/*
 * main.cpp — Brickwright ESP32 BLE Hardware Bridge Firmware (EV3 / NXT / RCX)
 *
 * Exposes a standard CoreBluetooth-compatible BLE GATT Nordic UART Service
 * (+ Control/Status characteristic) so App Store iPad / iOS / macOS / Chrome
 * clients running Brickwright can talk to non-BLE LEGO hubs without MFi:
 *
 *   - BW_TARGET_EV3: Classic-BT RFCOMM/SPP <-> BLE GATT (requires Classic ESP32)
 *   - BW_TARGET_NXT: Classic-BT SPP (PIN 1234 + keepalive) <-> BLE GATT (Classic ESP32)
 *   - BW_TARGET_RCX: 38 kHz IR UART (2400-8-O-1 + LEDC carrier) <-> BLE GATT
 *                    (works on ESP32, ESP32-C3, and ESP32-S3)
 *
 * All protocol framing, MTU chunking, RCX echo suppression, and Control TLV
 * parsing live in the portable C11 core (`../core/bw_bridge_*.c`).
 */
#include <Arduino.h>
#include <BLE2902.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>

extern "C" {
#include "bw_bridge_gatt.h"
}

static bw_gatt_bridge_t g_bridge;

#if defined(BW_TARGET_EV3) || defined(BW_TARGET_NXT)
#include <BluetoothSerial.h>
static BluetoothSerial SerialBT;
#endif

#if defined(BW_TARGET_RCX) || defined(BW_TARGET_PF) || defined(BW_TARGET_IR_DUAL)
#define BW_HAS_IR 1
#include <HardwareSerial.h>
#ifndef BW_RCX_TX_PIN
#define BW_RCX_TX_PIN 17
#endif
#ifndef BW_RCX_RX_PIN
#define BW_RCX_RX_PIN 16
#endif
#ifndef BW_RCX_CARRIER_PIN
#define BW_RCX_CARRIER_PIN 18
#endif
#define BW_RCX_CARRIER_HZ 38000u
#define BW_RCX_IDLE_FLUSH_MS 20u
#if defined(CONFIG_IDF_TARGET_ESP32C3) || (defined(SOC_UART_NUM) && (SOC_UART_NUM <= 2))
static HardwareSerial &RcxUart = Serial1;
#else
static HardwareSerial &RcxUart = Serial2;
#endif
static unsigned long g_rcx_last_hub_rx_ms = 0;
static unsigned long g_rcx_last_ble_rx_ms = 0;

/*
 * Transmit a LEGO Power Functions 16-bit IR word on the shared 38 kHz LEDC
 * carrier using exact 6-cycle (158 us) marks and RC v1.20 spaces/repeats.
 * Temporarily drives BW_RCX_TX_PIN as GPIO (active-low = IR light on), then
 * restores UART2 for RCX frames.
 */
static void send_pf_ir_word(uint16_t word, uint8_t repeats) {
    bw_pf_pulse_t pulses[BW_PF_PULSE_COUNT];
    if (bw_pf_encode_pulses(word, pulses) != BW_OK) {
        return;
    }
    if (repeats == 0 || repeats > BW_PF_MAX_REPEATS) {
        repeats = BW_PF_DEFAULT_REPEATS;
    }
    uint8_t ch = (uint8_t)((word >> 12) & 0x03u);

    RcxUart.end();
    pinMode(BW_RCX_TX_PIN, OUTPUT);
    digitalWrite(BW_RCX_TX_PIN, HIGH); /* IR LED off */

    for (uint8_t r = 0; r < repeats; ++r) {
        uint16_t delay_ms = bw_pf_repeat_delay_ms(ch, r);
        if (r > 0) {
            delay(delay_ms);
        }
        for (size_t i = 0; i < BW_PF_PULSE_COUNT; ++i) {
            digitalWrite(BW_RCX_TX_PIN, LOW); /* gate 38 kHz carrier ON */
            delayMicroseconds(pulses[i].mark_us);
            digitalWrite(BW_RCX_TX_PIN, HIGH); /* gate 38 kHz carrier OFF */
            delayMicroseconds(pulses[i].space_us);
        }
    }

    bool fast = (g_bridge.options & BW_OPT_RCX_BAUD_4800) != 0;
    RcxUart.begin(fast ? 4800 : 2400, fast ? SERIAL_8N1 : SERIAL_8O1,
                  BW_RCX_RX_PIN, BW_RCX_TX_PIN);
}
#endif

#if defined(BW_TARGET_RF24_BLE_ADV)
#include <esp_gap_ble_api.h>
static void broadcast_mk_ble_adv(const uint8_t *adv_struct, size_t len) {
    /*
     * Transmit raw BLE ManufacturerData (0xFFF0) advertisement packet to
     * Mould King 4.0 / 6.0 2.4 GHz hubs without requiring any extra hardware.
     */
    uint8_t raw_adv[31];
    size_t pos = 0;
    raw_adv[pos++] = 2;    /* Flags AD len */
    raw_adv[pos++] = 0x01; /* Flags AD type */
    raw_adv[pos++] = 0x06; /* LE General Discoverable | BR/EDR Not Supported */
    if (pos + len > sizeof(raw_adv)) {
        return;
    }
    memcpy(raw_adv + pos, adv_struct, len);
    pos += len;
    esp_ble_gap_config_adv_data_raw(raw_adv, (uint32_t)pos);
}
#endif

#if defined(BW_ENABLE_NRF24)
#include <SPI.h>
#ifndef BW_NRF24_CE_PIN
#define BW_NRF24_CE_PIN 4
#endif
#ifndef BW_NRF24_CSN_PIN
#define BW_NRF24_CSN_PIN 5
#endif
/*
 * Minimal register-level nRF24L01+ SPI driver matching Nordic datasheet &
 * Brickwright `bw-board/src/devices/nrf24.js` (CONFIG, EN_AA, EN_RXADDR,
 * SETUP_AW, RF_CH, RF_SETUP, STATUS, TX_ADDR, W_TX_PAYLOAD, FLUSH_TX).
 */
static void nrf24_write_reg(uint8_t reg, uint8_t val) {
    digitalWrite(BW_NRF24_CSN_PIN, LOW);
    SPI.transfer((uint8_t)(0x20u | (reg & 0x1Fu)));
    SPI.transfer(val);
    digitalWrite(BW_NRF24_CSN_PIN, HIGH);
}

static void nrf24_init_radio() {
    pinMode(BW_NRF24_CE_PIN, OUTPUT);
    pinMode(BW_NRF24_CSN_PIN, OUTPUT);
    digitalWrite(BW_NRF24_CE_PIN, LOW);
    digitalWrite(BW_NRF24_CSN_PIN, HIGH);
    SPI.begin();
    nrf24_write_reg(0x00, 0x02); /* CONFIG: PWR_UP=1, PRIM_RX=0, CRC disabled (software XN297) */
    nrf24_write_reg(0x01, 0x00); /* EN_AA: disable auto-ack for raw XN297/BK2425 */
    nrf24_write_reg(0x03, 0x03); /* SETUP_AW: 5-byte address */
    nrf24_write_reg(0x06, 0x07); /* RF_SETUP: 1 Mbps, 0 dBm */
}

static bool nrf24_send_xn297(uint8_t rf_ch, const uint8_t *addr,
                             const uint8_t *payload, size_t payload_len) {
    uint8_t pkt[BW_XN297_MAX_PACKET];
    size_t pkt_len = 0;
    if (bw_xn297_encode_packet(addr, payload, payload_len, pkt, sizeof(pkt), &pkt_len) != BW_OK) {
        return false;
    }
    nrf24_write_reg(0x05, (uint8_t)(rf_ch & 0x7Fu)); /* RF_CH */
    /* Fixed 5-byte XN297 preamble-sync TX_ADDR: 0x55 0x0F 0x71 0x0C 0x00 */
    digitalWrite(BW_NRF24_CSN_PIN, LOW);
    SPI.transfer(0x20u | 0x10u); /* W_REGISTER | TX_ADDR */
    static const uint8_t xn_sync[5] = { 0x55, 0x0F, 0x71, 0x0C, 0x00 };
    for (int i = 0; i < 5; ++i) SPI.transfer(xn_sync[i]);
    digitalWrite(BW_NRF24_CSN_PIN, HIGH);

    digitalWrite(BW_NRF24_CSN_PIN, LOW);
    SPI.transfer(0xE1u); /* FLUSH_TX */
    digitalWrite(BW_NRF24_CSN_PIN, HIGH);

    digitalWrite(BW_NRF24_CSN_PIN, LOW);
    SPI.transfer(0xA0u); /* W_TX_PAYLOAD */
    for (size_t i = 0; i < pkt_len; ++i) SPI.transfer(pkt[i]);
    digitalWrite(BW_NRF24_CSN_PIN, HIGH);

    digitalWrite(BW_NRF24_CE_PIN, HIGH);
    delayMicroseconds(15);
    digitalWrite(BW_NRF24_CE_PIN, LOW);
    nrf24_write_reg(0x07, 0x70); /* Clear STATUS IRQ flags */
    return true;
}
#endif

#ifndef BW_DEFAULT_HUB_NAME
#if defined(BW_TARGET_EV3)
#define BW_DEFAULT_HUB_NAME "EV3"
#elif defined(BW_TARGET_NXT)
#define BW_DEFAULT_HUB_NAME "NXT"
#else
#define BW_DEFAULT_HUB_NAME "RCX"
#endif
#endif

#ifndef BW_NXT_BT_PIN
#define BW_NXT_BT_PIN "1234"
#endif

static BLEServer *g_ble_server = nullptr;
static BLECharacteristic *g_tx_char = nullptr;
static BLECharacteristic *g_ctrl_char = nullptr;
static volatile bool g_ble_connected = false;
static volatile bool g_reconnect_requested = false;
#if defined(BW_TARGET_EV3) || defined(BW_TARGET_NXT)
static unsigned long g_last_reconnect_ms = 0;
static unsigned long g_last_keepalive_ms = 0;
#endif

static bw_bridge_mode_t active_mode() {
#if defined(BW_TARGET_EV3)
    return BW_MODE_EV3;
#elif defined(BW_TARGET_NXT)
    return BW_MODE_NXT;
#elif defined(BW_TARGET_IR_DUAL)
    return BW_MODE_IR_DUAL;
#elif defined(BW_TARGET_PF)
    return BW_MODE_PF;
#elif defined(BW_TARGET_RF24_BLE_ADV)
    return BW_MODE_RF24_BLE_ADV;
#elif defined(BW_TARGET_RF24_NRF24)
    return BW_MODE_RF24_NRF24;
#else
    return BW_MODE_RCX;
#endif
}

static String advertised_name() {
    uint64_t mac = ESP.getEfuseMac();
    uint16_t suffix = (uint16_t)((mac >> 32) & 0xFFFFu);
    char buf[24];
#if defined(BW_TARGET_EV3)
    snprintf(buf, sizeof(buf), "BW-EV3-%04X", suffix);
#elif defined(BW_TARGET_NXT)
    snprintf(buf, sizeof(buf), "BW-NXT-%04X", suffix);
#elif defined(BW_TARGET_IR_DUAL)
    snprintf(buf, sizeof(buf), "BW-IR-%04X", suffix);
#elif defined(BW_TARGET_PF)
    snprintf(buf, sizeof(buf), "BW-PF-%04X", suffix);
#elif defined(BW_TARGET_RF24_BLE_ADV)
    snprintf(buf, sizeof(buf), "BW-MK-%04X", suffix);
#elif defined(BW_TARGET_RF24_NRF24)
    snprintf(buf, sizeof(buf), "BW-RF24-%04X", suffix);
#else
    snprintf(buf, sizeof(buf), "BW-RCX-%04X", suffix);
#endif
    return String(buf);
}

static bool ble_tx_notify_cb(const uint8_t *chunk, size_t len, void *ctx) {
    (void)ctx;
    if (!g_ble_connected || !g_tx_char || len == 0) {
        return false;
    }
    g_tx_char->setValue(const_cast<uint8_t *>(chunk), len);
    g_tx_char->notify();
    /* Small pacing delay avoids overflowing iOS CoreBluetooth notification queue on bursts. */
    delay(2);
    return true;
}

static bool ble_ctrl_notify_cb(const uint8_t *chunk, size_t len, void *ctx) {
    (void)ctx;
    if (!g_ctrl_char || len == 0) {
        return false;
    }
    g_ctrl_char->setValue(const_cast<uint8_t *>(chunk), len);
    if (g_ble_connected) {
        g_ctrl_char->notify();
    }
    return true;
}

static bool hub_write_cb(const uint8_t *data, size_t len, void *ctx) {
    (void)ctx;
#if defined(BW_TARGET_EV3) || defined(BW_TARGET_NXT)
    if (!SerialBT.connected()) {
        return false;
    }
    size_t written = SerialBT.write(data, len);
    SerialBT.flush();
    return written == len;
#elif defined(BW_HAS_IR)
    if (len == BW_PF_BLE_FRAME_LEN && data[0] == BW_PF_BLE_MAGIC) {
        uint16_t word = (uint16_t)(((uint16_t)data[2] << 8) | data[3]);
        send_pf_ir_word(word, data[1]);
        return true;
    }
    size_t written = RcxUart.write(data, len);
    RcxUart.flush();
    return written == len;
#elif defined(BW_TARGET_RF24_BLE_ADV)
    if (len < 3u || data[0] != BW_RF24_BLE_MAGIC) {
        return false;
    }
    uint8_t sub = data[1];
    const uint8_t *pl = data + 3u;
    size_t plen = data[2];
    uint8_t adv[BW_MK_ADV_STRUCT_LEN];
    if (sub == BW_RF24_CMD_MK4_CONNECT) {
        uint8_t tg[8];
        bw_mk4_build_connect(tg);
        if (bw_mk_build_ble_adv(tg, sizeof(tg), adv) == BW_OK) {
            broadcast_mk_ble_adv(adv, sizeof(adv));
            return true;
        }
    } else if (sub == BW_RF24_CMD_MK4_CHANNELS && plen >= 4u) {
        uint8_t tg[8];
        bw_mk4_build_channels(reinterpret_cast<const int8_t *>(pl), tg);
        if (bw_mk_build_ble_adv(tg, sizeof(tg), adv) == BW_OK) {
            broadcast_mk_ble_adv(adv, sizeof(adv));
            return true;
        }
    } else if (sub == BW_RF24_CMD_MK6_CONNECT) {
        uint8_t tg[10];
        bw_mk6_build_connect(tg);
        if (bw_mk_build_ble_adv(tg, sizeof(tg), adv) == BW_OK) {
            broadcast_mk_ble_adv(adv, sizeof(adv));
            return true;
        }
    } else if (sub == BW_RF24_CMD_MK6_CHANNELS && plen >= 7u) {
        uint8_t tg[10];
        bw_mk6_build_channels(pl[0], reinterpret_cast<const int8_t *>(pl + 1u), tg);
        if (bw_mk_build_ble_adv(tg, sizeof(tg), adv) == BW_OK) {
            broadcast_mk_ble_adv(adv, sizeof(adv));
            return true;
        }
    } else if (sub == BW_RF24_CMD_RAW_BLE_ADV && plen > 0u) {
        broadcast_mk_ble_adv(pl, plen);
        return true;
    }
    return false;
#elif defined(BW_ENABLE_NRF24)
    if (len < 3u || data[0] != BW_RF24_BLE_MAGIC || data[1] != BW_RF24_CMD_XN297_TX) {
        return false;
    }
    size_t plen = data[2];
    if (plen <= 6u) {
        return false;
    }
    return nrf24_send_xn297(data[3], data + 4u, data + 9u, plen - 6u);
#else
    (void)data;
    (void)len;
    return false;
#endif
}

static void ctrl_action_cb(bw_ctrl_opcode_t op, const uint8_t *arg, size_t arg_len, void *ctx) {
    (void)arg;
    (void)arg_len;
    (void)ctx;
    if (op == BW_CTRL_SET_TARGET || op == BW_CTRL_RECONNECT) {
        g_reconnect_requested = true;
    }
#if defined(BW_HAS_IR)
    if (op == BW_CTRL_SET_OPTIONS) {
        bool fast = (g_bridge.options & BW_OPT_RCX_BAUD_4800) != 0;
        RcxUart.end();
        RcxUart.begin(fast ? 4800 : 2400, fast ? SERIAL_8N1 : SERIAL_8O1,
                      BW_RCX_RX_PIN, BW_RCX_TX_PIN);
    }
#endif
}

class BridgeServerCallbacks : public BLEServerCallbacks {
    void onConnect(BLEServer *server) override {
        g_ble_connected = true;
        uint16_t mtu = server->getPeerMTU(server->getConnId());
        bw_gatt_bridge_set_mtu(&g_bridge, mtu);
        uint8_t status[BW_STATUS_PACKET_LEN];
        size_t slen = 0;
        if (bw_gatt_encode_status(&g_bridge, status, sizeof(status), &slen) == BW_OK) {
            ble_ctrl_notify_cb(status, slen, nullptr);
        }
    }

    void onDisconnect(BLEServer *server) override {
        g_ble_connected = false;
        bw_gatt_bridge_set_mtu(&g_bridge, BW_BLE_MIN_ATT_MTU);
        server->startAdvertising();
    }
};

class BridgeRxCallbacks : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *characteristic) override {
        std::string val = characteristic->getValue();
        if (val.empty()) {
            return;
        }
        bw_gatt_on_ble_rx(&g_bridge, reinterpret_cast<const uint8_t *>(val.data()), val.size());
#if defined(BW_HAS_IR)
        g_rcx_last_ble_rx_ms = millis();
#endif
    }
};

class BridgeCtrlCallbacks : public BLECharacteristicCallbacks {
    void onWrite(BLECharacteristic *characteristic) override {
        std::string val = characteristic->getValue();
        if (!val.empty()) {
            bw_gatt_on_ctrl_write(
                &g_bridge, reinterpret_cast<const uint8_t *>(val.data()), val.size());
        }
    }
};

static void setup_ble() {
    String dev_name = advertised_name();
    BLEDevice::init(dev_name.c_str());
    BLEDevice::setMTU(247);

    g_ble_server = BLEDevice::createServer();
    g_ble_server->setCallbacks(new BridgeServerCallbacks());

    BLEService *service = g_ble_server->createService(BW_GATT_SERVICE_UUID);

    BLECharacteristic *rx_char = service->createCharacteristic(
        BW_GATT_CHAR_RX_UUID,
        BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
    rx_char->setCallbacks(new BridgeRxCallbacks());

    g_tx_char = service->createCharacteristic(
        BW_GATT_CHAR_TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
    g_tx_char->addDescriptor(new BLE2902());

    g_ctrl_char = service->createCharacteristic(
        BW_GATT_CHAR_CTRL_UUID,
        BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE |
            BLECharacteristic::PROPERTY_NOTIFY);
    g_ctrl_char->addDescriptor(new BLE2902());
    g_ctrl_char->setCallbacks(new BridgeCtrlCallbacks());

    uint8_t status[BW_STATUS_PACKET_LEN];
    size_t slen = 0;
    if (bw_gatt_encode_status(&g_bridge, status, sizeof(status), &slen) == BW_OK) {
        g_ctrl_char->setValue(status, slen);
    }

    service->start();

    BLEAdvertising *adv = BLEDevice::getAdvertising();
    adv->addServiceUUID(BW_GATT_SERVICE_UUID);
    adv->setScanResponse(true);
    /* iOS CoreBluetooth connection interval guidance (7.5 ms - 15 ms). */
    adv->setMinPreferred(0x06);
    adv->setMaxPreferred(0x0C);
    BLEDevice::startAdvertising();

    Serial.printf("[bw-bridge] BLE advertising as %s\n", dev_name.c_str());
}

#if defined(BW_TARGET_EV3) || defined(BW_TARGET_NXT)
static void connect_classic_bt() {
    const char *target = g_bridge.target[0] ? g_bridge.target : BW_DEFAULT_HUB_NAME;
    bw_gatt_bridge_set_link_state(&g_bridge, BW_LINK_CONNECTING, 127);
    Serial.printf("[bw-bridge] Connecting Classic-BT SPP to '%s'...\n", target);
    bool ok = SerialBT.connect(String(target));
    if (ok) {
        bw_gatt_bridge_set_link_state(&g_bridge, BW_LINK_CONNECTED, -50);
        Serial.println("[bw-bridge] Classic-BT connected!");
    } else {
        bw_gatt_bridge_set_link_state(&g_bridge, BW_LINK_ERROR, 127);
        Serial.println("[bw-bridge] Classic-BT connect failed; will retry.");
    }
    g_last_reconnect_ms = millis();
}
#endif

void setup() {
    Serial.begin(115200);
    delay(200);

    bw_gatt_bridge_init(&g_bridge, active_mode(), ble_tx_notify_cb, ble_ctrl_notify_cb,
                        hub_write_cb, ctrl_action_cb, nullptr);
    strncpy(g_bridge.target, BW_DEFAULT_HUB_NAME, sizeof(g_bridge.target) - 1);

    setup_ble();

#if defined(BW_TARGET_EV3) || defined(BW_TARGET_NXT)
    String bt_host = advertised_name() + "-BT";
    SerialBT.begin(bt_host, true); /* Master mode */
#if defined(BW_TARGET_NXT)
    SerialBT.setPin(BW_NXT_BT_PIN);
#endif
    connect_classic_bt();
#elif defined(BW_HAS_IR)
    /*
     * Hardware 38 kHz carrier (50% duty) on BW_RCX_CARRIER_PIN.
     * Wire IR LED cathode to BW_RCX_TX_PIN (active-low UART TX) and anode
     * through current-limiting resistor to BW_RCX_CARRIER_PIN (or an NPN/FET
     * AND gate): IR_LED = carrier(38 kHz) AND NOT(TXD).
     */
    ledcSetup(0, BW_RCX_CARRIER_HZ, 8);
    ledcAttachPin(BW_RCX_CARRIER_PIN, 0);
    ledcWrite(0, 128); /* 50% duty cycle */

    RcxUart.begin(2400, SERIAL_8O1, BW_RCX_RX_PIN, BW_RCX_TX_PIN);
    bw_gatt_bridge_set_link_state(&g_bridge, BW_LINK_CONNECTED, -40);
    Serial.printf("[bw-bridge] Dual 38 kHz IR ready (RCX 2400-8-O-1 + PF RC v1.20 on GPIO %d)\n",
                  BW_RCX_CARRIER_PIN);
#elif defined(BW_TARGET_RF24_BLE_ADV)
    bw_gatt_bridge_set_link_state(&g_bridge, BW_LINK_CONNECTED, -45);
    Serial.println("[bw-bridge] Mould King 4.0/6.0 BLE-Advertising (0xFFF0) ready");
#elif defined(BW_ENABLE_NRF24)
    nrf24_init_radio();
    bw_gatt_bridge_set_link_state(&g_bridge, BW_LINK_CONNECTED, -45);
    Serial.printf("[bw-bridge] nRF24L01+ 2.4 GHz GFSK/XN297 ready (CE=%d, CSN=%d)\n",
                  BW_NRF24_CE_PIN, BW_NRF24_CSN_PIN);
#endif
}

void loop() {
    unsigned long now = millis();
    (void)now;

#if defined(BW_TARGET_EV3) || defined(BW_TARGET_NXT)
    if (g_reconnect_requested) {
        g_reconnect_requested = false;
        if (SerialBT.connected()) {
            SerialBT.disconnect();
        }
        connect_classic_bt();
    } else if (!SerialBT.connected()) {
        if (g_bridge.link_state == BW_LINK_CONNECTED) {
            bw_gatt_bridge_set_link_state(&g_bridge, BW_LINK_IDLE, 127);
        }
        if (now - g_last_reconnect_ms >= 5000UL) {
            connect_classic_bt();
        }
    } else {
        uint8_t buf[128];
        int avail = SerialBT.available();
        if (avail > 0) {
            size_t to_read = (size_t)avail > sizeof(buf) ? sizeof(buf) : (size_t)avail;
            size_t got = SerialBT.readBytes(buf, to_read);
            if (got > 0) {
                bw_gatt_on_hub_rx(&g_bridge, buf, got);
                g_last_keepalive_ms = now;
            }
        }
#if defined(BW_TARGET_NXT)
        /* Prevent NXT RFCOMM idle drops with periodic KEEP_ALIVE no-reply telegram. */
        if ((g_bridge.options & BW_OPT_NXT_KEEPALIVE) && (now - g_last_keepalive_ms >= 15000UL)) {
            uint8_t ka[8];
            size_t ka_len = 0;
            if (bw_nxt_build_keepalive(ka, sizeof(ka), &ka_len) == BW_OK) {
                hub_write_cb(ka, ka_len, nullptr);
            }
            g_last_keepalive_ms = now;
        }
#endif
    }
#elif defined(BW_HAS_IR)
    uint8_t buf[64];
    int avail = RcxUart.available();
    if (avail > 0) {
        size_t to_read = (size_t)avail > sizeof(buf) ? sizeof(buf) : (size_t)avail;
        size_t got = RcxUart.readBytes(buf, to_read);
        if (got > 0) {
            bw_gatt_on_hub_rx(&g_bridge, buf, got);
            g_rcx_last_hub_rx_ms = now;
        }
    }
    if (g_rcx_last_ble_rx_ms && (now - g_rcx_last_ble_rx_ms >= BW_RCX_IDLE_FLUSH_MS)) {
        g_rcx_last_ble_rx_ms = 0;
        bw_gatt_flush_rcx(&g_bridge, false);
    }
    if (g_rcx_last_hub_rx_ms && (now - g_rcx_last_hub_rx_ms >= BW_RCX_IDLE_FLUSH_MS)) {
        g_rcx_last_hub_rx_ms = 0;
        bw_gatt_flush_rcx(&g_bridge, true);
    }
#endif
    delay(1);
}
