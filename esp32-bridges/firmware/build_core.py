"""PlatformIO extra script to compile shared C11 core sources from ../core."""

# ruff: noqa: F821

import os

Import("env")

core_dir = os.path.abspath(os.path.join(env["PROJECT_DIR"], "..", "core"))
env.BuildSources(os.path.join("$BUILD_DIR", "bw_core"), core_dir, src_filter=["+<*.c>"])
