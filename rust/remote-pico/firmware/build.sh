#!/bin/sh
# Builds remote-pico.uf2: hold BOOTSEL while plugging the Pico in, then copy
# the .uf2 onto the RPI-RP2 drive.
set -e
cd "$(dirname "$0")"
cargo build --release
python3 elf2uf2.py target/thumbv6m-none-eabi/release/remote-pico remote-pico.uf2
