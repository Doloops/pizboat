#!/bin/sh
# Cross-compiles the library and the picopwm tool for the Pi Zero 2 W (64-bit).
# Copy target/aarch64-unknown-linux-gnu/release/picopwm to the Zero.
# Tests on the PC: cargo test
set -e
cd "$(dirname "$0")"
cargo build --target=aarch64-unknown-linux-gnu --release
