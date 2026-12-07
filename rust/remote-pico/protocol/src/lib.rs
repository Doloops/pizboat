//! Protocol between the Pi Zero (host) and the Pico PWM board, shared by the
//! firmware and the host library. `no_std`, no dependencies, tested on the PC.
//!
//! * [`wire`]  frames: COBS-encoded, 0x00-terminated, CRC-8 checked,
//!   request/response matched by a sequence byte.
//! * [`pwm`]   RP2040 PWM arithmetic: frequency → divider/top, µs → compare.
//! * [`board`] the device state machine (channels, failsafe, counters); the
//!   firmware only copies its register values to the hardware.

#![cfg_attr(not(test), no_std)]

pub mod board;
pub mod pwm;
pub mod wire;

/// Bumped on any incompatible frame change; returned by `Ping`.
pub const PROTOCOL_VERSION: u8 = 4; // 2: GetInputs, 3: SetOutputs, 4: outputs GP16..21
/// Hardware PWM channels: 8 slices × outputs A/B on GP0..GP15.
pub const CHANNELS: usize = 16;
pub const SLICES: usize = 8;
/// On/off outputs: output n is `OUTPUT_PINS[n]` (they share PWM slices
/// 0..2 with GP0..GP5, so they cannot do independent PWM).
pub const OUTPUT_PINS: [u8; 6] = [16, 17, 18, 19, 20, 21];
/// Digital inputs reported by `GetInputs`, in order: input n is
/// `INPUT_PINS[n]`, with a pull-up to 3.3 V.
pub const INPUT_PINS: [u8; 1] = [22];
pub const MAX_INPUTS: usize = 8;
/// Analog inputs reported by `GetInputs`: ADC n is `ADC_PINS[n]`,
/// 12-bit (0..4095 for 0..3.3 V), mean of 16 samples taken over 16 ms.
pub const ADC_PINS: [u8; 3] = [26, 27, 28];
pub const MAX_ADC: usize = 4;
/// Full-scale voltage of the Pico ADC (its 3.3 V supply).
pub const ADC_VREF: f32 = 3.3;
/// Failsafe value meaning "keep the last command".
pub const FAILSAFE_HOLD: u16 = 0xFFFF;

/// Slice of a channel; the two channels of a slice share its frequency.
pub const fn slice_of(channel: usize) -> usize {
    channel / 2
}
