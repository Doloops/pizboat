//! The Pico's state machine, kept free of hardware so it runs in tests.
//!
//! The firmware feeds it raw frames and the time, calls [`Board::tick`]
//! regularly, and copies [`Board::regs`] of every slice reported by
//! [`Board::take_dirty`] to the PWM registers.
//!
//! * Boot: every slice at 50 Hz, every output low (no servo pulse), failsafe
//!   armed at 500 ms with every output low.
//! * A channel remembers its unit (µs or duty), so a frequency change keeps
//!   servo pulse widths.
//! * Failsafe: when no valid frame (any request counts) arrived for
//!   `timeout_ms`, each channel takes its failsafe value (µs, 0 = low,
//!   0xFFFF = hold). It stays there until the host sends new values.

use crate::pwm::SliceTiming;
use crate::wire::{
    ALL_SLICES, ErrorCode, Inputs, MAX_WIRE, Request, Response, Status, Values, decode_request, encode_response,
};
use crate::{CHANNELS, FAILSAFE_HOLD, PROTOCOL_VERSION, SLICES, slice_of};

/// Outputs (GP16..21): bit n = output n. Low at boot, low on failsafe.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct OutputState {
    levels: u8,
    fs_hold: u8,
    fs_levels: u8,
    dirty: bool,
}

pub const DEFAULT_HZ: u32 = 50;
pub const DEFAULT_FAILSAFE_MS: u16 = 500;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Setting {
    PulseUs(u16),
    Duty(u16),
}

/// Register values of one slice.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SliceRegs {
    pub div16: u16,
    pub top: u16,
    pub compare_a: u16,
    pub compare_b: u16,
}

pub struct Board {
    clk_hz: u32,
    timing: [SliceTiming; SLICES],
    setting: [Setting; CHANNELS],
    failsafe: [u16; CHANNELS],
    failsafe_timeout_ms: u16,
    last_rx_ms: u64,
    failsafe_active: bool,
    failsafe_trips: u32,
    frames_ok: u32,
    frames_bad: u32,
    dirty: u8,
    bootloader: bool,
    inputs: Inputs,
    outputs: OutputState,
}

impl Board {
    pub fn new(clk_hz: u32) -> Self {
        let t = SliceTiming::for_frequency(clk_hz, DEFAULT_HZ).expect("50 Hz always fits");
        Board {
            clk_hz,
            timing: [t; SLICES],
            setting: [Setting::PulseUs(0); CHANNELS],
            failsafe: [0; CHANNELS],
            failsafe_timeout_ms: DEFAULT_FAILSAFE_MS,
            last_rx_ms: 0,
            failsafe_active: false,
            failsafe_trips: 0,
            frames_ok: 0,
            frames_bad: 0,
            dirty: 0xFF,
            bootloader: false,
            inputs: Inputs::default(),
            outputs: OutputState { levels: 0, fs_hold: 0, fs_levels: 0, dirty: true },
        }
    }

    /// Handles one raw frame (from `Deframer`) and writes the response
    /// frame into `out`; returns its length.
    pub fn handle_frame(&mut self, now_ms: u64, raw: &[u8], out: &mut [u8; MAX_WIRE]) -> usize {
        let (seq, resp) = match decode_request(raw) {
            Ok((seq, req)) => {
                self.frames_ok = self.frames_ok.wrapping_add(1);
                self.last_rx_ms = now_ms;
                let resp = self.apply(now_ms, req); // Status reports the state before this frame
                self.failsafe_active = false;
                (seq, resp)
            }
            Err((seq, code)) => {
                self.frames_bad = self.frames_bad.wrapping_add(1);
                (seq, Response::Nack(code))
            }
        };
        encode_response(seq, &resp, out)
    }

    fn apply(&mut self, now_ms: u64, req: Request) -> Response {
        match req {
            Request::Ping => Response::Pong {
                version: PROTOCOL_VERSION,
                channels: CHANNELS as u8,
                slices: SLICES as u8,
                clk_sys_hz: self.clk_hz,
            },
            Request::SetFrequency { slice, hz } => {
                let slices = match slice {
                    ALL_SLICES => 0..SLICES,
                    s if (s as usize) < SLICES => s as usize..s as usize + 1,
                    _ => return Response::Nack(ErrorCode::BadSlice),
                };
                let Some(t) = SliceTiming::for_frequency(self.clk_hz, hz) else {
                    return Response::Nack(ErrorCode::BadFrequency);
                };
                for s in slices {
                    self.timing[s] = t;
                    self.dirty |= 1 << s;
                }
                Response::Frequency { slice, millihz: t.millihz(self.clk_hz), top: t.top, div16: t.div16 }
            }
            Request::SetPulseUs(v) => self.set(&v, Setting::PulseUs),
            Request::SetDuty(v) => self.set(&v, Setting::Duty),
            Request::SetFailsafe { timeout_ms, values } => {
                self.failsafe_timeout_ms = timeout_ms;
                for (ch, x) in values.iter() {
                    self.failsafe[ch] = x;
                }
                Response::Ack
            }
            Request::Bootloader => {
                self.bootloader = true;
                Response::Ack
            }
            Request::GetInputs => Response::Inputs(self.inputs),
            Request::SetOutputs { mask, levels } => {
                let o = &mut self.outputs;
                o.levels = (o.levels & !mask) | (levels & mask);
                o.dirty = true;
                Response::Ack
            }
            Request::SetOutputFailsafe { hold, levels } => {
                self.outputs.fs_hold = hold;
                self.outputs.fs_levels = levels;
                Response::Ack
            }
            Request::GetStatus => Response::Status(Status {
                uptime_ms: now_ms as u32,
                failsafe_active: self.failsafe_active,
                failsafe_trips: self.failsafe_trips,
                frames_ok: self.frames_ok,
                frames_bad: self.frames_bad,
            }),
        }
    }

    fn set(&mut self, v: &Values, f: fn(u16) -> Setting) -> Response {
        for (ch, x) in v.iter() {
            self.setting[ch] = f(x);
            self.dirty |= 1 << slice_of(ch);
        }
        Response::Ack
    }

    /// Trips the failsafe when the host went quiet. Call it every few ms.
    pub fn tick(&mut self, now_ms: u64) {
        let timeout = self.failsafe_timeout_ms as u64;
        if timeout == 0 || self.failsafe_active || now_ms.saturating_sub(self.last_rx_ms) < timeout {
            return;
        }
        self.failsafe_active = true;
        self.failsafe_trips = self.failsafe_trips.wrapping_add(1);
        let o = &mut self.outputs;
        o.levels = (o.levels & o.fs_hold) | (o.fs_levels & !o.fs_hold);
        o.dirty = true;
        for ch in 0..CHANNELS {
            if self.failsafe[ch] != FAILSAFE_HOLD {
                self.setting[ch] = Setting::PulseUs(self.failsafe[ch]);
                self.dirty |= 1 << slice_of(ch);
            }
        }
    }

    /// Output levels (bit n = output n) when they changed since the last call.
    pub fn take_outputs(&mut self) -> Option<u8> {
        let o = &mut self.outputs;
        core::mem::take(&mut o.dirty).then_some(o.levels)
    }

    /// Latest input snapshot from the firmware, returned by GetInputs.
    pub fn set_inputs(&mut self, inputs: Inputs) {
        self.inputs = inputs;
    }

    /// True once a Bootloader request was answered: the firmware sends the
    /// Ack, then reboots into the USB bootloader.
    pub fn bootloader_requested(&self) -> bool {
        self.bootloader
    }

    pub fn failsafe_active(&self) -> bool {
        self.failsafe_active
    }

    /// Bit n set: slice n changed since the last call.
    pub fn take_dirty(&mut self) -> u8 {
        core::mem::take(&mut self.dirty)
    }

    pub fn regs(&self, slice: usize) -> SliceRegs {
        let t = self.timing[slice];
        let cmp = |s: Setting| match s {
            Setting::PulseUs(us) => t.compare_for_us(self.clk_hz, us),
            Setting::Duty(d) => t.compare_for_duty(d),
        };
        SliceRegs {
            div16: t.div16,
            top: t.top,
            compare_a: cmp(self.setting[2 * slice]),
            compare_b: cmp(self.setting[2 * slice + 1]),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::{Deframer, decode_response, encode_request};

    const CLK: u32 = 125_000_000;

    fn call(b: &mut Board, now: u64, req: Request) -> Response {
        let mut wire = [0; MAX_WIRE];
        let n = encode_request(42, &req, &mut wire);
        let mut d = Deframer::new();
        let raw: Vec<u8> = wire[..n].iter().find_map(|&x| d.push(x).map(|f| f.to_vec())).unwrap();
        let mut out = [0; MAX_WIRE];
        let m = b.handle_frame(now, &raw, &mut out);
        let raw = out[..m - 1].to_vec();
        let (seq, resp) = decode_response(&raw).unwrap();
        assert_eq!(seq, 42);
        resp
    }

    fn us_of(b: &Board, ch: usize) -> f64 {
        let r = b.regs(ch / 2);
        let c = if ch % 2 == 0 { r.compare_a } else { r.compare_b };
        c as f64 * r.div16 as f64 / 16.0 / (CLK as f64 / 1e6)
    }

    #[test]
    fn boots_low_at_50hz() {
        let mut b = Board::new(CLK);
        assert_eq!(b.take_dirty(), 0xFF);
        for s in 0..SLICES {
            assert_eq!(b.regs(s), SliceRegs { div16: 611, top: 65465, compare_a: 0, compare_b: 0 });
        }
    }

    #[test]
    fn pulses_duty_and_dirty_slices() {
        let mut b = Board::new(CLK);
        b.take_dirty();
        let v = Values::new(3, &[1000, 1500, 2000]).unwrap(); // channels 3,4,5 → slices 1,2
        assert_eq!(call(&mut b, 1, Request::SetPulseUs(v)), Response::Ack);
        assert_eq!(b.take_dirty(), 0b0000_0110);
        for (ch, us) in [(3, 1000.0), (4, 1500.0), (5, 2000.0)] {
            assert!((us_of(&b, ch) - us).abs() < 0.2, "ch{ch}: {}", us_of(&b, ch));
        }
        call(&mut b, 2, Request::SetDuty(Values::new(15, &[0xFFFF]).unwrap()));
        assert_eq!(b.take_dirty(), 0b1000_0000);
        let r = b.regs(7);
        assert_eq!(r.compare_b, r.top + 1); // always high
    }

    #[test]
    fn frequency_change_keeps_pulse_width() {
        let mut b = Board::new(CLK);
        call(&mut b, 1, Request::SetPulseUs(Values::new(0, &[1500, 1500]).unwrap()));
        let r = call(&mut b, 2, Request::SetFrequency { slice: 0, hz: 333 });
        let Response::Frequency { millihz, .. } = r else { panic!("{r:?}") };
        assert!((millihz as i32 - 333_000).abs() < 50);
        assert!((us_of(&b, 0) - 1500.0).abs() < 0.2);
        assert_eq!(b.regs(1).div16, 611); // other slices untouched
        assert!(matches!(call(&mut b, 3, Request::SetFrequency { slice: ALL_SLICES, hz: 20_000 }), Response::Frequency { .. }));
        assert!((0..SLICES).all(|s| b.regs(s).top == 6249));
        assert_eq!(call(&mut b, 4, Request::SetFrequency { slice: 8, hz: 50 }), Response::Nack(ErrorCode::BadSlice));
        assert_eq!(call(&mut b, 5, Request::SetFrequency { slice: 0, hz: 2 }), Response::Nack(ErrorCode::BadFrequency));
    }

    #[test]
    fn failsafe_trips_holds_and_recovers() {
        let mut b = Board::new(CLK);
        let fs = Values::new(0, &[0, 1500, FAILSAFE_HOLD]).unwrap();
        call(&mut b, 0, Request::SetFailsafe { timeout_ms: 200, values: fs });
        call(&mut b, 10, Request::SetPulseUs(Values::new(0, &[1800, 1800, 1800]).unwrap()));
        b.tick(209);
        assert!(!b.failsafe_active());
        b.tick(210);
        assert!(b.failsafe_active());
        assert_eq!(us_of(&b, 0), 0.0); // off
        assert!((us_of(&b, 1) - 1500.0).abs() < 0.2); // neutral
        assert!((us_of(&b, 2) - 1800.0).abs() < 0.2); // hold
        let Response::Status(s) = call(&mut b, 300, Request::GetStatus) else { panic!() };
        // reported active, then the GetStatus frame itself revives the link
        assert!(s.failsafe_active && !b.failsafe_active());
        assert_eq!((s.uptime_ms, s.failsafe_trips, s.frames_ok, s.frames_bad), (300, 1, 3, 0));
        b.tick(400);
        assert!(!b.failsafe_active()); // 100 ms since the last frame
        b.tick(500);
        let Response::Status(s) = call(&mut b, 501, Request::GetStatus) else { panic!() };
        assert_eq!((s.failsafe_active, s.failsafe_trips), (true, 2));
    }

    #[test]
    fn bootloader_request() {
        let mut b = Board::new(CLK);
        assert!(!b.bootloader_requested());
        assert_eq!(call(&mut b, 0, Request::Bootloader), Response::Ack);
        assert!(b.bootloader_requested());
    }

    #[test]
    fn outputs_and_their_failsafe() {
        let mut b = Board::new(CLK);
        assert_eq!(b.take_outputs(), Some(0)); // low at boot
        assert_eq!(b.take_outputs(), None);
        call(&mut b, 0, Request::SetOutputs { mask: 0b1111, levels: 0b1011 });
        assert_eq!(b.take_outputs(), Some(0b1011));
        call(&mut b, 1, Request::SetOutputs { mask: 0b0001, levels: 0 }); // only output 0
        assert_eq!(b.take_outputs(), Some(0b1010));
        // failsafe: output 1 held, output 2 forced high, others low
        call(&mut b, 2, Request::SetOutputFailsafe { hold: 0b0010, levels: 0b0100 });
        b.tick(2 + DEFAULT_FAILSAFE_MS as u64);
        assert!(b.failsafe_active());
        assert_eq!(b.take_outputs(), Some(0b0110));
        assert_eq!(call(&mut b, 3, Request::SetOutputs { mask: 0b100_0000, levels: 0 }), Response::Nack(ErrorCode::BadChannel));
    }

    #[test]
    fn inputs_snapshot() {
        let mut b = Board::new(CLK);
        assert_eq!(call(&mut b, 0, Request::GetInputs), Response::Inputs(Inputs::default()));
        b.set_inputs(Inputs::new(0, &[42], &[1294, 2068, 2628]));
        let Response::Inputs(i) = call(&mut b, 1, Request::GetInputs) else { panic!() };
        assert_eq!((i.len(), i.is_high(0), i.falls(0)), (1, false, 42));
        assert_eq!((i.adc_len(), i.adc(0), i.adc(2)), (3, 1294, 2628));
    }

    #[test]
    fn failsafe_disabled_with_zero_timeout() {
        let mut b = Board::new(CLK);
        call(&mut b, 0, Request::SetFailsafe { timeout_ms: 0, values: Values::new(0, &[0]).unwrap() });
        b.tick(1_000_000);
        assert!(!b.failsafe_active());
    }

    #[test]
    fn damaged_frames_are_counted_and_nacked() {
        let mut b = Board::new(CLK);
        let mut out = [0; MAX_WIRE];
        let n = b.handle_frame(0, &[0x05, 0x01, 0x02, 0x03, 0x04], &mut out);
        let (_, r) = decode_response(&out[..n - 1]).unwrap();
        assert_eq!(r, Response::Nack(ErrorCode::BadFrame));
        let Response::Status(s) = call(&mut b, 1, Request::GetStatus) else { panic!() };
        assert_eq!(s.frames_bad, 1);
    }
}
