//! RP2040 PWM slice arithmetic.
//!
//! A slice counts 0..=top at clk_sys / (div16 / 16), so
//! f = clk_sys * 16 / (div16 * (top + 1)). The divider is picked as small as
//! possible, which gives the largest top, i.e. the finest pulse resolution.
//! top is capped at 65534 so that compare = top + 1 (always high) fits in u16.
//!
//! At 50 Hz with clk_sys = 125 MHz: div16 = 611 (÷38.19), top = 65465,
//! one count = 0.31 µs.

pub const TOP_MAX: u32 = 65534;
const DIV16_MIN: u32 = 16; // ÷1
const DIV16_MAX: u32 = 0xFFF; // ÷255.9375
/// Below this many counts per period the duty resolution is too coarse.
const PERIOD_MIN: u32 = 100;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SliceTiming {
    /// Divider in 1/16 (16 = ÷1).
    pub div16: u16,
    pub top: u16,
}

impl SliceTiming {
    /// Closest timing for `hz`, or None when out of range
    /// (≈7.5 Hz .. 1.25 MHz at 125 MHz).
    pub fn for_frequency(clk_hz: u32, hz: u32) -> Option<Self> {
        if hz == 0 {
            return None;
        }
        let clk16 = clk_hz as u64 * 16;
        let hz = hz as u64;
        let div16 = clk16.div_ceil(hz * (TOP_MAX as u64 + 1)).max(DIV16_MIN as u64);
        if div16 > DIV16_MAX as u64 {
            return None;
        }
        let period = (clk16 + div16 * hz / 2) / (div16 * hz); // rounded top + 1
        if period < PERIOD_MIN as u64 {
            return None;
        }
        let period = period.min(TOP_MAX as u64 + 1);
        Some(SliceTiming { div16: div16 as u16, top: (period - 1) as u16 })
    }

    /// Frequency actually produced, in mHz.
    pub fn millihz(&self, clk_hz: u32) -> u32 {
        let num = clk_hz as u64 * 16 * 1000;
        let den = self.div16 as u64 * (self.top as u64 + 1);
        ((num + den / 2) / den) as u32
    }

    /// Compare value for a pulse of `us` µs (rounded), saturating at
    /// top + 1 = always high.
    pub fn compare_for_us(&self, clk_hz: u32, us: u16) -> u16 {
        let num = us as u64 * clk_hz as u64 * 16;
        let den = self.div16 as u64 * 1_000_000;
        let c = (num + den / 2) / den;
        c.min(self.top as u64 + 1) as u16
    }

    /// Compare value for a duty cycle of duty/65535 (65535 = always high).
    pub fn compare_for_duty(&self, duty: u16) -> u16 {
        let period = self.top as u32 + 1;
        ((duty as u32 * period + 32767) / 65535) as u16
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const CLK: u32 = 125_000_000;

    #[test]
    fn servo_50hz() {
        let t = SliceTiming::for_frequency(CLK, 50).unwrap();
        assert_eq!(t, SliceTiming { div16: 611, top: 65465 });
        assert!((t.millihz(CLK) as i32 - 50_000).abs() <= 1);
        // 1500 µs → 1500 / 0.30552 µs per count
        let c = t.compare_for_us(CLK, 1500);
        let us = c as f64 * 611.0 / 16.0 / 125.0;
        assert!((us - 1500.0).abs() < 0.2, "{us}");
        assert_eq!(t.compare_for_us(CLK, 0), 0);
        assert_eq!(t.compare_for_us(CLK, 30_000), t.top + 1); // > period: always high
    }

    #[test]
    fn pigpio_style_500hz() {
        // remote/src/main.rs runs its PWM at 500 Hz.
        let t = SliceTiming::for_frequency(CLK, 500).unwrap();
        assert!((t.millihz(CLK) as i32 - 500_000).abs() <= 10);
        assert_eq!(t.compare_for_duty(0), 0);
        assert_eq!(t.compare_for_duty(65535), t.top + 1);
        let half = t.compare_for_duty(32768) as i32;
        assert!((half - (t.top as i32 + 1) / 2).abs() <= 1);
    }

    #[test]
    fn range_limits() {
        assert!(SliceTiming::for_frequency(CLK, 0).is_none());
        assert!(SliceTiming::for_frequency(CLK, 7).is_none());
        assert!(SliceTiming::for_frequency(CLK, 8).is_some());
        assert!(SliceTiming::for_frequency(CLK, 1_250_000).is_some());
        assert!(SliceTiming::for_frequency(CLK, 1_300_000).is_none());
        // 20 kHz (motor drivers): ÷1, 6250 counts.
        assert_eq!(SliceTiming::for_frequency(CLK, 20_000), Some(SliceTiming { div16: 16, top: 6249 }));
    }

    #[test]
    fn frequency_error_is_small_everywhere() {
        for hz in (8..2_000).chain((2_000..1_250_000).step_by(997)) {
            let t = SliceTiming::for_frequency(CLK, hz).unwrap();
            let err = (t.millihz(CLK) as f64 / 1000.0 - hz as f64).abs() / hz as f64;
            assert!(err < 0.006, "{hz} Hz: {err}");
        }
    }
}
