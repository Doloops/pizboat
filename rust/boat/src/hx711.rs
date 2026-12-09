// HX711 load-cell ADC, bit-banged through pigpiod (no root, no C library).
//
// PD_SCK held high for more than 60 µs powers the chip down, and a pigpiod
// round trip is longer than that. So a whole reading (24 data pulses plus the
// gain pulses) is sent as one pigpiod batch: the daemon runs the commands back
// to back and the clock never waits on the network while high.
// DOUT changes on the rising edge of PD_SCK and holds until the next one, so
// each bit is read right after the falling edge.

use crate::pigpiod::{Pigpiod, CMD_READ, CMD_WRITE, INPUT, OUTPUT};

use std::io;
use std::thread;
use std::time::{Duration, Instant};

/// HX711 gain settings which also select the channel
#[derive(Clone, Copy, Debug)]
#[allow(dead_code)]
pub enum Gain {
    /// Channel A with gain of 128 (default)
    ChAGain128 = 1,
    /// Channel B with gain of 32
    ChBGain32 = 2,
    /// Channel A with gain of 64
    ChAGain64 = 3,
}

/// A new conversion is ready every 100 ms (10 SPS) or 12.5 ms (80 SPS).
const READY_TIMEOUT: Duration = Duration::from_secs(1);
const READY_POLL: Duration = Duration::from_millis(1);

pub struct HX711 {
    pig: Pigpiod,
    pd_sck_pin: u32,
    dout_pin: u32,
    gain: Gain,
}

impl HX711 {
    /// * `pig` - connection to pigpiod
    /// * `dout_pin` - GPIO pin number for data output (DOUT)
    /// * `pd_sck_pin` - GPIO pin number for power down and serial clock (PD_SCK)
    /// * `gain` - gain and channel for every reading
    pub fn new(mut pig: Pigpiod, dout_pin: u32, pd_sck_pin: u32, gain: Gain) -> io::Result<Self> {
        pig.set_mode(pd_sck_pin, OUTPUT)?;
        pig.set_mode(dout_pin, INPUT)?;
        pig.write(pd_sck_pin, false)?;

        let mut hx711 = HX711 { pig, pd_sck_pin, dout_pin, gain };
        hx711.reset()?;
        hx711.init()?;
        Ok(hx711)
    }

    /// 10 clock pulses to flush whatever the chip was shifting out.
    fn init(&mut self) -> io::Result<()> {
        let mut cmds = Vec::new();
        for _ in 0..10 {
            self.push_pulse(&mut cmds);
        }
        self.pig.batch(&cmds).map(|_| ())
    }

    fn push_pulse(&self, cmds: &mut Vec<(u32, u32, u32)>) {
        cmds.push((CMD_WRITE, self.pd_sck_pin, 1));
        cmds.push((CMD_WRITE, self.pd_sck_pin, 0));
    }

    /// DOUT low means a conversion is ready.
    pub fn is_ready(&mut self) -> io::Result<bool> {
        Ok(!self.pig.read(self.dout_pin)?)
    }

    /// Raw reading, the 24-bit two's-complement word XOR 0x800000 (zero at 0x800000).
    /// Ok(None) when the chip did not become ready in time.
    pub fn get_value(&mut self) -> io::Result<Option<i32>> {
        let start = Instant::now();
        while !self.is_ready()? {
            if start.elapsed() > READY_TIMEOUT {
                return Ok(None);
            }
            thread::sleep(READY_POLL);
        }

        let mut cmds = Vec::with_capacity(24 * 3 + 3 * 2);
        for _ in 0..24 {
            self.push_pulse(&mut cmds);
            cmds.push((CMD_READ, self.dout_pin, 0));
        }
        // Extra pulses select the gain of the next reading.
        for _ in 0..self.gain as u8 {
            self.push_pulse(&mut cmds);
        }
        let results = self.pig.batch(&cmds)?;

        let count = results
            .chunks_exact(3)
            .take(24)
            .fold(0i32, |count, r| (count << 1) | (r[2] != 0) as i32);
        Ok(Some(count ^ 0x800000))
    }

    /// PD_SCK high for more than 60 µs powers the chip down.
    pub fn power_down(&mut self) -> io::Result<()> {
        self.pig.write(self.pd_sck_pin, false)?;
        thread::sleep(Duration::from_micros(100));
        self.pig.write(self.pd_sck_pin, true)?;
        thread::sleep(Duration::from_micros(100));
        Ok(())
    }

    /// Back to Channel A, gain 128; the gain set here applies from the second reading.
    pub fn power_up(&mut self) -> io::Result<()> {
        self.pig.write(self.pd_sck_pin, false)?;
        thread::sleep(Duration::from_micros(100));
        Ok(())
    }

    /// Power cycle.
    pub fn reset(&mut self) -> io::Result<()> {
        self.power_down()?;
        self.power_up()
    }
}
