//! Pi Zero side of the remote-pico PWM board: replaces the pigpiod calls.
//!
//! ```no_run
//! use pico_pwm::{Failsafe, PicoPwm};
//! let mut pico = PicoPwm::open("/dev/ttyACM0")?;
//! pico.set_failsafe(500, 0, &[Failsafe::PulseUs(1500); 4])?; // rudders/motor to neutral
//! pico.servo(0, 1500)?;                      // like pigpiod servo(gpio, µs)
//! pico.set_frequency(6, 500)?;               // slice 6 = channels 12, 13 at 500 Hz
//! pico.pwm(12, 32768)?;                      // 50 %
//! pico.set_pulses_us(0, &[1500, 1500, 1200, 1800])?; // channels 0..3 in one frame
//! # Ok::<(), pico_pwm::Error>(())
//! ```
//!
//! Channel n is GPn on the Pico (0..15); channels 2k and 2k+1 share slice k
//! and therefore its frequency. Every call waits for the Pico's answer
//! (≈1 ms over USB). A request without an answer is sent again, 4 tries of
//! 20 ms by default (every request is idempotent); [`Error::Timeout`] then
//! says what came back, and [`Error::is_disconnected`] tells a lost link
//! (reopen the port) from a slow one (keep it). The Pico falls back to its failsafe values when it hears
//! nothing for the failsafe timeout (500 ms at boot): send at least every
//! 100–200 ms, `status()` will do as a keep-alive.

use std::fmt;
use std::io::{self, Read, Write};
use std::time::{Duration, Instant};

use pico_protocol::wire::{
    ALL_SLICES, Deframer, ErrorCode, MAX_WIRE, Request, Response, Values, decode_response, encode_request,
};
pub use pico_protocol::wire::{Inputs, Status};
pub use pico_protocol::{ADC_PINS, ADC_VREF, CHANNELS, INPUT_PINS, OUTPUT_PINS, PROTOCOL_VERSION, SLICES, slice_of};

#[derive(Debug)]
pub enum Error {
    Io(io::Error),
    /// The device went away (unplugged, rebooted, USB reset): reopen it.
    Disconnected(io::Error),
    /// No usable answer after every try; the details tell where frames got lost.
    Timeout(NoAnswer),
    /// The Pico refused the request.
    Rejected(ErrorCode),
    /// Bad arguments, caught before sending.
    Invalid(&'static str),
    /// Answer of the wrong kind, or firmware with another protocol version.
    Protocol(String),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Error::Io(e) => write!(f, "pico: {e}"),
            Error::Disconnected(e) => write!(f, "pico: disconnected ({e})"),
            Error::Timeout(n) => write!(f, "pico: {n}"),
            Error::Rejected(c) => write!(f, "pico refused the request: {c:?}"),
            Error::Invalid(s) => write!(f, "pico: {s}"),
            Error::Protocol(s) => write!(f, "pico protocol: {s}"),
        }
    }
}

impl std::error::Error for Error {}

impl Error {
    /// The port is dead: drop it and open the device again.
    pub fn is_disconnected(&self) -> bool {
        matches!(self, Error::Disconnected(_))
    }

    /// The Pico did not answer in time but the port is still there.
    pub fn is_timeout(&self) -> bool {
        matches!(self, Error::Timeout(_))
    }
}

impl From<io::Error> for Error {
    fn from(e: io::Error) -> Self {
        use io::ErrorKind::*;
        // EIO, ENXIO, ENODEV: what a tty returns once its USB device is gone.
        let gone = matches!(e.kind(), BrokenPipe | NotConnected | UnexpectedEof | NotFound)
            || matches!(e.raw_os_error(), Some(5 | 6 | 19));
        if gone { Error::Disconnected(e) } else { Error::Io(e) }
    }
}

/// Why a request got no usable answer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NoAnswer {
    pub request: &'static str,
    pub tries: u32,
    pub waited: Duration,
    /// Bytes received while waiting.
    pub bytes: usize,
    /// Valid answers to earlier requests: the link is slower than the timeout.
    pub stale: u32,
    /// Frames that failed their CRC on the way back.
    pub damaged: u32,
}

impl fmt::Display for NoAnswer {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        write!(f, "no answer to {} after {} tries ({} ms): ", self.request, self.tries, self.waited.as_millis())?;
        if self.bytes == 0 {
            return write!(f, "nothing received (request or answer lost on USB, or Pico stuck)");
        }
        let mut parts = Vec::new();
        if self.stale > 0 {
            parts.push(format!("{} late answer(s) to earlier requests (raise the timeout)", self.stale));
        }
        if self.damaged > 0 {
            parts.push(format!("{} damaged frame(s)", self.damaged));
        }
        if parts.is_empty() {
            parts.push(format!("{} byte(s) but no complete frame", self.bytes));
        }
        write!(f, "{}", parts.join(", "))
    }
}

/// Link health since the port was opened, for diagnostics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LinkStats {
    /// Library calls that went on the wire.
    pub requests: u32,
    /// Frames written, retries included.
    pub sent: u32,
    pub retries: u32,
    /// Tries whose wait expired without an answer.
    pub unanswered: u32,
    /// Requests that ended in [`Error::Timeout`].
    pub failures: u32,
    /// Answers that arrived after their try had expired.
    pub stale: u32,
    /// Frames from the Pico that failed their CRC.
    pub damaged: u32,
    /// Requests the Pico received damaged (Nack BadFrame), then resent.
    pub refused: u32,
    /// Slowest round trip that got its answer, retries included.
    pub worst: Duration,
}

fn request_name(req: &Request) -> &'static str {
    match req {
        Request::Ping => "Ping",
        Request::SetFrequency { .. } => "SetFrequency",
        Request::SetPulseUs(_) => "SetPulseUs",
        Request::SetDuty(_) => "SetDuty",
        Request::SetFailsafe { .. } => "SetFailsafe",
        Request::GetStatus => "GetStatus",
        Request::Bootloader => "Bootloader",
        Request::GetInputs => "GetInputs",
        Request::SetOutputs { .. } => "SetOutputs",
        Request::SetOutputFailsafe { .. } => "SetOutputFailsafe",
    }
}

impl From<serialport::Error> for Error {
    fn from(e: serialport::Error) -> Self {
        match e.kind {
            serialport::ErrorKind::NoDevice => Error::Disconnected(io::Error::new(io::ErrorKind::NotFound, e.description)),
            serialport::ErrorKind::Io(kind) => io::Error::new(kind, e.description).into(),
            _ => Error::Io(e.into()),
        }
    }
}

pub type Result<T> = std::result::Result<T, Error>;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DeviceInfo {
    pub version: u8,
    pub channels: u8,
    pub slices: u8,
    pub clk_sys_hz: u32,
}

/// What a slice actually runs at after `set_frequency`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frequency {
    pub hz: f64,
    /// Counts per period − 1: the duty resolution.
    pub top: u16,
    /// Length of one count, i.e. the pulse-width resolution.
    pub resolution_us: f64,
}

/// What a channel does when the Pi Zero goes quiet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Failsafe {
    /// Output held low: no servo pulse, ESC disarmed.
    Low,
    /// Pulse of this width, e.g. 1500 µs servo neutral.
    PulseUs(u16),
    /// Keep the last command.
    Hold,
}

impl Failsafe {
    fn code(self) -> u16 {
        match self {
            Failsafe::Low => 0,
            Failsafe::PulseUs(us) => us.min(pico_protocol::FAILSAFE_HOLD - 1),
            Failsafe::Hold => pico_protocol::FAILSAFE_HOLD,
        }
    }
}

/// The serial port type [`PicoPwm::open`] returns.
pub type SerialPort = Box<dyn serialport::SerialPort>;

/// What an on/off output (GP16..21) does when the Pi Zero goes quiet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutputFailsafe {
    Low,
    High,
    Hold,
}

pub struct PicoPwm<P = SerialPort> {
    port: P,
    seq: u8,
    deframer: Deframer,
    timeout: Duration,
    tries: u32,
    clk_sys_hz: u32,
    stats: LinkStats,
}

pub const DEFAULT_TIMEOUT: Duration = Duration::from_millis(20);
pub const DEFAULT_TRIES: u32 = 4;

impl PicoPwm<SerialPort> {
    /// Opens the Pico's USB serial port and checks the firmware answers with
    /// the same protocol version. The baud rate means nothing over USB.
    pub fn open(path: &str) -> Result<Self> {
        let mut pico = Self::open_unchecked(path)?;
        pico.ping()?;
        Ok(pico)
    }

    /// Opens the port without checking the firmware version: only for
    /// [`PicoPwm::reboot_to_bootloader`], whose frame is the same in every
    /// version, to update an older firmware.
    pub fn open_unchecked(path: &str) -> Result<Self> {
        let port = serialport::new(path, 115_200).timeout(Duration::from_millis(10)).open()?;
        let _ = port.clear(serialport::ClearBuffer::All);
        Ok(PicoPwm::new(port))
    }
}

impl<P: Read + Write> PicoPwm<P> {
    /// Wraps any byte stream; the port's read timeout should be short
    /// (≈10 ms), the request timeout is [`PicoPwm::set_timeout`].
    pub fn new(port: P) -> Self {
        PicoPwm {
            port,
            seq: 0,
            deframer: Deframer::new(),
            timeout: DEFAULT_TIMEOUT,
            tries: DEFAULT_TRIES,
            clk_sys_hz: 0,
            stats: LinkStats::default(),
        }
    }

    /// Wait for each try (default 20 ms).
    pub fn set_timeout(&mut self, timeout: Duration) {
        self.timeout = timeout;
    }

    /// Tries per request, at least 1 (default 4). Keep tries × timeout well
    /// under the failsafe timeout.
    pub fn set_tries(&mut self, tries: u32) {
        self.tries = tries.clamp(1, 100);
    }

    pub fn link_stats(&self) -> LinkStats {
        self.stats
    }

    /// Sends `req` until an answer comes back, up to `tries` times. An answer
    /// to any try of this request is accepted: they are the same request.
    fn transact(&mut self, req: &Request) -> Result<Response> {
        let started = Instant::now();
        let mut no = NoAnswer { request: request_name(req), tries: 0, waited: Duration::ZERO, bytes: 0, stale: 0, damaged: 0 };
        let mut refused = false;
        self.stats.requests += 1;
        let mut wire = [0u8; MAX_WIRE];
        let mut buf = [0u8; 64];
        'tries: while no.tries < self.tries {
            if no.tries > 0 {
                self.stats.retries += 1;
            }
            no.tries += 1;
            refused = false;
            self.seq = self.seq.wrapping_add(1);
            let n = encode_request(self.seq, req, &mut wire);
            // No flush (tcdrain): it can block on a stuck USB link, and a tty
            // hands the bytes to the driver on write anyway.
            self.port.write_all(&wire[..n])?;
            self.stats.sent += 1;

            let deadline = Instant::now() + self.timeout;
            loop {
                match self.port.read(&mut buf) {
                    Ok(0) => return Err(io::Error::from(io::ErrorKind::UnexpectedEof).into()),
                    Ok(n) => {
                        no.bytes += n;
                        for &b in &buf[..n] {
                            let Some(raw) = self.deframer.push(b) else { continue };
                            match decode_response(raw) {
                                // seq of this try or of an earlier try of this request
                                Ok((seq, resp)) if (self.seq.wrapping_sub(seq) as u32) < no.tries => match resp {
                                    Response::Nack(ErrorCode::BadFrame) => {
                                        // The request was damaged on the way: send it again.
                                        self.stats.refused += 1;
                                        refused = true;
                                        continue 'tries;
                                    }
                                    Response::Nack(code) => return Err(Error::Rejected(code)),
                                    resp => {
                                        self.stats.worst = self.stats.worst.max(started.elapsed());
                                        return Ok(resp);
                                    }
                                },
                                Ok(_) => {
                                    no.stale += 1;
                                    self.stats.stale += 1;
                                }
                                Err(_) => {
                                    no.damaged += 1;
                                    self.stats.damaged += 1;
                                }
                            }
                        }
                    }
                    Err(e) if matches!(e.kind(), io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted) => {}
                    Err(e) => return Err(e.into()),
                }
                if Instant::now() >= deadline {
                    self.stats.unanswered += 1;
                    break;
                }
            }
        }
        if refused {
            return Err(Error::Rejected(ErrorCode::BadFrame)); // damaged on every try
        }
        no.waited = started.elapsed();
        self.stats.failures += 1;
        Err(Error::Timeout(no))
    }

    fn expect_ack(&mut self, req: &Request) -> Result<()> {
        match self.transact(req)? {
            Response::Ack => Ok(()),
            r => Err(Error::Protocol(format!("expected Ack, got {r:?}"))),
        }
    }

    pub fn ping(&mut self) -> Result<DeviceInfo> {
        match self.transact(&Request::Ping)? {
            Response::Pong { version, channels, slices, clk_sys_hz } => {
                if version != PROTOCOL_VERSION {
                    return Err(Error::Protocol(format!(
                        "firmware speaks version {version}, this library {PROTOCOL_VERSION}: reflash the Pico"
                    )));
                }
                self.clk_sys_hz = clk_sys_hz;
                Ok(DeviceInfo { version, channels, slices, clk_sys_hz })
            }
            r => Err(Error::Protocol(format!("expected Pong, got {r:?}"))),
        }
    }

    fn frequency(&mut self, slice: u8, hz: u32) -> Result<Frequency> {
        if self.clk_sys_hz == 0 {
            self.ping()?;
        }
        match self.transact(&Request::SetFrequency { slice, hz })? {
            Response::Frequency { millihz, top, div16, .. } => Ok(Frequency {
                hz: millihz as f64 / 1000.0,
                top,
                resolution_us: div16 as f64 / 16.0 / self.clk_sys_hz as f64 * 1e6,
            }),
            r => Err(Error::Protocol(format!("expected Frequency, got {r:?}"))),
        }
    }

    /// Frequency of slice `slice` (channels 2·slice and 2·slice+1),
    /// ≈7.5 Hz to 1.25 MHz. Pulse widths set in µs are kept.
    pub fn set_frequency(&mut self, slice: usize, hz: u32) -> Result<Frequency> {
        if slice >= SLICES {
            return Err(Error::Invalid("slice past 7"));
        }
        self.frequency(slice as u8, hz)
    }

    pub fn set_frequency_all(&mut self, hz: u32) -> Result<Frequency> {
        self.frequency(ALL_SLICES, hz)
    }

    /// Pulse widths in µs for channels `first..first + us.len()`.
    /// 0 = low; a width ≥ the period = always high.
    pub fn set_pulses_us(&mut self, first: usize, us: &[u16]) -> Result<()> {
        let v = Values::new(first, us).map_err(|_| Error::Invalid("channels past 15"))?;
        self.expect_ack(&Request::SetPulseUs(v))
    }

    /// Duty cycles, 0 = low … 65535 = always high, for channels
    /// `first..first + duty.len()`.
    pub fn set_duties(&mut self, first: usize, duty: &[u16]) -> Result<()> {
        let v = Values::new(first, duty).map_err(|_| Error::Invalid("channels past 15"))?;
        self.expect_ack(&Request::SetDuty(v))
    }

    /// Servo pulse in µs (pigpiod `servo`); 0 stops the pulses.
    pub fn servo(&mut self, channel: usize, us: u16) -> Result<()> {
        self.set_pulses_us(channel, &[us])
    }

    /// Duty cycle 0..=65535 (pigpiod `pwm`, with a fixed 16-bit range).
    pub fn pwm(&mut self, channel: usize, duty: u16) -> Result<()> {
        self.set_duties(channel, &[duty])
    }

    /// Uses a channel as a plain on/off output (duty 100 % or 0 %).
    pub fn set_digital(&mut self, channel: usize, on: bool) -> Result<()> {
        self.pwm(channel, if on { u16::MAX } else { 0 })
    }

    /// `timeout_ms` of silence trips the failsafe (0 disables it); then each
    /// channel of `first..first + values.len()` takes its value.
    pub fn set_failsafe(&mut self, timeout_ms: u16, first: usize, values: &[Failsafe]) -> Result<()> {
        let codes: Vec<u16> = values.iter().map(|f| f.code()).collect();
        let v = Values::new(first, &codes).map_err(|_| Error::Invalid("channels past 15"))?;
        self.expect_ack(&Request::SetFailsafe { timeout_ms, values: v })
    }

    /// Reboots the Pico into its USB bootloader: it then shows up as the
    /// RPI-RP2 drive, copy a .uf2 onto it to flash. The port is dead after.
    /// A lost Ack is not resent (the Pico leaves USB right after it), and a
    /// port that dies meanwhile means the reboot happened.
    pub fn reboot_to_bootloader(mut self) -> Result<()> {
        self.tries = 1;
        match self.expect_ack(&Request::Bootloader) {
            Err(Error::Disconnected(_)) => Ok(()),
            r => r,
        }
    }

    /// Switches on/off output `n` (0..5 = GP16..GP21).
    pub fn set_output(&mut self, n: usize, on: bool) -> Result<()> {
        if n >= OUTPUT_PINS.len() {
            return Err(Error::Invalid("output past 5"));
        }
        self.set_outputs(1 << n, if on { 1 << n } else { 0 })
    }

    /// Sets the outputs whose bit is in `mask` to their bit in `levels`
    /// (bit n = output n = GP16 + n), all in one frame.
    pub fn set_outputs(&mut self, mask: u8, levels: u8) -> Result<()> {
        if mask >> OUTPUT_PINS.len() != 0 {
            return Err(Error::Invalid("output past 5"));
        }
        self.expect_ack(&Request::SetOutputs { mask, levels })
    }

    /// Failsafe of outputs 0..values.len() (the others go low).
    /// Shares the PWM channels' timeout (`set_failsafe`, 500 ms at boot).
    pub fn set_output_failsafe(&mut self, values: &[OutputFailsafe]) -> Result<()> {
        if values.len() > OUTPUT_PINS.len() {
            return Err(Error::Invalid("output past 5"));
        }
        let (mut hold, mut levels) = (0u8, 0u8);
        for (n, v) in values.iter().enumerate() {
            match v {
                OutputFailsafe::Low => {}
                OutputFailsafe::High => levels |= 1 << n,
                OutputFailsafe::Hold => hold |= 1 << n,
            }
        }
        self.expect_ack(&Request::SetOutputFailsafe { hold, levels })
    }

    /// Digital inputs (GP22: level, falling edges since boot) and analog
    /// inputs (GP26..28: 0..4095 for 0..3.3 V, mean over the last 16 ms).
    pub fn inputs(&mut self) -> Result<Inputs> {
        match self.transact(&Request::GetInputs)? {
            Response::Inputs(i) => Ok(i),
            r => Err(Error::Protocol(format!("expected Inputs, got {r:?}"))),
        }
    }

    pub fn status(&mut self) -> Result<Status> {
        match self.transact(&Request::GetStatus)? {
            Response::Status(s) => Ok(s),
            r => Err(Error::Protocol(format!("expected Status, got {r:?}"))),
        }
    }
}

#[cfg(test)]
mod tests {
    //! The host library against the real board state machine, through an
    //! in-memory port.
    use super::*;
    use pico_protocol::board::Board;
    use std::collections::VecDeque;

    const CLK: u32 = 125_000_000;

    struct SimPort {
        board: Board,
        deframer: Deframer,
        to_host: VecDeque<u8>,
        now_ms: u64,
        /// Corrupt the next request on the way in.
        corrupt_next: bool,
        /// Swallow requests (Pico unplugged).
        dead: bool,
        /// Lose this many requests / answers.
        drop_requests: u32,
        drop_answers: u32,
        /// Answers come out only when the next frame is written (slow link).
        late: bool,
        held: Vec<u8>,
    }

    impl SimPort {
        fn new() -> Self {
            SimPort {
                board: Board::new(CLK),
                deframer: Deframer::new(),
                to_host: VecDeque::new(),
                now_ms: 0,
                corrupt_next: false,
                dead: false,
                drop_requests: 0,
                drop_answers: 0,
                late: false,
                held: Vec::new(),
            }
        }
    }

    impl Write for SimPort {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            if self.dead {
                return Ok(data.len());
            }
            if self.drop_requests > 0 {
                self.drop_requests -= 1;
                return Ok(data.len());
            }
            let held = std::mem::take(&mut self.held);
            self.to_host.extend(held);
            for &b in data {
                let b = if self.corrupt_next && b != 0 {
                    self.corrupt_next = false;
                    b ^ 0x10
                } else {
                    b
                };
                if let Some(raw) = self.deframer.push(b) {
                    let mut out = [0; MAX_WIRE];
                    let n = self.board.handle_frame(self.now_ms, raw, &mut out);
                    if self.drop_answers > 0 {
                        self.drop_answers -= 1;
                    } else if self.late {
                        self.held.extend(&out[..n]);
                    } else {
                        self.to_host.extend(&out[..n]);
                    }
                }
            }
            Ok(data.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    impl Read for SimPort {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            if self.to_host.is_empty() {
                return Err(io::ErrorKind::TimedOut.into());
            }
            // Dribble a few bytes at a time like a USB stream.
            let n = buf.len().min(self.to_host.len()).min(5);
            for b in buf.iter_mut().take(n) {
                *b = self.to_host.pop_front().unwrap();
            }
            Ok(n)
        }
    }

    fn pico() -> PicoPwm<SimPort> {
        PicoPwm::new(SimPort::new())
    }

    fn us_of(p: &PicoPwm<SimPort>, ch: usize) -> f64 {
        let r = p.port.board.regs(ch / 2);
        let c = if ch % 2 == 0 { r.compare_a } else { r.compare_b };
        c as f64 * r.div16 as f64 / 16.0 / (CLK as f64 / 1e6)
    }

    #[test]
    fn ping_reports_the_board() {
        let mut p = pico();
        assert_eq!(p.ping().unwrap(), DeviceInfo { version: PROTOCOL_VERSION, channels: 16, slices: 8, clk_sys_hz: CLK });
    }

    #[test]
    fn servo_pwm_and_digital() {
        let mut p = pico();
        p.servo(0, 1500).unwrap();
        p.set_pulses_us(1, &[1000, 2000]).unwrap();
        assert!((us_of(&p, 0) - 1500.0).abs() < 0.2);
        assert!((us_of(&p, 2) - 2000.0).abs() < 0.2);
        p.set_digital(15, true).unwrap();
        let r = p.port.board.regs(7);
        assert_eq!(r.compare_b, r.top + 1);
        p.pwm(15, 0).unwrap();
        assert_eq!(p.port.board.regs(7).compare_b, 0);
    }

    #[test]
    fn frequency_report() {
        let mut p = pico();
        let f = p.set_frequency(6, 500).unwrap();
        assert!((f.hz - 500.0).abs() < 0.01, "{f:?}");
        assert!(f.resolution_us < 0.05, "{f:?}");
        let f = p.set_frequency_all(50).unwrap();
        assert!((f.resolution_us - 0.3055).abs() < 0.001, "{f:?}");
        assert!(matches!(p.set_frequency(0, 3), Err(Error::Rejected(ErrorCode::BadFrequency))));
        assert!(matches!(p.set_frequency(8, 50), Err(Error::Invalid(_))));
    }

    #[test]
    fn bad_arguments_never_reach_the_wire() {
        let mut p = pico();
        assert!(matches!(p.servo(16, 1500), Err(Error::Invalid(_))));
        assert!(matches!(p.set_pulses_us(10, &[0; 7]), Err(Error::Invalid(_))));
        assert_eq!(p.status().unwrap().frames_ok, 1); // only the status itself
    }

    #[test]
    fn failsafe_values_and_status() {
        let mut p = pico();
        p.set_failsafe(200, 0, &[Failsafe::Low, Failsafe::PulseUs(1500), Failsafe::Hold]).unwrap();
        p.set_pulses_us(0, &[1800, 1800, 1800]).unwrap();
        p.port.now_ms = 1_000;
        p.port.board.tick(1_000);
        assert!(p.port.board.failsafe_active());
        assert_eq!(us_of(&p, 0), 0.0);
        assert!((us_of(&p, 1) - 1500.0).abs() < 0.2);
        assert!((us_of(&p, 2) - 1800.0).abs() < 0.2);
        let s = p.status().unwrap();
        assert!(s.failsafe_active);
        assert_eq!((s.uptime_ms, s.failsafe_trips, s.frames_ok), (1_000, 1, 3));
    }

    #[test]
    fn damaged_request_is_refused_then_link_recovers() {
        let mut p = pico();
        p.port.corrupt_next = true;
        // Refused as BadFrame (or its Nack lost to a damaged seq): sent again.
        p.set_timeout(Duration::from_millis(20));
        p.servo(0, 1500).unwrap();
        assert!((us_of(&p, 0) - 1500.0).abs() < 0.2);
        assert_eq!(p.link_stats().retries, 1);
        assert_eq!(p.status().unwrap().frames_bad, 1);
        // With a single try the damaged request is reported, never accepted.
        p.set_tries(1);
        p.port.corrupt_next = true;
        assert!(matches!(p.servo(0, 1000), Err(Error::Rejected(ErrorCode::BadFrame)) | Err(Error::Timeout(_))));
        assert!((us_of(&p, 0) - 1500.0).abs() < 0.2);
    }

    #[test]
    fn outputs() {
        let mut p = pico();
        assert_eq!(p.port.board.take_outputs(), Some(0));
        p.set_output(3, true).unwrap();
        p.set_output(0, true).unwrap();
        p.set_output(3, false).unwrap();
        assert_eq!(p.port.board.take_outputs(), Some(0b0001));
        p.set_outputs(0b0110, 0b0110).unwrap();
        assert_eq!(p.port.board.take_outputs(), Some(0b0111));
        assert!(matches!(p.set_output(6, true), Err(Error::Invalid(_))));
        p.set_output(5, true).unwrap();
        assert_eq!(p.port.board.take_outputs(), Some(0b10_0111));
        p.set_output(5, false).unwrap();
        p.port.board.take_outputs();
        p.set_output_failsafe(&[OutputFailsafe::Hold, OutputFailsafe::Low, OutputFailsafe::High]).unwrap();
        p.port.board.tick(10_000);
        assert_eq!(p.port.board.take_outputs(), Some(0b0101)); // 0 held high, 1 low, 2 high, 3 low
    }

    #[test]
    fn inputs_pass_through() {
        let mut p = pico();
        p.port.board.set_inputs(Inputs::new(0, &[5], &[1294, 2068, 2628]));
        let i = p.inputs().unwrap();
        assert_eq!((i.is_high(0), i.falls(0), i.adc(0), i.adc(1), i.adc(2)), (false, 5, 1294, 2068, 2628));
        assert!((i.adc_volts(1) - 1.6665).abs() < 0.001);
    }

    #[test]
    fn silent_pico_times_out() {
        let mut p = pico();
        p.port.dead = true;
        p.set_timeout(Duration::from_millis(30));
        p.set_tries(3);
        let t = Instant::now();
        let Err(Error::Timeout(no)) = p.status() else { panic!() };
        assert!(t.elapsed() >= Duration::from_millis(90));
        assert_eq!((no.request, no.tries, no.bytes, no.stale), ("GetStatus", 3, 0, 0));
        assert!(no.to_string().contains("nothing received"), "{no}");
        let st = p.link_stats();
        assert_eq!((st.requests, st.sent, st.retries, st.unanswered, st.failures), (1, 3, 2, 3, 1));
    }

    #[test]
    fn lost_frames_are_sent_again() {
        let mut p = pico();
        p.set_timeout(Duration::from_millis(10));
        p.port.drop_answers = 1;
        p.servo(0, 1500).unwrap();
        p.port.drop_requests = 2;
        p.servo(1, 1600).unwrap();
        assert!((us_of(&p, 1) - 1600.0).abs() < 0.2);
        let st = p.link_stats();
        assert_eq!((st.requests, st.sent, st.retries, st.unanswered, st.failures), (2, 5, 3, 3, 0));
        // The Pico saw the lost answer's request twice, the lost requests never.
        assert_eq!(p.status().unwrap().frames_ok, 4);
    }

    #[test]
    fn late_answers() {
        let mut p = pico();
        p.set_timeout(Duration::from_millis(10));
        p.port.late = true;
        // The answer to try 1 shows up during try 2: same request, accepted.
        p.servo(0, 1500).unwrap();
        assert_eq!(p.link_stats().retries, 1);
        // With one try it is too late, and the next request sees it as stale.
        p.set_tries(1);
        assert!(p.servo(0, 1500).unwrap_err().is_timeout());
        let Err(Error::Timeout(no)) = p.servo(0, 1500) else { panic!() };
        assert!(no.stale >= 1 && no.to_string().contains("raise the timeout"), "{no}");
    }

    #[test]
    fn unplugged_device_is_disconnected() {
        let e: Error = io::Error::from_raw_os_error(5).into();
        assert!(e.is_disconnected());
        let e: Error = io::Error::from(io::ErrorKind::BrokenPipe).into();
        assert!(e.is_disconnected());
        let e: Error = io::Error::from(io::ErrorKind::PermissionDenied).into();
        assert!(!e.is_disconnected());
    }
}
