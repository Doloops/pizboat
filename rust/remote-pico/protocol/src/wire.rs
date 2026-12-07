//! Frame format, both directions:
//!
//! ```text
//! COBS( seq | tag | payload… | crc8 ) 0x00
//! ```
//!
//! * COBS removes every 0x00 from the frame, so 0x00 always marks its end
//!   and a reader resynchronises after any garbage.
//! * crc8: polynomial 0x07 over seq, tag and payload.
//! * The response repeats the request's seq. All integers little-endian.
//!
//! Requests (host → Pico)
//! | tag  | name         | payload                                   | answer    |
//! |------|--------------|-------------------------------------------|-----------|
//! | 0x01 | Ping         | –                                         | Pong      |
//! | 0x02 | SetFrequency | slice u8 (0xFF = all), hz u32             | Frequency |
//! | 0x03 | SetPulseUs   | first u8, n × u16 µs                      | Ack       |
//! | 0x04 | SetDuty      | first u8, n × u16 (65535 = 100 %)         | Ack       |
//! | 0x05 | SetFailsafe  | timeout_ms u16 (0 = off), first u8, n × u16 µs or 0xFFFF hold | Ack |
//! | 0x06 | GetStatus    | –                                         | Status    |
//! | 0x07 | Bootloader   | magic u32 0xB007_10AD                     | Ack, then the Pico reboots as a USB drive (RPI-RP2) |
//! | 0x08 | GetInputs    | –                                         | Inputs    |
//! | 0x09 | SetOutputs   | mask u8, levels u8 (bit n = output n)     | Ack       |
//! | 0x0A | SetOutputFailsafe | hold u8, levels u8: outputs not held take their level bit | Ack |
//!
//! Responses (Pico → host)
//! | tag  | name      | payload                                          |
//! |------|-----------|--------------------------------------------------|
//! | 0x80 | Ack       | –                                                |
//! | 0x81 | Pong      | version u8, channels u8, slices u8, clk_sys_hz u32 |
//! | 0x82 | Frequency | slice u8, millihz u32, top u16, div16 u16       |
//! | 0x86 | Status    | uptime_ms u32, failsafe u8, failsafe_trips u32, frames_ok u32, frames_bad u32 |
//! | 0x88 | Inputs    | count u8, levels u8 (bit n = input n high), count × falling edges u32, adc_count u8, adc_count × u16 (0..4095) |
//! | 0xFF | Nack      | error u8 ([`ErrorCode`])                        |

use crate::{ADC_VREF, CHANNELS, MAX_ADC, MAX_INPUTS, OUTPUT_PINS};

/// Largest frame before COBS: seq + tag + payload + crc.
pub const MAX_BODY: usize = 64;
/// Largest frame on the wire: COBS adds one byte per 254, plus the 0x00.
pub const MAX_WIRE: usize = MAX_BODY + 2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ErrorCode {
    /// COBS or CRC error: the frame was damaged.
    BadFrame = 1,
    UnknownTag = 2,
    BadLength = 3,
    /// Channel index past 15, or more values than channels.
    BadChannel = 4,
    /// Slice index past 7.
    BadSlice = 5,
    /// Frequency the slice cannot produce (≈7.5 Hz .. 1.25 MHz).
    BadFrequency = 6,
}

impl ErrorCode {
    fn from_u8(v: u8) -> Option<Self> {
        Some(match v {
            1 => Self::BadFrame,
            2 => Self::UnknownTag,
            3 => Self::BadLength,
            4 => Self::BadChannel,
            5 => Self::BadSlice,
            6 => Self::BadFrequency,
            _ => return None,
        })
    }
}

/// Consecutive channel values `first..first + len`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Values {
    first: u8,
    len: u8,
    data: [u16; CHANNELS],
}

impl Values {
    pub fn new(first: usize, values: &[u16]) -> Result<Self, ErrorCode> {
        if values.is_empty() || first + values.len() > CHANNELS {
            return Err(ErrorCode::BadChannel);
        }
        let mut data = [0; CHANNELS];
        data[..values.len()].copy_from_slice(values);
        Ok(Values { first: first as u8, len: values.len() as u8, data })
    }

    pub fn first(&self) -> usize {
        self.first as usize
    }

    pub fn values(&self) -> &[u16] {
        &self.data[..self.len as usize]
    }

    /// (channel, value) pairs.
    pub fn iter(&self) -> impl Iterator<Item = (usize, u16)> + '_ {
        self.values().iter().enumerate().map(|(i, &v)| (self.first() + i, v))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request {
    Ping,
    SetFrequency { slice: u8, hz: u32 },
    SetPulseUs(Values),
    SetDuty(Values),
    SetFailsafe { timeout_ms: u16, values: Values },
    GetStatus,
    /// Reboots into the ROM's USB bootloader, for flashing from the Zero.
    Bootloader,
    GetInputs,
    /// Sets the outputs whose bit is in `mask` to their bit in `levels`.
    SetOutputs { mask: u8, levels: u8 },
    /// On failsafe, outputs in `hold` keep their state, the others take
    /// their bit in `levels`.
    SetOutputFailsafe { hold: u8, levels: u8 },
}

/// Bits of the outputs that exist.
pub const OUTPUT_MASK: u8 = ((1u16 << OUTPUT_PINS.len()) - 1) as u8;

/// Guards [`Request::Bootloader`] against a stray frame.
pub const BOOTLOADER_MAGIC: u32 = 0xB007_10AD;

pub const ALL_SLICES: u8 = 0xFF;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Status {
    pub uptime_ms: u32,
    /// Failsafe state when this request arrived (the request itself then
    /// revives the link).
    pub failsafe_active: bool,
    /// Times the failsafe tripped since boot.
    pub failsafe_trips: u32,
    pub frames_ok: u32,
    pub frames_bad: u32,
}

/// Digital inputs (level now, falling edges counted since boot, wrapping)
/// and analog inputs (12-bit readings). Digital input n is
/// [`crate::INPUT_PINS`]`[n]`, analog input n is [`crate::ADC_PINS`]`[n]`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Inputs {
    count: u8,
    levels: u8,
    falls: [u32; MAX_INPUTS],
    adc_count: u8,
    adc: [u16; MAX_ADC],
}

impl Inputs {
    /// `levels`: bit n set when digital input n is high.
    pub fn new(levels: u8, falls: &[u32], adc: &[u16]) -> Self {
        let n = falls.len().min(MAX_INPUTS);
        let mut f = [0; MAX_INPUTS];
        f[..n].copy_from_slice(&falls[..n]);
        let mask = if n == 8 { 0xFF } else { (1u8 << n) - 1 };
        let m = adc.len().min(MAX_ADC);
        let mut a = [0; MAX_ADC];
        a[..m].copy_from_slice(&adc[..m]);
        Inputs { count: n as u8, levels: levels & mask, falls: f, adc_count: m as u8, adc: a }
    }

    /// Number of digital inputs.
    pub fn len(&self) -> usize {
        self.count as usize
    }

    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    /// Number of analog inputs.
    pub fn adc_len(&self) -> usize {
        self.adc_count as usize
    }

    /// Raw reading of analog input `i`, 0..4095 for 0..3.3 V (0 past the last).
    pub fn adc(&self, i: usize) -> u16 {
        if i < self.adc_len() { self.adc[i] } else { 0 }
    }

    /// Analog input `i` in volts at the Pico pin.
    pub fn adc_volts(&self, i: usize) -> f32 {
        self.adc(i) as f32 * ADC_VREF / 4095.0
    }

    /// True when input `i` is high (false past the last input).
    pub fn is_high(&self, i: usize) -> bool {
        i < self.len() && self.levels & (1 << i) != 0
    }

    /// Falling edges on input `i` since the Pico booted (0 past the last input).
    pub fn falls(&self, i: usize) -> u32 {
        if i < self.len() { self.falls[i] } else { 0 }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Response {
    Ack,
    Pong { version: u8, channels: u8, slices: u8, clk_sys_hz: u32 },
    Frequency { slice: u8, millihz: u32, top: u16, div16: u16 },
    Status(Status),
    Inputs(Inputs),
    Nack(ErrorCode),
}

// ---------------------------------------------------------------- framing

pub fn crc8(data: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &b in data {
        crc ^= b;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 { (crc << 1) ^ 0x07 } else { crc << 1 };
        }
    }
    crc
}

/// COBS-encodes `src` into `dst` (no terminator); returns the length.
fn cobs_encode(src: &[u8], dst: &mut [u8]) -> usize {
    let mut code_at = 0;
    let mut code = 1u8;
    let mut o = 1;
    for &b in src {
        if b == 0 {
            dst[code_at] = code;
            code_at = o;
            o += 1;
            code = 1;
        } else {
            dst[o] = b;
            o += 1;
            code += 1;
            if code == 0xFF {
                dst[code_at] = code;
                code_at = o;
                o += 1;
                code = 1;
            }
        }
    }
    dst[code_at] = code;
    o
}

fn cobs_decode(src: &[u8], dst: &mut [u8]) -> Option<usize> {
    let (mut i, mut o) = (0, 0);
    while i < src.len() {
        let code = src[i] as usize;
        if code == 0 {
            return None;
        }
        i += 1;
        for _ in 1..code {
            *dst.get_mut(o)? = *src.get(i)?;
            o += 1;
            i += 1;
        }
        if code != 0xFF && i < src.len() {
            *dst.get_mut(o)? = 0;
            o += 1;
        }
    }
    Some(o)
}

/// Builds the wire frame (terminator included) in `out`; returns its length.
fn seal(seq: u8, tag: u8, payload: &[u8], out: &mut [u8; MAX_WIRE]) -> usize {
    let mut body = [0u8; MAX_BODY];
    body[0] = seq;
    body[1] = tag;
    body[2..2 + payload.len()].copy_from_slice(payload);
    let n = 2 + payload.len();
    body[n] = crc8(&body[..n]);
    let len = cobs_encode(&body[..n + 1], out);
    out[len] = 0;
    len + 1
}

/// Undoes [`seal`] on a frame without its terminator.
/// Ok((seq, tag, payload)), or Err(seq, best effort) when damaged.
fn open<'a>(raw: &[u8], body: &'a mut [u8; MAX_BODY]) -> Result<(u8, u8, &'a [u8]), u8> {
    let n = cobs_decode(raw, body).ok_or(0u8)?;
    if n < 3 {
        return Err(0);
    }
    if crc8(&body[..n - 1]) != body[n - 1] {
        return Err(body[0]);
    }
    Ok((body[0], body[1], &body[2..n - 1]))
}

/// Splits a byte stream into frames at each 0x00.
pub struct Deframer {
    buf: [u8; MAX_WIRE],
    len: usize,
    overflow: bool,
}

impl Default for Deframer {
    fn default() -> Self {
        Self::new()
    }
}

impl Deframer {
    pub const fn new() -> Self {
        Deframer { buf: [0; MAX_WIRE], len: 0, overflow: false }
    }

    /// Feeds one byte; returns a complete raw frame (terminator removed)
    /// when `b` ends one. Over-long frames are dropped whole.
    pub fn push(&mut self, b: u8) -> Option<&[u8]> {
        if b == 0 {
            let (len, overflow) = (self.len, self.overflow);
            self.len = 0;
            self.overflow = false;
            return (len > 0 && !overflow).then(|| &self.buf[..len]);
        }
        if self.len < self.buf.len() {
            self.buf[self.len] = b;
            self.len += 1;
        } else {
            self.overflow = true;
        }
        None
    }
}

// ---------------------------------------------------------------- payloads

struct Writer {
    buf: [u8; MAX_BODY - 3],
    len: usize,
}

impl Writer {
    fn new() -> Self {
        Writer { buf: [0; MAX_BODY - 3], len: 0 }
    }
    fn u8(&mut self, v: u8) -> &mut Self {
        self.buf[self.len] = v;
        self.len += 1;
        self
    }
    fn u16(&mut self, v: u16) -> &mut Self {
        self.bytes(&v.to_le_bytes())
    }
    fn u32(&mut self, v: u32) -> &mut Self {
        self.bytes(&v.to_le_bytes())
    }
    fn bytes(&mut self, b: &[u8]) -> &mut Self {
        self.buf[self.len..self.len + b.len()].copy_from_slice(b);
        self.len += b.len();
        self
    }
    fn values(&mut self, v: &Values) -> &mut Self {
        self.u8(v.first);
        for &x in v.values() {
            self.u16(x);
        }
        self
    }
    fn as_slice(&self) -> &[u8] {
        &self.buf[..self.len]
    }
}

struct Reader<'a>(&'a [u8]);

impl Reader<'_> {
    fn u8(&mut self) -> Result<u8, ErrorCode> {
        let (&v, rest) = self.0.split_first().ok_or(ErrorCode::BadLength)?;
        self.0 = rest;
        Ok(v)
    }
    fn u16(&mut self) -> Result<u16, ErrorCode> {
        Ok(u16::from_le_bytes([self.u8()?, self.u8()?]))
    }
    fn u32(&mut self) -> Result<u32, ErrorCode> {
        Ok(u32::from_le_bytes([self.u8()?, self.u8()?, self.u8()?, self.u8()?]))
    }
    fn values(&mut self) -> Result<Values, ErrorCode> {
        let first = self.u8()? as usize;
        if self.0.is_empty() || self.0.len() % 2 != 0 {
            return Err(ErrorCode::BadLength);
        }
        let mut v = [0u16; CHANNELS];
        let n = self.0.len() / 2;
        if n > CHANNELS {
            return Err(ErrorCode::BadChannel);
        }
        for x in v.iter_mut().take(n) {
            *x = self.u16()?;
        }
        Values::new(first, &v[..n])
    }
    fn end(&self) -> Result<(), ErrorCode> {
        if self.0.is_empty() { Ok(()) } else { Err(ErrorCode::BadLength) }
    }
}

// ---------------------------------------------------------------- messages

pub fn encode_request(seq: u8, req: &Request, out: &mut [u8; MAX_WIRE]) -> usize {
    let mut w = Writer::new();
    let tag = match req {
        Request::Ping => 0x01,
        Request::SetFrequency { slice, hz } => {
            w.u8(*slice).u32(*hz);
            0x02
        }
        Request::SetPulseUs(v) => {
            w.values(v);
            0x03
        }
        Request::SetDuty(v) => {
            w.values(v);
            0x04
        }
        Request::SetFailsafe { timeout_ms, values } => {
            w.u16(*timeout_ms).values(values);
            0x05
        }
        Request::GetStatus => 0x06,
        Request::Bootloader => {
            w.u32(BOOTLOADER_MAGIC);
            0x07
        }
        Request::GetInputs => 0x08,
        Request::SetOutputs { mask, levels } => {
            w.u8(*mask).u8(*levels);
            0x09
        }
        Request::SetOutputFailsafe { hold, levels } => {
            w.u8(*hold).u8(*levels);
            0x0A
        }
    };
    seal(seq, tag, w.as_slice(), out)
}

/// Decodes a raw frame from [`Deframer`]. On error, returns the seq (best
/// effort) and the code to answer with.
pub fn decode_request(raw: &[u8]) -> Result<(u8, Request), (u8, ErrorCode)> {
    let mut body = [0u8; MAX_BODY];
    let (seq, tag, payload) = open(raw, &mut body).map_err(|s| (s, ErrorCode::BadFrame))?;
    let mut r = Reader(payload);
    let req = (|| {
        let req = match tag {
            0x01 => Request::Ping,
            0x02 => Request::SetFrequency { slice: r.u8()?, hz: r.u32()? },
            0x03 => return Ok(Request::SetPulseUs(r.values()?)),
            0x04 => return Ok(Request::SetDuty(r.values()?)),
            0x05 => return Ok(Request::SetFailsafe { timeout_ms: r.u16()?, values: r.values()? }),
            0x06 => Request::GetStatus,
            0x07 if r.u32()? == BOOTLOADER_MAGIC => Request::Bootloader,
            0x07 => return Err(ErrorCode::BadLength),
            0x08 => Request::GetInputs,
            0x09 => {
                let (mask, levels) = (r.u8()?, r.u8()?);
                if mask & !OUTPUT_MASK != 0 {
                    return Err(ErrorCode::BadChannel);
                }
                Request::SetOutputs { mask, levels }
            }
            0x0A => {
                let (hold, levels) = (r.u8()?, r.u8()?);
                if (hold | levels) & !OUTPUT_MASK != 0 {
                    return Err(ErrorCode::BadChannel);
                }
                Request::SetOutputFailsafe { hold, levels }
            }
            _ => return Err(ErrorCode::UnknownTag),
        };
        r.end()?;
        Ok(req)
    })();
    req.map(|q| (seq, q)).map_err(|e| (seq, e))
}

pub fn encode_response(seq: u8, resp: &Response, out: &mut [u8; MAX_WIRE]) -> usize {
    let mut w = Writer::new();
    let tag = match resp {
        Response::Ack => 0x80,
        Response::Pong { version, channels, slices, clk_sys_hz } => {
            w.u8(*version).u8(*channels).u8(*slices).u32(*clk_sys_hz);
            0x81
        }
        Response::Frequency { slice, millihz, top, div16 } => {
            w.u8(*slice).u32(*millihz).u16(*top).u16(*div16);
            0x82
        }
        Response::Status(s) => {
            w.u32(s.uptime_ms).u8(s.failsafe_active as u8).u32(s.failsafe_trips).u32(s.frames_ok).u32(s.frames_bad);
            0x86
        }
        Response::Inputs(i) => {
            w.u8(i.count).u8(i.levels);
            for &f in &i.falls[..i.len()] {
                w.u32(f);
            }
            w.u8(i.adc_count);
            for &a in &i.adc[..i.adc_len()] {
                w.u16(a);
            }
            0x88
        }
        Response::Nack(e) => {
            w.u8(*e as u8);
            0xFF
        }
    };
    seal(seq, tag, w.as_slice(), out)
}

/// Decodes a raw frame from [`Deframer`] into (seq, response).
pub fn decode_response(raw: &[u8]) -> Result<(u8, Response), ErrorCode> {
    let mut body = [0u8; MAX_BODY];
    let (seq, tag, payload) = open(raw, &mut body).map_err(|_| ErrorCode::BadFrame)?;
    let mut r = Reader(payload);
    let resp = match tag {
        0x80 => Response::Ack,
        0x81 => Response::Pong { version: r.u8()?, channels: r.u8()?, slices: r.u8()?, clk_sys_hz: r.u32()? },
        0x82 => Response::Frequency { slice: r.u8()?, millihz: r.u32()?, top: r.u16()?, div16: r.u16()? },
        0x86 => Response::Status(Status {
            uptime_ms: r.u32()?,
            failsafe_active: r.u8()? != 0,
            failsafe_trips: r.u32()?,
            frames_ok: r.u32()?,
            frames_bad: r.u32()?,
        }),
        0x88 => {
            let count = r.u8()? as usize;
            if count > MAX_INPUTS {
                return Err(ErrorCode::BadLength);
            }
            let levels = r.u8()?;
            let mut falls = [0u32; MAX_INPUTS];
            for f in falls.iter_mut().take(count) {
                *f = r.u32()?;
            }
            let adc_count = r.u8()? as usize;
            if adc_count > MAX_ADC {
                return Err(ErrorCode::BadLength);
            }
            let mut adc = [0u16; MAX_ADC];
            for a in adc.iter_mut().take(adc_count) {
                *a = r.u16()?;
            }
            Response::Inputs(Inputs::new(levels, &falls[..count], &adc[..adc_count]))
        }
        0xFF => Response::Nack(ErrorCode::from_u8(r.u8()?).ok_or(ErrorCode::BadLength)?),
        _ => return Err(ErrorCode::UnknownTag),
    };
    r.end()?;
    Ok((seq, resp))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frames(bytes: &[u8]) -> Vec<Vec<u8>> {
        let mut d = Deframer::new();
        bytes.iter().filter_map(|&b| d.push(b).map(|f| f.to_vec())).collect()
    }

    fn all_requests() -> Vec<Request> {
        vec![
            Request::Ping,
            Request::SetFrequency { slice: 3, hz: 50 },
            Request::SetFrequency { slice: ALL_SLICES, hz: 20_000 },
            Request::SetPulseUs(Values::new(0, &[1500; 16]).unwrap()),
            Request::SetPulseUs(Values::new(15, &[0]).unwrap()),
            Request::SetDuty(Values::new(4, &[0, 0xFFFF, 0x0100, 0x00FF]).unwrap()),
            Request::SetFailsafe { timeout_ms: 500, values: Values::new(0, &[0, 1500, crate::FAILSAFE_HOLD]).unwrap() },
            Request::GetStatus,
            Request::Bootloader,
            Request::GetInputs,
            Request::SetOutputs { mask: 0b1010, levels: 0b1000 },
            Request::SetOutputFailsafe { hold: 0b0001, levels: 0b0100 },
        ]
    }

    #[test]
    fn requests_roundtrip_and_never_contain_zero() {
        for (seq, req) in all_requests().into_iter().enumerate() {
            let mut out = [0; MAX_WIRE];
            let n = encode_request(seq as u8, &req, &mut out);
            assert!(!out[..n - 1].contains(&0) && out[n - 1] == 0);
            let f = frames(&out[..n]);
            assert_eq!(f.len(), 1);
            assert_eq!(decode_request(&f[0]), Ok((seq as u8, req)));
        }
    }

    #[test]
    fn responses_roundtrip() {
        let all = [
            Response::Ack,
            Response::Pong { version: 1, channels: 16, slices: 8, clk_sys_hz: 125_000_000 },
            Response::Frequency { slice: 2, millihz: 50_000, top: 65465, div16: 611 },
            Response::Status(Status { uptime_ms: 123_456, failsafe_active: true, failsafe_trips: 2, frames_ok: 7, frames_bad: 0 }),
            Response::Inputs(Inputs::new(0b1, &[123_456], &[2068, 0, 4095])),
            Response::Inputs(Inputs::new(0b1010_0101, &[0, 1, 2, 3, 4, 5, 6, u32::MAX], &[1, 2, 3, 4])),
            Response::Inputs(Inputs::new(0, &[], &[])),
            Response::Nack(ErrorCode::BadFrequency),
        ];
        for (seq, resp) in all.into_iter().enumerate() {
            let mut out = [0; MAX_WIRE];
            let n = encode_response(seq as u8 + 200, &resp, &mut out);
            assert_eq!(decode_response(&frames(&out[..n])[0]), Ok((seq as u8 + 200, resp)));
        }
    }

    #[test]
    fn resynchronises_after_garbage_and_split_reads() {
        let mut stream = vec![0x13, 0x37, 0xAA, 0x00]; // garbage then a terminator
        let mut out = [0; MAX_WIRE];
        for (seq, req) in all_requests().iter().enumerate() {
            let n = encode_request(seq as u8, req, &mut out);
            stream.extend_from_slice(&out[..n]);
        }
        let f = frames(&stream);
        assert_eq!(f.len(), 1 + all_requests().len());
        assert!(decode_request(&f[0]).is_err());
        for (seq, req) in all_requests().into_iter().enumerate() {
            assert_eq!(decode_request(&f[seq + 1]), Ok((seq as u8, req)));
        }
    }

    #[test]
    fn every_single_bit_flip_is_detected() {
        let mut out = [0; MAX_WIRE];
        let n = encode_request(9, &Request::SetPulseUs(Values::new(2, &[1000, 2000, 1500]).unwrap()), &mut out);
        for i in 0..n - 1 {
            for bit in 0..8 {
                let mut bad = out[..n].to_vec();
                bad[i] ^= 1 << bit;
                for f in frames(&bad) {
                    assert!(decode_request(&f).is_err(), "byte {i} bit {bit} undetected");
                }
            }
        }
    }

    #[test]
    fn bad_payloads_are_rejected() {
        let mut out = [0; MAX_WIRE];
        let n = seal(1, 0x03, &[14, 1, 2, 3, 4, 5, 6], &mut out); // 3 values from channel 14
        assert_eq!(decode_request(&frames(&out[..n])[0]), Err((1, ErrorCode::BadChannel)));
        let n = seal(2, 0x03, &[0, 1, 2, 3], &mut out); // odd byte count
        assert_eq!(decode_request(&frames(&out[..n])[0]), Err((2, ErrorCode::BadLength)));
        let n = seal(2, 0x03, &[0, 1, 2, 3, 4], &mut out); // channels 0,1
        assert_eq!(decode_request(&frames(&out[..n])[0]).map(|r| r.0), Ok(2));
        let n = seal(3, 0x02, &[0, 50], &mut out);
        assert_eq!(decode_request(&frames(&out[..n])[0]), Err((3, ErrorCode::BadLength)));
        let n = seal(5, 0x09, &[0b100_0000, 0], &mut out); // output 6 does not exist
        assert_eq!(decode_request(&frames(&out[..n])[0]), Err((5, ErrorCode::BadChannel)));
        let n = seal(4, 0x42, &[], &mut out);
        assert_eq!(decode_request(&frames(&out[..n])[0]), Err((4, ErrorCode::UnknownTag)));
        assert!(Values::new(0, &[]).is_err());
        assert!(Values::new(0, &[0; 17]).is_err());
    }

    #[test]
    fn inputs_accessors() {
        let i = Inputs::new(0b11, &[7], &[4095, 2048]); // bit 1 is past the only input
        assert_eq!((i.len(), i.is_high(0), i.is_high(1), i.falls(0), i.falls(3)), (1, true, false, 7, 0));
        assert_eq!((i.adc_len(), i.adc(0), i.adc(1), i.adc(2)), (2, 4095, 2048, 0));
        assert!((i.adc_volts(0) - 3.3).abs() < 1e-6);
        assert_eq!(Inputs::new(0b1, &[0; 9], &[0; 5]).len(), MAX_INPUTS);
        assert_eq!(Inputs::new(0b1, &[0; 9], &[0; 5]).adc_len(), MAX_ADC);
    }
}
