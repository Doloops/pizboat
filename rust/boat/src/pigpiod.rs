// Minimal client for the pigpiod socket interface, see https://abyz.me.uk/rpi/pigpio/sif.html
// Each request is 4 x u32 (cmd, p1, p2, p3), the daemon echoes them back with the result in p3.
// No C library involved, so nothing to link when cross-compiling, and no root needed.

use std::io::{self, Read, Write};
use std::net::TcpStream;

pub const CMD_MODES: u32 = 0;
pub const CMD_READ: u32 = 3;
pub const CMD_WRITE: u32 = 4;
const CMD_PIGPV: u32 = 26;

pub const INPUT: u32 = 0;
pub const OUTPUT: u32 = 1;

pub struct Pigpiod {
    stream: TcpStream,
}

impl Pigpiod {
    pub fn connect(addr: &str) -> io::Result<Self> {
        let stream = TcpStream::connect(addr)?;
        stream.set_nodelay(true)?;
        Ok(Pigpiod { stream })
    }

    // Sends all the commands in a single write, then reads all the answers.
    // pigpiod executes the commands of one socket in order and back to back,
    // so the delay between two of them is the daemon's own time (a few µs),
    // not a network round trip (~100 µs): needed for bit-banged protocols.
    // Negative results are pigpio error codes (see pigpio.h) and come back as
    // ErrorKind::InvalidInput; any other error kind means the socket itself failed.
    pub fn batch(&mut self, cmds: &[(u32, u32, u32)]) -> io::Result<Vec<u32>> {
        let mut buf = Vec::with_capacity(cmds.len() * 16);
        for &(cmd, p1, p2) in cmds {
            for v in [cmd, p1, p2, 0] {
                buf.extend_from_slice(&v.to_le_bytes());
            }
        }
        self.stream.write_all(&buf)?;
        self.stream.read_exact(&mut buf)?;

        let mut results = Vec::with_capacity(cmds.len());
        for (&(cmd, p1, p2), answer) in cmds.iter().zip(buf.chunks_exact(16)) {
            let res = i32::from_le_bytes([answer[12], answer[13], answer[14], answer[15]]);
            if res < 0 && cmd != CMD_PIGPV {
                return Err(io::Error::new(io::ErrorKind::InvalidInput, format!("pigpiod command {} ({}, {}) failed with error {}", cmd, p1, p2, res)));
            }
            results.push(res as u32);
        }
        Ok(results)
    }

    fn command(&mut self, cmd: u32, p1: u32, p2: u32) -> io::Result<u32> {
        Ok(self.batch(&[(cmd, p1, p2)])?[0])
    }

    pub fn version(&mut self) -> io::Result<u32> {
        self.command(CMD_PIGPV, 0, 0)
    }

    pub fn set_mode(&mut self, gpio: u32, mode: u32) -> io::Result<()> {
        self.command(CMD_MODES, gpio, mode).map(|_| ())
    }

    pub fn read(&mut self, gpio: u32) -> io::Result<bool> {
        self.command(CMD_READ, gpio, 0).map(|level| level != 0)
    }

    pub fn write(&mut self, gpio: u32, level: bool) -> io::Result<()> {
        self.command(CMD_WRITE, gpio, level as u32).map(|_| ())
    }
}
