//! Bench tool for the remote-pico PWM board.
//!
//! picopwm [-p /dev/ttyACM0] [-t ms] [-n tries] [--once] <command>
//!   info                          firmware version, clock
//!   status                        uptime, failsafe, frame counters
//!   freq <slice|all> <hz>         slice k = channels 2k, 2k+1
//!   pulse <ch> <µs> [<µs>…]       consecutive channels from <ch>
//!   duty <ch> <%> [<%>…]
//!   on <ch> | off <ch>            PWM channel at 100 % / 0 %
//!   out <0-5> on|off              on/off output GP16..GP21
//!   outfs low|high|hold …         output failsafe, one word per output from 0
//!   sweep <ch> <min µs> <max µs> [period s]
//!   failsafe <ms> <ch> low|hold|<µs> […]   0 ms disables it
//!   bench [n] [period ms]         n round trips: latency, losses and where
//!   bootloader                    reboot the Pico as the RPI-RP2 drive (flashing)
//!   inputs [period ms]            GP22 level/edges and GP26..28 ADC (default every 200 ms)
//!
//! -t: wait per try (default 20 ms), -n: tries per request (default 4).
//! pulse, duty, on, off, out, sweep and inputs keep running until Ctrl-C (the
//! Pico's failsafe then takes over); add --once to send or read once. They
//! report link errors and go on, and reopen the Pico if it disappears.

use std::process::ExitCode;
use std::thread::sleep;
use std::time::{Duration, Instant};

use pico_pwm::{Failsafe, LinkStats, OutputFailsafe, PicoPwm};

const KEEPALIVE: Duration = Duration::from_millis(100);
const REOPEN_EVERY: Duration = Duration::from_secs(1);

fn usage() -> ExitCode {
    let doc = include_str!("picopwm.rs");
    let text: Vec<&str> = doc.lines().skip(2).take_while(|l| l.starts_with("//!")).map(|l| l.trim_start_matches("//!")).collect();
    eprintln!("{}", text.join("\n"));
    ExitCode::from(2)
}

fn num<T: std::str::FromStr>(s: &str, what: &str) -> Result<T, String> {
    s.parse().map_err(|_| format!("bad {what}: {s}"))
}

struct Opts {
    port: String,
    timeout: Option<Duration>,
    tries: Option<u32>,
    once: bool,
}

/// Removes `flag value` from args.
fn take_opt(args: &mut Vec<String>, flag: &str) -> Result<Option<String>, ()> {
    let Some(i) = args.iter().position(|a| a == flag) else { return Ok(None) };
    if i + 1 >= args.len() {
        return Err(());
    }
    let v = args.remove(i + 1);
    args.remove(i);
    Ok(Some(v))
}

fn main() -> ExitCode {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let parsed = (|| -> Result<Opts, String> {
        let port = take_opt(&mut args, "-p").map_err(|_| "usage")?.unwrap_or_else(|| "/dev/ttyACM0".into());
        let timeout = take_opt(&mut args, "-t").map_err(|_| "usage")?.map(|t| num(&t, "timeout")).transpose()?.map(Duration::from_millis);
        let tries = take_opt(&mut args, "-n").map_err(|_| "usage")?.map(|n| num(&n, "tries")).transpose()?;
        let once = args.iter().any(|a| a == "--once");
        args.retain(|a| a != "--once");
        Ok(Opts { port, timeout, tries, once })
    })();
    let opts = match parsed {
        Ok(o) if !args.is_empty() => o,
        Ok(_) => return usage(),
        Err(e) if e == "usage" => return usage(),
        Err(e) => {
            eprintln!("picopwm: {e}");
            return ExitCode::from(2);
        }
    };
    match run(&opts, &args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) if e == "usage" => usage(),
        Err(e) => {
            eprintln!("picopwm: {e}");
            ExitCode::FAILURE
        }
    }
}

fn open(opts: &Opts) -> Result<PicoPwm, pico_pwm::Error> {
    let mut pico = PicoPwm::open_unchecked(&opts.port)?;
    if let Some(t) = opts.timeout {
        pico.set_timeout(t);
    }
    if let Some(n) = opts.tries {
        pico.set_tries(n);
    }
    pico.ping()?; // version check
    Ok(pico)
}

/// What a command does after its first exchange.
#[derive(Clone, Copy)]
enum Then {
    Exit,
    /// Keep the command alive with status requests.
    Hold,
    Inputs(Duration),
    Sweep { ch: usize, lo: f64, hi: f64, period: f64 },
}

fn run(opts: &Opts, args: &[String]) -> Result<(), String> {
    let port = &opts.port;
    if args == ["bootloader"] {
        // Works on any firmware version, to update an old one.
        let pico = PicoPwm::open_unchecked(port).map_err(|e| format!("{port}: {e}"))?;
        pico.reboot_to_bootloader().map_err(|e| e.to_string())?;
        println!("rebooting into the USB bootloader: copy a .uf2 onto the RPI-RP2 drive");
        return Ok(());
    }
    let a: Vec<&str> = args.iter().map(String::as_str).collect();
    let mut pico = open(opts).map_err(|e| format!("{port}: {e}"))?;
    if let ["bench", rest @ ..] = a.as_slice() {
        return bench(&mut pico, rest);
    }
    let then = command(&mut pico, &a)?;
    if opts.once || matches!(then, Then::Exit) {
        return Ok(());
    }
    if matches!(then, Then::Hold) {
        println!("holding, Ctrl-C to release (the Pico's failsafe then takes over)");
    }
    keep_running(opts, pico, &a, then)
}

/// First exchange of a command; errors here are fatal.
fn command(pico: &mut PicoPwm, a: &[&str]) -> Result<Then, String> {
    let e = |e: pico_pwm::Error| e.to_string();
    match a {
        ["info"] => {
            let i = pico.ping().map_err(e)?;
            println!("protocol v{}, {} channels on {} slices, clk_sys {} MHz", i.version, i.channels, i.slices, i.clk_sys_hz as f64 / 1e6);
            Ok(Then::Exit)
        }
        ["status"] => {
            let s = pico.status().map_err(e)?;
            println!(
                "uptime {:.1} s, failsafe {} (tripped {} times), frames ok {} bad {}",
                s.uptime_ms as f64 / 1000.0,
                if s.failsafe_active { "ACTIVE" } else { "idle" },
                s.failsafe_trips,
                s.frames_ok,
                s.frames_bad
            );
            Ok(Then::Exit)
        }
        ["freq", slice, hz] => {
            let hz = num(hz, "frequency")?;
            let f = if *slice == "all" { pico.set_frequency_all(hz) } else { pico.set_frequency(num(slice, "slice")?, hz) }.map_err(e)?;
            println!("{:.3} Hz, {} counts per period, {:.3} µs per count", f.hz, f.top as u32 + 1, f.resolution_us);
            Ok(Then::Exit)
        }
        ["failsafe", ms, rest @ ..] => {
            let ms = num(ms, "timeout")?;
            if rest.is_empty() || rest.len() % 2 != 0 {
                return Err("usage".into());
            }
            for pair in rest.chunks(2) {
                let f = match pair[1] {
                    "low" => Failsafe::Low,
                    "hold" => Failsafe::Hold,
                    us => Failsafe::PulseUs(num(us, "pulse")?),
                };
                pico.set_failsafe(ms, num(pair[0], "channel")?, &[f]).map_err(e)?;
            }
            println!("failsafe {}", if ms == 0 { "off".into() } else { format!("after {ms} ms") });
            Ok(Then::Exit)
        }
        ["outfs", rest @ ..] if !rest.is_empty() => {
            let v: Vec<OutputFailsafe> = rest
                .iter()
                .map(|w| match *w {
                    "low" => Ok(OutputFailsafe::Low),
                    "high" => Ok(OutputFailsafe::High),
                    "hold" => Ok(OutputFailsafe::Hold),
                    _ => Err(format!("bad output failsafe: {w}")),
                })
                .collect::<Result<_, _>>()?;
            pico.set_output_failsafe(&v).map_err(e)?;
            println!("output failsafe set");
            Ok(Then::Exit)
        }
        ["inputs", rest @ ..] if rest.len() <= 1 => {
            let period: u64 = rest.first().map(|s| num(s, "period")).transpose()?.unwrap_or(200);
            print_inputs(pico).map_err(e)?;
            Ok(Then::Inputs(Duration::from_millis(period)))
        }
        ["pulse", ch, us @ ..] if !us.is_empty() => {
            let us: Vec<u16> = us.iter().map(|s| num(s, "pulse")).collect::<Result<_, _>>()?;
            pico.set_pulses_us(num(ch, "channel")?, &us).map_err(e)?;
            Ok(Then::Hold)
        }
        ["duty", ch, pct @ ..] if !pct.is_empty() => {
            let d: Vec<u16> = pct
                .iter()
                .map(|s| num::<f64>(s, "duty").map(|p| (p.clamp(0.0, 100.0) * 655.35).round() as u16))
                .collect::<Result<_, _>>()?;
            pico.set_duties(num(ch, "channel")?, &d).map_err(e)?;
            Ok(Then::Hold)
        }
        ["out", n, state @ ("on" | "off")] => {
            pico.set_output(num(n, "output")?, *state == "on").map_err(e)?;
            Ok(Then::Hold)
        }
        ["on", ch] => {
            pico.set_digital(num(ch, "channel")?, true).map_err(e)?;
            Ok(Then::Hold)
        }
        ["off", ch] => {
            pico.set_digital(num(ch, "channel")?, false).map_err(e)?;
            Ok(Then::Hold)
        }
        ["sweep", ch, lo, hi, rest @ ..] => {
            let (ch, lo, hi): (usize, f64, f64) = (num(ch, "channel")?, num(lo, "min")?, num(hi, "max")?);
            let period: f64 = rest.first().map(|s| num(s, "period")).transpose()?.unwrap_or(4.0);
            pico.servo(ch, ((lo + hi) / 2.0).round() as u16).map_err(e)?;
            println!("sweeping channel {ch} {lo}..{hi} µs, Ctrl-C to stop");
            Ok(Then::Sweep { ch, lo, hi, period })
        }
        _ => Err("usage".into()),
    }
}

fn print_inputs(pico: &mut PicoPwm) -> pico_pwm::Result<()> {
    let i = pico.inputs()?;
    let mut line = String::new();
    for (n, pin) in pico_pwm::INPUT_PINS.iter().enumerate().take(i.len()) {
        line += &format!("GP{pin} {} ({} falls)  ", if i.is_high(n) { "high" } else { "LOW " }, i.falls(n));
    }
    for (n, pin) in pico_pwm::ADC_PINS.iter().enumerate().take(i.adc_len()) {
        line += &format!("GP{pin} {:4} = {:.3} V  ", i.adc(n), i.adc_volts(n));
    }
    println!("{}", line.trim_end());
    Ok(())
}

/// Runs a holding command until Ctrl-C. Link errors are reported and the loop
/// goes on; a vanished Pico is reopened and the command sent again.
fn keep_running(opts: &Opts, mut pico: PicoPwm, a: &[&str], then: Then) -> Result<(), String> {
    let t0 = Instant::now();
    let stamp = || format!("[{:9.3} s]", t0.elapsed().as_secs_f64());
    let mut failing_since: Option<Instant> = None;
    let mut errors = 0u32;
    loop {
        let step = match then {
            Then::Exit => return Ok(()),
            Then::Hold => {
                sleep(KEEPALIVE);
                pico.status().map(|s| {
                    if s.failsafe_active {
                        eprintln!("{} failsafe had tripped on the Pico, command sent again", stamp());
                        true
                    } else {
                        false
                    }
                })
            }
            Then::Inputs(period) => {
                sleep(period);
                print_inputs(&mut pico).map(|_| false)
            }
            Then::Sweep { ch, lo, hi, period } => {
                sleep(Duration::from_millis(20));
                let phase = (t0.elapsed().as_secs_f64() / period * std::f64::consts::TAU).sin();
                let us = (lo + hi) / 2.0 + (hi - lo) / 2.0 * phase;
                pico.servo(ch, us.round() as u16).map(|_| false)
            }
        };
        match step {
            Ok(resend) => {
                if let Some(t) = failing_since.take() {
                    eprintln!("{} link back after {} ms", stamp(), t.elapsed().as_millis());
                }
                if resend && let Err(e) = command(&mut pico, a) {
                    eprintln!("{} {e}", stamp());
                }
            }
            Err(e) if e.is_disconnected() => {
                eprintln!("{} {e}; reopening {} every second", stamp(), opts.port);
                let lost = Instant::now();
                let mut last = String::new();
                pico = loop {
                    sleep(REOPEN_EVERY);
                    match open(opts) {
                        Ok(p) => break p,
                        Err(e) if e.is_disconnected() => {}
                        Err(e) if e.to_string() != last => {
                            last = e.to_string();
                            eprintln!("{} {last}", stamp());
                        }
                        Err(_) => {}
                    }
                };
                eprintln!("{} Pico back after {:.1} s, command sent again", stamp(), lost.elapsed().as_secs_f64());
                failing_since = None;
                if let Err(e) = command(&mut pico, a) {
                    eprintln!("{} {e}", stamp());
                }
            }
            Err(e) => {
                errors += 1;
                failing_since.get_or_insert_with(Instant::now);
                eprintln!("{} {e} (error {errors}; {})", stamp(), stats_line(&pico.link_stats()));
            }
        }
    }
}

fn stats_line(s: &LinkStats) -> String {
    format!(
        "{} requests, {} retries, {} failed, {} late, {} damaged, worst {:.1} ms",
        s.requests,
        s.retries,
        s.failures,
        s.stale,
        s.damaged + s.refused,
        s.worst.as_secs_f64() * 1e3
    )
}

/// n SetPulseUs round trips; the Pico's frame counters, read before and
/// after, tell requests lost on the way out from answers lost on the way back.
fn bench(pico: &mut PicoPwm, rest: &[&str]) -> Result<(), String> {
    let n: u32 = rest.first().map(|s| num(s, "count")).transpose()?.unwrap_or(1000);
    let period = Duration::from_millis(rest.get(1).map(|s| num(s, "period")).transpose()?.unwrap_or(0));
    if rest.len() > 2 || n == 0 {
        return Err("usage".into());
    }
    let e = |e: pico_pwm::Error| e.to_string();
    let s0 = pico.status().map_err(e)?;
    let before = pico.link_stats();
    let mut lat = Vec::with_capacity(n as usize);
    let mut failed = 0u32;
    let t0 = Instant::now();
    for i in 0..n {
        let t = Instant::now();
        match pico.set_pulses_us(0, &[1000 + (i % 1000) as u16; 16]) {
            Ok(()) => lat.push(t.elapsed()),
            Err(err) if err.is_disconnected() => return Err(format!("after {i} frames: {err}")),
            Err(err) => {
                failed += 1;
                eprintln!("[{:9.3} s] frame {i}: {err}", t0.elapsed().as_secs_f64());
            }
        }
        if !period.is_zero() {
            sleep(period);
        }
    }
    let elapsed = t0.elapsed();
    let _ = pico.set_pulses_us(0, &[0; 16]);
    let s1 = pico.status().map_err(e)?;
    let st = pico.link_stats();

    lat.sort();
    let pct = |p: f64| lat.get(((lat.len() as f64 - 1.0) * p).round() as usize).copied().unwrap_or_default();
    let ms = |d: Duration| d.as_secs_f64() * 1e3;
    println!("{n} frames of 16 channels in {:.1} s: {} ok, {failed} failed", elapsed.as_secs_f64(), lat.len());
    if !lat.is_empty() {
        let mean = lat.iter().sum::<Duration>() / lat.len() as u32;
        println!(
            "latency ms: mean {:.2}, median {:.2}, p99 {:.2}, max {:.2}",
            ms(mean),
            ms(pct(0.5)),
            ms(pct(0.99)),
            ms(pct(1.0))
        );
    }
    // Frames written after the first status, the last status included,
    // against frames the Pico counted over the same span.
    let sent = st.sent - before.sent;
    let seen_ok = s1.frames_ok.wrapping_sub(s0.frames_ok);
    let seen_bad = s1.frames_bad.wrapping_sub(s0.frames_bad);
    let unanswered = st.unanswered - before.unanswered;
    let lost_out = sent.saturating_sub(seen_ok + seen_bad);
    println!("frames sent {sent} ({} retries), Pico received {seen_ok} ok + {seen_bad} damaged", st.retries - before.retries);
    println!(
        "lost Zero→Pico: {lost_out}, answers lost or late Pico→Zero: {} (late: {}), damaged on the way back: {}",
        unanswered.saturating_sub(lost_out),
        st.stale - before.stale,
        st.damaged - before.damaged
    );
    Ok(())
}
