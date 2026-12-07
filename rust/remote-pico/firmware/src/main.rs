//! Pico (RP2040) firmware: 16 hardware PWM outputs on GP0..GP15, driven by
//! the Pi Zero over USB serial with the `pico-protocol` frames.
//!
//! Channel n is on GPn (physical pins 1..20, one side of the board):
//! slice n/2, output A for even n, B for odd n. The two channels of a slice
//! share its frequency.
//!
//! On/off outputs GP16..21 (`SetOutputs`, output n = OUTPUT_PINS[n]), low at boot and on failsafe.
//!
//! Inputs, read with `GetInputs`: GP22 digital (pull-up, falling edges
//! counted), GP26/27/28 analog (ADC0..2, mean of 16 samples over 16 ms).
//!
//! All the logic is in `pico_protocol::board` (tested on the PC); this file
//! only moves bytes between USB and the board and copies its registers to
//! the PWM hardware. A hardware watchdog reboots the Pico if this loop ever
//! stalls; outputs then restart low.

#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_rp::adc::{Adc, Blocking, Channel as AdcChannel, Config as AdcConfig};
use embassy_rp::gpio::{Input, Level, Output, Pull};
use embassy_rp::peripherals::USB;
use embassy_rp::pwm::{Config as PwmConfig, Pwm};
use embassy_rp::usb::{Driver, InterruptHandler};
use embassy_rp::watchdog::Watchdog;
use embassy_rp::{bind_interrupts, clocks};
use embassy_time::{Duration, Instant, Timer, with_timeout};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::{Builder, Config, UsbDevice};
use fixed::FixedU16;
use pico_protocol::board::Board;
use pico_protocol::wire::{Deframer, Inputs, MAX_WIRE};
use pico_protocol::{ADC_PINS, OUTPUT_PINS, SLICES};
use portable_atomic::{AtomicBool, AtomicU16, AtomicU32, Ordering};
use static_cell::StaticCell;

/// Main-loop period; also bounds failsafe latency.
const TICK: Duration = Duration::from_millis(5);
const WATCHDOG: Duration = Duration::from_millis(200);
/// Give up on a response the host does not read.
const WRITE_TIMEOUT: Duration = Duration::from_millis(50);

type UsbDrv = Driver<'static, USB>;

/// Written by the input tasks, read by the main loop before each frame.
static IN_HIGH: AtomicBool = AtomicBool::new(true);
static IN_FALLS: AtomicU32 = AtomicU32::new(0);
static ADC_MEAN: [AtomicU16; ADC_PINS.len()] = [const { AtomicU16::new(0) }; ADC_PINS.len()];
const ADC_SAMPLES: u32 = 16;
const ADC_PERIOD: Duration = Duration::from_millis(1);

fn inputs_snapshot() -> Inputs {
    let adc: [u16; ADC_PINS.len()] = core::array::from_fn(|i| ADC_MEAN[i].load(Ordering::Relaxed));
    Inputs::new(IN_HIGH.load(Ordering::Relaxed) as u8, &[IN_FALLS.load(Ordering::Relaxed)], &adc)
}

bind_interrupts!(struct Irqs {
    USBCTRL_IRQ => InterruptHandler<USB>;
});

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    // Outputs first, all low, before anything else can fail.
    let mut board = Board::new(clocks::clk_sys_freq());
    let c = PwmConfig::default;
    let mut pwms: [Pwm<'static>; SLICES] = [
        Pwm::new_output_ab(p.PWM_SLICE0, p.PIN_0, p.PIN_1, c()),
        Pwm::new_output_ab(p.PWM_SLICE1, p.PIN_2, p.PIN_3, c()),
        Pwm::new_output_ab(p.PWM_SLICE2, p.PIN_4, p.PIN_5, c()),
        Pwm::new_output_ab(p.PWM_SLICE3, p.PIN_6, p.PIN_7, c()),
        Pwm::new_output_ab(p.PWM_SLICE4, p.PIN_8, p.PIN_9, c()),
        Pwm::new_output_ab(p.PWM_SLICE5, p.PIN_10, p.PIN_11, c()),
        Pwm::new_output_ab(p.PWM_SLICE6, p.PIN_12, p.PIN_13, c()),
        Pwm::new_output_ab(p.PWM_SLICE7, p.PIN_14, p.PIN_15, c()),
    ];
    let mut outputs: [Output<'static>; OUTPUT_PINS.len()] = [
        Output::new(p.PIN_16, Level::Low),
        Output::new(p.PIN_17, Level::Low),
        Output::new(p.PIN_18, Level::Low),
        Output::new(p.PIN_19, Level::Low),
        Output::new(p.PIN_20, Level::Low),
        Output::new(p.PIN_21, Level::Low),
    ];
    let mut hw = Hardware { pwms: &mut pwms, outputs: &mut outputs };
    hw.apply(&mut board);

    let mut watchdog = Watchdog::new(p.WATCHDOG);
    watchdog.start(WATCHDOG);

    // USB CDC-ACM serial, /dev/ttyACM0 on the Zero.
    let mut config = Config::new(0x2e8a, 0x000a); // Raspberry Pi VID, Pico SDK CDC PID
    config.manufacturer = Some("pizboat");
    config.product = Some("remote-pico PWM");
    config.serial_number = Some("remote-pico-0001");
    config.max_power = 100;

    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static STATE: StaticCell<State> = StaticCell::new();
    let mut builder = Builder::new(
        Driver::new(p.USB, Irqs),
        config,
        CONFIG_DESC.init([0; 256]),
        BOS_DESC.init([0; 256]),
        &mut [],
        CONTROL_BUF.init([0; 64]),
    );
    let mut class = CdcAcmClass::new(&mut builder, STATE.init(State::new()), 64);
    spawner.spawn(usb_task(builder.build()).unwrap());

    // Inputs.
    spawner.spawn(digital_input_task(Input::new(p.PIN_22, Pull::Up)).unwrap());
    let adc = Adc::new_blocking(p.ADC, AdcConfig::default());
    let channels = [
        AdcChannel::new_pin(p.PIN_26, Pull::None),
        AdcChannel::new_pin(p.PIN_27, Pull::None),
        AdcChannel::new_pin(p.PIN_28, Pull::None),
    ];
    spawner.spawn(adc_task(adc, channels).unwrap());

    let mut deframer = Deframer::new();
    let mut rx = [0u8; 64];
    let mut tx = [0u8; MAX_WIRE];
    loop {
        watchdog.feed(WATCHDOG);
        board.tick(Instant::now().as_millis());
        hw.apply(&mut board);

        match select(class.read_packet(&mut rx), Timer::after(TICK)).await {
            Either::First(Ok(n)) => {
                let now = Instant::now().as_millis();
                board.set_inputs(inputs_snapshot());
                for &b in &rx[..n] {
                    if let Some(raw) = deframer.push(b) {
                        let len = board.handle_frame(now, raw, &mut tx);
                        hw.apply(&mut board); // outputs before the answer
                        let _ = with_timeout(WRITE_TIMEOUT, class.write_packet(&tx[..len])).await;
                        if board.bootloader_requested() {
                            Timer::after_millis(50).await; // let the Ack leave
                            watchdog.stop();
                            embassy_rp::rom_data::reset_to_usb_boot(0, 0);
                        }
                    }
                }
            }
            // USB not configured (cable out, host asleep): the failsafe runs.
            Either::First(Err(_)) => Timer::after(TICK).await,
            Either::Second(()) => {}
        }
    }
}

struct Hardware<'a> {
    pwms: &'a mut [Pwm<'static>; SLICES],
    outputs: &'a mut [Output<'static>; OUTPUT_PINS.len()],
}

impl Hardware<'_> {
    /// Copies every changed slice and the outputs to the hardware.
    fn apply(&mut self, board: &mut Board) {
        let dirty = board.take_dirty();
        for (s, pwm) in self.pwms.iter_mut().enumerate() {
            if dirty & (1 << s) != 0 {
                let r = board.regs(s);
                let mut c = PwmConfig::default();
                c.divider = FixedU16::from_bits(r.div16);
                c.top = r.top;
                c.compare_a = r.compare_a;
                c.compare_b = r.compare_b;
                pwm.set_config(&c);
            }
        }
        if let Some(levels) = board.take_outputs() {
            for (n, out) in self.outputs.iter_mut().enumerate() {
                out.set_level(if levels & (1 << n) != 0 { Level::High } else { Level::Low });
            }
        }
    }
}

/// Tracks GP22's level and counts its falling edges. If an edge wakes the
/// task but the level is unchanged, a whole pulse went by (low pulse:
/// fall + rise, high pulse: rise + fall), which holds one fall either way.
#[embassy_executor::task]
async fn digital_input_task(mut pin: Input<'static>) -> ! {
    let mut high = pin.is_high();
    IN_HIGH.store(high, Ordering::Relaxed);
    loop {
        pin.wait_for_any_edge().await;
        let now = pin.is_high();
        if !now || now == high {
            IN_FALLS.fetch_add(1, Ordering::Relaxed);
        }
        high = now;
        IN_HIGH.store(now, Ordering::Relaxed);
    }
}

/// Samples ADC0..2 every millisecond and publishes the mean of each 16
/// samples (averaging also hides the RP2040 ADC's missing codes).
#[embassy_executor::task]
async fn adc_task(mut adc: Adc<'static, Blocking>, mut channels: [AdcChannel<'static>; ADC_PINS.len()]) -> ! {
    let mut sums = [0u32; ADC_PINS.len()];
    let mut n = 0;
    loop {
        for (sum, ch) in sums.iter_mut().zip(channels.iter_mut()) {
            *sum += adc.blocking_read(ch).unwrap_or(0) as u32;
        }
        n += 1;
        if n == ADC_SAMPLES {
            for (i, sum) in sums.iter_mut().enumerate() {
                ADC_MEAN[i].store(((*sum + ADC_SAMPLES / 2) / ADC_SAMPLES) as u16, Ordering::Relaxed);
                *sum = 0;
            }
            n = 0;
        }
        Timer::after(ADC_PERIOD).await;
    }
}

#[embassy_executor::task]
async fn usb_task(mut usb: UsbDevice<'static, UsbDrv>) -> ! {
    usb.run().await
}

/// Reboots instead of hanging: outputs restart low.
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    cortex_m::peripheral::SCB::sys_reset()
}
