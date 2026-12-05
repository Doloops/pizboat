mod display;
mod config;
mod adc;
mod buttons;
mod websocket;
mod octled;
mod pigpiod;

use websocket::{websocket_thread, CommandMessage, QueryMessage};
use config::{Settings, ControlMode};
use display::{DisplayData, display_thread};
use adc::AdcReader;
use buttons::{ButtonReader, Edge};
use octled::OctLed;

use std::sync::mpsc::{self, SyncSender, Receiver};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

const BUTTON_PINS: [u8; 6] = [0, 25, 24, 23, 16, 15];

const RUDDER_ADC: usize = 6;
const MOTOR_ADC: usize = 7;

const MISC_PINS: [u8; 4] = [12, 13, 19, 18];
const MISC_ADC: [usize; 4] = [2, 0, RUDDER_ADC, MOTOR_ADC];

const ADC_CHANNELS: usize = 8;

fn handle_buttons_for_settings(settings: &mut Settings, button_reader: &mut ButtonReader) {
    let edges = button_reader.read_and_detect_edges();
        
    // Handle button events based on mode
    for (i, &edge) in edges.iter().enumerate() {
        if let Some(Edge::Falling) = edge {
            println!("[EVENT] Button {} pressed in mode {:?}", i, settings.mode);
            settings.handle_button(i);
        }
    }
}

const BUTTON_BOOM_UP:    usize = 0;
const BUTTON_BOOM_DOWN:  usize = 3;
const BUTTON_GENOA_UP:   usize = 1;
const BUTTON_GENOA_DOWN: usize = 4;

const PERIOD_MS: u64 = 10;

const SWEEP_HZ: f64 = 0.5;

const MISC_AVG_LEN: usize = 10;

struct RollingAvg {
    buf: [u16; MISC_AVG_LEN],
    idx: usize,
    count: usize,
    sum: u32,
}

impl RollingAvg {
    const fn new() -> Self {
        Self { buf: [0; MISC_AVG_LEN], idx: 0, count: 0, sum: 0 }
    }

    fn push(&mut self, v: u16) -> u16 {
        self.sum -= self.buf[self.idx] as u32;
        self.buf[self.idx] = v;
        self.sum += v as u32;
        self.idx = (self.idx + 1) % MISC_AVG_LEN;
        if self.count < MISC_AVG_LEN { self.count += 1; }
        (self.sum / self.count as u32) as u16
    }
}


fn main() -> Result<(), Box<dyn std::error::Error>> {
    let start = Instant::now();

    println!("Starting RC Boat Controller with WebSocket");

    let mut button_reader = ButtonReader::new(&BUTTON_PINS)?;
    let mut adc_reader = AdcReader::new()?;
    
    // let mut led = OctLed::new(&LED_PINS)?;
    
    // led.k2000();
    
    let (tx_display, rx_display): (SyncSender<DisplayData>, Receiver<DisplayData>) = mpsc::sync_channel(1);
    
    thread::spawn(move || {
        display_thread(rx_display);
    });

    let data_mutex: Arc<Mutex<Option<CommandMessage>>> = Arc::new(Mutex::new(None));
    let query_mutex: Arc<Mutex<Option<QueryMessage>>> = Arc::new(Mutex::new(None));

    let data_mutex_clone = Arc::clone(&data_mutex);
    let query_mutex_clone = Arc::clone(&query_mutex);
    thread::spawn(move || {
        websocket_thread(data_mutex_clone, query_mutex_clone);
    });

    let mut settings = Settings::new("settings.json");
    
    let zero_buttons = vec![false; 6];
    
    match settings.load() {
        Ok(_) => println!("Loaded successfully"),
        Err(e) => {
            println!("Error loading: {}", e);
        }
    }

    // let gpio = Gpio::new()?;
    
    let mut pig = pigpiod::Pigpiod::connect("localhost:8888")?;
    println!("Connected to pigpiod. Version: {}", pig.version()?);
    
    // let mut misc_pwm = Gpio::new()?.get(MISC_PIN)?.into_output();
    
    let mut misc_pwms = MISC_PINS.map(|pin| {
        pig.set_mode(pin as u32, pigpiod::OUTPUT).unwrap();

        pig.set_pwm_frequency(pin as u32, 500).unwrap(); // Set to modulate at 500hz.
        let real_range = pig.set_pwm_range(pin as u32, 3000).unwrap(); // Set range to 1000. 1 range = 2 us;
        println!("PWM pin {} real range {}", pin, real_range);

        /*
        gpio.get(pin)
            .unwrap_or_else(|e| panic!("MISC pin {pin}: {e}"))
            .into_output()
            */
    });

    let mut misc_avgs: [RollingAvg; MISC_PINS.len()] = std::array::from_fn(|_| RollingAvg::new());

    settings.save()?;

    loop {
        let previous_mode = settings.mode;
        
        handle_buttons_for_settings(&mut settings, &mut button_reader);
        
        let adc_values = adc_reader.read_all_channels()?;

        // Transform ADC values (rudder on channel 0, motor on channel 1)
        let rudder_star = settings.channels[0].transform_adc(adc_values[RUDDER_ADC]);
        let rudder_port = settings.channels[1].transform_adc(adc_values[RUDDER_ADC]);
        let motor_value = settings.channels[2].transform_adc(adc_values[MOTOR_ADC]);
        
        print!("ADC 0 {} 1 {} 2 {} 5 {} 6 {} 7 {} ", adc_values[0], adc_values[1], adc_values[2], adc_values[5], adc_values[6], adc_values[7]);

        let button_states = if previous_mode == ControlMode::Normal { button_reader.get_current_states() } else { zero_buttons.clone() };
        
        // println!("previous_mode {:?} mode {:?} button_states[0] = {}", previous_mode, settings.mode, button_states[0]);
        
        let boom = settings.channels[3].apply_button(button_states[BUTTON_BOOM_UP], button_states[BUTTON_BOOM_DOWN], adc_values[1]);
        let genoa = settings.channels[4].apply_button(button_states[BUTTON_GENOA_UP], button_states[BUTTON_GENOA_DOWN], adc_values[0]);
        
        print!("| Servos ");
        
        for misc in 0..misc_pwms.len() {
            let misc_pin = MISC_PINS[misc];
            let misc_adc = MISC_ADC[misc];
            // let misc_adc_value = adc_values[misc_adc];
            let misc_adc_raw = adc_values[misc_adc];
            let misc_adc_value = misc_adc_raw; // misc_avgs[misc].push(misc_adc_raw);
            let misc_value = misc_adc_value * 3; // settings.channels[5].transform_adc(misc_adc_value);
            
            // let t = start.elapsed().as_secs_f64();
            // let sweep = (1550.0 + 300.0 * (std::f64::consts::TAU * SWEEP_HZ * t).sin());
            // let misc_value = sweep as u16;
            // let misc_value = 1500.0 as u16;
            
            let misc_width_us = misc_value.clamp(0, 3000);
            print!("| {} => {} => {} => {}ms", misc_pin, misc_adc_value, misc_value, misc_width_us);
            
            pig.pwm(misc_pin as u32, misc_width_us.into())?;
        }
        println!(".");
        
       
        let mut wireless_quality: i16 = -1;
        let mut latency: u64 = 0;
        let mut weight: f32 = (-1) as f32;
        
        {
            match query_mutex.lock().unwrap().as_ref() {
                Some(query) => { 
                    wireless_quality = query.wireless_quality.unwrap_or(0-1);
                    latency = query.latency.unwrap_or(0);
                    /*
                    if wireless_quality > 0 && wireless_quality <= 70
                    {
                        let qual8 = (wireless_quality * 8) / 70;
                        led.display_value(qual8 as u8);
                    }
                    */
                    weight = query.weight.unwrap_or(0 as f32);
                    let w8 = ((weight * 8.) / 500.) as u8;
                    // led.display_value(w8);
                }
                None => { }
            }
        }
        
        let display_data = DisplayData {
            settings: settings.clone(),
            rudder_star,
            rudder_port,
            motor_value,
            boom,
            genoa,
        
            wireless_quality,
            latency,
            weight
        };
        let _ = tx_display.try_send(display_data);
        
        
        let command_message = CommandMessage {
            msg_type: String::from("command"),
            timestamp: 0,
            rudder_star,
            rudder_port,
            motor: motor_value,
            boom,
            genoa
        };
        
        {
            let mut locked_data = data_mutex.lock().unwrap();
            *locked_data = Some(command_message);
        }
        
        thread::sleep(Duration::from_millis(40));
    }
}
