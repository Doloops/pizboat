mod hx711;
mod pigpiod;

use hx711::{HX711, Gain};

use anyhow::Result;
use pico_pwm::{Failsafe, PicoPwm};
use pigpiod::Pigpiod;
use serde::{Deserialize, Serialize};
use std::thread;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use tungstenite::{connect, Message};
use std::fs;

const WS_URL: &str = "ws://10.250.1.1:10013";

#[derive(Debug, Serialize)]
struct QueryMessage {
    #[serde(rename = "type")]
    msg_type: String,
    timestamp: u64,
    wireless_quality: i16,
    latency: u64,
    weight: f32
}

#[derive(Debug, Deserialize)]
struct CommandResponse {
    #[serde(rename = "type")]
    msg_type: String,
    timestamp: u64,
    rudder_star: Option<u32>,
    rudder_port: Option<u32>,
    motor: Option<u32>,
    boom: Option<u32>,
    genoa: Option<u32>,
}

/// Servos are driven by the Pico (remote-pico firmware) over USB.
/// Channel n is the Pico's GPn; the comment gives the Zero GPIO it replaces.
const PICO_PORT: &str = "/dev/serial/by-id/usb-pizboat_remote-pico_PWM_remote-pico-0001-if00";
const RUDDER_STAR: usize = 1; // was GPIO 23
const RUDDER_PORT: usize = 2; // was GPIO 24
const MOTOR: usize = 0;       // was GPIO 25
const BOOM: usize = 3;        // was GPIO 22
const GENOA: usize = 4;       // was GPIO 27
const SERVOS: usize = 5;      // channels 0..SERVOS, sent in one frame

const NEUTRAL_US: u16 = 1450;
/// Without a command for this long (lost WebSocket, crashed program), the
/// Pico puts rudders and motor to neutral and holds boom and genoa.
const FAILSAFE_MS: u16 = 500;
const FAILSAFE: [Failsafe; SERVOS] = [
    Failsafe::PulseUs(NEUTRAL_US), // rudder_star
    Failsafe::PulseUs(NEUTRAL_US), // rudder_port
    Failsafe::PulseUs(NEUTRAL_US), // motor
    Failsafe::Hold,                // boom
    Failsafe::Hold,                // genoa
];
const RECONNECT_EVERY: Duration = Duration::from_secs(1);

struct BoatController {
    port: String,
    pico: Option<PicoPwm>,
    last_attempt: Option<Instant>,
    pulses: [u16; SERVOS],
}

impl BoatController {
    fn new() -> Self {
        let port = std::env::var("PICO_PWM_PORT").unwrap_or_else(|_| PICO_PORT.to_string());
        let mut controller = Self { port, pico: None, last_attempt: None, pulses: [NEUTRAL_US; SERVOS] };
        if let Err(e) = controller.send() {
            eprintln!("Pico not ready yet: {}", e);
        }
        controller
    }

    fn connect(&mut self) -> Result<()> {
        self.last_attempt = Some(Instant::now());
        let mut pico = PicoPwm::open(&self.port)?;
        let info = pico.ping()?;
        pico.set_failsafe(FAILSAFE_MS, RUDDER_STAR, &FAILSAFE)?;
        println!("Pico on {}: protocol v{}, {} channels", self.port, info.version, info.channels);
        self.pico = Some(pico);
        Ok(())
    }

    /// Sends the five pulses in one frame; reopens the Pico (at most once a
    /// second) after it was unplugged or rebooted.
    fn send(&mut self) -> Result<()> {
        if self.pico.is_none() {
            if self.last_attempt.is_some_and(|t| t.elapsed() < RECONNECT_EVERY) {
                return Err(anyhow::anyhow!("Pico disconnected"));
            }
            self.connect()?;
        }
        let result = self.pico.as_mut().unwrap().set_pulses_us(RUDDER_STAR, &self.pulses);
        // A timeout (already retried by pico-pwm) keeps the port: the next
        // command goes out 40 ms later. Only a vanished device is reopened.
        if result.as_ref().is_err_and(|e| e.is_disconnected()) {
            self.pico = None;
        }
        Ok(result?)
    }

    fn apply_commands(&mut self, cmd: &CommandResponse) -> Result<()> {
        for (channel, value) in [
            (RUDDER_STAR, cmd.rudder_star),
            (RUDDER_PORT, cmd.rudder_port),
            (MOTOR, cmd.motor),
            (BOOM, cmd.boom),
            (GENOA, cmd.genoa),
        ] {
            if let Some(us) = value {
                self.pulses[channel] = us.clamp(1000, 2000) as u16;
            }
        }
        self.send()
    }
}

fn get_wireless_link_quality() -> i16 {
    match read_link_quality() {
        Ok(quality) => quality,
        Err(err) => {
            // Equivalent of logger.info in Python
            eprintln!("Caught exception: {:?}", err);
            -1
        }
    }
}

fn read_link_quality() -> Result<i16, Box<dyn std::error::Error>> {
    let content = fs::read_to_string("/proc/net/wireless")?;
    let lines: Vec<&str> = content.lines().collect();
    if lines.len() < 3 { return Ok(-1); }
    let data_line = lines[2].trim();
    let fields: Vec<&str> = data_line.split_whitespace().collect();
    if fields.len() <= 2 { return Ok(-1); }
    let link_quality = fields[2];
    let link_quality = link_quality.trim_end_matches('.');
    let quality = link_quality.parse::<i16>()?;
    Ok(quality)
}

fn get_timestamp_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_millis() as u64
}

fn handle_websocket(controller: &mut BoatController, weight_mutex: Arc<Mutex<Option<f32>>>) -> Result<()> {
    let (mut socket, _response) = connect(WS_URL)?;
    println!("WebSocket connected to {}", WS_URL);

    let mut counter = 0;
    let max_counter = 1000 / 40;
    
    let mut latency = 0;
    

    loop {
        let timestamp = get_timestamp_ms();
        let wireless_quality = get_wireless_link_quality();
        
        let weight = match *(weight_mutex.lock().unwrap())
        {
        Some(d) => { d }
        None => { -1 as f32 }
        };
        
        let query = QueryMessage {
            msg_type: "query".to_string(),
            timestamp,
            wireless_quality,
            latency,
            weight
        };
        
        let query_json = serde_json::to_string(&query)?;
        
        // println!("Update {query_json}");
        socket.send(Message::Text(query_json))?;
        
        match socket.read() {
            Ok(Message::Text(text)) => {
                // println!("Update {text}");
                match serde_json::from_str::<CommandResponse>(&text) {
                    Ok(response) => {
                        let now = get_timestamp_ms();
                        latency = now.saturating_sub(response.timestamp);
                        
                        if false {
                            println!("Frame from remote ts={} lag={}ms rudder_star={:?} rudder_port={:?} motor={:?}",
                                response.timestamp, latency, response.rudder_star, response.rudder_port, response.motor);
                        }

                        if let Err(e) = controller.apply_commands(&response) {
                            eprintln!("Error applying command: {}", e);
                        } else {
                            // println!("Commands applied - lag: {}ms", lag_ms);
                            counter += 1;
                            if counter % max_counter == 0
                            {
                                println!("Counter {} wireless quality: {} lag: {}ms", counter, wireless_quality, latency);
                            }
                        }
                    }
                    Err(e) => eprintln!("JSON parse error: {}", e),
                }
            }
            Err(e) => {
                eprintln!("WebSocket error: {}", e);
                break;
            }
            _ => {}
        }
        
        thread::sleep(Duration::from_millis(40));
    }

    Ok(())
}

// Your calibration constants
const OFFSET: i32 = 8661777;  // Zero offset value
const SCALE: f32 = 960.33;     // Scale factor (raw units per gram)


/// The load cell is not fitted: no HX711 thread, the weight is sent as -1.
const HX711_ENABLED: bool = false;

/// pigpiod runs as root and owns the GPIOs; the boat itself does not need root.
const PIGPIOD_ADDR: &str = "localhost:8888";

fn set_weight(weight_mutex: &Mutex<Option<f32>>, weight: Option<f32>) {
    *weight_mutex.lock().unwrap() = weight;
}

/// Reads the load cell forever; reconnects to pigpiod when the socket fails.
fn hx711_thread(weight_mutex: Arc<Mutex<Option<f32>>>) {
    loop {
        if let Err(e) = hx711_loop(&weight_mutex) {
            eprintln!("HX711 error: {}", e);
            set_weight(&weight_mutex, None);
            thread::sleep(Duration::from_secs(1));
        }
    }
}

fn hx711_loop(weight_mutex: &Mutex<Option<f32>>) -> std::io::Result<()> {
    let mut pig = Pigpiod::connect(PIGPIOD_ADDR)?;
    println!("HX711: connected to pigpiod, version {}", pig.version()?);
    let mut hx711 = HX711::new(pig, 5, 6, Gain::ChAGain128)?;

    loop {
        match hx711.get_value()? {
            Some(raw_value) => {
                // Calculate weight using calibration
                let weight = (raw_value - OFFSET) as f32 / SCALE;
                // println!("Raw: {:8} | Weight: {:8.2} g", raw_value, weight);
                set_weight(weight_mutex, Some(weight));
            }
            None => {
                println!("Error: HX711 not ready");
                set_weight(weight_mutex, None);
            }
        }
        thread::sleep(Duration::from_micros(20_000));
    }
}


fn main() -> Result<(), Box<dyn std::error::Error>> {

    let weight_mutex: Arc<Mutex<Option<f32>>> = Arc::new(Mutex::new(None));
    let weight_mutex_clone = Arc::clone(&weight_mutex);
    
    
    if HX711_ENABLED {
        thread::spawn(move || hx711_thread(weight_mutex_clone));
    }

    let mut controller = BoatController::new();

    loop {
        println!("Connecting to {}", WS_URL);
        if let Err(e) = handle_websocket(&mut controller, Arc::clone(&weight_mutex)) {
            eprintln!("Connection error: {}", e);
            thread::sleep(Duration::from_secs(1));
        }
    }
}
