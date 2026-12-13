#![no_std]
#![no_main]

use embassy_executor::Spawner;
//use embassy_time::Instant;
use embassy_time::{Duration, Timer, Instant};
use esp_backtrace as _;
use esp_hal::{timer::timg::TimerGroup, uart::{Config as UartConfig, Uart}, Async};
use esp_println::println;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use esp_hal::{i2c::master::{Config as I2cConfig, I2c}, time::Rate};

esp_bootloader_esp_idf::esp_app_desc!();

#[derive(Clone, Default)]
struct GpsFix {
    valid: bool,
    lat: f64,
    lon: f64,
    utc_h: u8,
    utc_m: u8,
    utc_s: u8,
    stamp: Option<Instant>,
}

pub static GPS: Mutex<CriticalSectionRawMutex, GpsFix> = Mutex::new(GpsFix {
    valid: false,
    lat: 0.0,
    lon: 0.0,
    utc_h: 0,
    utc_m: 0,
    utc_s: 0,
    stamp: None,
});

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let p = esp_hal::init(esp_hal::Config::default());
    let timg0 = TimerGroup::new(p.TIMG0);
    esp_rtos::start(timg0.timer0, p.FROM_CPU_INTR0);

    let cfg = UartConfig::default().with_baudrate(9600);
    let uart = Uart::new(p.UART1, cfg).unwrap().with_rx(p.GPIO0).with_tx(p.GPIO1).into_async();

    let i2c = I2c::new(p.I2C0, I2cConfig::default().with_frequency(Rate::from_khz(400))).unwrap().with_sda(p.GPIO6).with_scl(p.GPIO7);
    spawner.spawn(gps::task(uart).unwrap());
    spawner.spawn(wspr::scheduler_task(i2c).unwrap());

    //wspr::self_test();
    }

mod gps;
mod wspr;
mod radio;



