#![no_std]
#![no_main]

use embassy_executor::Spawner;
use embassy_time::Instant;
use esp_backtrace as _;
use esp_hal::{timer::timg::TimerGroup, uart::{Config as UartConfig, Uart}, Async};
use esp_println::println;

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

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let p = esp_hal::init(esp_hal::Config::default());
    let timg0 = TimerGroup::new(p.TIMG0);
    esp_rtos::start(timg0.timer0, p.FROM_CPU_INTR0);

    let cfg = UartConfig::default().with_baudrate(9600);
    let uart = Uart::new(p.UART1, cfg).unwrap()
        .with_rx(p.GPIO0)   // GPS TX -> GPIO0
        .with_tx(p.GPIO1)   // GPS RX <- GPIO1
        .into_async();

    spawner.spawn(gps::task(uart).unwrap());
}

mod gps;
mod wspr;