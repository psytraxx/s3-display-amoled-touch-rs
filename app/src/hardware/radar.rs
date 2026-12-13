//! Radar sensor hardware initialization module
//!
//! This module handles the initialization of the LD2410 human presence radar
//! sensor via UART interface.

use drivers::ld2410::LD2410;
use embassy_time::Delay;
use esp_hal::Async;
use esp_hal::gpio::AnyPin;
use esp_hal::peripherals::UART0;
use esp_hal::uart::{Config as UartConfig, Parity, StopBits, Uart};

/// Type alias for the LD2410 radar sensor driver instance
pub type RadarSensor = LD2410<Uart<'static, Async>, Delay>;

/// Creates the LD2410 driver on a UART at 256000 baud, 8N1.
pub fn initialize_radar(
    uart: UART0<'static>,
    rx_pin: AnyPin<'static>,
    tx_pin: AnyPin<'static>,
) -> RadarSensor {
    let config = UartConfig::default()
        .with_baudrate(256000)
        .with_parity(Parity::None)
        .with_stop_bits(StopBits::_1);
    let uart = Uart::new(uart, config)
        .expect("Failed to initialize radar UART")
        .with_rx(rx_pin)
        .with_tx(tx_pin)
        .into_async();
    LD2410::new(uart, Delay)
}
