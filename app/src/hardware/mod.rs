//! Hardware initialization modules
//!
//! This module provides organized initialization functions for all hardware
//! components used in the ESP32-S3 touch display application:
//!
//! - **Display**: RM67162 display controller via SPI with DMA
//! - **Touchpad**: CST816x capacitive touch controller via I2C
//! - **Radar**: LD2410 human presence sensor via UART
//! - **PMU**: BQ25896 battery charger via I2C

use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use esp_hal::{Async, i2c::master::I2c};

/// A device handle on the I2C bus shared by the touchpad and PMU.
pub type SharedI2cDevice = I2cDevice<'static, CriticalSectionRawMutex, I2c<'static, Async>>;

pub mod display;
pub mod pmu;
pub mod radar;
pub mod touch;

// Re-export commonly used types and functions for convenience
pub use display::{DISPLAY_HEIGHT, DISPLAY_WIDTH, TouchDisplay, initialize_display};
pub use pmu::{Charger, initialize_pmu};
pub use radar::{RadarSensor, initialize_radar};
pub use touch::{Touchpad, initialize_touchpad};
