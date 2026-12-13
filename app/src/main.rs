#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]

// Import core allocator utilities and modules
extern crate alloc;

// This creates a default app-descriptor required by the esp-idf bootloader.
// For more information see: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/app_image_format.html#application-description>
esp_bootloader_esp_idf::esp_app_desc!();

use alloc::boxed::Box;
use controller::Controller;
use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use esp_alloc::psram_allocator;
use esp_backtrace as _;
use esp_hal::Async;
use esp_hal::clock::CpuClock;
use esp_hal::gpio::{AnyPin, Level, Output, OutputConfig, Pin};
use esp_hal::i2c::master::I2c;
use esp_hal::peripherals::I2C0;
use esp_hal::timer::timg::TimerGroup;
use log::info;
use radar_task::{probe_radar, radar_task};
use render_task::render_task;
use slint::platform::software_renderer::{MinimalSoftwareWindow, RepaintBufferType};
use slint::{ComponentHandle, PhysicalSize};
use slint_backend::Backend;
use slint_generated::AppWindow;
use static_cell::StaticCell;

// Hardware initialization modules
mod hardware;
use hardware::*;

mod controller;
mod display_line_buffer;
mod radar_task;
mod render_task;
mod slint_backend;

/// Main entry point for the application
#[esp_rtos::main]
async fn main(spawner: Spawner) {
    // Initialize peripherals and configure the CPU clock
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::_240MHz));

    // Route log output over USB-Serial-JTAG (the port espflash monitors)
    esp_log::init_usb!(peripherals);

    // Reserve memory for dynamic allocations
    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 65552);

    // Set up the timer group for the embassy executor
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0);
    info!("Embassy initialized!");

    // Initialize the PSRAM allocator for extra memory requirements
    psram_allocator!(peripherals.PSRAM, esp_hal::psram);

    // Enable the power management IC by setting the PMICEN pin high
    let mut pmicen = Output::new(peripherals.GPIO38, Level::Low, OutputConfig::default());
    pmicen.set_high();
    info!("PMICEN set high");

    // Initialize the I2C bus used by several peripherals
    let i2c_bus = initialize_i2c(
        peripherals.I2C0,
        peripherals.GPIO3.degrade(),
        peripherals.GPIO2.degrade(),
    );

    // Create the GUI window for Slint's minimal software renderer
    let window = MinimalSoftwareWindow::new(RepaintBufferType::ReusedBuffer);
    let size = PhysicalSize::new(DISPLAY_WIDTH.into(), DISPLAY_HEIGHT.into());
    window.set_size(size);

    // Set up the Slint rendering platform backend
    let backend = Box::new(Backend::new(window.clone()));
    slint::platform::set_platform(backend).expect("set_platform failed");

    // Initialize the touchpad interface for user interactions
    let touchpad = initialize_touchpad(I2cDevice::new(i2c_bus), peripherals.GPIO21.degrade()).await;

    // Initialize the display via SPI with DMA support
    let display = initialize_display(
        peripherals.GPIO17.degrade(),
        peripherals.GPIO7.degrade(),
        peripherals.GPIO47.degrade(),
        peripherals.GPIO18.degrade(),
        peripherals.GPIO6.degrade(),
        peripherals.SPI2,
        peripherals.DMA_CH0,
    );

    // Launch the GUI render task asynchronously
    spawner.spawn(render_task(window, display, touchpad).expect("Unable to spawn render task"));

    // Initialize the radar (LD2410) sensor interface via UART
    let mut radar = initialize_radar(
        peripherals.UART0,
        peripherals.GPIO44.degrade(),
        peripherals.GPIO43.degrade(),
    );

    // Probe the radar sensor before committing to the task and UI tab
    let radar_available = probe_radar(&mut radar).await;
    if radar_available {
        spawner.spawn(radar_task(radar).expect("Unable to spawn radar task"));
    } else {
        info!("Radar sensor not detected, disabling Radar tab");
    }

    // Create and show the application window UI
    let app_window = AppWindow::new().expect("UI init failed");
    app_window.set_radar_available(radar_available);
    app_window.show().expect("UI show failed");

    // Initialize the PMU for battery charging control
    let pmu = initialize_pmu(I2cDevice::new(i2c_bus)).await;

    // Start the main event loop in the controller with the UI and PMU
    let mut controller = Controller::new(&app_window, pmu);
    controller.run().await;
}

/// Type alias for the shared I2C bus wrapped in a Mutex
type SharedI2cBus = Mutex<CriticalSectionRawMutex, I2c<'static, Async>>;

/// Initialize the I2C bus used to communicate with external devices.
/// Returns a shared I2C bus wrapped in a Mutex for safe concurrent access.
fn initialize_i2c(
    i2c: I2C0<'static>,
    sda: AnyPin<'static>,
    scl: AnyPin<'static>,
) -> &'static SharedI2cBus {
    // Create a new I2C master instance with default configuration
    let i2c = I2c::new(i2c, esp_hal::i2c::master::Config::default())
        .unwrap()
        .with_sda(sda)
        .with_scl(scl)
        .into_async();

    // Wrap it in a Mutex for sharing between devices
    static I2C_BUS: StaticCell<SharedI2cBus> = StaticCell::new();
    I2C_BUS.init(Mutex::new(i2c))
}
