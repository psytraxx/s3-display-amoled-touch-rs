# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is an embedded Rust project for the LilyGo T-Display-S3 AMOLED Plus development board. It targets the ESP32-S3 microcontroller (xtensa architecture) and integrates display, touch, radar sensor, and power management capabilities with a GUI built using Slint.

**Target Platform**: ESP32-S3 (xtensa-esp32s3-none-elf)
**Toolchain**: esp-rs Xtensa Rust 1.100.0.0 (channel = "esp-1.100", pinned in `rust-toolchain.toml`)
**Main Dependencies**: esp-hal, esp-rtos, embassy, Slint UI framework

## Code Quality

Always run these after finishing any changes:

```bash
cargo fmt
cargo clippy
```

## Changelog

Before pushing any commits, update `CHANGELOG.md` with an entry describing the change.

- Group entries under a date heading (`## YYYY-MM-DD`), using today's date. Add a new heading per push date; don't reuse an old one or use "Unreleased".
- Within a date, use `### Added`, `### Changed`, `### Fixed`, `### Removed` subsections as needed.
- Describe **why** the change was made and **what** effect it has for the user/device behavior — not how it was implemented in code. Skip implementation details like function or file names.

## Build Commands

Build and flash require sourcing ESP toolchain environment first (`source ~/export-esp.sh`).

`rust-toolchain.toml` pins the `esp-1.100` channel. Install it under that name with:

```bash
espup install --name esp-1.100 --toolchain-version 1.100.0.0
```

CI installs the same name and version via `esp-rs/xtensa-toolchain`; keep the workflow and `rust-toolchain.toml` in step when bumping.

### Build
```bash
# Release build (default)
./scripts/build.sh
# or
cargo build --release

# Debug build
./scripts/build.sh debug
# or
cargo build
```

### Flash to Device
```bash
# Flash release build (default)
./scripts/flash.sh

# Flash debug build
./scripts/flash.sh debug
```

The flash script uses `cargo run` which automatically builds and flashes via espflash (configured in `.cargo/config.toml`).

### Documentation
```bash
# Generate and open app documentation
cargo doc -p app --no-deps --open

# Generate and open drivers documentation
cargo doc -p drivers --no-deps --open
```

## Project Architecture

### Workspace Structure

This is a Cargo workspace with three members:

1. **`app/`** - Main application binary for ESP32-S3
2. **`drivers/`** - Hardware driver library (BQ25896 PMU, CST816S touch, LD2410 radar)
3. **`slint-generated/`** - Slint UI compilation package

### Core Application Architecture

The application uses an **async task-based architecture** with Embassy executor:

- **Main loop** (`main.rs`): Initializes hardware and spawns async tasks
- **Controller** (`controller.rs`): Central event loop that processes user actions and sensor data using Embassy channels
- **Render Task** (`render_task.rs`): Dedicated task for Slint UI rendering and touch event processing
- **Radar Task** (`radar_task.rs`): Background task for reading LD2410 radar sensor data

### Communication Pattern

The app uses **Embassy channels** for inter-task communication:

- `ACTION` channel (in `controller.rs`): UI callbacks send actions to controller
- `RADAR_DATA` channel (in `radar_task.rs`): Radar task sends data to controller
- Controller's main loop uses `embassy_futures::select` to handle events from both channels

### Hardware Initialization

Hardware modules are organized in `app/src/hardware/`:

- **`display.rs`**: RM67162 AMOLED display via SPI with DMA (536x240 resolution)
- **`touch.rs`**: CST816x capacitive touch controller via I2C
- **`pmu.rs`**: BQ25896 battery charger/PMU via I2C
- **`radar.rs`**: LD2410 24GHz radar sensor via UART

All I2C devices share a single bus using `embassy_embedded_hal::shared_bus` with mutex protection.

### Display and UI

- **UI Framework**: Slint with software renderer (RGB565)
- **UI Files**: Located in `slint-generated/ui/` (`.slint` files)
- **Build Process**: Slint files are compiled via `build.rs` in slint-generated package
- **Rendering**: Line-by-line rendering using `DisplayLineBuffer` to minimize memory usage
- **Touch Mapping**: Touch coordinates are transformed and inverted to match display orientation (see `render_task.rs`)

### Memory Configuration

- **Heap**: 65,552 bytes of DRAM placed in the RAM reclaimed from the bootloader (`#[esp_hal::ram(reclaimed)]`); esp-bootloader-esp-idf 0.7 shrank that region to exactly this size on the S3, so the heap cannot grow there. For more DRAM, add a second `esp_alloc::heap_allocator!` region in regular DRAM
- **PSRAM**: Octal PSRAM enabled for additional memory (configured via `ESP_HAL_CONFIG_PSRAM_MODE`)
- **Profile**: Even debug builds use optimization level "s" for size (ESP32 debug is too slow)

## Important Implementation Details

### Async/Sync Boundary

UI callbacks in Slint are synchronous, but the controller runs async. The controller's `send_action()` uses **non-blocking `try_send()`** to bridge this gap. If the channel is full, the action is dropped with an error log.

### Touch Event Handling

Touch events require careful state management:
- Down events clear any previous unreleased touch state before registering new touch
- Up events use last tracked position for reliable release when finger goes off-screen
- Coordinates are clamped and transformed: `x = DISPLAY_WIDTH - point.x`, `y = DISPLAY_HEIGHT - point.y`

### Driver Features

Each driver in the `drivers` crate has a single implementation (`<driver>/driver.rs`), written as async code:
- With the `async` feature it compiles as-is against `embedded-hal-async` / `embedded-io-async`
- Without it, `maybe_async::must_be_sync` strips `async`/`.await` to produce the blocking API against `embedded-hal` / `embedded-io`
- `must_be_sync` cannot see inside macro invocations: never put `.await` inside `format!`, `info!`, etc. Bind the value with `let` first
- CI runs clippy on both builds; check the blocking one locally with `cargo clippy -p drivers --features log-04`

### Logging

`esp_log::init_usb!(peripherals)` (right after `esp_hal::init`) routes `log` output over USB-Serial-JTAG, the `/dev/ttyACM*` port espflash monitors. esp-println and esp-backtrace's `println` feature are deprecated; esp-backtrace reports panics through `log-04`. The level comes from `ESP_LOG` in `.cargo/config.toml` at build time.

### Linker Configuration

`app/build.rs` only adds the `-Tlinkall.x` linker script, which must be last.

## Development Environment Setup

1. Install the ESP Rust toolchain (`esp-1.100`, see above) and espflash
2. Ensure `~/export-esp.sh` exists and exports ESP toolchain environment
3. Use nightly Rust with `static_cell` nightly features

## Hardware Notes

- GPIO38 (PMICEN) must be set high to enable the power management IC
- SPI driver is placed in RAM for performance (`ESP_HAL_PLACE_SPI_DRIVER_IN_RAM`)
