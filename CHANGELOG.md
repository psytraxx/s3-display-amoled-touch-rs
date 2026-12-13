# Changelog

All notable changes to this project are documented here. Entries are grouped by date and by type (Added, Changed, Fixed, Removed). Each entry explains *why* the change was made and *what* effect it has, not how it was implemented.

## 2026-12-13

### Changed

- Updated the ESP32 HAL, RTOS, bootloader, allocator, backtrace and Slint UI crates to their latest releases to stay on supported versions and pick up upstream fixes.
- Pinned the Xtensa Rust toolchain to version 1.100 so local builds and CI use the same compiler instead of whatever "esp" toolchain happens to be installed.
- Serial logging now goes through the newer ESP logging backend over the board's USB port, replacing the deprecated one; panic messages still appear in the espflash monitor.
- The internal-RAM heap is now 65,552 bytes (was 73,744) because the new bootloader leaves less RAM to reclaim; large buffers still live in PSRAM, so the device behaves the same.

## 2026-09-16

### Fixed

- The Radar tab is now hidden when no LD2410 sensor is connected, instead of showing a UI page that would never receive data. Previously an unresponsive/missing radar sensor would still show a Radar screen with no way to know it wasn't working.
- Removed deprecated Slint layout properties that were producing build warnings, keeping the UI on a supported API surface going forward.
