# Changelog

All notable changes to this project are documented here. Entries are grouped by date and by type (Added, Changed, Fixed, Removed). Each entry explains *why* the change was made and *what* effect it has, not how it was implemented.

## 2026-12-13

### Changed

- Updated the ESP32 HAL, RTOS, bootloader, allocator, backtrace and Slint UI crates to their latest releases to stay on supported versions and pick up upstream fixes.
- Pinned the Xtensa Rust toolchain to version 1.100 so local builds and CI use the same compiler instead of whatever "esp" toolchain happens to be installed.
- Serial logging now goes through the newer ESP logging backend over the board's USB port, replacing the deprecated one; panic messages still appear in the espflash monitor.
- The internal-RAM heap is now 65,552 bytes (was 73,744) because the new bootloader leaves less RAM to reclaim; large buffers still live in PSRAM, so the device behaves the same.
- Simplified the firmware and drivers to make them easier to maintain. The blocking and async versions of each driver were near-duplicate copies that had drifted apart; each driver now has one implementation that builds either way, so fixes reach both APIs and CI checks both.
- Blocking driver users now get the fixes the async drivers already had: the LD2410 radar resynchronises to the frame header after line noise instead of failing the read, and the PMU status report shows the full set of charger, input, fault and device fields.
- The LD2410 blocking driver no longer retries a command until its own timeout (the `timeout_ms` polling setting is removed); callers wrap commands in their own timeout, as async callers already do.
- The battery charging indicator on the main screen now updates after toggling the charger or refreshing PMU details, instead of only at boot.
- Startup logging is shorter: the PMU state is logged as one summary, and repetitive radar and board-detection messages are gone.

## 2026-09-16

### Fixed

- The Radar tab is now hidden when no LD2410 sensor is connected, instead of showing a UI page that would never receive data. Previously an unresponsive/missing radar sensor would still show a Radar screen with no way to know it wasn't working.
- Removed deprecated Slint layout properties that were producing build warnings, keeping the UI on a supported API surface going forward.
