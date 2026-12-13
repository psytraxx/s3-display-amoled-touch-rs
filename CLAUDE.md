# s3-display-amoled-touch-rs

LilyGo T-Display-S3 AMOLED Plus (ESP32-S3): Slint UI on the RM67162 display, CST816 touch, BQ25896 PMU, LD2410 radar. Cargo workspace: `app/` (Embassy firmware), `drivers/` (PMU, touch, radar), `slint-generated/` (`.slint` UI in `ui/`, compiled by its `build.rs`).

## Build
Toolchain `esp-1.100` (`espup install --name esp-1.100 --toolchain-version 1.100.0.0`). CI installs the same, so bump both together. `. ~/export-esp.sh`, then `./scripts/build.sh [debug]` / `./scripts/flash.sh [debug]`.

## Pitfalls
- **The drivers crate is written once, as async.** Without the `async` feature, `maybe_async::must_be_sync` strips `.await` to make the blocking API, but it can't see inside macros: never `.await` inside `format!`, `info!` etc. (bind with `let` first). CI clippies both builds. Check the blocking one with `cargo clippy -p drivers --features log-04`.
- Slint callbacks are sync, so `controller::send_action()` uses `try_send()` and **drops** the action if the channel is full. Don't change it to a blocking send.
- Touch: a Down event clears any unreleased touch first. Up uses the last tracked position (for when the finger slides off-screen). Coordinates are inverted to match the display orientation (`render_task.rs`).
- The heap sits in bootloader-reclaimed RAM, capped at 65,552 bytes on the S3. Use PSRAM for anything bigger.
- `app/build.rs` adds `-Tlinkall.x`, which must stay last. GPIO38 (PMICEN) must be high before the display.
- Logging goes over USB-Serial-JTAG via `esp_log::init_usb!` (esp-println is deprecated).

## CHANGELOG
`## YYYY-MM-DD` per push date (never "Unreleased") → `### Added/Changed/Fixed/Removed`.
