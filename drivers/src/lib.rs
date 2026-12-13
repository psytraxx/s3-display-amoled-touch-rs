#![no_std]
//! Drivers for LilyGo T-Display-S3 AMOLED Plus peripherals.
//!
//! Provides BQ25896 PMU, CST816x touch, and LD2410 radar sensor drivers.
//! Each driver has a single implementation: async with the `async` feature, blocking otherwise.

/// BQ25896 battery charging and power path management IC driver.
pub mod bq25896;

/// CST816S capacitive touch sensor driver.
pub mod cst816x;

/// LD2410 radar sensor driver.
pub mod ld2410;

extern crate alloc;

// `maybe-async` only rewrites code for the blocking build; reference it so the
// async build doesn't flag it as an unused dependency.
#[cfg(feature = "async")]
use maybe_async as _;
