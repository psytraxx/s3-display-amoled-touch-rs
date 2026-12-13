//! Power Management Unit (PMU) hardware initialization module
//!
//! This module handles the initialization and configuration of the BQ25896
//! battery charger IC via I2C interface.

use drivers::bq25896::BQ25896;
use log::info;

use super::SharedI2cDevice;

/// BQ25896 I2C slave address
const BQ25896_SLAVE_ADDRESS: u8 = 0x6B;

/// Battery charge target voltage in millivolts (4.208V)
const PMU_CHARGE_TARGET_VOLTAGE: u16 = 4208;

/// Precharge current in milliamperes (128mA)
const PMU_PRECHARGE_CURRENT: u16 = 128;

/// Constant (fast) charge current in milliamperes (1536mA)
const PMU_CONSTANT_CHARGE_CURRENT: u16 = 1536;

/// Type alias for the BQ25896 PMU driver instance
pub type Charger = BQ25896<SharedI2cDevice>;

/// Initializes the BQ25896, applies the charging configuration and logs the resulting state.
///
/// Panics if any I2C transaction fails, since the board can't run safely without it.
pub async fn initialize_pmu(i2c_device: SharedI2cDevice) -> Charger {
    let mut pmu = BQ25896::new(i2c_device, BQ25896_SLAVE_ADDRESS);
    pmu.init().await.expect("Failed to initialize BQ25896");
    pmu.set_charge_target_voltage(PMU_CHARGE_TARGET_VOLTAGE)
        .await
        .expect("set_charge_target_voltage failed");
    pmu.set_precharge_current(PMU_PRECHARGE_CURRENT)
        .await
        .expect("set_precharge_current failed");
    pmu.set_fast_charge_current_limit(PMU_CONSTANT_CHARGE_CURRENT)
        .await
        .expect("set_fast_charge_current_limit failed");
    // ADC is needed for voltage/current readings
    pmu.set_adc_enabled().await.expect("set_adc_enabled failed");

    info!(
        "PMU state:\n{}",
        pmu.get_info().await.expect("get_info failed")
    );

    pmu
}
