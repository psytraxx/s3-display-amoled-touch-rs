use drivers::ld2410::RadarData;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use embassy_time::{Duration, Timer, with_timeout};
use log::{debug, error, info, warn};

use crate::RadarSensor;

pub static RADAR_DATA: Channel<CriticalSectionRawMutex, RadarData, 2> = Channel::new();

/// Probes the radar sensor by requesting a factory reset, returning whether it responded.
///
/// This lets the caller decide whether to spawn [`radar_task`] and show the Radar UI tab
/// before committing to either.
pub async fn probe_radar(radar: &mut RadarSensor) -> bool {
    // Give the sensor time to power up
    Timer::after_millis(100).await;

    match with_timeout(Duration::from_secs(2), radar.request_factory_reset()).await {
        Ok(Ok(success)) => {
            info!("Radar factory reset complete: {success:?}");
            true
        }
        Ok(Err(e)) => {
            error!("Radar factory reset failed: {e:?}");
            false
        }
        Err(_) => {
            error!(
                "Radar not responding after 2s (check UART0 wiring: TX GPIO43, RX GPIO44, 256000 baud, sensor power)"
            );
            false
        }
    }
}

#[embassy_executor::task()]
pub async fn radar_task(mut radar: RadarSensor) {
    match with_timeout(Duration::from_secs(2), radar.get_firmware_version()).await {
        Ok(Ok(Some(v))) => info!("Radar firmware version: {v}"),
        other => warn!("Radar firmware version unavailable: {other:?}"),
    }
    match with_timeout(Duration::from_secs(2), radar.get_configuration()).await {
        Ok(Ok(Some(c))) => info!("Radar configuration: {c}"),
        other => warn!("Radar configuration unavailable: {other:?}"),
    }

    let mut failures = 0u32;
    loop {
        match with_timeout(Duration::from_millis(100), radar.get_radar_data()).await {
            Ok(Ok(Some(data))) => {
                debug!("Radar data: {data:?}");
                if RADAR_DATA.try_send(data).is_err() {
                    warn!("Radar data channel full, dropping frame");
                }
            }
            // Log the first failure and then every 50th, to avoid flooding the log
            result => {
                failures += 1;
                if failures % 50 == 1 {
                    warn!("Radar read failed ({failures} so far): {result:?}");
                }
            }
        }
        Timer::after_millis(10).await
    }
}
