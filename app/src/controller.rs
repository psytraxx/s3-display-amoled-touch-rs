use embassy_futures::select::{Either, select};
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use log::{error, info};
use slint_generated::AppWindow;

use crate::Charger;
use crate::radar_task::RADAR_DATA;

pub struct Controller<'a> {
    app_window: &'a AppWindow,
    pmu: Charger,
}

#[derive(Debug, Clone)]
pub enum Action {
    RequestPmuUpdate,
    ToggleCharger(bool),
}

pub static ACTION: Channel<CriticalSectionRawMutex, Action, 2> = Channel::new();

impl<'a> Controller<'a> {
    pub fn new(app_window: &'a AppWindow, pmu: Charger) -> Self {
        Self { app_window, pmu }
    }

    pub async fn run(&mut self) {
        self.app_window
            .on_toggle_charger(|state| send_action(Action::ToggleCharger(state)));
        self.app_window
            .on_request_pmu_update(|| send_action(Action::RequestPmuUpdate));

        self.refresh_battery().await;

        loop {
            match select(ACTION.receive(), RADAR_DATA.receive()).await {
                Either::First(action) => {
                    info!("process action {action:?}");
                    self.process_action(action).await;
                }
                Either::Second(radar_data) => {
                    self.app_window.set_radar_data(radar_data.get_info().into());
                }
            }
        }
    }

    async fn process_action(&mut self, action: Action) {
        match action {
            Action::RequestPmuUpdate => match self.pmu.get_info().await {
                Ok(text) => self.app_window.set_pmu_details(text.into()),
                Err(e) => {
                    error!("Failed to get PMU info: {e:?}");
                    self.app_window.set_pmu_details(
                        "Error: Failed to read PMU data\nCheck I2C connection".into(),
                    );
                    return;
                }
            },
            Action::ToggleCharger(state) => {
                let result = if state {
                    self.pmu.set_charge_enabled().await
                } else {
                    self.pmu.set_charge_disabled().await
                };
                if let Err(e) = result {
                    error!("Failed to toggle charger to {state}: {e:?}");
                    self.app_window.set_pmu_details(
                        "Error: Failed to toggle charger\nI2C communication error\nTry again or check hardware"
                            .into(),
                    );
                    return;
                }
                info!("Charger state changed to: {state}");
            }
        }
        self.refresh_battery().await;
    }

    /// Updates the battery percentage and charging indicator on the main screen.
    async fn refresh_battery(&mut self) {
        match self.pmu.get_battery_percentage().await {
            Ok(percentage) => self.app_window.set_battery_percentage(percentage as i32),
            Err(e) => error!("Failed to get battery percentage: {e:?}"),
        }
        match self.pmu.is_charging().await {
            Ok(charging) => self.app_window.set_charging(charging),
            Err(e) => error!("Failed to get charging state: {e:?}"),
        }
    }
}

/// Queues an action from a (synchronous) UI callback. Drops it if the queue is full.
fn send_action(a: Action) {
    if let Err(a) = ACTION.try_send(a) {
        error!("user action queue full, could not add: {a:?}");
    }
}
