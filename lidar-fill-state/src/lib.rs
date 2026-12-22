#![no_std]

use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use esp_radio::wifi::ap::AccessPointInfo;
use embassy_sync::{
    mutex::{Mutex}
};

extern crate alloc;

pub mod modules;

pub static WIFI_SCAN_REQUEST: Signal<CriticalSectionRawMutex, (),> = Signal::new();
pub static WIFI_SCAN_RESULTS: Mutex<CriticalSectionRawMutex, Option<alloc::vec::Vec<AccessPointInfo>>,> = Mutex::new(None);
