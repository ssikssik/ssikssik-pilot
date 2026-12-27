//! Standalone cluster parts from 4bee63e65 and 7743e1e1c.
//! No manager, vehicle-control or global libusb state lives in this library.
mod discovery;
mod lighting;

use lighting::{Ambient, Lighting};
use std::path::Path;

// Absence is authoritative only if sysfs is readable. libusb confirms presence.
#[no_mangle]
pub extern "C" fn cluster_usb_may_exist_v1(product: u16) -> bool {
    discovery::kernel_present(Path::new("/sys/bus/usb/devices"), product) != Some(false)
}

#[no_mangle]
pub extern "C" fn cluster_light_new_v1() -> *mut Ambient {
    Box::into_raw(Box::default())
}

/// # Safety
/// The owner must release this handle exactly once after the last sample.
#[no_mangle]
pub unsafe extern "C" fn cluster_light_free_v1(state: *mut Ambient) {
    if !state.is_null() {
        drop(unsafe { Box::from_raw(state) });
    }
}

/// # Safety
/// The caller owns one live handle per sensor and serializes samples.
#[no_mangle]
pub unsafe extern "C" fn cluster_light_sample_v1(
    state: *mut Ambient,
    level: u16,
    dark: bool,
    now: f64,
) -> i32 {
    let Some(sensor) = (unsafe { state.as_mut() }) else {
        return -1;
    };
    let input = now.is_finite().then_some((level, dark));
    sensor.sample(input, now).map_or(-1, |(percent, night)| {
        percent as i32 + (i32::from(night) << 8)
    })
}

#[no_mangle]
pub extern "C" fn cluster_light_day_v1(day: u16, night: u16, minute: u16) -> bool {
    Lighting {
        day: day.into(),
        night: night.into(),
        ..Lighting::default()
    }
    .scheduled_light(minute.into())
}

#[no_mangle]
pub extern "C" fn cluster_brightness_v1(
    level: i32,
    device: i32,
    scale: u16,
    minimum: u16,
    maximum: u16,
) -> i32 {
    let policy = Lighting {
        vehicle_brightness: level >= 0,
        minimum: minimum.into(),
        maximum: maximum.into(),
        scale: scale.into(),
        ..Lighting::default()
    };
    policy.brightness(Some((i64::from(level), false)), Some(device)) as i32
}
