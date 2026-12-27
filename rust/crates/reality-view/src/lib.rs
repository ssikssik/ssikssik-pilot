//! The Reality View: a picture of the street around the car, drawn by a small
//! net from what the driving model sees (openpilot 0.11.2, Parallax V4.3).
//!
//! `net.py`, `lens.py`, `pose.py`, `memory.py` and `realityviewd.py` in
//! `openpilot/selfdrive/modeld/parallax/reality` are the source. The net itself
//! runs from `view.bin`; here is what the processor does around it.
pub mod lens;
pub mod memory;
pub mod pose;
pub mod schedule;
pub mod view;

/// s since the system started, without the time that it slept.
pub fn monotonic() -> f64 {
    let now = rustix::time::clock_gettime(rustix::time::ClockId::Monotonic);
    now.tv_sec as f64 + now.tv_nsec as f64 / 1e9
}
