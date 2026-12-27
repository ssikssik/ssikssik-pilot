//! Draws the street around the car for the screen. It must never take time from
//! driving: ordinary scheduling, the small cores, and the last place in the
//! graphics chip's queue. When something fails or the memory gets short it ends,
//! and the screen shows the camera until the next drive. It needs the features of
//! Parallax on JetLink V3: without them it loads nothing, and it waits when they
//! stop.
use std::process::ExitCode;

#[cfg(all(target_os = "linux", target_pointer_width = "64"))]
mod daemon;

#[cfg(all(target_os = "linux", target_pointer_width = "64"))]
fn main() -> ExitCode {
    match openpilot_managed_entry::runtime(
        "openpilot.selfdrive.modeld.parallax.reality.realityviewd",
        "realityviewd",
        || daemon::main().map_err(openpilot_managed_entry::StepError::raised),
    ) {
        Ok(_) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("realityviewd: {error}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(not(all(target_os = "linux", target_pointer_width = "64")))]
fn main() -> ExitCode {
    eprintln!("realityviewd draws only on the comma's graphics chip");
    ExitCode::FAILURE
}
