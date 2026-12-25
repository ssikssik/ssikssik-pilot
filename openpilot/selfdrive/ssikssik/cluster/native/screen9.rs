//! Display-only screen 9 kernels. All buffers and the graphics context are caller-owned.
#![no_std]

mod screen9_motion;
mod screen9_surface;
mod screen9_drive;
mod screen9_hud;

#[cfg(not(test))]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    extern "C" {
        fn abort() -> !;
    }
    unsafe { abort() }
}

#[no_mangle]
pub extern "C" fn cluster9_abi() -> u32 {
    1
}
