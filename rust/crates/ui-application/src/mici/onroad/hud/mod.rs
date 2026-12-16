pub mod badges;
pub mod blind_spot;
pub mod deceleration;
pub mod obd;
mod renderer;
pub use renderer::Hud;
pub mod turn_intent;
pub mod wayon;

/// Python's `str(round(x))` for a whole number: ties to even, never "-0".
pub(crate) fn py_round(x: f64) -> String {
    let rounded = x.round_ties_even() + 0.0;
    format!("{rounded:.0}")
}
