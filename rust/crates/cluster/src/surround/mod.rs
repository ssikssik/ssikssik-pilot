//! Calculations of the surround screens (8 and 9). Everything here is display-only:
//! it reads the UI state and returns coloured geometry, never a vehicle command.
pub mod asphalt;
pub mod blindspot;
pub mod cue;
pub mod floor;
pub mod fork;
pub mod lamps;
pub mod lane_hint;
pub mod lead_start;
pub mod lines;
pub mod maneuver;
pub mod mesh;
pub mod motion;
pub mod route_markings;
pub mod signals;
#[cfg(test)]
mod tests;
