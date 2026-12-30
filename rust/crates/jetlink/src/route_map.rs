//! Negotiated ssikssik N16 over reliable USB. Absence clears the map.
//! An explicitly supplied all-zero image is a valid map and may be reused.
use openpilot_cereal::log_capnp::event;
use openpilot_mapsd::output::{self, Map};
use openpilot_messaging::{runtime::SubMaster, state::Options};
use std::{cell::RefCell, path::Path, time::Duration};

pub const SEND: u32 = 1 << 4;
pub const REUSE: u32 = 1 << 5;

/// A zero image can be sent or reused to clear the route, but is never a
/// valid route for modelV2. Compare in bulk without allocating a new image.
pub fn nonblank(image: &[u8]) -> bool {
    static BLANK: [u8; output::MAP_BYTES] = [0; output::MAP_BYTES];
    image.len() == BLANK.len() && image != BLANK.as_slice()
}

pub fn flags(previous: Option<&[u8]>, current: Option<&[u8]>, reset: bool) -> u32 {
    match current {
        None => 0,
        Some(_) if !reset && previous == current => REUSE,
        Some(_) => SEND,
    }
}

fn current(map: Map, route: u64, age: f64, published: u64, now: u64) -> Option<Vec<u8>> {
    (map.valid
        && route != 0
        && map.route_id == route
        && (0.0..2.0).contains(&age)
        && published > 0
        && now
            .checked_sub(published)
            .is_some_and(|dt| dt < 2_000_000_000)
        && now
            .checked_sub(map.rendered_ns)
            .is_some_and(|dt| dt < 500_000_000))
    .then_some(map.image)
}

// Keep subscriptions off the frame publisher and local to the USB owner thread.
pub(crate) fn image() -> Option<Vec<u8>> {
    if !Path::new("/TICI").is_file() {
        return None;
    }
    thread_local! {
        static NAV:RefCell<Option<SubMaster>>=const{RefCell::new(None)};
    }
    NAV.with(|nav| {
        let mut slot = nav.borrow_mut();
        if slot.is_none() {
            *slot =
                SubMaster::for_runtime(&["navInstructionCarrot", "navRoute"], Options::default())
                    .ok();
        }
        let sub = slot.as_mut()?;
        if sub.update(Duration::ZERO).is_err() {
            *slot = None;
            return None;
        }
        let instruction = sub.state.topic("navInstructionCarrot").ok()?;
        let route = sub.state.topic("navRoute").ok()?;
        if !instruction.seen || !instruction.valid || !route.seen || !route.valid {
            return None;
        }
        let event::NavRoute(Ok(route)) = route.event().ok()?.which().ok()? else {
            return None;
        };
        let now = crate::now_ns();
        current(
            output::read(Path::new(output::PATH))?,
            route.get_carrot_route_id(),
            now as f64 * 1e-9 - instruction.receive_time,
            instruction.log_mono_time,
            now,
        )
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn stale_or_other_route_clears_the_stream() {
        let map = || Map {
            valid: true,
            route_id: 7,
            rendered_ns: 100,
            image: vec![0; output::MAP_BYTES],
        };
        assert!(current(map(), 7, 1.99, 100, 500000099).is_some());
        for (route, age, now) in [
            (0, 0., 100),
            (8, 0., 100),
            (7, -0.1, 100),
            (7, 2., 100),
            (7, 0., 99),
            (7, 0., 500000100),
        ] {
            assert!(current(map(), route, age, 1, now).is_none());
        }
        // A newly rendered map cannot revive a queued navigation instruction.
        let now = 3_000_000_000;
        let current_map = || Map {
            rendered_ns: now,
            ..map()
        };
        for published in [0, now + 1, now - 2_000_000_000] {
            assert!(current(current_map(), 7, 0., published, now).is_none());
        }
        assert!(current(current_map(), 7, 0., now - 1, now).is_some());
        let mut invalid = map();
        invalid.valid = false;
        assert!(current(invalid, 7, 0., 1, 100).is_none());
    }
    #[test]
    fn nonblank_requires_a_complete_map_with_at_least_one_nonzero_pixel() {
        let mut image = vec![0; output::MAP_BYTES];
        assert!(!nonblank(&image));
        image[output::MAP_BYTES - 1] = 1;
        assert!(nonblank(&image));
        assert!(!nonblank(&image[1..]));
        assert!(!nonblank(&[]));
    }
    #[test]
    fn reset_resends_repeated_pixels_and_missing_map_is_not_a_blank_map() {
        let zero = Some(&[0u8; 8][..]);
        assert_eq!(flags(None, zero, false), SEND);
        assert_eq!(flags(zero, zero, false), REUSE);
        assert_eq!(flags(zero, zero, true), SEND);
        assert_eq!(flags(zero, Some(&[1; 8]), false), SEND);
        assert_eq!(flags(zero, None, false), 0);
    }
}
