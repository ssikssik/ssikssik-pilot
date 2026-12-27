//! The rendered route map handed to the model link: one shared-memory file,
//! replaced atomically per render. carrot's mapsd served it over VisionIPC.
pub use crate::vehicle_navi_route::{
    ramp_status_path, read_ramp_status, read_turn_status, turn_status_path, write_ramp_status,
    write_turn_status, RampStatus, TurnStatus, RAMP_STATUS_PATH, TURN_STATUS_PATH,
};
use std::{
    fs,
    io::{self, Read},
    path::Path,
};

pub const PATH: &str = "/dev/shm/carrot-nav-map";
/// Touched by modeld while a navigation graph is connected.
pub const DEMAND_PATH: &str = "/dev/shm/carrot-nav-map-demand";
const MAGIC: &[u8; 4] = b"NMAP";
pub const MAP_BYTES: usize = crate::renderer::SIZE * crate::renderer::SIZE;
const HEADER: usize = 4 + 8 + 8 + 1;

#[derive(Clone, Debug, PartialEq)]
pub struct Map {
    pub route_id: u64,
    /// Monotonic ns at render start: a slow tile request never looks fresh.
    pub rendered_ns: u64,
    pub valid: bool,
    pub image: Vec<u8>,
}

impl Map {
    pub fn is_blank(&self) -> bool {
        self.image.iter().all(|&pixel| pixel == 0)
    }
}

pub fn write(path: &Path, map: &Map) -> io::Result<()> {
    let mut bytes = Vec::with_capacity(HEADER + MAP_BYTES);
    bytes.extend_from_slice(MAGIC);
    bytes.extend_from_slice(&map.route_id.to_le_bytes());
    bytes.extend_from_slice(&map.rendered_ns.to_le_bytes());
    bytes.push(u8::from(map.valid));
    bytes.extend_from_slice(&map.image);
    let temporary = path.with_extension("tmp");
    fs::write(&temporary, &bytes)?;
    fs::rename(&temporary, path)
}

// Keep the opened file across the header and image reads. A concurrent rename
// must never pair one render's timestamp with another render's pixels.
fn open_map(path: &Path) -> Option<(fs::File, Map)> {
    let mut file = fs::File::open(path).ok()?;
    if file.metadata().ok()?.len() != (HEADER + MAP_BYTES) as u64 {
        return None;
    }
    let mut bytes = [0; HEADER];
    file.read_exact(&mut bytes).ok()?;
    if &bytes[..4] != MAGIC {
        return None;
    }
    let map = Map {
        route_id: u64::from_le_bytes(bytes[4..12].try_into().ok()?),
        rendered_ns: u64::from_le_bytes(bytes[12..20].try_into().ok()?),
        valid: bytes[20] == 1,
        image: Vec::new(),
    };
    Some((file, map))
}

fn pixels(mut file: fs::File) -> Option<Vec<u8>> {
    let mut image = vec![0; MAP_BYTES];
    file.read_exact(&mut image).ok()?;
    Some(image)
}

pub fn read(path: &Path) -> Option<Map> {
    let (file, mut map) = open_map(path)?;
    map.image = pixels(file)?;
    Some(map)
}

/// Send only changed model input, including one blank image when a route
/// becomes invalid or its render is more than half a second old.
pub fn changed_image(last_render: &mut Option<u64>, now_ns: u64) -> Option<Vec<u8>> {
    changed_at(Path::new(PATH), last_render, now_ns)
}

/// Whether the model would be sent this map: `changed_image`'s test.
fn usable(map: &Map, now_ns: u64) -> bool {
    map.valid
        && map.rendered_ns != 0
        && now_ns
            .checked_sub(map.rendered_ns)
            .is_some_and(|age| age < 500_000_000)
}

/// Whether the model has a route map now, from the header alone (screens).
pub fn live(path: &Path, now_ns: u64) -> bool {
    open_map(path).is_some_and(|(_, map)| usable(&map, now_ns))
}

fn changed_at(path: &Path, last_render: &mut Option<u64>, now_ns: u64) -> Option<Vec<u8>> {
    if let Some((file, map)) = open_map(path) {
        let stamp = map.rendered_ns;
        if usable(&map, now_ns) {
            // Camera frames arrive faster than mapsd renders the 256x256 image.
            if *last_render == Some(stamp) {
                return None;
            }
            if let Some(image) = pixels(file) {
                *last_render = Some(stamp);
                return Some(image);
            }
        }
    }
    // Stamp zero means the peer has already received a blank image.
    (last_render.replace(0) != Some(0)).then(|| vec![0; MAP_BYTES])
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_lost_or_invalid_route_is_cleared_once_per_model_connection() {
        use super::{changed_at, write, Map, MAP_BYTES};
        let path = std::env::temp_dir().join(format!("nav-retry-{}", std::process::id()));
        let mut last = None;
        let mut map = Map {
            route_id: 1,
            rendered_ns: 1_000_000_000,
            valid: true,
            image: vec![3; MAP_BYTES],
        };
        let blank = vec![0; MAP_BYTES];
        write(&path, &map).unwrap();
        assert_eq!(
            changed_at(&path, &mut last, 1_499_999_999),
            Some(map.image.clone())
        );
        assert_eq!(
            changed_at(&path, &mut last, 1_500_000_000),
            Some(blank.clone())
        );
        assert!(changed_at(&path, &mut last, 1_500_000_001).is_none());

        map.route_id = 2;
        map.rendered_ns = 1_600_000_000;
        map.image.fill(5);
        write(&path, &map).unwrap();
        assert_eq!(
            changed_at(&path, &mut last, map.rendered_ns),
            Some(map.image.clone())
        );
        // A reconnect must receive the current image even without another render.
        assert_eq!(
            changed_at(&path, &mut None, map.rendered_ns),
            Some(map.image.clone())
        );
        map.valid = false;
        write(&path, &map).unwrap();
        assert_eq!(
            changed_at(&path, &mut last, map.rendered_ns),
            Some(blank.clone())
        );
        std::fs::remove_file(&path).unwrap();
        assert!(changed_at(&path, &mut last, map.rendered_ns).is_none());
        assert_eq!(changed_at(&path, &mut None, map.rendered_ns), Some(blank));
    }

    #[test]
    fn unchanged_maps_expire_once_and_recover_after_a_new_render() {
        use super::{changed_at, write, Map, MAP_BYTES};

        let path = std::env::temp_dir().join(format!("nav-update-{}", std::process::id()));
        let mut map = Map {
            route_id: 7,
            rendered_ns: 1_000_000_000,
            valid: true,
            image: vec![3; MAP_BYTES],
        };
        let mut last = None;
        let blank = vec![0; MAP_BYTES];
        write(&path, &map).unwrap();
        assert_eq!(changed_at(&path, &mut last, 999_999_999).unwrap(), blank);
        assert!(!super::live(&path, 999_999_999));
        assert!(super::live(&path, 1_499_999_999));
        assert!(!super::live(&path, 1_500_000_000));
        let initial = changed_at(&path, &mut last, map.rendered_ns).unwrap();
        assert_eq!(initial, map.image);
        assert!(changed_at(&path, &mut last, 1_499_999_999).is_none());
        assert_eq!(changed_at(&path, &mut last, 1_500_000_000).unwrap(), blank);
        assert!(changed_at(&path, &mut last, 1_600_000_000).is_none());

        map.rendered_ns *= 2;
        map.image.fill(8);
        write(&path, &map).unwrap();
        let now = map.rendered_ns;
        assert_eq!(changed_at(&path, &mut last, now).unwrap(), map.image);
        map.rendered_ns = 0;
        write(&path, &map).unwrap();
        assert_eq!(changed_at(&path, &mut last, 1).unwrap(), blank);
        map.rendered_ns = now;
        write(&path, &map).unwrap();
        assert_eq!(changed_at(&path, &mut last, now).unwrap(), map.image);

        // Bad files must clear a previous image even if their header is unchanged.
        map.image.truncate(MAP_BYTES - 1);
        write(&path, &map).unwrap();
        assert_eq!(changed_at(&path, &mut last, now).unwrap(), blank);
        assert!(super::read(&path).is_none());
        std::fs::remove_file(&path).unwrap();
        assert!(changed_at(&path, &mut last, now).is_none());
    }

    #[test]
    fn round_trips() {
        let path = std::env::temp_dir().join(format!("nav-map-{}", std::process::id()));
        let map = super::Map {
            route_id: 7,
            rendered_ns: 99,
            valid: true,
            image: vec![3; super::MAP_BYTES],
        };
        super::write(&path, &map).unwrap();
        assert_eq!(super::read(&path).unwrap(), map);

        let (file, header) = super::open_map(&path).unwrap();
        let mut next = map.clone();
        next.rendered_ns += 1;
        next.image.fill(4);
        super::write(&path, &next).unwrap();
        assert_eq!(header.rendered_ns, map.rendered_ns);
        assert_eq!(super::pixels(file).unwrap(), map.image);
        assert_eq!(super::read(&path).unwrap(), next);
        let _ = std::fs::remove_file(path);
    }

    #[test]
    fn turn_and_ramp_status_json_schemas_match_carrot_man_contract() {
        let dir = std::env::temp_dir().join(format!("mapsd-output-json-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let turn_path = dir.join("carrot_navi_turn.json");
        let ramp_path = dir.join("carrot_navi_ramp.json");

        let turn = super::TurnStatus {
            maneuver_type: "turn".into(),
            modifier: "right".into(),
            distance: 80.0,
            angle: 45.5,
            curve: Some([78.5, 24.]),
            mono: 12.25,
        };
        super::write_turn_status(Some(&turn), &turn_path).unwrap();
        let turn_json: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&turn_path).unwrap()).unwrap();
        assert_eq!(turn_json["curve"], serde_json::json!([78.5, 24.]));
        assert_eq!(turn_json["type"].as_str(), Some("turn"));
        assert_eq!(turn_json["modifier"].as_str(), Some("right"));
        assert_eq!(turn_json["distance"].as_f64(), Some(80.0));
        assert_eq!(turn_json["angle"].as_f64(), Some(45.5));
        assert_eq!(turn_json["mono"].as_f64(), Some(12.25));
        assert_eq!(super::read_turn_status(&turn_path).as_ref(), Some(&turn));

        super::write_turn_status(None, &turn_path).unwrap();
        assert_eq!(std::fs::read_to_string(&turn_path).unwrap(), "{}");
        assert_eq!(super::read_turn_status(&turn_path), None);

        let ramp = super::RampStatus {
            mono: 12.5,
            curves: vec![[175.3, 60.2], [240.0, 95.5]],
        };
        super::write_ramp_status(Some(&ramp), &ramp_path).unwrap();
        let ramp_json: serde_json::Value =
            serde_json::from_slice(&std::fs::read(&ramp_path).unwrap()).unwrap();
        assert_eq!(ramp_json["mono"].as_f64(), Some(12.5));
        let curves = ramp_json["curves"].as_array().unwrap();
        assert_eq!(curves.len(), 2);
        assert_eq!(curves[0][0].as_f64(), Some(175.3));
        assert_eq!(curves[0][1].as_f64(), Some(60.2));
        assert_eq!(super::read_ramp_status(&ramp_path).as_ref(), Some(&ramp));

        super::write_ramp_status(None, &ramp_path).unwrap();
        assert_eq!(std::fs::read_to_string(&ramp_path).unwrap(), "{}");
        assert_eq!(super::read_ramp_status(&ramp_path), None);

        let _ = std::fs::remove_dir_all(&dir);
    }
}
