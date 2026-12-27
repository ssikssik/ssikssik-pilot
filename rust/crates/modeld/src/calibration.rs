use crate::numpy_trig::trig;

type Matrix = [f64; 9];

pub const WIDE_MODEL_FOV_CHOICES: [u32; 4] = [65, 70, 75, 80];

const IDENTITY_MATRIX: Matrix = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
const SBIGMODEL_WIDTH: f64 = 512.0;
const SBIGMODEL_FL: f64 = 455.0;
const SBIGMODEL_CX: f64 = 0.5 * SBIGMODEL_WIDTH;
const SBIGMODEL_CY: f64 = 0.5 * (256.0 + 47.6);

/// Maps the `ModelWideFov` parameter selection (`1..=4`) to its FOV in degrees.
pub fn wide_model_fov(selection: i32) -> Option<u32> {
    let index = usize::try_from(selection.checked_sub(1)?).ok()?;
    WIDE_MODEL_FOV_CHOICES.get(index).copied()
}

/// Right-multiplier that widens calibrated wide-camera input while preserving
/// the stock optical center (`sbigmodel_intrinsics @ inv(intrinsics)`).
/// Returns the identity matrix for `0` or any unsupported FOV.
pub fn wide_model_input_warp(fov_deg: u32) -> Matrix {
    if !WIDE_MODEL_FOV_CHOICES.contains(&fov_deg) {
        return IDENTITY_MATRIX;
    }
    let focal = SBIGMODEL_WIDTH / (2.0 * (f64::from(fov_deg) / 2.0).to_radians().tan());
    let sbig_intrinsics = [
        SBIGMODEL_FL,
        0.0,
        SBIGMODEL_CX,
        0.0,
        SBIGMODEL_FL,
        SBIGMODEL_CY,
        0.0,
        0.0,
        1.0,
    ];
    let inv_intrinsics = [
        1.0 / focal,
        0.0,
        -SBIGMODEL_CX / focal,
        0.0,
        1.0 / focal,
        -SBIGMODEL_CY / focal,
        0.0,
        0.0,
        1.0,
    ];
    multiply(sbig_intrinsics, inv_intrinsics)
}

#[derive(Clone, Copy)]
pub struct CalibrationUpdate<'a> {
    pub updated: bool,
    pub road_seen: bool,
    pub device_seen: bool,
    pub rpy: [f32; 3],
    pub calibrated: bool,
    pub yaw_trim_degrees: f64,
    pub device: &'a str,
    pub sensor: &'a str,
    pub main_wide: bool,
    pub use_extra: bool,
}

#[derive(Debug, thiserror::Error)]
#[error("unknown device/camera calibration")]
pub struct UnknownCamera;

#[derive(Default)]
pub struct DrivingCalibration {
    main: [f32; 9],
    stock_extra: Matrix,
    extra: [f32; 9],
    calibrated: bool,
    has_wide_camera: bool,
    wide_fov_selection: i32,
    seen: bool,
}

impl DrivingCalibration {
    pub fn main(&self) -> [f32; 9] {
        self.main
    }
    pub fn extra(&self) -> [f32; 9] {
        self.extra
    }
    /// Full wide camera geometry, independent of the selected model crop.
    pub fn stock_extra(&self) -> [f64; 9] {
        self.stock_extra
    }
    pub fn seen(&self) -> bool {
        self.seen
    }
    pub fn calibrated(&self) -> bool {
        self.calibrated
    }

    pub fn set_wide_fov_selection(&mut self, selection: i32) -> bool {
        if selection == self.wide_fov_selection {
            return false;
        }
        self.wide_fov_selection = selection;
        if self.seen {
            self.recompute_extra();
        }
        true
    }

    fn recompute_extra(&mut self) {
        let matrix = if self.calibrated && self.has_wide_camera {
            match wide_model_fov(self.wide_fov_selection) {
                Some(fov_deg) => multiply(self.stock_extra, wide_model_input_warp(fov_deg)),
                None => self.stock_extra,
            }
        } else {
            self.stock_extra
        };
        self.extra = matrix.map(|value| value as f32);
    }

    pub fn update(&mut self, input: CalibrationUpdate<'_>) -> Result<bool, UnknownCamera> {
        if !input.updated || !input.road_seen || !input.device_seen {
            return Ok(false);
        }
        let (front, wide) = cameras(input.device, input.sensor)?;
        let mut rpy = input.rpy;
        let trim = if input.calibrated {
            input.yaw_trim_degrees
        } else {
            0.0
        };
        if trim != 0.0 {
            rpy[2] = (f64::from(rpy[2]) - trim.to_radians()) as f32;
        }
        self.main = warp_f64(rpy, if input.main_wide { wide } else { front }, false)
            .map(|value| value as f32);
        self.calibrated = input.calibrated;
        self.has_wide_camera = input.use_extra || input.main_wide;
        self.stock_extra = warp_f64(
            rpy,
            if self.has_wide_camera { wide } else { front },
            true,
        );
        self.recompute_extra();
        self.seen = true;
        Ok(true)
    }
}

fn cameras(device: &str, sensor: &str) -> Result<([f64; 3], [f64; 3]), UnknownCamera> {
    let ar = ([1928.0, 1208.0, 2648.0], [1928.0, 1208.0, 567.0]);
    match (device, sensor) {
        ("neo", "unknown") => Ok(([1164.0, 874.0, 910.0], [0.0; 3])),
        ("tici" | "pc", "unknown") | ("unknown", "ar0231" | "ox03c10") => Ok(ar),
        ("tici" | "tizi" | "mici", "ar0231" | "ox03c10") => Ok(ar),
        ("tici" | "tizi" | "mici", "os04c10") => {
            Ok(([1344.0, 760.0, 1141.5], [1344.0, 760.0, 425.25]))
        }
        _ => Err(UnknownCamera),
    }
}

fn multiply(left: Matrix, right: Matrix) -> Matrix {
    std::array::from_fn(|index| {
        let row = (index / 3) * 3;
        let col = index % 3;
        (left[row] * right[col] + left[row + 1] * right[col + 3]) + left[row + 2] * right[col + 6]
    })
}

fn warp_f64(rpy: [f32; 3], camera: [f64; 3], big: bool) -> Matrix {
    let [sx, sy, sz] = rpy.map(|value| f64::from(trig(value, false)));
    let [cx, cy, cz] = rpy.map(|value| f64::from(trig(value, true)));
    let roll = [1.0, 0.0, 0.0, 0.0, cx, -sx, 0.0, sx, cx];
    let pitch = [cy, 0.0, sy, 0.0, 1.0, 0.0, -sy, 0.0, cy];
    let yaw = [cz, -sz, 0.0, sz, cz, 0.0, 0.0, 0.0, 1.0];
    let rotation = multiply(multiply(yaw, pitch), roll);
    let intrinsics = [
        camera[2],
        0.0,
        camera[0] / 2.0,
        0.0,
        camera[2],
        camera[1] / 2.0,
        0.0,
        0.0,
        1.0,
    ];
    let view = [0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0];
    let camera_from_calib = multiply(multiply(intrinsics, view), rotation);
    // Preserve float64 residuals from the original NumPy inverse before the final float32 cast.
    let inverse: [u64; 9] = if big {
        [
            0,
            0,
            0x3ff0_0000_0000_0000,
            0x3f62_0120_1201_2012,
            0x8000_0000_0000_0000,
            0xbfe2_0120_1201_2012,
            0xbbf3_aa69_5ee7_da03,
            0x3f62_0120_1201_2012,
            0xbfd5_5a22_6ef3_bc09,
        ]
    } else {
        [
            0,
            0x3c55_833a_1583_3a16,
            0x3ff0_0000_0000_0000,
            0x3f52_0120_1201_2012,
            0xbc38_3524_aa7e_493d,
            0xbfd2_0120_1201_2012,
            0xbbda_9e4d_bbe5_fbcf,
            0x3f52_0120_1201_2011,
            0xbfaa_c812_e794_dfb3,
        ]
    };
    multiply(camera_from_calib, inverse.map(f64::from_bits))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wide_model_input_warp_matches_python_for_valid_and_invalid_fovs() {
        for invalid in [0, 1, 59, 64, 66, 85, 120, u32::MAX] {
            assert_eq!(
                wide_model_input_warp(invalid),
                IDENTITY_MATRIX,
                "fov={invalid}"
            );
        }
        let mut prev_scale = f64::INFINITY;
        for fov in WIDE_MODEL_FOV_CHOICES {
            let warp = wide_model_input_warp(fov);
            let expected_focal = SBIGMODEL_WIDTH / (2.0 * (f64::from(fov) / 2.0).to_radians().tan());
            let expected_scale = SBIGMODEL_FL / expected_focal;
            assert!(
                (warp[0] - expected_scale).abs() < 1e-12,
                "fov={fov} warp[0]={}",
                warp[0]
            );
            assert!((warp[4] - expected_scale).abs() < 1e-12);
            assert_eq!(warp[1], 0.0);
            assert_eq!(warp[3], 0.0);
            assert_eq!(warp[6], 0.0);
            assert_eq!(warp[7], 0.0);
            assert_eq!(warp[8], 1.0);
            // Optical center (256.0, 151.8) is preserved as a fixed point.
            let mapped_cx = warp[0] * SBIGMODEL_CX + warp[2];
            let mapped_cy = warp[4] * SBIGMODEL_CY + warp[5];
            assert!((mapped_cx - SBIGMODEL_CX).abs() < 1e-11);
            assert!((mapped_cy - SBIGMODEL_CY).abs() < 1e-11);
            // Wider FOV maps a wider camera region into 512 px -> larger scale in camera coords.
            assert!(expected_scale > 1.0);
            if prev_scale.is_finite() {
                assert!(expected_scale > prev_scale);
            }
            prev_scale = expected_scale;
        }
    }

    #[test]
    fn driving_calibration_applies_wide_fov_only_when_calibrated_with_wide_camera() {
        let base_input = CalibrationUpdate {
            updated: true,
            road_seen: true,
            device_seen: true,
            rpy: [0.01, -0.02, 0.03],
            calibrated: true,
            yaw_trim_degrees: 0.0,
            device: "mici",
            sensor: "os04c10",
            main_wide: false,
            use_extra: true,
        };
        let mut stock = DrivingCalibration::default();
        stock.update(base_input).unwrap();

        let mut widened = DrivingCalibration::default();
        widened.update(base_input).unwrap();
        for (selection, fov) in [(1, 65), (2, 70), (3, 75), (4, 80)] {
            assert!(widened.set_wide_fov_selection(selection));
            assert!(!widened.set_wide_fov_selection(selection));
            assert_eq!(widened.main(), stock.main());
            let expected = multiply(stock.stock_extra, wide_model_input_warp(fov))
                .map(|value| value as f32);
            assert_eq!(widened.extra(), expected, "selection={selection} fov={fov}");
            assert_ne!(widened.extra(), stock.extra());
        }
        for reset in [0, -1, 5, 99] {
            widened.set_wide_fov_selection(reset);
            assert_eq!(widened.extra(), stock.extra(), "reset={reset}");
        }

        // Uncalibrated wide camera must retain the stock extra warp.
        let mut uncalibrated = DrivingCalibration::default();
        uncalibrated.set_wide_fov_selection(4);
        uncalibrated
            .update(CalibrationUpdate {
                calibrated: false,
                ..base_input
            })
            .unwrap();
        let mut uncalibrated_stock = DrivingCalibration::default();
        uncalibrated_stock
            .update(CalibrationUpdate {
                calibrated: false,
                ..base_input
            })
            .unwrap();
        assert_eq!(uncalibrated.extra(), uncalibrated_stock.extra());

        // Calibrated narrow-only camera (use_extra = false, main_wide = false) stays stock.
        let mut narrow = DrivingCalibration::default();
        narrow.set_wide_fov_selection(4);
        narrow
            .update(CalibrationUpdate {
                use_extra: false,
                main_wide: false,
                ..base_input
            })
            .unwrap();
        let mut narrow_stock = DrivingCalibration::default();
        narrow_stock
            .update(CalibrationUpdate {
                use_extra: false,
                main_wide: false,
                ..base_input
            })
            .unwrap();
        assert_eq!(narrow.extra(), narrow_stock.extra());
    }
}
