//! Where things really are in the wide camera's picture. modeld cuts its wide
//! picture as if both cameras looked the same way and the wide lens were flat.
//! In truth the wide one looks a little higher and to the right, and its lens is
//! round. These numbers are measured on drives.

/// px: focal length of the flat lens.
pub const FLAT: f64 = 567. * 0.75;
const ROUND: f64 = 598. * 0.75;
const BEND: [f64; 4] = [-0.0143559, -0.00558797, 0.00237681, -0.00077131];
/// `rpyCalib` of the drives where it was measured.
pub const USUAL: [f64; 3] = [0., -0.0261799, 0.0232129];
/// Radians: where the wide camera looked in them.
const LEFT: f64 = 0.0028;
const DOWN: f64 = 0.0009;
const ANGLES: usize = 4001;

pub struct Lens {
    pub rpy: [f64; 3],
    pub round: f64,
    /// Calibrated to device frame, both ahead, right, down.
    pub turned: [[f64; 3]; 3],
    pub left: f64,
    pub down: f64,
    /// px from the middle of the lens for each of the angles.
    bent: Vec<f64>,
}

fn angle(index: usize) -> f64 {
    1.75 * index as f64 / (ANGLES - 1) as f64
}

impl Lens {
    /// `wide`: how much larger the lens really sees than `ROUND` says.
    pub fn new(rpy: [f64; 3], wide: f64) -> Self {
        let [a, b, c] = rpy.map(f64::cos);
        let [d, e, f] = rpy.map(f64::sin);
        let round = ROUND * wide;
        Self {
            rpy,
            round,
            turned: [
                [b * c, d * e * c - a * f, a * e * c + d * f],
                [b * f, d * e * f + a * c, a * e * f - d * c],
                [-e, d * b, a * b],
            ],
            left: LEFT + rpy[2] - USUAL[2],
            down: DOWN + rpy[1] - USUAL[1],
            bent: (0..ANGLES)
                .map(|i| {
                    let o = angle(i);
                    let bend: f64 = BEND
                        .iter()
                        .enumerate()
                        .map(|(i, k)| k * o.powi(2 * i as i32 + 2))
                        .sum();
                    round * o * (1. + bend)
                })
                .collect(),
        }
    }

    /// `numpy.interp(r, bent(ANGLES), ANGLES)`.
    fn unbent(&self, r: f64) -> f64 {
        let next = self.bent.partition_point(|&bent| bent <= r);
        if next == 0 {
            return angle(0);
        }
        if next == ANGLES {
            return angle(ANGLES - 1);
        }
        let (a, b) = (self.bent[next - 1], self.bent[next]);
        let (x, y) = (angle(next - 1), angle(next));
        x + (y - x) / (b - a) * (r - a)
    }

    /// Directions for which modeld cuts a place of the picture -> the true ones,
    /// ahead, right, down, of length 1.
    pub fn truly(&self, direction: [f64; 3]) -> [f64; 3] {
        let [a, u, v] = self.turned.map(|row| crate::pose::dot(row, direction));
        let (u, v) = (FLAT * u / a, FLAT * v / a);
        let r = u.hypot(v) + 1e-9;
        let (sin, a) = self.unbent(r).sin_cos();
        let (u, v) = (u / r * sin, v / r * sin);
        let q = [
            a + self.left * u - self.down * v,
            u - self.left * a,
            v + self.down * a,
        ];
        let n = crate::pose::norm(q);
        q.map(|x| x / n)
    }
}
