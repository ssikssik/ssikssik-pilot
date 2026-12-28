//! Pixel evidence from the native road image. No stop distance or colour authority.
fn runs(mask: &[bool]) -> impl Iterator<Item = (usize, usize)> + '_ {
    let mut i = 0;
    std::iter::from_fn(move || {
        while i < mask.len() && !mask[i] {
            i += 1;
        }
        let start = i;
        while i < mask.len() && mask[i] {
            i += 1;
        }
        (start < i).then_some((start, i))
    })
}

fn zebra(row: &[bool]) -> Option<f64> {
    let mut group = [(0, 0); 4];
    for (i, pair) in runs(row).enumerate() {
        group.rotate_left(1);
        group[3] = pair;
        if i < 3 || group[0].0 >= 80 || group[3].1 <= 80 {
            continue;
        }
        let period = (group[3].0 - group[0].0) as f64 / 3.;
        if (6. ..=40.).contains(&period)
            && group
                .windows(2)
                .all(|w| ((w[1].0 - w[0].0) as f64 - period).abs() <= 0.2 * period)
            && group.iter().all(|&(left, right)| {
                (0.25 * period..=0.75 * period).contains(&((right - left) as f64))
            })
        {
            return Some(4. * period);
        }
    }
    None
}

fn pixel(rgb: &[u8], row: usize, col: usize) -> (bool, u8) {
    let i = ((row + 350) * 1344 + 352 + col * 4) * 3;
    let (a, b, c) = (rgb[i], rgb[i + 1], rgb[i + 2]);
    let lo = a.min(b).min(c);
    (lo >= 96 && a.max(b).max(c) - lo <= 55, lo)
}

/// Near and far bar rows, visible half-span, zebra row and stripe period.
/// Subsample four horizontal pixels at a time; reject colour glare and multiple bars.
pub fn rows(rgb: &[u8]) -> Option<[f64; 5]> {
    if rgb.len() != 1344 * 760 * 3 {
        return None;
    }
    let mask: [bool; 350] = std::array::from_fn(|y| (72..=88).all(|x| pixel(rgb, y, x).0));
    let stripes = |y| {
        let row: [bool; 161] = std::array::from_fn(|x| pixel(rgb, y, x).0);
        zebra(&row)
    };
    let mut result = None;
    for (index, (top, end)) in runs(&mask).enumerate() {
        if index >= 5 {
            return None;
        }
        if top < 40 || end >= 347 || !(2..=26).contains(&(end - top)) {
            continue;
        }
        let mid = (top + end - 1) / 2;
        let mut span = 0;
        for dx in 0..=64 {
            if ![80 - dx, 80 + dx].into_iter().all(|x| {
                let (white, lo) = pixel(rgb, mid, x);
                white
                    && lo.saturating_sub(pixel(rgb, top - 2, x).1.max(pixel(rgb, end + 1, x).1))
                        >= 30
            }) {
                break;
            }
            span = 4 * dx;
        }
        if span < 44 {
            continue;
        }
        for row in ((top.saturating_sub(80).max(1) + 1)..=top - 4)
            .rev()
            .step_by(2)
        {
            let Some(pitch) = stripes(row) else {
                continue;
            };
            if stripes(row - 1) != Some(pitch) {
                continue;
            }
            if result.is_some() {
                return None;
            }
            result = Some([
                (end + 349) as f64,
                (top + 350) as f64,
                span as f64,
                (row + 350) as f64,
                pitch,
            ]);
            break;
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    fn image(bar: bool, zebra: bool) -> Vec<u8> {
        let mut data = vec![52; 1344 * 760 * 3];
        if bar {
            for y in 463..466 {
                data[(1344 * y + 390) * 3..(1344 * y + 954) * 3].fill(191);
            }
        }
        if zebra {
            for y in 444..454 {
                for x in (417..966).step_by(60) {
                    data[(1344 * y + x) * 3..(1344 * y + x + 30) * 3].fill(181);
                }
            }
        }
        data
    }

    #[test]
    fn a_bar_and_zebra_must_be_separate_and_span_the_road() {
        assert_eq!(
            rows(&image(true, true)),
            Some([465., 463., 256., 453., 60.])
        );
        assert_eq!(rows(&image(false, true)), None);
        assert_eq!(rows(&image(true, false)), None);
        assert_eq!(rows(&image(false, false)), None);
        assert_eq!(rows(&[0; 24]), None);
        let mut yellow = image(true, true);
        for x in yellow.iter_mut().skip(2).step_by(3) {
            *x = 0;
        }
        assert_eq!(rows(&yellow), None);
    }

    #[test]
    fn only_prepare_receives_evidence_and_truncated_groups_have_no_authority() {
        let mut o = serde_json::json!({"frame_id":4,"session":"run","timestamp_eof":123,"tracks":[],
                                      "paint":[465,463,256,453,60]});
        assert_eq!(crate::transport::prepare(&o).unwrap()["paint"], o["paint"]);
        assert!(crate::transport::start(&o).unwrap().get("paint").is_none());
        o["tracks"] = serde_json::json!(vec![serde_json::json!({}); 21]);
        assert!(crate::transport::prepare(&o)
            .unwrap()
            .get("paint")
            .is_none());
    }
}
