//! The OBD side column (`ObdBleDongle` -> `obdData`) of
//! `mici/onroad/hud_renderer.py`: battery and tire readings along the right
//! edge, above the navigation and Jetson badges.
use super::py_round;
use crate::onroad::hud::style::{self, Anchor, Text};
use crate::paint::color;
use openpilot_ui_framework::{
    draw::Draw,
    geometry::Rect,
    text::Font,
    text_layout::{self, float},
    Error,
};

/// `tiresMonoTime` older than this shows no tire rows.
pub(crate) const TIRE_STALE_NS: i128 = 30_000_000_000;
/// Below this the column shows that tire in red.
pub(crate) const TIRE_LOW_PSI: f64 = 31.;
pub(crate) const TIRE_NAMES: [&str; 4] = ["FL", "FR", "RL", "RR"];
/// What-is-this labels after entering the driving screen or tapping it.
pub(crate) const SIDE_LABEL_SEC: f64 = 5.;
/// Battery rows light green; power and the BMS limit orange while charging.
pub(crate) const BATT_RGB: (u8, u8, u8) = (200, 255, 215);
pub(crate) const CHARGE_RGB: (u8, u8, u8) = (255, 160, 60);
const RED: u32 = color(255, 70, 70, 255);
const WHITE: u32 = color(255, 255, 255, 255);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Kind {
    Volt,
    Power,
    Limit,
    BattTemp,
    Psi,
    Low,
    TireTemp,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Row {
    pub value: String,
    pub unit: String,
    pub label: &'static str,
    pub kind: Kind,
    /// The battery group's colour; none for the fixed tire colours.
    pub rgb: Option<(u8, u8, u8)>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Tire {
    pub pressure_psi: f64,
    pub temperature_c: f64,
}

/// The pack/BMS readings; NaN unless an EV profile is publishing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Battery {
    pub temperature: f64,
    pub voltage: f64,
    pub power: f64,
    pub limit_out: f64,
    pub limit_in: f64,
}

impl Battery {
    pub const NONE: Self = Self {
        temperature: f64::NAN,
        voltage: f64::NAN,
        power: f64::NAN,
        limit_out: f64::NAN,
        limit_in: f64::NAN,
    };
}

fn row(
    value: String,
    unit: &str,
    label: &'static str,
    kind: Kind,
    rgb: Option<(u8, u8, u8)>,
) -> Row {
    Row {
        value,
        unit: unit.into(),
        label,
        kind,
        rgb,
    }
}

/// `obd_side_layout`: the usual 30 px rows unless the bottom badges would
/// cover the last reading. (first row centre, pitch, font size).
pub(crate) fn layout(height: f64, badge_height: f64, count: usize) -> (f64, f64, f64) {
    let pitch = 30f64.min((height - badge_height - 57.) / count as f64);
    (57. + pitch / 2., pitch, 23f64.min(pitch.trunc() - 2.))
}

/// `obd_side_rows`, top to bottom: battery group (pack voltage, power, BMS
/// limit, battery temperature), then tire pressure and temperature. A row
/// without a value is left out. `tires_mono_ns` and `now_ns` are both
/// CLOCK_MONOTONIC.
pub(crate) fn rows(tires: &[Tire], tires_mono_ns: u64, now_ns: i128, battery: Battery) -> Vec<Row> {
    let age = now_ns - i128::from(tires_mono_ns);
    let fresh = tires.len() == 4 && tires_mono_ns > 0 && (0..=TIRE_STALE_NS).contains(&age);
    let psi: Vec<(f64, &str)> = tires
        .iter()
        .zip(TIRE_NAMES)
        .filter(|(tire, _)| fresh && tire.pressure_psi.is_finite())
        .map(|(tire, name)| (tire.pressure_psi, name))
        .collect();
    let temperatures: Vec<f64> = tires
        .iter()
        .filter(|tire| fresh && tire.temperature_c.is_finite())
        .map(|tire| tire.temperature_c)
        .collect();
    // min() over (psi, name) tuples.
    let lowest = psi
        .iter()
        .copied()
        .reduce(|a, b| if (b.0, b.1) < (a.0, a.1) { b } else { a });
    let mut rows = Vec::new();
    let Battery {
        temperature,
        voltage,
        power,
        limit_out,
        limit_in,
    } = battery;
    if voltage.is_finite() && voltage > 0. {
        rows.push(row(
            py_round(voltage),
            "V",
            "pack voltage",
            Kind::Volt,
            Some(BATT_RGB),
        ));
    }
    // The same test as the "-5" the power row shows.
    let regen = power.is_finite() && power.round_ties_even() < 0.;
    let flow = if regen { CHARGE_RGB } else { BATT_RGB };
    if power.is_finite() {
        rows.push(row(py_round(power), "kW", "power", Kind::Power, Some(flow)));
    }
    let limit = if regen { limit_in } else { limit_out };
    if limit.is_finite() && limit > 0. {
        rows.push(row(
            format!("{}{}", if regen { "-" } else { "" }, py_round(limit)),
            "max",
            if regen { "max charge" } else { "max discharge" },
            Kind::Limit,
            Some(flow),
        ));
    }
    if temperature.is_finite() {
        rows.push(row(
            py_round(temperature),
            "°C",
            "battery temperature",
            Kind::BattTemp,
            Some(BATT_RGB),
        ));
    }
    match lowest {
        // The position in the unit slot: "29.8RR".
        Some((value, name)) if value < TIRE_LOW_PSI => {
            rows.push(row(
                format!("{value:.1}"),
                name,
                "tire pressure",
                Kind::Low,
                None,
            ));
        }
        _ if !psi.is_empty() => {
            let average = psi.iter().map(|(value, _)| value).sum::<f64>() / psi.len() as f64;
            rows.push(row(
                format!("{average:.1}"),
                "psi",
                "tire pressure",
                Kind::Psi,
                None,
            ));
        }
        _ => {}
    }
    if !temperatures.is_empty() {
        let average = temperatures.iter().sum::<f64>() / temperatures.len() as f64;
        rows.push(row(
            py_round(average),
            "°C",
            "tire temperature",
            Kind::TireTemp,
            None,
        ));
    }
    rows
}

fn tint(row: &Row, alpha: u8) -> u32 {
    match (row.rgb, row.kind) {
        (Some((r, g, b)), _) => color(r, g, b, alpha),
        (None, Kind::Low) => RED,
        (None, _) => WHITE,
    }
}

/// `draw_obd_tires_side` once the rows are known.
pub(crate) fn draw_rows(
    draw: &mut dyn Draw,
    rect: Rect,
    badge_height: f64,
    rows: &[Row],
    labels: bool,
) -> Result<(), Error> {
    if rows.is_empty() {
        return Ok(());
    }
    let (first, pitch, font_size) = layout(f64::from(rect.height), badge_height, rows.len());
    let first = first + f64::from(rect.y);
    let font = Font::Display;
    let right = f64::from(rect.x) + f64::from(rect.width) - 2.;
    let mut lefts = Vec::with_capacity(rows.len());
    for (i, row) in rows.iter().enumerate() {
        // The BMS limit: smaller and translucent, a side value under power.
        let side = row.kind == Kind::Limit;
        let size = if side {
            (font_size * 16. / 23.).round_ties_even()
        } else {
            font_size
        };
        let value_color = tint(row, if side { 140 } else { 255 });
        let value_size = text_layout::measure(draw, font, &row.value, size, 0.);
        let unit_size = text_layout::measure(draw, font, &row.unit, 8., 0.);
        let top = first + pitch * i as f64 - f64::from(value_size.y) / 2.;
        // KaiGenGothicKR ascent / (ascent + descent): units sit on the baseline.
        let baseline = top + f64::from(value_size.y) * 0.88;
        let value_right = right - f64::from(unit_size.x) - 1.;
        lefts.push(value_right - f64::from(value_size.x));
        style::text(
            draw,
            Text {
                value: &row.value,
                position: [value_right, top],
                size,
                font,
                color: value_color,
                anchor: Anchor::RightTop,
                border: 1.,
                shadow: 2.,
                y_offset: 0.,
            },
        )?;
        style::text(
            draw,
            Text {
                value: &row.unit,
                position: [right, baseline - f64::from(unit_size.y) * 0.88],
                size: 8.,
                font,
                color: if row.kind == Kind::Low {
                    RED
                } else {
                    color(170, 170, 170, if side { 140 } else { 235 })
                },
                anchor: Anchor::RightTop,
                border: 0.,
                shadow: 1.,
                y_offset: 0.,
            },
        )?;
    }
    if labels {
        let label_right = lefts.iter().copied().fold(f64::INFINITY, f64::min) - 8.;
        let label_width = rows
            .iter()
            .map(|row| f64::from(text_layout::measure(draw, font, row.label, font_size, 0.).x))
            .fold(f64::NEG_INFINITY, f64::max);
        draw.rounded_segments(
            Rect {
                x: float(label_right - label_width - 8.),
                y: float(first - pitch / 2.),
                width: float(label_width + 14.),
                height: float(pitch * rows.len() as f64),
            },
            0.15,
            8,
            color(0, 0, 0, 170),
            false,
        )?;
        for (i, row) in rows.iter().enumerate() {
            style::text(
                draw,
                Text {
                    value: row.label,
                    position: [label_right, first + pitch * i as f64],
                    size: font_size,
                    font,
                    color: tint(row, 255),
                    anchor: Anchor::RightCenter,
                    border: 1.,
                    shadow: 2.,
                    y_offset: 0.,
                },
            )?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const NOW: i128 = 100_000_000_000;

    fn tires(psi: [f64; 4], temp: [f64; 4]) -> Vec<Tire> {
        psi.into_iter()
            .zip(temp)
            .map(|(pressure_psi, temperature_c)| Tire {
                pressure_psi,
                temperature_c,
            })
            .collect()
    }

    fn values(rows: &[Row]) -> Vec<(String, String, Kind)> {
        rows.iter()
            .map(|row| (row.value.clone(), row.unit.clone(), row.kind))
            .collect()
    }

    fn owned(rows: &[(&str, &str, Kind)]) -> Vec<(String, String, Kind)> {
        rows.iter()
            .map(|(value, unit, kind)| ((*value).into(), (*unit).into(), *kind))
            .collect()
    }

    #[test]
    fn ev_rows_follow_the_owner_order() {
        let battery = Battery {
            temperature: 27.5,
            voltage: 693.6,
            power: 42.4,
            limit_out: 277.2,
            limit_in: 147.,
        };
        let rows = rows(
            &tires([36., 36.5, 37., 37.4], [20., 21., 22., 23.]),
            NOW as u64,
            NOW,
            battery,
        );
        assert_eq!(
            values(&rows),
            owned(&[
                ("694", "V", Kind::Volt),
                ("42", "kW", Kind::Power),
                ("277", "max", Kind::Limit),
                // round(27.5) is 28: ties to even.
                ("28", "°C", Kind::BattTemp),
                ("36.7", "psi", Kind::Psi),
                ("22", "°C", Kind::TireTemp),
            ])
        );
        assert!(rows[..4].iter().all(|row| row.rgb == Some(BATT_RGB)));
        assert_eq!(rows[2].label, "max discharge");
        assert!(rows[4..].iter().all(|row| row.rgb.is_none()));
    }

    #[test]
    fn regen_shows_the_charge_limit_with_a_minus_in_orange() {
        let battery = Battery {
            power: -5.2,
            limit_out: 277.,
            limit_in: 147.4,
            ..Battery::NONE
        };
        let rows = rows(&[], 0, NOW, battery);
        assert_eq!(
            values(&rows),
            owned(&[("-5", "kW", Kind::Power), ("-147", "max", Kind::Limit)])
        );
        assert!(rows.iter().all(|row| row.rgb == Some(CHARGE_RGB)));
        assert_eq!(rows[1].label, "max charge");
        // round(-0.4) is 0: not regen, and never "-0".
        let rows = super::rows(
            &[],
            0,
            NOW,
            Battery {
                power: -0.4,
                ..Battery::NONE
            },
        );
        assert_eq!(values(&rows), owned(&[("0", "kW", Kind::Power)]));
        assert_eq!(rows[0].rgb, Some(BATT_RGB));
    }

    #[test]
    fn a_low_tire_replaces_the_average() {
        // An average hides one low tire: 30 + 40 x 3 = 37.5.
        let rows = rows(
            &tires([40., 40., 40., 29.84], [f64::NAN; 4]),
            NOW as u64,
            NOW,
            Battery::NONE,
        );
        assert_eq!(values(&rows), owned(&[("29.8", "RR", Kind::Low)]));
        // Equal pressures pick the first name in order.
        let rows = super::rows(
            &tires([30., 40., 30., 40.], [f64::NAN; 4]),
            NOW as u64,
            NOW,
            Battery::NONE,
        );
        assert_eq!(values(&rows), owned(&[("30.0", "FL", Kind::Low)]));
        let rows = super::rows(
            &tires([f64::NAN, 32., 33., f64::NAN], [10., f64::NAN, 11., 12.]),
            NOW as u64,
            NOW,
            Battery::NONE,
        );
        assert_eq!(
            values(&rows),
            owned(&[("32.5", "psi", Kind::Psi), ("11", "°C", Kind::TireTemp)])
        );
    }

    #[test]
    fn stale_or_missing_tires_show_no_rows() {
        let four = tires([35.; 4], [20.; 4]);
        let stale = NOW as u64 - TIRE_STALE_NS as u64 - 1;
        assert!(rows(&four, stale, NOW, Battery::NONE).is_empty());
        assert_eq!(rows(&four, stale + 1, NOW, Battery::NONE).len(), 2);
        assert!(rows(&four, 0, NOW, Battery::NONE).is_empty());
        assert!(rows(&four, NOW as u64 + 1, NOW, Battery::NONE).is_empty());
        assert!(rows(&four[..3], NOW as u64, NOW, Battery::NONE).is_empty());
        assert!(rows(&[], 0, NOW, Battery::NONE).is_empty());
        // Non-positive limits and voltage are not readings.
        let battery = Battery {
            voltage: 0.,
            power: 3.,
            limit_out: 0.,
            ..Battery::NONE
        };
        assert_eq!(
            values(&rows(&[], 0, NOW, battery)),
            owned(&[("3", "kW", Kind::Power)])
        );
    }

    #[test]
    fn rows_shrink_only_when_the_badges_would_cover_them() {
        assert_eq!(layout(240., 0., 6), (72., 30., 23.));
        // 240 - 60 - 57 = 123 over 6 rows: 20.5 px, font 18.
        assert_eq!(layout(240., 60., 6), (57. + 10.25, 20.5, 18.));
        // Lane position visible: the compact warning reserves 240 - 142 + 4.
        let (_, pitch, font) = layout(240., 102., 7);
        assert!((pitch - 81. / 7.).abs() < 1e-12);
        assert_eq!(font, 9.);
    }
}
