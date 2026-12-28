//! A saturated night core gives an inferred housing. At a stationary stop,
//! changing the lit lens may change both its size and its tracker identity.
use super::Track;

#[derive(Debug)]
pub(super) struct Change {
    id: i64,
    bounds: [f64; 4],
    lower: Vec<(i64, [f64; 4])>,
    since: f64,
    last_core: f64,
    last_red: f64,
    mixed_at: f64,
    count: u32,
    green: Option<(i64, [f64; 4])>,
    pub(super) green_since: f64,
    votes: u32,
}

impl Change {
    pub(super) fn confirmed(&self, ts: f64) -> bool {
        self.votes >= 10 && ts - self.green_since >= 1. - 1e-9
    }
    pub(super) fn step(
        old: Option<Self>,
        tracks: &[Track],
        ts: f64,
        model_go: bool,
    ) -> Option<Self> {
        let mut main = None;
        let mut green = None;
        let mut lower = Vec::new();
        for (index, t) in tracks.iter().enumerate() {
            let id = t.id?;
            if t.wide || id < 0 || tracks[..index].iter().any(|a| a.id == Some(id)) {
                return None;
            }
            match t.raw.as_str() {
                "green" if green.is_none() => green = Some(t),
                "green" => return None,
                "red" if t.core || old.as_ref().is_some_and(|a| a.id == id) => {
                    if main.replace(t).is_some() {
                        return None;
                    }
                }
                "red" if t.template && lower.len() < 2 => lower.push((id, t.bounds)),
                "red" => return None,
                _ => (),
            }
        }
        let direct = main.filter(|t| t.core);
        let b = direct
            .map(|t| t.bounds)
            .or_else(|| old.as_ref().map(|a| a.bounds))?;
        let (w, h) = (b[2] - b[0], b[3] - b[1]);
        if !(36. ..=88.).contains(&w)
            || w != 2. * h
            || !(0.45..=0.55).contains(&((b[0] + b[2]) / 2688.))
            || (b[1] + b[3]) / 1520. > 0.45
        {
            return None;
        }
        // Only unchanged, much lower, template-only matches present throughout
        // red confirmation may coexist. They are never removed from the guard.
        if lower
            .iter()
            .any(|(_, a)| a[2] - a[0] > 0.5 * w || a[3] - a[1] > 0.5 * h || a[1] < b[3] + 3. * h)
        {
            return None;
        }
        lower.sort_by_key(|a| a.0);
        if let Some(red) = direct {
            let id = red.id?;
            if old
                .as_ref()
                .is_none_or(|a| a.id != id || a.bounds != b || a.lower != lower || a.votes > 0)
            {
                return Some(Self {
                    id,
                    bounds: b,
                    lower,
                    since: ts,
                    last_core: ts,
                    last_red: ts,
                    mixed_at: if green.is_some() {
                        ts
                    } else {
                        f64::NEG_INFINITY
                    },
                    count: 1,
                    green: None,
                    green_since: f64::INFINITY,
                    votes: 0,
                });
            }
        }
        let mut a = old?;
        if a.lower != lower {
            return None;
        }
        if let Some(red) = main {
            if red.core {
                a.last_core = ts;
                a.count += 1;
            } else if !red.template || red.bounds != b || ts - a.last_core > 3.5 || a.votes > 0 {
                return None;
            }
            // A concurrent arrow is never evidence for a green transition.
            if green.is_some() {
                a.mixed_at = ts;
            }
            a.last_red = ts;
            return Some(a);
        }
        if a.last_red - a.mixed_at < 0.5
            || a.count < 10
            || a.last_core - a.since < 1. - 1e-9
            || a.votes == 0 && ts - a.last_red > 0.35
        {
            return None;
        }
        let Some(green) = green else {
            return (a.votes == 0).then_some(a);
        };
        let g = green.bounds;
        let (gw, gh) = (g[2] - g[0], g[3] - g[1]);
        // The lit green core must be at the right lens of the fixed red box.
        if !green.core
            || green.id? == a.id
            || !(20. ..=w).contains(&gw)
            || gw != 2. * gh
            || g[0] < b[0]
            || g[2] > b[2]
            || g[1] < b[1]
            || g[3] > b[3]
            || (g[2] - 0.125 * gw - (b[2] - 0.125 * w)).abs() > 0.125 * w
            || (g[1] + g[3] - b[1] - b[3]).abs() > 0.35 * h
        {
            return None;
        }
        let key = (green.id?, g);
        if a.votes == 0 {
            a.green = Some(key);
        }
        if a.green != Some(key) {
            return None;
        }
        a.votes += 1;
        a.green_since = if model_go {
            a.green_since.min(ts)
        } else {
            f64::INFINITY
        };
        Some(a)
    }
}

#[cfg(test)]
mod tests {
    use super::super::{Guard, Input};
    use serde_json::json;
    #[test]
    fn night_change_requires_continuous_model_support_and_a_fixed_lens() {
        for fault in [
            "none",
            "model",
            "turn",
            "new_red",
            "green_jump",
            "wide",
            "red",
            "weak",
            "arrow",
            "restart",
            "duplicate",
            "late",
            "gap",
            "other_green",
        ] {
            let mut guard = Guard::default();
            let mut released = vec![];
            for i in 0..42 {
                let red = json!({"id":1,"raw":"red","box":[650,270,694,292],"night":"core"});
                let low = json!({"id":2,"raw":"red","box":[660,380,680,390],"night":"template"});
                let green = json!({"id":3,"raw":"green","box":[666,276,690,288],"night":"core"});
                let arrow = json!({"id":8,"raw":"green","box":[654,276,678,288],"night":"core"});
                let mut tracks = if i < 20 {
                    vec![red.clone(), low, arrow.clone()]
                } else if i < 30 {
                    vec![red.clone(), low]
                } else {
                    vec![green, low]
                };
                if (20..30).contains(&i) {
                    tracks[0]["night"] = json!("template");
                }
                if i >= 30 {
                    match fault {
                        "new_red"=>tracks[1]["id"]=json!(7),
                        "wide"=>tracks.push(json!({"id":5,"raw":"red","box":[600,-50,640,-30],"wide":true,"timestamp":i as f64*0.1})),
                        "red" if i==38=>tracks.push(red),
                        "other_green"=>tracks.push(arrow),
                        "green_jump" if i==38=>tracks[0]["box"]=json!([665,276,689,288]),
                        "weak"=>tracks[0]["night"]=json!(null),
                        "duplicate"=>tracks[0]["id"]=json!(2),
                        "arrow"=>tracks[0]=arrow,
                        _=>()
                    }
                }
                let ts = i as f64 * 0.1 + if i >= 30 && fault == "gap" { 0.5 } else { 0. };
                let session = if fault == "restart" && i >= 30 {
                    "new"
                } else {
                    "s"
                };
                let input = Input {
                    now: ts
                        + if fault == "late" && i >= 30 {
                            0.45
                        } else {
                            0.1
                        },
                    observation: Some(
                        json!({"timestamp":ts,"frame_id":i,"session":session,"tracks":tracks}),
                    ),
                    enabled: true,
                    valid: true,
                    drive: true,
                    gas: false,
                    speed: 0.,
                    departure: true,
                };
                let result = guard
                    .update_with_model(&input, fault != "model" && !(fault == "turn" && i == 38));
                if result.released {
                    assert_eq!(result.reason, "night_transition");
                    released.push(i);
                }
                if i >= 2 && (fault != "none" || i < 40) {
                    assert!(result.hold, "{fault} {i}");
                }
            }
            if fault == "none" {
                assert_eq!(released, [40]);
            } else {
                assert!(released.is_empty(), "{fault}");
            }
        }
    }
}
