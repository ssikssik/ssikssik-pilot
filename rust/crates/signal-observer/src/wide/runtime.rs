//! Wide camera and vehicle speed acquisition. Any missing, late or mismatched
//! input ends the continuation; the road camera result is never changed.
use super::{still_above, to_road, Handover, SpeedGate, CROP, SCALED};
use crate::{
    pixels::Rgb,
    process::Process,
    runtime::{monotonic_ns, Error},
    worker,
};
use openpilot_cereal::log_capnp::event;
use openpilot_messaging::{runtime::SubMaster, state::Options};
use openpilot_msgq::{VisionClient, VisionStream};
use openpilot_opencv_runtime as cv;
use serde_json::{json, Value};
use std::time::Duration;

const SPEED_AGE: f64 = 0.5;
/// Both cameras expose together; one frame of difference is still usable.
const FRAME_DIFFERENCE_NS: u64 = 75_000_000;

#[derive(Default)]
pub struct Runtime {
    gate: SpeedGate,
    subscriber: Option<SubMaster>,
    client: Option<VisionClient>,
    process: Process,
    handover: Handover,
    session: String,
    retry: f64,
    /// Lights from the last wide frame, for the next road publication only.
    pending: Option<(u64, Vec<Value>)>,
}
fn now() -> f64 {
    monotonic_ns() as f64 / 1e9
}
impl Runtime {
    fn reset(&mut self) {
        self.process = Process::default();
        self.handover = Handover::default();
        self.pending = None;
    }
    /// Follows a road camera connection. Connecting can wait for the camera
    /// server, so it never happens between road frames.
    pub fn connect(&mut self) -> Result<(), Error> {
        self.reset();
        if self.client.is_none() {
            self.client = Some(VisionClient::new("camerad", VisionStream::WideRoad, true)?);
        }
        self.client
            .as_mut()
            .ok_or("wide client absent")?
            .connect()?;
        Ok(())
    }
    /// Lights to add to the start guard's observation of this road frame. They
    /// come from the wide frame read after the previous road publication.
    pub fn take(&mut self, session: &str, tracks: &Value) -> Vec<Value> {
        match self.pending.take() {
            Some((eof, lights))
                if self.session == session && worker::result_fresh(eof, monotonic_ns()) =>
            {
                still_above(lights, tracks)
            }
            _ => Vec::new(),
        }
    }
    /// Runs after the road result is published, so it cannot delay that result.
    pub fn update(
        &mut self,
        enabled: bool,
        session: &str,
        road_eof: u64,
        tracks: &Value,
        event: &mut impl FnMut(&str, Value) -> Result<(), Error>,
    ) {
        if !enabled || now() < self.retry {
            self.reset();
            return;
        }
        if let Err(error) = self.update_inner(session, road_eof, tracks) {
            // Keep both readers; each new one takes a shared queue slot.
            self.reset();
            self.retry = now() + 1.;
            let _ = event("signalWideFailed", json!({"error":error.to_string()}));
        }
    }
    fn update_inner(&mut self, session: &str, road_eof: u64, tracks: &Value) -> Result<(), Error> {
        self.pending = None;
        if self.session != session {
            self.reset();
            self.session = session.into();
        }
        let speed = self.speed()?;
        let road = tracks.as_array().ok_or("road tracks must be an array")?;
        if !self.gate.update(speed) || !self.handover.needed(road) {
            self.reset();
            return Ok(());
        }
        let Some((eof, image)) = self.image(road_eof)? else {
            return Ok(());
        };
        let result = self.process.process(&image, eof as f64 / 1e9, true)?;
        let mut wide = result["tracks"].as_array().cloned().unwrap_or_default();
        for track in &mut wide {
            let bounds = serde_json::from_value(track["box"].clone())?;
            track["box"] = json!(to_road(bounds));
        }
        let lights = self.handover.update(eof as f64 / 1e9, road, &wide);
        self.pending = Some((eof, lights));
        Ok(())
    }
    fn speed(&mut self) -> Result<Option<f64>, Error> {
        if self.subscriber.is_none() {
            self.subscriber = Some(SubMaster::for_runtime(&["carState"], Options::default())?);
        }
        let sub = self.subscriber.as_mut().ok_or("wide subscriber absent")?;
        sub.update(Duration::ZERO)?;
        let topic = sub.state.topic("carState")?;
        let age = now() - topic.log_mono_time as f64 / 1e9;
        if !topic.seen || !topic.valid || !(0. ..=SPEED_AGE).contains(&age) {
            return Ok(None);
        }
        match topic.event()?.which()? {
            event::CarState(car) => Ok(Some(f64::from(car?.get_v_ego()))),
            _ => Err("wide topic variant mismatch".into()),
        }
    }
    fn image(&mut self, road_eof: u64) -> Result<Option<(u64, Rgb)>, Error> {
        let Some(client) = self.client.as_mut().filter(|c| c.is_connected()) else {
            return Err("wide camera is not connected".into());
        };
        let Some(frame) = client.receive(Duration::ZERO)? else {
            return Ok(None);
        };
        let meta = *frame.metadata();
        if meta.timestamp_eof.abs_diff(road_eof) > FRAME_DIFFERENCE_NS
            || !worker::result_fresh(meta.timestamp_eof, monotonic_ns())
        {
            return Ok(None);
        }
        let (width, height) = (meta.width.try_into()?, meta.height.try_into()?);
        if !worker::RoadView::from_size(width, height).allows_assist() {
            return Err("unsupported wide camera size".into());
        }
        let mut bytes = vec![0; meta.len];
        frame.copy_into(&mut bytes)?;
        if frame.descriptor()?.buffer_frame_id != u64::from(meta.frame_id) {
            return Ok(None);
        }
        let full = worker::copy_nv12_rgb(&bytes, width, height, meta.stride, meta.uv_offset)?;
        Ok(Some((meta.timestamp_eof, upper(&full)?)))
    }
}
/// Enlarge the upper wide view so that the detector sees a light at a size
/// between the two cameras, in an image of the size it is tuned for.
fn upper(full: &Rgb) -> Result<Rgb, Error> {
    let part = full.crop(CROP).ok_or("wide crop is empty")?;
    let scaled = cv::resize_linear(part.view()?, cv::Dimensions::new(SCALED.0, SCALED.1)?)?;
    let mut data = scaled.into_data();
    data.resize(full.width as usize * full.height as usize * 3, 0);
    Ok(Rgb {
        width: full.width,
        height: full.height,
        data,
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn a_wide_pixel_lands_where_the_geometry_says() {
        cv::initialize(1).unwrap();
        let mut full = Rgb {
            width: 1344,
            height: 760,
            data: vec![0; 1344 * 760 * 3],
        };
        for y in 195..205 {
            for x in 695..705 {
                full.data[(y * 1344 + x) * 3..][..3].fill(255);
            }
        }
        let image = upper(&full).unwrap();
        let (mut sx, mut sy, mut n) = (0., 0., 0.);
        for (i, p) in image.data.chunks_exact(3).enumerate() {
            if p[0] > 128 {
                sx += (i % 1344) as f64 + 0.5;
                sy += (i / 1344) as f64 + 0.5;
                n += 1.;
            }
        }
        let b = to_road([sx / n, sy / n, sx / n, sy / n]);
        assert!((b[0] - (672. + 28. * 1141.5 / 425.25)).abs() < 2.);
        assert!((b[1] - (380. - 180. * 1141.5 / 425.25)).abs() < 2.);
    }
}
