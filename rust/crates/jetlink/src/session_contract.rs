//! One immutable graph/wire contract per connected session.
use crate::{contract, model_spec::ModelSpec, wire::Version, Error};
use serde_json::Value;
#[derive(Clone, Debug)]
pub struct SessionContract {
    pub spec: ModelSpec,
    pub version: Version,
    raw: Value,
    packed: usize,
    pub(crate) noo_v8: bool,
}
impl SessionContract {
    /// Version of the Parallax policy of this session. V3 runs it on the comma, V2 in the signed package.
    pub fn parallax_head(&self) -> &'static str {
        match self.version {
            crate::wire::Version::V2 => crate::parallax::SIGNED_HEAD,
            crate::wire::Version::V3 => crate::parallax::HEAD,
        }
    }
    pub fn native_default() -> &'static Self {
        static NATIVE: std::sync::LazyLock<SessionContract> = std::sync::LazyLock::new(|| {
            SessionContract::native_legacy().expect("embedded native contract validated")
        });
        &NATIVE
    }
    pub fn native_legacy() -> Result<Self, Error> {
        Self::parse(contract::contract()?, Version::V2)
    }
    pub fn parse(raw: Value, version: Version) -> Result<Self, Error> {
        let spec = ModelSpec::parse(&serde_json::to_vec(&raw)?)?;
        // The native contract keeps its historic v2 layout. Approved Orin
        // navigation models and Parallax use their local scalar+extension layout.
        let packed = if version == Version::V2 && raw == contract::contract()? {
            contract::PACKED_FLOATS
        } else {
            spec.local_packed_count(version)?
        };
        Ok(Self {
            spec,
            version,
            raw,
            packed,
            noo_v8: false,
        })
    }
    pub(crate) fn with_noo_v8(mut self) -> Result<Self, Error> {
        if self.version != Version::V2 || !self.spec.is_parallax() {
            return Err(Error::Contract("NOO v8 requires the signed v2 host graph"));
        }
        self.noo_v8 = true;
        self.packed = crate::noo_v8::PACKED;
        Ok(self)
    }
    pub(crate) fn with_orin_noo_v8(mut self, graph: &str) -> Result<Self, Error> {
        if self.version != Version::V3
            || !self.spec.is_parallax()
            || graph != crate::parallax::PARALLAX_SHA
            || self.spec.sha256 != graph
        {
            return Err(Error::Contract(
                "NOO v8 requires the matching V3 Orin graph",
            ));
        }
        self.noo_v8 = true;
        self.packed = crate::noo_v8::PACKED;
        Ok(self)
    }
    pub(crate) fn navigation_model(&self) -> bool {
        self.spec.navigation() || self.noo_v8
    }
    pub fn orin_noo_v8(&self) -> bool {
        self.version == Version::V3 && self.noo_v8
    }
    pub fn raw(&self) -> &Value {
        &self.raw
    }
    /// The wide picture follows the existing motion and optional map only on local V3 IPC.
    pub(crate) fn wide_words(&self) -> usize {
        if self.version == Version::V3 && self.spec.is_parallax() {
            crate::parallax::WIDE_WORDS
        } else {
            0
        }
    }
    pub fn packed_count(&self) -> usize {
        self.packed + self.wide_words()
    }
    pub fn wire_packed_count(&self) -> Result<usize, Error> {
        if self.orin_noo_v8() {
            Ok(crate::noo_v8::V3_CONTROLS)
        } else if self.noo_v8 {
            // The optional image follows the scalar block as bytes.
            Ok(crate::noo_v8::PIXELS)
        } else if self.version == Version::V2 && self.raw == contract::contract()? {
            Ok(contract::PACKED_FLOATS)
        } else {
            self.spec.wire_packed_count(self.version)
        }
    }
    pub fn local_output_count(&self) -> Result<usize, Error> {
        self.spec.local_output_count()
    }
    pub fn check_input(&self, warped: &[u8], packed: &[f32]) -> Result<(), Error> {
        if warped.len() != contract::WARPED_BYTES
            || packed.len() != self.packed_count()
            || !packed.iter().all(|v| v.is_finite())
        {
            return Err(Error::Contract("session input shape/finite"));
        }
        Ok(())
    }
    pub fn check_output(&self, output: &[f32]) -> Result<(), Error> {
        if output.len() != self.local_output_count()? || !output.iter().all(|v| v.is_finite()) {
            return Err(Error::Contract("session output shape/finite"));
        }
        Ok(())
    }
    pub fn check_full_output(&self, output: &[f32]) -> Result<(), Error> {
        if output.len() != self.spec.output_count()? || !output.iter().all(|v| v.is_finite()) {
            return Err(Error::Contract("session output shape/finite"));
        }
        Ok(())
    }
}
