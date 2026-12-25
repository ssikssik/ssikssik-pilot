//! Minimal safe `ZIP_STORED` + NumPy `.npy` v1.0/v2.0 parser with SHA-256 verification.
use sha2::{Digest, Sha256};
use std::collections::HashMap;

const EOCD_SIG: u32 = 0x0605_4b50;
const CD_SIG: u32 = 0x0201_4b50;
const LOCAL_SIG: u32 = 0x0403_4b50;
const NPY_MAGIC: &[u8; 6] = b"\x93NUMPY";

#[derive(Debug)]
pub enum NpyData {
    F32(Vec<f32>),
    F64(Vec<f64>),
    I32(Vec<i32>),
    U8(Vec<u8>),
}

#[derive(Debug)]
pub struct NpyArray {
    pub shape: Vec<usize>,
    pub data: NpyData,
}

fn u16_le(bytes: &[u8], off: usize) -> Result<u16, String> {
    let slice = bytes
        .get(off..off + 2)
        .ok_or_else(|| "truncated archive".to_owned())?;
    Ok(u16::from_le_bytes([slice[0], slice[1]]))
}

fn u32_le(bytes: &[u8], off: usize) -> Result<u32, String> {
    let slice = bytes
        .get(off..off + 4)
        .ok_or_else(|| "truncated archive".to_owned())?;
    Ok(u32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]))
}

fn find_eocd(bytes: &[u8]) -> Result<usize, String> {
    if bytes.len() < 22 {
        return Err("NPZ archive too small".to_owned());
    }
    let min_off = bytes.len().saturating_sub(22 + 65_535);
    for off in (min_off..=bytes.len() - 22).rev() {
        if u32_le(bytes, off)? == EOCD_SIG {
            let comment_len = usize::from(u16_le(bytes, off + 20)?);
            if off + 22 + comment_len == bytes.len() {
                return Ok(off);
            }
        }
    }
    Err("NPZ end-of-central-directory missing".to_owned())
}

fn extract_quoted<'a>(header: &'a str, key: &str) -> Result<&'a str, String> {
    let needle_sq = format!("'{key}'");
    let needle_dq = format!("\"{key}\"");
    let start = header
        .find(&needle_sq)
        .or_else(|| header.find(&needle_dq))
        .ok_or_else(|| format!("missing NPY header key {key}"))?;
    let after_key = &header[start + needle_sq.len()..];
    let colon = after_key
        .find(':')
        .ok_or_else(|| format!("malformed NPY header key {key}"))?;
    let rest = after_key[colon + 1..].trim_start();
    let quote = rest
        .as_bytes()
        .first()
        .copied()
        .filter(|&b| b == b'\'' || b == b'"')
        .ok_or_else(|| format!("expected quoted value for {key}"))?;
    let body = &rest[1..];
    let end = body
        .find(quote as char)
        .ok_or_else(|| format!("unterminated string for {key}"))?;
    Ok(&body[..end])
}

fn parse_shape(header: &str) -> Result<Vec<usize>, String> {
    let start = header
        .find("'shape'")
        .or_else(|| header.find("\"shape\""))
        .ok_or_else(|| "missing NPY shape".to_owned())?;
    let rest = &header[start..];
    let open = rest
        .find('(')
        .ok_or_else(|| "missing NPY shape tuple".to_owned())?;
    let close = rest[open..]
        .find(')')
        .ok_or_else(|| "unterminated NPY shape tuple".to_owned())?;
    let inner = rest[open + 1..open + close].trim();
    if inner.is_empty() {
        return Ok(Vec::new());
    }
    let mut dims = Vec::new();
    for part in inner.split(',') {
        let trimmed = part.trim();
        if trimmed.is_empty() {
            continue;
        }
        dims.push(
            trimmed
                .parse::<usize>()
                .map_err(|_| format!("invalid NPY shape dim: {trimmed}"))?,
        );
    }
    Ok(dims)
}

fn parse_npy(bytes: &[u8]) -> Result<NpyArray, String> {
    if bytes.len() < 10 || &bytes[..6] != NPY_MAGIC {
        return Err("invalid NPY magic".to_owned());
    }
    let (header_len, data_off) = match (bytes[6], bytes[7]) {
        (1, 0) => {
            let len = usize::from(u16_le(bytes, 8)?);
            (len, 10 + len)
        }
        (2, 0) => {
            let len = usize::try_from(u32_le(bytes, 8)?)
                .map_err(|_| "oversized NPY header".to_owned())?;
            (len, 12 + len)
        }
        (major, minor) => return Err(format!("unsupported NPY version {major}.{minor}")),
    };
    let header_start = data_off - header_len;
    let header_bytes = bytes
        .get(header_start..data_off)
        .ok_or_else(|| "truncated NPY header".to_owned())?;
    let header =
        std::str::from_utf8(header_bytes).map_err(|_| "non-UTF-8 NPY header".to_owned())?;
    let fortran =
        header.contains("'fortran_order': True") || header.contains("\"fortran_order\": True");
    if !fortran
        && !header.contains("'fortran_order': False")
        && !header.contains("\"fortran_order\": False")
    {
        return Err("missing NPY array order".to_owned());
    }
    let descr = extract_quoted(header, "descr")?;
    let shape = parse_shape(header)?;
    if fortran && (descr != "<f4" || shape.len() != 2) {
        return Err("unsupported column-major NPY type or rank".to_owned());
    }
    let elem_count = shape
        .iter()
        .try_fold(1_usize, |acc, &d| acc.checked_mul(d))
        .ok_or_else(|| "NPY shape overflow".to_owned())?;
    let payload = bytes
        .get(data_off..)
        .ok_or_else(|| "truncated NPY data".to_owned())?;
    let data = match descr {
        "<f4" => {
            if elem_count.checked_mul(4) != Some(payload.len()) {
                return Err("NPY f32 byte length mismatch".to_owned());
            }
            // The V4 ctx.past_proj matrix is column-major on disk.
            let mut values = vec![0.; elem_count];
            for (i, c) in payload.chunks_exact(4).enumerate() {
                let at = if fortran {
                    (i % shape[0]) * shape[1] + i / shape[0]
                } else {
                    i
                };
                values[at] = f32::from_le_bytes([c[0], c[1], c[2], c[3]]);
            }
            NpyData::F32(values)
        }
        "<f8" => {
            if elem_count.checked_mul(8) != Some(payload.len()) {
                return Err("NPY f64 byte length mismatch".to_owned());
            }
            NpyData::F64(
                payload
                    .chunks_exact(8)
                    .map(|c| f64::from_le_bytes([c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]]))
                    .collect(),
            )
        }
        "<i4" => {
            if elem_count.checked_mul(4) != Some(payload.len()) {
                return Err("NPY i32 byte length mismatch".to_owned());
            }
            NpyData::I32(
                payload
                    .chunks_exact(4)
                    .map(|c| i32::from_le_bytes([c[0], c[1], c[2], c[3]]))
                    .collect(),
            )
        }
        "|u1" => {
            if payload.len() != elem_count {
                return Err("NPY u8 byte length mismatch".to_owned());
            }
            NpyData::U8(payload.to_vec())
        }
        other => return Err(format!("unsupported NPY dtype {other}")),
    };
    Ok(NpyArray { shape, data })
}

/// Verify SHA-256 of `bytes` and parse all `ZIP_STORED` `.npy` entries.
pub fn load_npz(bytes: &[u8], expected_sha256: &str) -> Result<HashMap<String, NpyArray>, String> {
    let actual = format!("{:x}", Sha256::digest(bytes));
    if actual != expected_sha256 {
        return Err(format!(
            "NPZ archive failed SHA-256 verification: expected {expected_sha256}, got {actual}"
        ));
    }
    let eocd = find_eocd(bytes)?;
    let entries = usize::from(u16_le(bytes, eocd + 10)?);
    let cd_size = usize::try_from(u32_le(bytes, eocd + 12)?)
        .map_err(|_| "invalid NPZ central directory size".to_owned())?;
    let cd_off = usize::try_from(u32_le(bytes, eocd + 16)?)
        .map_err(|_| "invalid NPZ central directory offset".to_owned())?;
    let cd_end = cd_off
        .checked_add(cd_size)
        .filter(|&end| end <= eocd)
        .ok_or_else(|| "NPZ central directory out of bounds".to_owned())?;

    let mut pos = cd_off;
    let mut out = HashMap::with_capacity(entries);
    for _ in 0..entries {
        if pos + 46 > cd_end || u32_le(bytes, pos)? != CD_SIG {
            return Err("invalid NPZ central directory entry".to_owned());
        }
        let method = u16_le(bytes, pos + 10)?;
        if method != 0 {
            return Err(format!("unsupported ZIP compression method {method}"));
        }
        let comp_size = usize::try_from(u32_le(bytes, pos + 20)?)
            .map_err(|_| "invalid ZIP compressed size".to_owned())?;
        let uncomp_size = usize::try_from(u32_le(bytes, pos + 24)?)
            .map_err(|_| "invalid ZIP uncompressed size".to_owned())?;
        if comp_size != uncomp_size {
            return Err("ZIP stored entry size mismatch".to_owned());
        }
        let name_len = usize::from(u16_le(bytes, pos + 28)?);
        let extra_len = usize::from(u16_le(bytes, pos + 30)?);
        let comment_len = usize::from(u16_le(bytes, pos + 32)?);
        let local_off = usize::try_from(u32_le(bytes, pos + 42)?)
            .map_err(|_| "invalid ZIP local offset".to_owned())?;
        let name_end = pos + 46 + name_len;
        let name_bytes = bytes
            .get(pos + 46..name_end)
            .ok_or_else(|| "truncated ZIP filename".to_owned())?;
        let name =
            std::str::from_utf8(name_bytes).map_err(|_| "non-UTF-8 ZIP filename".to_owned())?;
        pos = name_end + extra_len + comment_len;

        if local_off + 30 > bytes.len() || u32_le(bytes, local_off)? != LOCAL_SIG {
            return Err("invalid ZIP local file header".to_owned());
        }
        let local_name_len = usize::from(u16_le(bytes, local_off + 26)?);
        let local_extra_len = usize::from(u16_le(bytes, local_off + 28)?);
        let data_start = local_off
            .checked_add(30)
            .and_then(|v| v.checked_add(local_name_len))
            .and_then(|v| v.checked_add(local_extra_len))
            .ok_or_else(|| "ZIP data offset overflow".to_owned())?;
        let data_end = data_start
            .checked_add(uncomp_size)
            .ok_or_else(|| "ZIP data length overflow".to_owned())?;
        let entry_bytes = bytes
            .get(data_start..data_end)
            .ok_or_else(|| "truncated ZIP entry payload".to_owned())?;
        let key = name.strip_suffix(".npy").unwrap_or(name).to_owned();
        if out.insert(key, parse_npy(entry_bytes)?).is_some() {
            return Err(format!("duplicate NPZ entry {name}"));
        }
    }
    Ok(out)
}
