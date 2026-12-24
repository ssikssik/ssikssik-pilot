//! Exact IEEE 754 binary16 conversion with round-to-nearest-even semantics.

/// Convert an IEEE 754 binary32 float to binary16 bits using round-to-nearest-even.
#[must_use]
pub fn f32_to_f16(x: f32) -> u16 {
    let bits = x.to_bits();
    let sign = ((bits >> 16) & 0x8000) as u16;
    let exp = ((bits >> 23) & 0xff) as i32;
    let mant = bits & 0x007f_ffff;

    if exp == 0xff {
        if mant == 0 {
            return sign | 0x7c00;
        }
        return sign | 0x7e00 | ((mant >> 13) as u16);
    }
    if exp == 0 {
        return sign;
    }

    let he = exp - 112;
    if he >= 31 {
        return sign | 0x7c00;
    }
    if he <= 0 {
        if he < -10 {
            return sign;
        }
        let sig = mant | 0x0080_0000;
        let shift = (14 - he) as u32;
        let rounded = sig >> shift;
        let half = 1_u32 << (shift - 1);
        let rem = sig & ((1_u32 << shift) - 1);
        let inc = u32::from(rem > half || (rem == half && (rounded & 1) != 0));
        return sign | ((rounded + inc) as u16);
    }

    let rounded = mant >> 13;
    let rem = mant & 0x1fff;
    let inc = u32::from(rem > 0x1000 || (rem == 0x1000 && (rounded & 1) != 0));
    let combined = (((he as u32) << 10) | rounded) + inc;
    sign | (combined as u16)
}

/// Convert IEEE 754 binary16 bits to binary32.
#[must_use]
#[inline]
pub fn f16_to_f32(h: u16) -> f32 {
    let sign = u32::from(h & 0x8000) << 16;
    let bits = u32::from(h & 0x7fff) << 13;
    // Rebias by 2^112. This is exact and also normalizes subnormals.
    let finite = (f32::from_bits(bits) * f32::from_bits(0x7780_0000)).to_bits();
    let special = bits | 0x7f80_0000 | if bits > 0x0f80_0000 { 0x0040_0000 } else { 0 };
    f32::from_bits(sign | if bits >= 0x0f80_0000 { special } else { finite })
}

/// Round a binary32 value through IEEE 754 binary16 and back to binary32.
#[must_use]
pub fn round_f16(x: f32) -> f32 {
    f16_to_f32(f32_to_f16(x))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exhaustive_f16_roundtrip_and_ties_to_even() {
        for raw in 0_u16..=u16::MAX {
            let f = f16_to_f32(raw);
            let exp = (raw >> 10) & 0x1f;
            let mant = raw & 0x03ff;
            if exp == 31 && mant != 0 {
                assert!(f.is_nan(), "raw={raw:#06x}");
                let back = f32_to_f16(f);
                assert_eq!((back >> 10) & 0x1f, 31);
                assert_ne!(back & 0x03ff, 0);
            } else {
                assert_eq!(f32_to_f16(f), raw, "raw={raw:#06x} f={f}");
            }
        }
        // Normal tie-to-even around 1.0 (ULP in f16 is 2^-10, half-ULP is 2^-11).
        let half = 2.0_f32.powi(-11);
        assert_eq!(f32_to_f16(1.0 + half), 0x3c00); // even
        assert_eq!(f32_to_f16(1.0 + 3.0 * half), 0x3c02); // rounds up to even
        assert_eq!(f32_to_f16(1.0 + half + f32::EPSILON), 0x3c01);

        // Subnormal min (2^-24) tie-to-even at 2^-25.
        let half_min = 2.0_f32.powi(-25);
        assert_eq!(f32_to_f16(half_min), 0x0000);
        assert_eq!(f32_to_f16(half_min * 1.0001), 0x0001);

        // Overflow to infinity at >= 65520.0, max finite at 65504.0.
        assert_eq!(f32_to_f16(65504.0), 0x7bff);
        assert_eq!(f32_to_f16(65519.0), 0x7bff);
        assert_eq!(f32_to_f16(65520.0), 0x7c00);
        assert_eq!(f32_to_f16(-65520.0), 0xfc00);
    }
}
