// ENGMODEL-OWNER-UNIT: FU-SIM-CORE
//! serde helpers for state that serde does not cover by itself (feature `snapshot`):
//! fixed arrays longer than 32 elements, plain or boxed. Use as
//! `#[cfg_attr(feature = "snapshot", serde(with = "sim_core::snap::arr"))]`.

/// `[T; N]` for any N.
pub mod arr {
    use serde::{Deserialize, Deserializer, Serialize, Serializer};
    // TRLC-LINKS: REQ-SIM-012
    pub fn serialize<S: Serializer, T: Serialize, const N: usize>(
        a: &[T; N],
        s: S,
    ) -> Result<S::Ok, S::Error> {
        s.collect_seq(a.iter())
    }
    // TRLC-LINKS: REQ-SIM-012
    pub fn deserialize<'de, D: Deserializer<'de>, T: Deserialize<'de>, const N: usize>(
        d: D,
    ) -> Result<[T; N], D::Error> {
        let v: Vec<T> = Vec::deserialize(d)?;
        let n = v.len();
        v.try_into()
            .map_err(|_| serde::de::Error::invalid_length(n, &"array length"))
    }
}

/// `Box<[T; N]>` for any N.
pub mod boxarr {
    use serde::{Deserialize, Deserializer, Serialize, Serializer};
    // TRLC-LINKS: REQ-SIM-012
    pub fn serialize<S: Serializer, T: Serialize, const N: usize>(
        a: &[T; N],
        s: S,
    ) -> Result<S::Ok, S::Error> {
        s.collect_seq(a.iter())
    }
    // TRLC-LINKS: REQ-SIM-012
    pub fn deserialize<'de, D: Deserializer<'de>, T: Deserialize<'de>, const N: usize>(
        d: D,
    ) -> Result<Box<[T; N]>, D::Error> {
        let v: Vec<T> = Vec::deserialize(d)?;
        let n = v.len();
        v.into_boxed_slice()
            .try_into()
            .map_err(|_| serde::de::Error::invalid_length(n, &"array length"))
    }
}

/// `[[T; M]; N]` for any M, N.
pub mod arr2 {
    use serde::{Deserialize, Deserializer, Serialize, Serializer};
    // TRLC-LINKS: REQ-SIM-012
    pub fn serialize<S: Serializer, T: Serialize, const M: usize, const N: usize>(
        a: &[[T; M]; N],
        s: S,
    ) -> Result<S::Ok, S::Error> {
        s.collect_seq(a.iter().flat_map(|r| r.iter()))
    }
    // TRLC-LINKS: REQ-SIM-012
    pub fn deserialize<
        'de,
        D: Deserializer<'de>,
        T: Deserialize<'de>,
        const M: usize,
        const N: usize,
    >(
        d: D,
    ) -> Result<[[T; M]; N], D::Error> {
        let v: Vec<T> = Vec::deserialize(d)?;
        let n = v.len();
        let mut it = v.into_iter();
        let rows: Vec<[T; M]> = (0..N)
            .map(|_| {
                it.by_ref()
                    .take(M)
                    .collect::<Vec<T>>()
                    .try_into()
                    .map_err(|_| ())
            })
            .collect::<Result<_, _>>()
            .map_err(|_| serde::de::Error::invalid_length(n, &"array length"))?;
        rows.try_into()
            .map_err(|_| serde::de::Error::invalid_length(n, &"array length"))
    }
}

// TRLC-LINKS: REQ-SIM-020
/// `u64::MAX`, for `serde(default = "sim_core::snap::u64_max")` on skipped cache keys (forces
/// a rebuild after a load).
pub fn u64_max() -> u64 {
    u64::MAX
}

// TRLC-LINKS: REQ-SIM-020
/// Deserialize a `&'static str` (names from static tables) by leaking the loaded string; use as
/// `serde(deserialize_with = "sim_core::snap::leak_str")`.
pub fn leak_str<'de, D: serde::Deserializer<'de>>(d: D) -> Result<&'static str, D::Error> {
    use serde::Deserialize;
    Ok(Box::leak(String::deserialize(d)?.into_boxed_str()))
}

// TRLC-LINKS: REQ-SIM-020
/// Serialize a `HashMap` with its entries in key order, so equal states give equal bytes; use
/// as `serde(serialize_with = "sim_core::snap::sorted_map")` (deserialization is serde's own).
pub fn sorted_map<S, K, V, H>(
    m: &std::collections::HashMap<K, V, H>,
    s: S,
) -> Result<S::Ok, S::Error>
where
    S: serde::Serializer,
    K: Ord + serde::Serialize,
    V: serde::Serialize,
{
    let mut v: Vec<(&K, &V)> = m.iter().collect();
    v.sort_by(|a, b| a.0.cmp(b.0));
    s.collect_map(v)
}

// TRLC-LINKS: REQ-SIM-020
/// Serialize a `HashSet` in order (see [`sorted_map`]).
pub fn sorted_set<S, T, H>(m: &std::collections::HashSet<T, H>, s: S) -> Result<S::Ok, S::Error>
where
    S: serde::Serializer,
    T: Ord + serde::Serialize,
{
    let mut v: Vec<&T> = m.iter().collect();
    v.sort();
    s.collect_seq(v)
}
