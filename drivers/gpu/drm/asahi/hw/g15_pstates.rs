// SPDX-License-Identifier: GPL-2.0-only

//! G15 GPU perf-state tables from the live ADT.
//!
//! iBoot bins the GPU's volts per chip into the ADT's `perf-states`: one
//! table a cluster, `count` rows of {Hz, mV} each, table-major. m1n1 copies
//! it into `apple,perf-states`, with `apple,perf-state-table-count`. As
//! macOS's `createMGPUPerfStateTables` does, the GPU's perf-state maps
//! pick the rows of tables A and B, and as G15X's
//! `populateMaximumPerformancePower` does, each state of table A gets its
//! maximum power (chip-config.md: the GPU perf-state tables, maximum
//! power; G15S's and G15G's add the chip's leakage, g15s.md, g15g.md).
//! macOS computes the
//! power in float32, this in fixed point: the two can differ by 1 mW where
//! macOS's value lies within about 0.01 of an integer.

use super::{CsAfrPwrConfig, GpuIdConfig, GpuVariant, PState};
use kernel::prelude::*;

/// (mV / 1000)^1.2 in Q30.
fn pow_1_2(mv: u32) -> u64 {
    let mv = u64::from(mv.min(5000));
    let v = (mv << 30) / 1000;
    // y = (mV / 1000)^(1/5): the largest Q30 y with y^5 <= v, y < 1.5
    // (y^5 stays below 2^64 in Q30).
    let (mut lo, mut hi) = (0u64, 3u64 << 29);
    while lo + 1 < hi {
        let y = (lo + hi) / 2;
        let mut p = y;
        for _ in 0..4 {
            p = (p * y) >> 30;
        }
        if p <= v {
            lo = y;
        } else {
            hi = y;
        }
    }
    mv * lo / 1000
}

/// V · min(`leak`'s L · a · e^(b · mV + c) + V^1.2 · `k10` / 10 · MHz · `n`
/// / `d`, `clamp`) in mW, truncated, with a, b and c `bands`' for the mV;
/// `leak` is L in Q30.
#[allow(clippy::too_many_arguments)]
fn max_power(
    mv: u32,
    mhz: u32,
    k10: u64,
    n: u32,
    d: u64,
    clamp: u64,
    leak: u64,
    bands: &[(u32, (u64, u64, u64)); 3],
) -> u32 {
    let mv = mv.min(5000);
    let clamp = clamp << 30;
    let dynamic = pow_1_2(mv) * k10 * u64::from(mhz) * u64::from(n) / (10 * d);
    let p = u64::from(mv) * (leakage(leak, band(bands, mv), mv, clamp) + dynamic).min(clamp) / 1000;
    (p >> 30) as u32
}

/// The a, b and c of `bands` for `mv`.
fn band(bands: &[(u32, (u64, u64, u64)); 3], mv: u32) -> (u64, u64, u64) {
    bands.iter().find(|r| mv < r.0).map_or(bands[2].1, |r| r.1)
}

/// A positive f32 below 2^33 (its bits) in Q30, truncated; 0 otherwise.
pub(super) fn f32_q30(bits: u32) -> u64 {
    let e = ((bits >> 23) & 0xff) as i32 - 127;
    if bits >> 31 != 0 || bits >> 23 == 0 || e >= 33 {
        return 0;
    }
    let mant = u64::from((bits & 0x7f_ffff) | 0x80_0000);
    let shift = e + 30 - 23;
    if shift >= 0 {
        mant << shift
    } else if shift > -64 {
        mant >> -shift
    } else {
        0
    }
}

/// e^(`x` / 2^48) in Q48, for `x` < 9 << 48.
fn exp_q48(x: u64) -> u64 {
    // e^0 ... e^8 in Q48
    const E: [u64; 9] = [
        0x1000000000000,
        0x2b7e151628aed,
        0x763992e35376b,
        0x1415e5bf6fb106,
        0x3699205c4e74b1,
        0x9469c4cb819c79,
        0x1936dc5690c08f3,
        0x448a216abb76a9c,
        0xba4f53ea38636f8,
    ];
    // e^f for the fraction f < 1: the Taylor series to f^20 / 20!, each
    // term at most 1 in Q48 (no u128 division: the kernel has none)
    let f = u128::from(x & ((1 << 48) - 1));
    let (mut sum, mut term) = (1u64 << 48, 1u64 << 48);
    for n in 1..=20u64 {
        term = ((u128::from(term) * f) >> 48) as u64 / n;
        sum += term;
    }
    ((u128::from(E[(x >> 48) as usize]) * u128::from(sum)) >> 48) as u64
}

/// L · a · e^(b · mV + c) in Q30, at most `cap`: `leak` is L in Q30, a, b
/// and c are in Q48.
fn leakage(leak: u64, (a, b, c): (u64, u64, u64), mv: u32, cap: u64) -> u64 {
    let x = b * u64::from(mv.min(5000)) + c;
    if x >= 9 << 48 {
        return cap;
    }
    let la = (u128::from(leak) * u128::from(a)) >> 48;
    ((la * u128::from(exp_q48(x))) >> 48).min(u128::from(cap)) as u64
}

/// 27.2's G15X `populateMaximumPerformancePower` (AGXG15C_272
/// `0xfffffe0008bbcaac`): the bands of mV (below 700, below 900, the rest),
/// then a, b and c of the GPU's L · a · e^(b · mV + c), L a cluster's
/// fused leakage, the f32 constants in Q48 (truncated).
const G15X_LEAK: [(u32, (u64, u64, u64)); 3] = [
    (700, (0x2b6ef300000, 0x7165680000, 0x3227078000000)),
    (900, (0x1b7ab9a0000, 0xa3ab1e0000, 0x3138a60000000)),
    (u32::MAX, (0x9a573a0000, 0xf80f9b0000, 0x2f11b30000000)),
];

/// The CS's, as `G15X_LEAK` (`populateMaximumPerformancePowerCS`,
/// `0xfffffe0008bbc760`), L a die's fused CS leakage.
const G15X_CS_LEAK: [(u32, (u64, u64, u64)); 3] = [
    (700, (0x2a6999c0000, 0x6da62d0000, 0x33140cc000000)),
    (900, (0x1aa41d60000, 0xa5c84b0000, 0x3152a80000000)),
    (u32::MAX, (0x9843b20000, 0xfc24f10000, 0x2e62e9c000000)),
];

/// G15S's (core 0x17) one power for the GPU, in mW, truncated:
/// V · min(L · a · e^(b · mV + c) + V^1.2 · 32 · MHz · `n` / 20, 70000),
/// with `n` the enabled cores and `leak` cluster 0's L in Q30.
fn max_power_g15s(mv: u32, mhz: u32, n: u32, leak: u64) -> u32 {
    let mv = mv.min(5000);
    let clamp = 70000u64 << 30;
    let k = band(&G15X_LEAK, mv);
    let dynamic = pow_1_2(mv) * 320 * u64::from(mhz) * u64::from(n) / 200;
    let p = u64::from(mv) * (leakage(leak, k, mv, clamp) + dynamic).min(clamp) / 1000;
    (p >> 30) as u32
}

/// G15G's `populateMaximumPerformancePower`, the bands of the chip's
/// leakage L (L / 3897.66 at 0.758, 1.071, 1.433, 1.789): the least L, then
/// a, b and c of L · a · e^(b · mV + c), the f32 constants in Q48.
const G15G_LEAK: [(u64, u64, u64, u64); 5] = [
    (0, 0x36a80f00000, 0x838f380000, 0x33fdcf8000000),
    (2954, 0x339a5c00000, 0x8bb08b0000, 0x333376c000000),
    (4175, 0x31b53000000, 0x83e8810000, 0x33dc094000000),
    (5585, 0x2f78dd40000, 0x84f3bd0000, 0x3330ce4000000),
    (6972, 0x30b94380000, 0x8d6bed0000, 0x3019c68000000),
];

/// V · min(L · a · e^(b · mV + c) + V^1.2 · 16.5 · MHz · `n` / 10, 24800)
/// in mW, truncated; `leak` is L in Q30.
fn max_power_g15g(mv: u32, mhz: u32, n: u32, leak: u64) -> u32 {
    let mv = mv.min(5000);
    let clamp = 24800u64 << 30;
    let (_, a, b, c) = G15G_LEAK
        .iter()
        .rev()
        .find(|r| leak >= r.0 << 30)
        .unwrap_or(&G15G_LEAK[0]);
    let dynamic = pow_1_2(mv) * 165 * u64::from(mhz) * u64::from(n) / 100;
    let p = u64::from(mv) * (leakage(leak, (*a, *b, *c), mv, clamp) + dynamic).min(clamp) / 1000;
    (p >> 30) as u32
}

/// Builds tables A and B from `raw` (`apple,perf-states`) with the maps
/// `map` (table A's 16 entries, then table B's), each state with
/// `clusters` volts; table A's states carry their maximum power. `leak` is
/// each cluster's fused leakage in Q30 (`apple,core-leak-coef`): G15C's
/// power takes each cluster's, G15S's and G15G's the chip's (cluster 0's);
/// the CS's is `csafr`'s per die.
#[allow(clippy::too_many_arguments)]
pub(super) fn build(
    raw: &[u32],
    tables: u32,
    clusters: u32,
    dies: u32,
    map: &[u32; 32],
    id: &GpuIdConfig,
    csafr: Option<&CsAfrPwrConfig>,
    leak: &[u64; 8],
) -> Result<(KVec<PState>, KVec<PState>)> {
    let tables = tables as usize;
    if tables == 0 || tables > 8 || raw.len() % (2 * tables) != 0 {
        return Err(EINVAL);
    }
    let count = raw.len() / (2 * tables);
    if !(2..=16).contains(&count) {
        return Err(EINVAL);
    }
    // Row i of table t, {Hz, mV}; a zero volt takes table 0's.
    let volt = |i: usize, m: usize| {
        let v = if m < tables {
            raw[2 * (m * count + i) + 1]
        } else {
            0
        };
        if v != 0 {
            v
        } else {
            raw[2 * i + 1]
        }
    };

    // Both tables start with state 0; MAP_A's first entry past the
    // source ends both.
    let mut rows_a = KVec::new();
    let mut rows_b = KVec::new();
    rows_a.push(0usize, GFP_KERNEL)?;
    rows_b.push(0usize, GFP_KERNEL)?;
    for j in 1..16 {
        let (a, b) = (map[j] as usize, map[16 + j] as usize);
        if a >= count {
            break;
        }
        if a != 0 {
            rows_a.push(a, GFP_KERNEL)?;
        }
        if b != 0 && b < count {
            rows_b.push(b, GFP_KERNEL)?;
        }
    }

    // The CS states' power per die (`populateMaximumPerformancePowerCS`),
    // scaled by die 0's CS mask (G15C: 37000 mW clamp, 11.7).
    let k = (id.num_clusters / dies.max(1)).max(1);
    let cs_power = |s: usize, d: usize| -> u32 {
        let Some(cs) = csafr.map(|c| &c.perf_states_cs) else {
            return 0;
        };
        let s = s.min(cs.len().saturating_sub(1));
        if s == 0 {
            return 0;
        }
        let ps = &cs[s];
        let mv = *ps.volt_mv.get(d).unwrap_or(&ps.volt_mv[0]);
        max_power(
            mv,
            ps.freq_hz / 1_000_000,
            117,
            id.g15_cs_mask.count_ones(),
            16,
            37000,
            csafr
                .and_then(|c| c.leak_coef_cs.get(d))
                .map_or(0, |c| f32_q30(c.to_bits())),
            &G15X_CS_LEAK,
        )
    };

    let mut a = KVec::new();
    for (s, &i) in rows_a.iter().enumerate() {
        let mut volt_mv = KVec::new();
        let mut pwr_mw = 0u32;
        let mhz = raw[2 * i] / 1_000_000;
        for m in 0..clusters as usize {
            let mv = volt(i, m);
            volt_mv.push(mv, GFP_KERNEL)?;
            if s == 0 || m >= id.num_clusters as usize {
                continue;
            }
            // The cluster's enabled cores (`getEnabledNumUSCs`), 34000 mW
            // clamp, 19.9, and its share of the CS power; G15S and G15G
            // have their own formulas.
            let n = id.core_masks.get(m).map_or(0, |c| c.count_ones());
            if id.gpu_variant == GpuVariant::S {
                // One power for the GPU, from table 0's volts
                if m == 0 {
                    let all = id.core_masks.iter().map(|c| c.count_ones()).sum();
                    pwr_mw = max_power_g15s(mv, mhz, all, leak[0]);
                }
                continue;
            }
            if id.gpu_variant == GpuVariant::G {
                pwr_mw += max_power_g15g(mv, mhz, n, leak[0]);
                continue;
            }
            pwr_mw += max_power(mv, mhz, 199, n, 10, 34000, leak.get(m).copied().unwrap_or(0), &G15X_LEAK);
            pwr_mw += cs_power(s, m / k as usize) / k;
        }
        a.push(
            PState {
                volt_mv,
                freq_hz: raw[2 * i],
                pwr_mw,
            },
            GFP_KERNEL,
        )?;
    }

    let mut b = KVec::new();
    for &i in rows_b.iter() {
        let mut volt_mv = KVec::new();
        for m in 0..clusters as usize {
            volt_mv.push(volt(i, m), GFP_KERNEL)?;
        }
        b.push(
            PState {
                volt_mv,
                freq_hz: raw[2 * i],
                pwr_mw: 0,
            },
            GFP_KERNEL,
        )?;
    }

    Ok((a, b))
}

/// Whether two tables have the same clocks and volts (their power may
/// differ: the DT's has no leakage, which is the chip's fuses').
pub(super) fn same(x: &[PState], y: &[PState]) -> bool {
    x.len() == y.len()
        && x
            .iter()
            .zip(y.iter())
            .all(|(p, q)| p.freq_hz == q.freq_hz && p.volt_mv[..] == q.volt_mv[..])
}
