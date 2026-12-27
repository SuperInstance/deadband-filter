//! Deterministic proving ground: fixed-seed walk, quantized outputs,
//! FNV-1a checksum. Same checksum on x86_64 and aarch64 = same semantics.
use deadband_filter::{DeadbandFilter, IntDeadbandFilter};

fn fnv(mut h: u64, v: i64) -> u64 {
    for b in v.to_le_bytes() {
        h ^= b as u64;
        h = h.wrapping_mul(0x100000001b3);
    }
    h
}

fn main() {
    let mut state = 0x123456789abcdef0u64;
    let mut f = DeadbandFilter::new(0.25).unwrap().with_max_silence(50);
    let mut intf = IntDeadbandFilter::new(7);
    let (mut x, mut h) = (0.0f64, 0xcbf29ce484222325u64);
    for i in 0..200_000i64 {
        state = state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        x += ((state >> 33) as f64 / (1u64 << 31) as f64 - 1.0) * 0.1;
        if let Some(v) = f.push(x).reported() {
            h = fnv(h, (v * 1e6).round() as i64);
        }
        if let Some(v) = intf.push(i % 997 - 500) {
            h = fnv(h, v);
        }
    }
    let s = f.stats();
    println!(
        "seen={} reported={} suppressed={} max_suppressed_error={:.6} int_reported={}",
        s.seen,
        s.reported,
        s.suppressed,
        s.max_suppressed_error,
        intf.reported()
    );
    println!("checksum={h:016x}");
}
