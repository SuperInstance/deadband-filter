# deadband-filter

Exact-semantics deadband filters for telemetry, control, and sensor
streams. Zero dependencies, `no_std`, MIT.

A deadband suppresses small changes: report only when a sample has moved
far enough from the last *reported* value. The boundary decisions are
pinned, documented, and tested:

- **Strict inequality** — report iff `|x - last_reported| > width`.
  Exactly `width` is suppressed, so every suppressed sample is
  guaranteed within `width` of what the receiver holds.
- **Reference is the last reported value**, so slow drift accumulates
  and eventually reports instead of creeping forever.
- **Non-finite samples are rejected** and never poison the reference.
- **Optional heartbeat** (`with_max_silence`) bounds staleness: a flat
  signal still proves liveness.
- Relative+absolute width, an exact `i64` filter (no floating point,
  full-range safe), a hysteresis (Schmitt) switch, and a continuous
  dead zone are included.

```rust
use deadband_filter::{DeadbandFilter, Decision};

let mut f = DeadbandFilter::new(0.5).unwrap().with_max_silence(100);
assert!(f.push(10.0).is_report());        // first sample
assert!(!f.push(10.5).is_report());       // exactly width: suppressed
assert!(f.push(10.6).is_report());        // beyond width
assert!(matches!(f.push(f64::NAN), Decision::Invalid { .. }));
```

## Why this exists (crates.io uniqueness check, 2026-12-27)

Searched the crates.io API for `deadband`, `deadband filter`, and
`hysteresis filter`, and checked the exact names `deadband` and
`deadband-filter` (both unregistered at search time). What exists:

| Crate | What it is | Gap |
|---|---|---|
| `deadband-core` / `deadband-observation` / `deadband-adapter-*` | Agent-orchestration policy engine ("Deadband" the product) | Not a signal filter at all |
| `plato-deadband`, `plato-threshold` | Priority-governance protocol / adaptive thresholds for one system | No general exact-semantics filter |
| `feedback-machines` | PID + hysteresis control primitives | Controller-focused; no report-on-exception deadband with bounded-error guarantee |
| `runi-sustain` | Anti-flap decisions: hysteresis, debounce, N-of-M, slew | Decision logic, not a deadband filter with pinned boundary semantics |
| `epics-ca-rs` / `epics-base-rs` | EPICS protocol stack (deadband is one record field inside) | Not usable as a standalone primitive |

No crate offered the plain, standalone primitive: *report-on-exception
deadband with documented strict-boundary semantics, a provable bound on
suppressed error, heartbeat staleness bound, integer variant, and
NaN policy, with zero dependencies.* That is this crate.

## Limitations (honest)

- One-dimensional, per-stream state; no multi-channel coupling.
- Width is fixed at construction (rebuild to retune; `reset()` keeps
  the width). Adaptive widths are a policy layer above this primitive.
- The suppressed-error bound is against the last *reported* value;
  if your receiver drops reports, that is a transport problem this
  crate cannot see.
- `f64` filter: boundary comparisons are exact in floating point, so
  a width that is not representable behaves as the nearest `f64`.
  Use `IntDeadbandFilter` when you need integer-exactness.

## Proving ground

`examples/proving_ground.rs` runs a fixed-seed 200k-sample walk and
prints an FNV-1a checksum of quantized outputs.

Measured 2026-12-27 on Thor (aarch64) and ProArt (x86_64), identical output:

```text
seen=200000 reported=35291 suppressed=164709 max_suppressed_error=0.250000 int_reported=25075
checksum=5e5375fa2de4cc9c
```

Suppressed error hit but never exceeded the 0.25 width, as guaranteed.

## License

MIT
