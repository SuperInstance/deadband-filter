//! Exact-semantics deadband filters for telemetry, control, and sensor streams.
//!
//! A deadband suppresses small changes: report a sample only when it has moved
//! far enough from the last *reported* value. That one sentence hides several
//! decisions that change behaviour at the boundary, so this crate pins them:
//!
//! * **Strict inequality.** A sample is reported iff `|x - last| > width`.
//!   A move of exactly `width` is suppressed. The provable consequence:
//!   every suppressed sample satisfies `|x - last_reported| <= width`, so a
//!   receiver holding the last reported value is never wrong by more than
//!   `width` (until a heartbeat, below, deliberately reports sooner).
//! * **Reference is the last reported value**, not the last seen sample.
//!   Slow drift therefore accumulates and eventually reports; it cannot
//!   creep forever in sub-width steps.
//! * **Non-finite samples are rejected**, counted, and never update state.
//!   A `NaN` cannot poison the reference.
//! * **Bounded staleness (optional).** After `max_silence` consecutive
//!   suppressed samples the next finite sample reports anyway, so a flat
//!   signal still proves liveness on a schedule the caller chooses.
//!
//! Also included: a relative+absolute width, an integer (`i64`) filter with
//! no floating point at all, a hysteresis (Schmitt) switch, and the classic
//! continuous dead zone. Zero dependencies, `no_std`.
//!
//! ```
//! use deadband_filter::{DeadbandFilter, Decision};
//!
//! let mut f = DeadbandFilter::new(0.5).unwrap();
//! assert!(matches!(f.push(10.0), Decision::Report { .. })); // first sample
//! assert!(matches!(f.push(10.4), Decision::Suppress { .. })); // within width
//! assert!(matches!(f.push(10.5), Decision::Suppress { .. })); // exactly width: suppressed
//! assert!(matches!(f.push(10.6), Decision::Report { .. })); // beyond width
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#[cfg(test)]
extern crate std;

/// Why a sample was reported.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReportReason {
    /// First finite sample ever seen.
    First,
    /// Moved strictly more than the effective width from the last report.
    Excursion,
    /// `max_silence` suppressed samples elapsed; reporting to prove liveness.
    Heartbeat,
}

/// Outcome of pushing one sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Decision {
    /// Report this value downstream.
    Report {
        /// The sample value.
        value: f64,
        /// Why it reported.
        reason: ReportReason,
        /// `value - previous_last_reported` (0.0 for the first sample).
        delta: f64,
    },
    /// Suppress this sample; downstream keeps the last reported value.
    Suppress {
        /// The sample value.
        value: f64,
        /// `value - last_reported`; guaranteed `|error| <= effective width`.
        error: f64,
        /// Consecutive suppressed samples including this one.
        silence: u64,
    },
    /// Non-finite sample rejected; state unchanged.
    Invalid {
        /// The rejected value (`NaN` or infinite).
        value: f64,
    },
}

impl Decision {
    /// The reported value, if this decision reports.
    pub fn reported(&self) -> Option<f64> {
        match *self {
            Decision::Report { value, .. } => Some(value),
            _ => None,
        }
    }
    /// Whether this decision reports.
    pub fn is_report(&self) -> bool {
        matches!(self, Decision::Report { .. })
    }
}

/// Invalid filter configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConfigError {
    /// Width was negative, `NaN`, or infinite.
    BadWidth,
    /// Relative width was negative, `NaN`, or infinite.
    BadRelativeWidth,
    /// Hysteresis thresholds were not finite or `low >= high`.
    BadThresholds,
}

impl core::fmt::Display for ConfigError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let s = match self {
            ConfigError::BadWidth => "deadband width must be finite and >= 0",
            ConfigError::BadRelativeWidth => "relative width must be finite and >= 0",
            ConfigError::BadThresholds => "thresholds must be finite with low < high",
        };
        f.write_str(s)
    }
}

/// Counters describing everything the filter has seen.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Stats {
    /// Finite samples pushed.
    pub seen: u64,
    /// Samples reported.
    pub reported: u64,
    /// Samples suppressed.
    pub suppressed: u64,
    /// Non-finite samples rejected.
    pub invalid: u64,
    /// Largest `|error|` among suppressed samples (never exceeds the
    /// effective width at that sample, by construction).
    pub max_suppressed_error: f64,
}

/// Report-on-exception deadband filter. See the crate docs for the exact
/// boundary semantics.
#[derive(Debug, Clone)]
pub struct DeadbandFilter {
    abs_width: f64,
    rel_width: f64,
    max_silence: Option<u64>,
    last_reported: Option<f64>,
    silence: u64,
    stats: Stats,
}

impl DeadbandFilter {
    /// Absolute-width filter. `width` must be finite and `>= 0`.
    /// A width of 0 reports every change and suppresses exact repeats.
    pub fn new(width: f64) -> Result<Self, ConfigError> {
        Self::with_relative(width, 0.0)
    }

    /// Filter whose effective width at reference `last` is
    /// `max(abs_width, rel_width * |last|)`.
    pub fn with_relative(abs_width: f64, rel_width: f64) -> Result<Self, ConfigError> {
        if !abs_width.is_finite() || abs_width < 0.0 {
            return Err(ConfigError::BadWidth);
        }
        if !rel_width.is_finite() || rel_width < 0.0 {
            return Err(ConfigError::BadRelativeWidth);
        }
        Ok(Self {
            abs_width,
            rel_width,
            max_silence: None,
            last_reported: None,
            silence: 0,
            stats: Stats::default(),
        })
    }

    /// Report anyway after `n` consecutive suppressed samples
    /// (`n = 0` disables the heartbeat, as does never calling this).
    pub fn with_max_silence(mut self, n: u64) -> Self {
        self.max_silence = if n == 0 { None } else { Some(n) };
        self
    }

    /// Effective width against the current reference (absolute width before
    /// the first sample).
    pub fn effective_width(&self) -> f64 {
        match self.last_reported {
            Some(last) => self.abs_width.max(self.rel_width * last.abs()),
            None => self.abs_width,
        }
    }

    /// Last reported value, if any.
    pub fn last_reported(&self) -> Option<f64> {
        self.last_reported
    }

    /// Counters so far.
    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// Forget the reference and counters; the next finite sample reports
    /// as [`ReportReason::First`].
    pub fn reset(&mut self) {
        self.last_reported = None;
        self.silence = 0;
        self.stats = Stats::default();
    }

    /// Push one sample and decide whether it reports.
    pub fn push(&mut self, x: f64) -> Decision {
        if !x.is_finite() {
            self.stats.invalid += 1;
            return Decision::Invalid { value: x };
        }
        self.stats.seen += 1;
        let Some(last) = self.last_reported else {
            self.last_reported = Some(x);
            self.stats.reported += 1;
            return Decision::Report {
                value: x,
                reason: ReportReason::First,
                delta: 0.0,
            };
        };
        let delta = x - last;
        if delta.abs() > self.effective_width() {
            self.last_reported = Some(x);
            self.silence = 0;
            self.stats.reported += 1;
            return Decision::Report {
                value: x,
                reason: ReportReason::Excursion,
                delta,
            };
        }
        self.silence += 1;
        if let Some(max) = self.max_silence {
            if self.silence > max {
                self.last_reported = Some(x);
                self.silence = 0;
                self.stats.reported += 1;
                return Decision::Report {
                    value: x,
                    reason: ReportReason::Heartbeat,
                    delta,
                };
            }
        }
        self.stats.suppressed += 1;
        if delta.abs() > self.stats.max_suppressed_error {
            self.stats.max_suppressed_error = delta.abs();
        }
        Decision::Suppress {
            value: x,
            error: delta,
            silence: self.silence,
        }
    }
}

/// Integer deadband filter: exact arithmetic, no floating point anywhere.
/// Reports iff the sample moved strictly more than `width` from the last
/// reported value. Differences are computed in `i128`, so the full `i64`
/// range is safe.
#[derive(Debug, Clone)]
pub struct IntDeadbandFilter {
    width: u64,
    max_silence: Option<u64>,
    last_reported: Option<i64>,
    silence: u64,
    reported: u64,
    suppressed: u64,
}

impl IntDeadbandFilter {
    /// Filter with the given width (any `u64`; 0 reports every change).
    pub fn new(width: u64) -> Self {
        Self {
            width,
            max_silence: None,
            last_reported: None,
            silence: 0,
            reported: 0,
            suppressed: 0,
        }
    }

    /// Report anyway after `n` consecutive suppressed samples (0 disables).
    pub fn with_max_silence(mut self, n: u64) -> Self {
        self.max_silence = if n == 0 { None } else { Some(n) };
        self
    }

    /// Push one sample; returns `Some(value)` iff it reports.
    pub fn push(&mut self, x: i64) -> Option<i64> {
        let Some(last) = self.last_reported else {
            self.last_reported = Some(x);
            self.reported += 1;
            return Some(x);
        };
        let delta = (x as i128 - last as i128).unsigned_abs();
        if delta > self.width as u128 {
            self.last_reported = Some(x);
            self.silence = 0;
            self.reported += 1;
            return Some(x);
        }
        self.silence += 1;
        if let Some(max) = self.max_silence {
            if self.silence > max {
                self.last_reported = Some(x);
                self.silence = 0;
                self.reported += 1;
                return Some(x);
            }
        }
        self.suppressed += 1;
        None
    }

    /// Last reported value, if any.
    pub fn last_reported(&self) -> Option<i64> {
        self.last_reported
    }
    /// Samples reported so far.
    pub fn reported(&self) -> u64 {
        self.reported
    }
    /// Samples suppressed so far.
    pub fn suppressed(&self) -> u64 {
        self.suppressed
    }
}

/// Hysteresis (Schmitt) switch: turns on at `x >= high`, off at `x <= low`,
/// and holds its state strictly between. The gap `high - low` is what stops
/// a signal dithering on one threshold from flapping the output.
#[derive(Debug, Clone)]
pub struct HysteresisSwitch {
    low: f64,
    high: f64,
    on: bool,
    transitions: u64,
}

impl HysteresisSwitch {
    /// Switch starting off. Requires finite `low < high`.
    pub fn new(low: f64, high: f64) -> Result<Self, ConfigError> {
        Self::with_initial(low, high, false)
    }

    /// Switch with an explicit initial state.
    pub fn with_initial(low: f64, high: f64, on: bool) -> Result<Self, ConfigError> {
        if !low.is_finite() || !high.is_finite() || low >= high {
            return Err(ConfigError::BadThresholds);
        }
        Ok(Self {
            low,
            high,
            on,
            transitions: 0,
        })
    }

    /// Push one sample; returns the (possibly unchanged) state.
    /// Non-finite samples hold the state.
    pub fn push(&mut self, x: f64) -> bool {
        if x.is_finite() {
            let next = if x >= self.high {
                true
            } else if x <= self.low {
                false
            } else {
                self.on
            };
            if next != self.on {
                self.on = next;
                self.transitions += 1;
            }
        }
        self.on
    }

    /// Current state.
    pub fn is_on(&self) -> bool {
        self.on
    }
    /// State changes so far.
    pub fn transitions(&self) -> u64 {
        self.transitions
    }
}

/// Continuous dead zone: `0` inside `[-width, width]`, and the excess
/// `x - sign(x) * width` outside, so the output is continuous at the edge.
/// Non-finite input yields `NaN` (this is a pure function, not a filter).
pub fn dead_zone(x: f64, width: f64) -> f64 {
    if !x.is_finite() || !width.is_finite() || width < 0.0 {
        return f64::NAN;
    }
    if x > width {
        x - width
    } else if x < -width {
        x + width
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::vec;
    use std::vec::Vec;

    #[test]
    fn boundary_is_strict() {
        let mut f = DeadbandFilter::new(0.5).unwrap();
        assert!(f.push(0.0).is_report());
        assert!(!f.push(0.5).is_report()); // exactly width
        assert!(!f.push(-0.5).is_report());
        assert!(f.push(0.500_000_1).is_report());
    }

    #[test]
    fn drift_accumulates_against_last_reported() {
        let mut f = DeadbandFilter::new(1.0).unwrap();
        let reports: Vec<f64> = (0..=10)
            .filter_map(|i| f.push(i as f64 * 0.3).reported())
            .collect();
        // 0, then 1.2 (first >1 from 0), 2.4, ... drift cannot creep.
        assert_eq!(reports, vec![0.0, 1.2, 2.4]);
        assert!(f.stats().max_suppressed_error <= 1.0);
    }

    #[test]
    fn nan_never_poisons_reference() {
        let mut f = DeadbandFilter::new(1.0).unwrap();
        f.push(5.0);
        assert!(matches!(f.push(f64::NAN), Decision::Invalid { .. }));
        assert!(matches!(f.push(f64::INFINITY), Decision::Invalid { .. }));
        assert_eq!(f.last_reported(), Some(5.0));
        assert!(!f.push(5.5).is_report());
        assert_eq!(f.stats().invalid, 2);
    }

    #[test]
    fn heartbeat_bounds_staleness() {
        let mut f = DeadbandFilter::new(10.0).unwrap().with_max_silence(3);
        assert!(f.push(1.0).is_report());
        assert!(!f.push(1.0).is_report());
        assert!(!f.push(1.0).is_report());
        assert!(!f.push(1.0).is_report());
        match f.push(1.0) {
            Decision::Report { reason, .. } => assert_eq!(reason, ReportReason::Heartbeat),
            other => panic!("expected heartbeat, got {other:?}"),
        }
    }

    #[test]
    fn relative_width_scales() {
        let mut f = DeadbandFilter::with_relative(0.1, 0.01).unwrap();
        f.push(1000.0); // effective width = max(0.1, 10) = 10
        assert!(!f.push(1009.0).is_report());
        assert!(f.push(1011.0).is_report());
        assert!(DeadbandFilter::new(-1.0).is_err());
        assert!(DeadbandFilter::new(f64::NAN).is_err());
    }

    #[test]
    fn zero_width_reports_changes_only() {
        let mut f = DeadbandFilter::new(0.0).unwrap();
        assert!(f.push(2.0).is_report());
        assert!(!f.push(2.0).is_report());
        assert!(f.push(2.0 + 4.0 * f64::EPSILON).is_report());
    }

    #[test]
    fn int_filter_full_range() {
        let mut f = IntDeadbandFilter::new(10);
        assert_eq!(f.push(i64::MIN), Some(i64::MIN));
        assert_eq!(f.push(i64::MIN + 10), None); // exactly width
        assert_eq!(f.push(i64::MAX), Some(i64::MAX)); // i128 delta, no overflow
        assert_eq!(f.reported(), 2);
        assert_eq!(f.suppressed(), 1);
    }

    #[test]
    fn hysteresis_holds_between_thresholds() {
        let mut s = HysteresisSwitch::new(20.0, 25.0).unwrap();
        assert!(!s.push(24.9));
        assert!(s.push(25.0)); // >= high turns on
        assert!(s.push(20.1)); // holds
        assert!(!s.push(20.0)); // <= low turns off
        assert!(!s.push(f64::NAN)); // holds, no flap
        assert_eq!(s.transitions(), 2);
        assert!(HysteresisSwitch::new(25.0, 20.0).is_err());
    }

    #[test]
    fn dead_zone_is_continuous() {
        assert_eq!(dead_zone(0.5, 1.0), 0.0);
        assert_eq!(dead_zone(1.0, 1.0), 0.0);
        assert_eq!(dead_zone(2.5, 1.0), 1.5);
        assert_eq!(dead_zone(-2.5, 1.0), -1.5);
        assert!(dead_zone(f64::NAN, 1.0).is_nan());
    }

    #[test]
    fn suppressed_error_never_exceeds_width_property() {
        // Deterministic pseudo-random walk (LCG), no external crates.
        let mut state = 0x1234_5678_9abc_def0u64;
        let mut next = move || {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((state >> 33) as f64 / (1u64 << 31) as f64) - 1.0
        };
        let mut f = DeadbandFilter::new(0.25).unwrap();
        let mut x = 0.0;
        for _ in 0..100_000 {
            x += next() * 0.1;
            if let Decision::Suppress { error, .. } = f.push(x) {
                assert!(error.abs() <= 0.25);
            }
        }
        let st = f.stats();
        assert_eq!(st.seen, st.reported + st.suppressed);
        assert!(st.max_suppressed_error <= 0.25);
    }
}
