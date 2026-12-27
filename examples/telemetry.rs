//! A temperature sensor reporting only real changes, with a heartbeat.
use deadband_filter::{DeadbandFilter, Decision};
fn main() {
    let mut f = DeadbandFilter::new(0.2).unwrap().with_max_silence(5);
    for t in [
        20.0, 20.1, 20.15, 20.3, 20.35, 20.4, 20.4, 20.4, 20.4, 20.4, 20.4, 21.0,
    ] {
        match f.push(t) {
            Decision::Report { value, reason, .. } => println!("report {value:.2} ({reason:?})"),
            Decision::Suppress { error, .. } => {
                println!("suppress (receiver off by {error:+.2}, bound 0.20)")
            }
            Decision::Invalid { value } => println!("invalid {value}"),
        }
    }
}
