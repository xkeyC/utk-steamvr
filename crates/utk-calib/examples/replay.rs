//! Runs detection and the solve on a saved recording, e.g. a calibration attempt that
//! utk-calibrate kept in `~/.local/state/utk-steamvr/attempts/`:
//!
//!     cargo run --release -p utk-calib --example replay -- <file.jsonl>

use utk_calib::{SolveOptions, detect, load_jsonl, progress, solve_with};

fn main() {
    let path = std::env::args()
        .nth(1)
        .expect("usage: replay <recording.jsonl>");
    let rec = load_jsonl(&path).expect("reading the recording");
    for (kind, map) in [("controller", &rec.controllers), ("tracker", &rec.trackers)] {
        for (serial, v) in map {
            let span = v.last().map_or(0, |l| l.t_ns - v[0].t_ns) as f64 / 1e9;
            println!(
                "{kind} {serial}: {} samples over {span:.1} s ({:.0} Hz)",
                v.len(),
                v.len() as f64 / span.max(1e-9)
            );
        }
    }
    let dets = detect(&rec);
    for d in &dets {
        println!(
            "  {} x {}: corr {:+.3} lag {:+.0} ms",
            d.controller, d.tracker, d.correlation, d.lag_ms
        );
    }
    let Some(best) = dets.first() else {
        println!("no pair");
        return;
    };
    let p = progress(&rec, best);
    println!(
        "held {:.1} s, rotation diversity {:.2}, ready {}",
        p.held_seconds, p.rotation_diversity, p.ready
    );
    for drift in [true, false] {
        let opt = SolveOptions {
            drift,
            ..Default::default()
        };
        match solve_with(&rec, best, &opt) {
            Ok(s) => println!(
                "drift {drift}: {:.1} mm, {:.2}°, lag {:+.1} ms, {} samples, parts differ by {:.2}° / {:.1} mm, yaw {:.1}°, t {:?}",
                s.rms_mm,
                s.rot_median_deg,
                s.lag_ms,
                s.samples,
                s.split_yaw_deg,
                s.split_translation_mm,
                utk_calib::yaw_deg(&s.rotation),
                s.translation
            ),
            Err(e) => println!("drift {drift}: {e}"),
        }
    }
}
