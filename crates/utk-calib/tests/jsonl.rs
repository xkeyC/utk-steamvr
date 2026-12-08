//! save_jsonl output reads back unchanged (map-frame trackers are not re-timed).

use utk_calib::{Recording, Sample, load_jsonl, save_jsonl};

#[test]
fn round_trip() {
    let mut rec = Recording::default();
    // Tracker samples 1 ms apart would be merged into batches if they were re-timed.
    for i in 0..50i64 {
        let s = Sample {
            t_ns: 1_000_000_000 + i * 1_000_000,
            pos: [0.1 * i as f64, -0.25, 1.5],
            rot: [0.0, 0.38268343236508984, 0.0, 0.9238795325112867],
        };
        rec.controllers.entry("ctrl".into()).or_default().push(s);
        rec.trackers.entry("trk".into()).or_default().push(s);
    }
    let path =
        std::env::temp_dir().join(format!("utk-calib-roundtrip-{}.jsonl", std::process::id()));
    save_jsonl(&rec, &path).unwrap();
    let back = load_jsonl(&path).unwrap();
    std::fs::remove_file(&path).ok();
    // serde_json's default float parser may be off by one ulp.
    let close = |a: &[Sample], b: &[Sample]| {
        a.len() == b.len()
            && a.iter().zip(b).all(|(a, b)| {
                a.t_ns == b.t_ns
                    && a.pos
                        .iter()
                        .chain(&a.rot)
                        .zip(b.pos.iter().chain(&b.rot))
                        .all(|(x, y)| (x - y).abs() < 1e-12)
            })
    };
    assert!(close(&back.controllers["ctrl"], &rec.controllers["ctrl"]));
    assert!(close(&back.trackers["trk"], &rec.trackers["trk"]));
}
