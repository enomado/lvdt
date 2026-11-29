//! Records of the coupled transient model `scripts/physical_firmware_study.py`
//! shared by host tests: terminal waveforms in input-plane volts with the
//! readout setup and the independent projection of each case.

// Each test crate that includes this module reads a different part of a record.
#![allow(dead_code)]

use std::process::Command;

use lvdt::firmware::ReadoutMode;
use lvdt::lut::LUT_LEN;

/// Front end of one model case: readout topology, whether the signal sits on
/// B, the phase of the positive response and the fixed gain of each input
/// before the PGA.
pub struct ReadoutSetup {
    pub mode:  ReadoutMode,
    pub swap:  bool,
    pub phase: f32,
    pub fixed: [f64; 2],
}

/// CSV records of `scripts/physical_firmware_study.py` with the given arguments.
pub fn model_fixture(args: &[&str]) -> String {
    let output = Command::new("python3")
        .env("PYTHONDONTWRITEBYTECODE", "1")
        .arg(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/scripts/physical_firmware_study.py"
        ))
        .args(args)
        .output()
        .expect("Python 3 coupled transient model");
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    String::from_utf8(output.stdout).unwrap()
}

/// History behind a travel point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TravelPass {
    /// `travel`: periodic solution from the demagnetized state, no memory.
    Independent,
    /// `travel-passes`: the core moved up from −70 µm, or back down from
    /// +70 µm, with the material state carried between positions.
    Up,
    Down,
}

/// One stationary position of a saturated travel sweep.
pub struct TravelPoint {
    pub pass:        TravelPass,
    /// Where the core stands.
    pub position_um: f64,
    /// The plateau the travel meant to reach. It differs from `position_um`
    /// only on the down pass of `travel-passes --backlash-um B`, by B.
    pub plateau_um:  f64,
    /// Part of the calibration table; the other positions only check it.
    pub fit:         bool,
    pub setup:       ReadoutSetup,
    /// Independent floating projection of the same terminal samples: the
    /// Separate ratio, or the Midpoint in-phase ratio MI.
    pub expected:    f64,
    /// The Midpoint quadrature ratio MQ of the same projection, 0 for Separate.
    pub quadrature:  f64,
    /// Largest |J|/Js of any magnetic path over the period.
    pub saturation:  f64,
    /// One period of terminal volts on inputs A and B, `LUT_LEN` samples.
    pub samples:     Vec<[f64; 2]>,
}

/// Travel points of the model run with `args`: `["travel"]`,
/// `["travel-passes"]` or `["travel-passes", "--backlash-um", B]`.
pub fn travel_points(args: &[&str]) -> Vec<TravelPoint> {
    let points = travel_records(&model_fixture(args));
    assert_eq!(points.len(), if args == ["travel"] { 28 } else { 56 });
    assert!(points.iter().all(|p| p.samples.len() == LUT_LEN));
    points
}

/// Parses `travel` or `travel-passes` records. A `pass` record carries the
/// direction as an extra third field and the plateau coordinate as the last
/// one; the fields between match `travel`.
pub fn travel_records(text: &str) -> Vec<TravelPoint> {
    let mut points = Vec::<TravelPoint>::new();
    for line in text.lines() {
        let f: Vec<_> = line.split(',').collect();
        let number = |k: usize| f[k].parse::<f64>().unwrap();
        let (pass, at) = match (f[0], f.get(2).copied()) {
            ("travel", _) => (TravelPass::Independent, 2),
            ("pass", Some("up")) => (TravelPass::Up, 3),
            ("pass", Some("down")) => (TravelPass::Down, 3),
            ("sample", _) => {
                points.last_mut().unwrap().samples.push([number(1), number(2)]);
                continue;
            }
            _ => panic!("unknown travel record {line}"),
        };
        assert_eq!(
            f.len(),
            at + if pass == TravelPass::Independent { 8 } else { 9 },
            "{line}"
        );
        points.push(TravelPoint {
            pass,
            position_um: number(at),
            plateau_um: if pass == TravelPass::Independent {
                number(at)
            } else {
                number(at + 8)
            },
            fit: f[at + 1] == "1",
            setup: ReadoutSetup {
                mode:  if f[1] == "separate" {
                    ReadoutMode::Separate
                } else {
                    ReadoutMode::Midpoint
                },
                swap:  false,
                phase: number(at + 2) as f32,
                fixed: [number(at + 3), number(at + 4)],
            },
            expected: number(at + 5),
            quadrature: number(at + 6),
            saturation: number(at + 7),
            samples: Vec::new(),
        });
    }
    points
}
