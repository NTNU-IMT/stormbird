// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! **Temporary** reference harness for the motion rework (see `plans/motion_rework.md`, step 0 and
//! "Verification", and `reference_data/motion_rework/README.md`).
//!
//! The harness checks that the rework preserves the results of the code from before the rework,
//! which is tagged `motion-rework-reference` in git. It is removed in the last step of the rework.
//!
//! - `case.rs`: the format of the case files (independent of the API).
//! - `adapter.rs`: turns a case into API calls, and the results into the neutral output format.
//!   This is the only part that is rewritten when the API changes.
//! - `output.rs`: the neutral output format and the comparison with tolerances.

pub mod case;
pub mod output;
pub mod adapter;

use std::path::PathBuf;

use crate::test_utils::tolerance;

use case::*;
use output::*;
use adapter::*;

/// Relative tolerance of the comparison, see `output::compare`.
///
/// With double precision, all series are compared with `1e-9`. With single precision, the
/// comparison against the double precision reference is a sanity check only: the series that only
/// depend on the motion and the geometry are compared with `1e-4`, while the results of the
/// solvers are compared with `1e-2`, as the solvers amplify round-off a lot in some cases, e.g.,
/// close to stall. This still catches errors in the frames, which give differences of order one.
fn relative_tolerance(name: &str) -> f64 {
    if cfg!(feature = "single_precision") {
        if is_motion_series(name) { 1e-4 } else { 1e-2 }
    } else {
        1e-9
    }
}

/// Absolute tolerance for groups that are zero in the reference
const ZERO_TOLERANCE: f64 = tolerance(1e-12, 1e-5) as f64;

fn reference_path(case_name: &str) -> PathBuf {
    data_dir().join("reference").join(format!("{}.json", case_name))
}

/// Cases selected with the environment variable `MOTION_REWORK_CASES` (comma separated names), or
/// all cases if it is not set
fn selected_cases() -> Vec<Case> {
    let cases = read_all_cases();

    match std::env::var("MOTION_REWORK_CASES") {
        Ok(names) if !names.trim().is_empty() => {
            let names: Vec<&str> = names.split(',').map(|name| name.trim()).collect();

            for name in &names {
                assert!(
                    cases.iter().any(|case| case.name == *name),
                    "Unknown case in MOTION_REWORK_CASES: {}", name
                );
            }

            cases.into_iter().filter(|case| names.contains(&case.name.as_str())).collect()
        },
        _ => cases,
    }
}

/// Runs the cases in parallel threads, as each case is independent
fn run_cases(cases: &[Case]) -> Vec<CaseOutput> {
    std::thread::scope(|scope| {
        let handles: Vec<_> = cases.iter()
            .map(|case| scope.spawn(move || run_case_all_outputs(case)))
            .collect();

        handles.into_iter().map(|handle| handle.join().unwrap()).collect()
    })
}

#[test]
/// Compares all cases (or the cases in `MOTION_REWORK_CASES`) with the reference data
fn motion_rework_reference_matches() {
    let cases: Vec<Case> = selected_cases().into_iter()
        .filter(|case| case.single_precision_check || !cfg!(feature = "single_precision"))
        .collect();

    assert!(!cases.is_empty());

    let outputs = run_cases(&cases);

    // The new outputs can be written to a folder for inspection, e.g., to compare with the
    // reference in Python
    if let Ok(dir) = std::env::var("MOTION_REWORK_OUTPUT_DIR") {
        std::fs::create_dir_all(&dir).unwrap();

        for output in &outputs {
            output.write_to_file(&PathBuf::from(&dir).join(format!("{}.json", output.case)));
        }
    }

    let mut errors = Vec::new();

    for (case, output) in cases.iter().zip(&outputs) {
        let reference = CaseOutput::from_file(&reference_path(&case.name));

        assert_eq!(reference.format_version, FORMAT_VERSION);

        errors.extend(compare(&reference, output, &relative_tolerance, ZERO_TOLERANCE));
    }

    assert!(
        errors.is_empty(),
        "{} differences from the reference:\n{}", errors.len(), errors.join("\n")
    );
}

#[test]
#[ignore]
/// Generates the reference data from the current code. Run with
///
/// `cargo test --release generate_motion_rework_reference -- --ignored`
///
/// Only to be run at the tagged commit (all cases), or in a bug-fix commit for the cases that the
/// fix affects (selected with `MOTION_REWORK_CASES`), which must then be recorded in
/// `manifest.json`.
fn generate_motion_rework_reference() {
    assert!(
        !cfg!(feature = "single_precision"),
        "The reference data must be generated with double precision"
    );

    let cases = selected_cases();

    std::fs::create_dir_all(data_dir().join("reference")).unwrap();

    for output in run_cases(&cases) {
        output.write_to_file(&reference_path(&output.case));
    }
}

#[test]
/// Every case file has a reference file and vice versa, and the bug numbers in the cases are in
/// the table of known bugs in the plan
fn motion_rework_reference_files_are_consistent() {
    let cases = read_all_cases();

    let reference_dir = data_dir().join("reference");

    let mut reference_names: Vec<String> = std::fs::read_dir(&reference_dir)
        .unwrap()
        .map(|entry| entry.unwrap().path())
        .filter(|path| path.extension().is_some_and(|ext| ext == "json"))
        .map(|path| path.file_stem().unwrap().to_str().unwrap().to_string())
        .collect();

    reference_names.sort();

    let case_names: Vec<String> = cases.iter().map(|case| case.name.clone()).collect();

    assert_eq!(case_names, reference_names);

    for case in &cases {
        for change in &case.expected_changes {
            assert!(
                (1..=11).contains(&change.bug),
                "Unknown bug number {} in {}", change.bug, case.name
            );
        }
    }
}
