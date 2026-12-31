extern crate std;

use super::*;
use std::vec::Vec;

/// Reads `readings` one second apart from `start`, returning the decisions that were not
/// `None` with the second they came at.
fn run(ceiling: &mut Ceiling, start: u64, readings: &[Option<u32>]) -> Vec<(u64, Decision)> {
    readings
        .iter()
        .enumerate()
        .map(|(index, &reading)| {
            let now = start + 1000 * index as u64;
            (now, ceiling.reading(reading, now))
        })
        .filter(|(_, decision)| *decision != Decision::None)
        .collect()
}

#[test]
fn the_threshold_is_the_recorded_slowdown_temperature() {
    let ceiling = Ceiling::NEW;
    assert_eq!(ceiling.threshold(), 82);
    assert_eq!(SLOWDOWN_C, 82);
    assert_eq!(TRIP_READINGS, 3);
    assert_eq!((RELEASE_BELOW_C, RELEASE_MS), (5, 30_000));
}

#[test]
fn three_readings_in_a_row_clamp_the_floor_and_a_stray_one_does_not() {
    let mut ceiling = Ceiling::NEW;
    // 81 C is below the threshold; two readings at 82 then one below do not trip.
    let mut readings = std::vec![Some(81); 10];
    readings.extend([Some(82), Some(83), Some(81), Some(82), Some(82)]);
    assert!(run(&mut ceiling, 0, &readings).is_empty());
    assert!(!ceiling.engaged());
    assert_eq!(ceiling.apply(49, 20), 49);
    // The third in a row engages.
    assert_eq!(
        ceiling.reading(Some(82), 20_000),
        Decision::Engaged { celsius: 82 }
    );
    assert!(ceiling.engaged());
    assert_eq!(ceiling.apply(49, 20), 20);
    // A ceiling already below the floor (the idle drop's rung 0) stays as it is.
    assert_eq!(ceiling.apply(5, 20), 5);
    // Nothing changes while the temperature is still at or above the threshold.
    assert_eq!(ceiling.reading(Some(84), 21_000), Decision::None);
}

#[test]
fn the_release_needs_30_s_five_degrees_under() {
    let mut ceiling = Ceiling::NEW;
    run(&mut ceiling, 0, &[Some(84); 3]);
    assert!(ceiling.engaged());
    // 78 C is not 5 C under 82 C: held.
    assert!(run(&mut ceiling, 3_000, &[Some(78); 60]).is_empty());
    assert!(ceiling.engaged());
    // 77 C for 30 s: released at the reading 30 s after the first cool one; one warm
    // reading (79 C) starts the 30 s again.
    let mut cool = std::vec![Some(77); 30];
    cool.push(Some(79));
    cool.extend(std::vec![Some(77); 31]);
    let decisions = run(&mut ceiling, 100_000, &cool);
    assert_eq!(
        decisions,
        [(
            100_000 + 61_000,
            Decision::Released {
                celsius: 77,
                peak: 84,
                ms: 161_000 - 2_000
            }
        )]
    );
    assert!(!ceiling.engaged());
}

#[test]
fn an_invalid_reading_neither_trips_nor_releases() {
    let mut ceiling = Ceiling::NEW;
    let decisions = run(
        &mut ceiling,
        0,
        &[Some(82), Some(82), None, None, Some(82), Some(83), Some(82)],
    );
    // The invalid reading resets the consecutive count: `Lost` once, then the third valid
    // reading in a row after it engages.
    assert_eq!(
        decisions,
        [
            (2_000, Decision::Lost),
            (6_000, Decision::Engaged { celsius: 82 })
        ]
    );
    assert!(ceiling.engaged());
    // Engaged: a minute of invalid readings keeps the ceiling, then 30 s at 77 C releases.
    let mut readings = std::vec![None; 60];
    readings.extend(std::vec![Some(77); 31]);
    let decisions = run(&mut ceiling, 7_000, &readings);
    assert_eq!(decisions.len(), 2);
    assert_eq!(decisions[0], (7_000, Decision::Lost));
    assert!(matches!(
        decisions[1].1,
        Decision::Released { celsius: 77, .. }
    ));
    assert!(!ceiling.engaged());
    // Not engaged: invalid readings report `Lost` once and never trip.
    let mut ceiling = Ceiling::NEW;
    assert_eq!(
        run(&mut ceiling, 0, &[Some(82), Some(82), None, Some(82), None]),
        [(2_000, Decision::Lost), (4_000, Decision::Lost)]
    );
    assert!(!ceiling.engaged());
}

#[test]
fn the_ceiling_stays_small() {
    assert!(core::mem::size_of::<Ceiling>() <= 64);
}
