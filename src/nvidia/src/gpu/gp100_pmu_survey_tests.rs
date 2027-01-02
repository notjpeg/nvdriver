// SPDX-License-Identifier: LicenseRef-MITNC-1.1
extern crate std;

use super::*;
use crate::{
    gpu::{
        gp100_operating_point::{
            build_clk_measure_rpc, parse_clk_measure_reply, CLK_MEASURE_BYTES, FUNC_CLK_MEASURE,
        },
        gp100_secure_boot::Error as PostStartError,
        pmu_clk_groups::UNIT_CLK,
        pmu_volt::{FUNC_VOLT_RAIL_GET_VOLTAGE, UNIT_VOLT},
    },
    le::idx,
};
use nv_rs_abi::NvStatus;
use std::vec::Vec;

const RAILS_UV: [u32; RAILS] = [668_750, 681_250];
const CLOCKS_KHZ: [u32; 4] = [810_000, 1_544_000, 1_544_000, 1_670_000];

#[derive(Clone, Copy)]
enum Failure {
    Timeout,
    Transport,
    Status(NvStatus, u8),
}

struct FakePmu {
    rails_uv: [u32; RAILS],
    clocks_khz: [u32; 4],
    /// `(unit, function, bytes, word at +0x10, word at +0x14)`.
    sent: Vec<(u8, u8, usize, u32, u32)>,
    fail: Option<(usize, Failure)>,
    wrong_echo: Option<usize>,
}

impl FakePmu {
    fn new() -> Self {
        Self {
            rails_uv: RAILS_UV,
            clocks_khz: CLOCKS_KHZ,
            sent: Vec::new(),
            fail: None,
            wrong_echo: None,
        }
    }

    fn call(&mut self, request: &mut [u8]) -> Result<(NvStatus, u8), PostStartError> {
        let index = self.sent.len();
        let unit = request[1];
        let function = request[2];
        let p10 = idx::u32(request, 0x10);
        let p14 = idx::u32(request, 0x14);
        self.sent.push((unit, function, request.len(), p10, p14));
        if let Some((at, failure)) = self.fail {
            if at == index {
                return match failure {
                    Failure::Timeout => Err(PostStartError::Timeout),
                    Failure::Transport => Err(PostStartError::Voltage),
                    Failure::Status(status, firmware) => Ok((status, firmware)),
                };
            }
        }
        if (unit, function) == (UNIT_VOLT, FUNC_VOLT_RAIL_GET_VOLTAGE) {
            let rail = usize::from(request[0x14]);
            let uv = self.rails_uv.get(rail).copied().unwrap_or(0);
            idx::put_u32(request, 0x10, uv);
        } else if (unit, function) == (UNIT_CLK, FUNC_CLK_MEASURE) {
            let domain = idx::u32(request, 0x10);
            let slot = DOMAINS.iter().position(|known| *known == domain);
            if let Some(slot) = slot {
                let at = 0x14 + 4 * domain.trailing_zeros() as usize;
                idx::put_u32(request, at, self.clocks_khz[slot]);
            }
            if self.wrong_echo == Some(index) {
                idx::put_u32(request, 0x10, 0);
            }
        }
        Ok((NvStatus::OK, 0))
    }
}

#[test]
fn survey_reads_rails_then_clocks_in_order() {
    let mut pmu = FakePmu::new();
    let survey = survey_with(|request| pmu.call(request)).unwrap();
    assert_eq!(survey.rails_uv, RAILS_UV);
    assert_eq!(survey.clocks_khz, CLOCKS_KHZ);
    assert_eq!(
        pmu.sent,
        [
            (UNIT_VOLT, FUNC_VOLT_RAIL_GET_VOLTAGE, 0x18, 0, 0),
            (UNIT_VOLT, FUNC_VOLT_RAIL_GET_VOLTAGE, 0x18, 0, 1),
            (UNIT_CLK, FUNC_CLK_MEASURE, CLK_MEASURE_BYTES, 0x1000, 0),
            (UNIT_CLK, FUNC_CLK_MEASURE, CLK_MEASURE_BYTES, 0x4000, 0),
            (UNIT_CLK, FUNC_CLK_MEASURE, CLK_MEASURE_BYTES, 0x2000, 0),
            (UNIT_CLK, FUNC_CLK_MEASURE, CLK_MEASURE_BYTES, 0x8000, 0),
        ]
    );
}

#[test]
fn clock_measure_builders_and_parsers_validate_domain_bits() {
    for domain in DOMAINS {
        let rpc = build_clk_measure_rpc(domain).unwrap();
        assert_eq!((rpc[1], rpc[2]), (UNIT_CLK, FUNC_CLK_MEASURE));
        assert_eq!(idx::u32(&rpc, 0x10), domain);
        let bit = domain.trailing_zeros() as usize;
        let mut reply = rpc;
        let expected = 1_000_000 + bit as u32;
        idx::put_u32(&mut reply, 0x14 + 4 * bit, expected);
        assert_eq!(parse_clk_measure_reply(&reply, domain), Some(expected));
    }
    for bad in [0, 3, 0x1001, 0x5000, 0xffff_ffff] {
        assert_eq!(build_clk_measure_rpc(bad), None, "{bad:#x}");
    }
    // A reply must echo the requested single-bit domain.
    let mut reply = build_clk_measure_rpc(0x4000).unwrap();
    idx::put_u32(&mut reply, 0x10, 0x1000);
    idx::put_u32(&mut reply, 0x14 + 4 * 14, 1_544_000);
    assert_eq!(parse_clk_measure_reply(&reply, 0x4000), None);
    assert_eq!(parse_clk_measure_reply(&reply, 0), None);
}

#[test]
fn survey_accepts_only_plausible_rail_and_clock_values() {
    let mut pmu = FakePmu::new();
    pmu.rails_uv = [1, RAIL_MAX_UV];
    pmu.clocks_khz = [1, CLOCK_MAX_KHZ, 405_000, 835_000];
    let survey = survey_with(|request| pmu.call(request)).unwrap();
    assert_eq!(survey.rails_uv, [1, RAIL_MAX_UV]);
    assert_eq!(survey.clocks_khz, pmu.clocks_khz);
}

#[test]
fn survey_stops_at_the_first_out_of_range_reply() {
    for (rails, clocks, expected) in [
        (
            [0, 681_250],
            CLOCKS_KHZ,
            SurveyError::RailRange { rail: 0, uv: 0 },
        ),
        (
            [RAIL_MAX_UV + 1, 681_250],
            CLOCKS_KHZ,
            SurveyError::RailRange {
                rail: 0,
                uv: RAIL_MAX_UV + 1,
            },
        ),
        (
            [668_750, 0],
            CLOCKS_KHZ,
            SurveyError::RailRange { rail: 1, uv: 0 },
        ),
        (
            [668_750, 681_250],
            [0, 1_544_000, 1_544_000, 1_670_000],
            SurveyError::ClockRange { index: 0, khz: 0 },
        ),
        (
            [668_750, 681_250],
            [810_000, 1_544_000, CLOCK_MAX_KHZ + 1, 1_670_000],
            SurveyError::ClockRange {
                index: 2,
                khz: CLOCK_MAX_KHZ + 1,
            },
        ),
    ] {
        let mut pmu = FakePmu::new();
        pmu.rails_uv = rails;
        pmu.clocks_khz = clocks;
        assert_eq!(survey_with(|request| pmu.call(request)), Err(expected));
        let expected_sent = match expected {
            SurveyError::RailRange { rail, .. } => usize::from(rail) + 1,
            SurveyError::ClockRange { index, .. } => RAILS + index + 1,
            _ => unreachable!(),
        };
        assert_eq!(pmu.sent.len(), expected_sent);
    }
}

#[test]
fn survey_rejects_a_clock_reply_for_another_domain() {
    let mut pmu = FakePmu::new();
    pmu.wrong_echo = Some(RAILS + 1);
    let error = survey_with(|request| pmu.call(request)).unwrap_err();
    assert_eq!(
        error,
        SurveyError::ClockReply {
            index: 1,
            domain: DOMAINS[1]
        }
    );
    assert_eq!(pmu.sent.len(), RAILS + 2);
}

#[test]
fn survey_maps_failures_and_sends_nothing_after_them() {
    for (at, failure, expected) in [
        (0, Failure::Timeout, SurveyError::Timeout(Request::Rail(0))),
        (
            1,
            Failure::Status(NvStatus(0x14), 0x30),
            SurveyError::Refused(Request::Rail(1), NvStatus(0x14)),
        ),
        (
            3,
            Failure::Transport,
            SurveyError::Transport(Request::Clock(1)),
        ),
        (5, Failure::Timeout, SurveyError::Timeout(Request::Clock(3))),
    ] {
        let mut pmu = FakePmu::new();
        pmu.fail = Some((at, failure));
        assert_eq!(survey_with(|request| pmu.call(request)), Err(expected));
        assert_eq!(pmu.sent.len(), at + 1);
    }
}

#[test]
fn survey_error_codes_name_the_failure_and_slot() {
    assert_eq!(SurveyError::NotReady.code(), 0x0100);
    assert_eq!(SurveyError::TableEncoders.code(), 0x0800);
    assert_eq!(SurveyError::Timeout(Request::Rail(0)).code(), 0x0200);
    assert_eq!(SurveyError::Timeout(Request::Clock(1)).code(), 0x0203);
    assert_eq!(
        SurveyError::Refused(Request::Rail(1), NvStatus(0x14)).code(),
        0x0301
    );
    assert_eq!(SurveyError::Transport(Request::Clock(2)).code(), 0x0404);
    assert_eq!(SurveyError::RailRange { rail: 1, uv: 0 }.code(), 0x0501);
    assert_eq!(
        SurveyError::ClockReply {
            index: 2,
            domain: 0x2000
        }
        .code(),
        0x0602
    );
    assert_eq!(SurveyError::ClockRange { index: 3, khz: 0 }.code(), 0x0703);
}
