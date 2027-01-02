// SPDX-License-Identifier: LicenseRef-MITNC-1.1
//! One-shot read-only survey of a Tesla P100's PMU rails and clocks over the retained
//! post-start transport.
//!
//! The survey sends only two read-only request kinds: `VOLT_RAIL_GET_VOLTAGE` for rails 0 and 1,
//! then `CLK_MEASURE` for the four report domains. It sends no SET, no `VOLT_LOAD` or `CLK_LOAD`,
//! and writes no clock or voltage register. Every reply must be clean and carry a plausible value;
//! on any failure the survey stops and sends nothing further. Readiness asks for the board-table
//! setup (`TableSetup::Required`): until the P100 VOLT/THERM/CLK board-table encoders exist,
//! [`survey_session`] refuses with [`SurveyError::TableEncoders`] before any request (the signed
//! start has not sent the stock table SETs or `VOLT_LOAD` those reads depend on). A clean firmware
//! refusal stops only the survey and leaves the session and shared transport usable; transport,
//! framing, timeout and voltage failures mark the session and stop the PMU through [`PostStart`]
//! as for other post-start requests (matching the board-power I2C path).
use super::{
    gp100_clock_move::{readiness_parts, NotReady as MoveNotReady, TableSetup},
    gp100_clock_plan::CLOCKS,
    gp100_operating_point::{build_clk_measure_rpc, parse_clk_measure_reply, RAILS},
    gp100_secure_boot::{Error as PostStartError, Host, PostStart, Session},
    pmu_fbq::Transport,
    pmu_volt::{build_volt_rail_get_voltage_rpc, parse_volt_rail_get_voltage_reply},
};
use nv_rs_abi::NvStatus;

/// The four report clock domains (2x), in the order of [`Survey::clocks_khz`].
pub const DOMAINS: [u32; 4] = CLOCKS;
/// Broad plausibility bound for a rail reply in µV (5 V). This is not a regulator limit: only
/// zero and clearly corrupt values are refused.
pub const RAIL_MAX_UV: u32 = 5_000_000;
/// Broad plausibility bound for a measured clock in kHz (10 GHz). This is not a clock-plan limit.
pub const CLOCK_MAX_KHZ: u32 = 10_000_000;

/// A completed survey: rails 0 and 1 in µV, then the four domains in kHz.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Survey {
    pub rails_uv: [u32; RAILS],
    pub clocks_khz: [u32; DOMAINS.len()],
}

/// The request a survey error happened on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request {
    Rail(u8),
    Clock(usize),
}

impl Request {
    const fn slot(self) -> u32 {
        match self {
            Self::Rail(rail) => rail as u32,
            Self::Clock(index) => 2 + index as u32,
        }
    }
}

/// Why the survey stopped. Every variant leaves the caller a closed survey; a clean firmware
/// refusal or an implausible reply leaves the session and transport usable, while a transport,
/// framing, timeout or voltage failure marks the session through [`PostStart`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SurveyError {
    /// No running signed session or no ready retained transport; no request was sent.
    NotReady,
    /// The caller needs the VOLT/THERM/CLK board tables uploaded before a read, and their P100
    /// encoders are not proven in this tree; no request was sent.
    TableEncoders,
    /// The request timed out; the session was marked failed and the PMU stopped.
    Timeout(Request),
    /// The PMU answered with a clean reply that refused the request (a non-OK status or a nonzero
    /// firmware status byte); the session and transport stay usable and no request follows.
    Refused(Request, NvStatus),
    /// The transport, framing, HALT or voltage baseline check failed; the session was marked failed
    /// and the PMU stopped.
    Transport(Request),
    /// The rail reply was zero or outside the broad sanity bound.
    RailRange { rail: u8, uv: u32 },
    /// The clock reply did not echo the requested domain bit or could not be read.
    ClockReply { index: usize, domain: u32 },
    /// The clock reply was zero or outside the broad sanity bound.
    ClockRange { index: usize, khz: u32 },
}

impl SurveyError {
    /// Compact code for the bring-up note: bits 8..15 name the failure kind, the low byte the
    /// request slot (0..1 rails, 2..5 clocks) or rail/clock index.
    pub const fn code(self) -> u32 {
        const NOT_READY: u32 = 1;
        const TIMEOUT: u32 = 2;
        const REFUSED: u32 = 3;
        const TRANSPORT: u32 = 4;
        const RAIL_RANGE: u32 = 5;
        const CLOCK_REPLY: u32 = 6;
        const CLOCK_RANGE: u32 = 7;
        const TABLE_ENCODERS: u32 = 8;
        match self {
            Self::NotReady => NOT_READY << 8,
            Self::TableEncoders => TABLE_ENCODERS << 8,
            Self::Timeout(request) => (TIMEOUT << 8) | request.slot(),
            Self::Refused(request, _) => (REFUSED << 8) | request.slot(),
            Self::Transport(request) => (TRANSPORT << 8) | request.slot(),
            Self::RailRange { rail, .. } => (RAIL_RANGE << 8) | rail as u32,
            Self::ClockReply { index, .. } => (CLOCK_REPLY << 8) | index as u32,
            Self::ClockRange { index, .. } => (CLOCK_RANGE << 8) | index as u32,
        }
    }
}

fn exchange<F>(call: &mut F, request: &mut [u8], which: Request) -> Result<(), SurveyError>
where
    F: FnMut(&mut [u8]) -> Result<(NvStatus, u8), PostStartError>,
{
    match call(request) {
        Ok((status, firmware)) if status == NvStatus::OK && firmware == 0 => Ok(()),
        Ok((status, _)) => Err(SurveyError::Refused(which, status)),
        Err(PostStartError::Timeout) => Err(SurveyError::Timeout(which)),
        Err(_) => Err(SurveyError::Transport(which)),
    }
}

/// Runs the read-only survey over a caller-supplied request function. Stops at the first bad
/// reply: no request follows a failure.
pub fn survey_with<F>(mut call: F) -> Result<Survey, SurveyError>
where
    F: FnMut(&mut [u8]) -> Result<(NvStatus, u8), PostStartError>,
{
    let mut rails_uv = [0u32; RAILS];
    for (index, slot) in rails_uv.iter_mut().enumerate() {
        let rail = index as u8;
        let mut request = build_volt_rail_get_voltage_rpc(rail);
        exchange(&mut call, &mut request, Request::Rail(rail))?;
        let uv = parse_volt_rail_get_voltage_reply(&request);
        if !(1..=RAIL_MAX_UV).contains(&uv) {
            return Err(SurveyError::RailRange { rail, uv });
        }
        *slot = uv;
    }
    let mut clocks_khz = [0u32; DOMAINS.len()];
    for (index, (slot, domain)) in clocks_khz.iter_mut().zip(DOMAINS).enumerate() {
        let Some(mut request) = build_clk_measure_rpc(domain) else {
            return Err(SurveyError::ClockReply { index, domain });
        };
        exchange(&mut call, &mut request, Request::Clock(index))?;
        let Some(khz) = parse_clk_measure_reply(&request, domain) else {
            return Err(SurveyError::ClockReply { index, domain });
        };
        if !(1..=CLOCK_MAX_KHZ).contains(&khz) {
            return Err(SurveyError::ClockRange { index, khz });
        }
        *slot = khz;
    }
    Ok(Survey {
        rails_uv,
        clocks_khz,
    })
}

/// Runs the read-only survey through a running signed session. Readiness requires the board
/// tables ([`TableSetup::Required`]): while the P100 VOLT/THERM/CLK board-table encoders are
/// unproven it refuses with [`SurveyError::TableEncoders`] and sends no request; a session or
/// transport that is not ready refuses with [`SurveyError::NotReady`] and sends no request.
pub fn survey_session<H: Host>(
    session: &mut Session,
    transport: &mut Transport,
    host: &mut H,
) -> Result<Survey, SurveyError> {
    readiness_parts(session, transport, TableSetup::Required).map_err(|refusal| match refusal {
        MoveNotReady::TableEncoders => SurveyError::TableEncoders,
        _ => SurveyError::NotReady,
    })?;
    let mut post = session
        .post_start(transport)
        .map_err(|_| SurveyError::NotReady)?;
    survey_post_start(&mut post, host)
}

/// Runs the read-only survey through a retained post-start session whose readiness the caller has
/// checked (see [`survey_session`]). A clean firmware refusal stops only the survey and leaves the
/// session and transport usable; transport, framing, timeout and voltage failures fail closed
/// through [`PostStart`]; an out-of-range reply stops only the survey.
pub fn survey_post_start<H: Host>(
    post: &mut PostStart<'_, '_>,
    host: &mut H,
) -> Result<Survey, SurveyError> {
    survey_with(|request| post.call_reply(host, request, 0))
}

#[cfg(test)]
#[path = "gp100_pmu_survey_tests.rs"]
mod tests;
