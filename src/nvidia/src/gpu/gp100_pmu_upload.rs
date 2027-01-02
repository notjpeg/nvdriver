//! Pure Tesla P100 (GP100) PMU table-upload request plan, proven-envelope
//! builders, refusal-only payload dispatch and full stock-order readiness.
//!
//! Scope: pure metadata and byte builders only. Nothing here touches a GPU
//! register, BAR0, a PMU transport or command memory, and there is no live
//! caller. [`live_emit`] always refuses (`NotWired` for proven payloads,
//! `UnprovenEncoder` for unproven or observed-only payloads/bodies) and never
//! writes to its sink; [`emit_set_payload`] forwards only the proven
//! PERF/PMGR VBIOS encoders (#1..#9); the `#16` GPIO pin-table body is
//! encoded by [`gp100_voltage::encode_gpio_pin_table`](super::gp100_voltage::encode_gpio_pin_table)
//! in the guarded experiment, and every other request refuses without writing.
//!
//! Evidence:
//! - `[O]`/`[A]` the 41-request stock order (#1..#42 without the never-sent
//!   #14), request lengths, scratch sizes and surface windows come from the
//!   recorded stock board-object replay and the P100 group descriptors in
//!   `gp100_pmu_tables` and `gp100_pmu_volt_therm_clk`.
//! - `[A]`/`[O]` the #1..#9 PERF/PMGR payload encoders live in
//!   `gp100_pmu_tables::emit`; their request metadata is
//!   `gp100_pmu_tables::request_len`/`request_byte`. That API embeds the
//!   transport status preset (`0x1b`) in byte 4, while the envelope builders
//!   here (like `group_request`) leave byte 4 zero for the transport to fill;
//!   every other byte is identical.
//! - `[O]` the proven envelopes built here are #35/#36 `CLK_LOAD`, class-6
//!   #37, PERF LOAD/VFE active #38 (byte-identical to
//!   `pmu_vfe::build_gv100_vfe_load_rpc(true)`), VFE variable copy-out #39,
//!   the #40 VFE evaluate SET envelope (the rest of its `0x214`-byte request
//!   is unproven) and the #41 VFE evaluate GET with the mask at `+0x50`; the
//!   observed THERM `#23`/`#28`/`#29` RPC builders are also here.
//! - `[O]` the VOLT `#17..#19` windows are proven behind the production
//!   [`LayoutProvenance::p100`](super::gp100_pmu_volt_groups::LayoutProvenance::p100)
//!   token in `gp100_pmu_volt_groups` and consumed by the guarded
//!   `gp100_pmu_volt_upload` experiment; this Vbios-only dispatcher has no
//!   parsed voltage tables and keeps refusing them.
//! - `[O]` the CLK `#30..#34`/`#37` (classes 0x01..0x06) windows are proven
//!   behind the production
//!   [`LayoutProvenance::p100`](super::gp100_pmu_clk_groups::LayoutProvenance::p100)
//!   token in `gp100_pmu_clk_groups` and consumed by the guarded
//!   `gp100_pmu_volt_upload` experiment; this Vbios-only dispatcher has no
//!   parsed clock tables and keeps refusing them.
//! - `[O]` the THERM `#25`/`#26` (classes 0x22/0x23) windows are proven
//!   behind the production
//!   [`LayoutProvenance::p100`](super::gp100_pmu_therm_groups::LayoutProvenance::p100)
//!   token in `gp100_pmu_therm_groups` and consumed by the guarded
//!   `gp100_pmu_volt_upload` experiment; this Vbios-only dispatcher has no
//!   parsed thermal tables and keeps refusing them. THERM class 0x24 (`#27`)
//!   and 0x25 still have no established input/output layout.
//! - `[U]` the extra requests #10..#13/#15 are observed only; #16 is the
//!   prerequisite of #20 `VOLT_LOAD` and has a proven body encoder in
//!   `gp100_voltage`, used by the guarded experiment. PMGR #5..#9 and extras
//!   #10..#13/#15 are optional in the recorded replay and marked
//!   [`Requirement::Optional`].
//!
//! Refusals: unknown/absent requests, out-of-order or missing prerequisites,
//! unproven payloads/bodies, missing layouts, malformed VBIOS tables and the
//! top-level live encoder refusal. Every check is bounds-safe and never
//! fabricates bytes.

use super::gp100_pmu_tables::{self, Vbios};
use super::gp100_pmu_volt_therm_clk::{group_request, REQUEST_BYTES, UNIT_CLK, UNIT_THERM};
use crate::le::idx;

/// Stock index of the request that is never sent (`#14`, a system-memory
/// buffer address the stock driver maps and this tree does not).
pub const ABSENT_STOCK: u8 = 14;
/// Number of stock requests in the full sequence (`#1..#42`).
pub const STOCK_REQUEST_COUNT: u8 = 42;

/// `RM_PMU_UNIT_PERF` unit used by the VFE load, copy-out and evaluate RPCs.
pub const UNIT_PERF: u8 = 0x13;
/// `PERF` function of the VFE active load request (`#38`).
pub const FUNC_PERF_VFE_LOAD: u8 = 0x02;
/// `CLK` function of the `CLK_LOAD` requests (`#35/#36`).
pub const FUNC_CLK_LOAD: u8 = 0x0a;
/// `PERF` function of the VFE evaluate SET request (`#40`).
pub const FUNC_VFE_EQU_MONITOR_SET: u8 = 0x0d;
/// `PERF` function of the VFE evaluate GET request (`#41`).
pub const FUNC_VFE_EQU_MONITOR_GET: u8 = 0x0e;

/// `CLK` board-object class of the frequency-control group (`#37`).
pub const CLASS_CLK_FREQ_CONTROL: u8 = 0x06;
/// `PERF` board-object class of the VFE variable copy-out (`#39`).
pub const CLASS_VFE_VARIABLE: u8 = 0x19;

/// Size of the `CLK_LOAD` requests (`#35/#36`).
pub const CLK_LOAD_BYTES: usize = 0x20;
const CLK_LOAD_FEATURE_OFFSET: usize = 0x10;
const CLK_LOAD_ACTION_OFFSET: usize = 0x14;
const CLK_LOAD_FEATURE_VIN: u8 = 2;
const CLK_LOAD_ACTION_VIN: u8 = 0x18;
const CLK_LOAD_FEATURE_AVERAGE: u8 = 4;
const CLK_LOAD_ACTION_AVERAGE: u8 = 4;

/// Byte offset of the active flag in the PERF LOAD/VFE active request (`#38`).
const VFE_ACTIVE_OFFSET: usize = 0x10;

/// `THERM` functions of the stock `#23`/`#28`/`#29` requests (`unit 0x14`).
pub const FUNC_THERM_0X06: u8 = 0x06;
pub const FUNC_THERM_0X0A: u8 = 0x0a;
pub const FUNC_THERM_0X04: u8 = 0x04;
/// Length of the stock `#23` THERM request (`0x1c` bytes, header only).
pub const THERM_0X06_BYTES: usize = 0x1c;

/// Full length of the VFE evaluate SET request (`#40`).
pub const VFE_EVALUATE_SET_BYTES: u16 = 0x214;
/// Size of the VFE evaluate GET request (`#41`).
pub const VFE_EVALUATE_GET_BYTES: usize = 0x54;
/// Offset of the evaluation mask in the VFE evaluate GET request (`#41`).
pub const VFE_EVALUATE_MASK_OFFSET: usize = 0x50;

const _: () = assert!(VFE_EVALUATE_SET_BYTES as usize > REQUEST_BYTES);
const _: () = assert!(VFE_EVALUATE_MASK_OFFSET + 4 <= VFE_EVALUATE_GET_BYTES);

/// Whether a stock request is mandatory for later steps or optional in the
/// recorded replay.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Requirement {
    /// Required before later mandatory requests become ready.
    Required,
    /// Optional in the recorded replay: PMGR `#5..#9` and extras
    /// `#10..#13`/`#15`. Marking it is still ordered by stock index.
    Optional,
}

/// How a request carries its payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UploadKind {
    /// Board-object group `CMD_SET` with a super-surface member.
    BoardObjectSet,
    /// Board-object group `CMD_GET` copy-out.
    BoardObjectCopyOut,
    /// RPC whose body is a captured image or unproven layout (`#11`, `#24`,
    /// `#40`).
    RpcBody,
    /// RPC whose fixed envelope/parameters are observed only.
    BuiltRpc,
    /// PMGR GPIO pin table RPC (`#16`).
    GpioPins,
    /// PERFMON INIT RPC (`#15`).
    Perfmon,
    /// VFE evaluate GET with a caller-supplied mask (`#41`).
    Evaluate,
}

/// Provenance of a request envelope or payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProvenState {
    /// Exact bytes are proven (`[A]`/`[O]`) and built here or by an existing
    /// encoder.
    Proven,
    /// Shape and bytes are observed only from the recorded stock replay; no
    /// zero-diff oracle exists.
    Observed,
    /// No proven encoder: refusal-only.
    Unproven,
    /// The VBIOS input table or PMU layout is unknown: refusal-only.
    MissingLayout,
}

/// One stock P100 PMU upload request (`#1..#42` without the absent `#14`).
///
/// `bytes` is the RPC request length (envelope plus any body), `scratch` the
/// DMEM scratch bytes, and `set_surface`/`set_region` or
/// `copy_out_surface`/`copy_out_region` the super-surface window the request
/// reads or writes. `envelope` and `payload` record whether their bytes are
/// proven, observed only or refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UploadSpec {
    /// Stock index (`#1..#42`, never [`ABSENT_STOCK`]).
    pub stock: u8,
    /// PMU unit byte (`[1]` of the request).
    pub unit: u8,
    /// PMU function byte (`[2]` of the request).
    pub function: u8,
    /// Board-object class (`[0x10]`), or `None` for non-board-object RPCs.
    pub class: Option<u8>,
    /// RPC request length in bytes.
    pub bytes: u16,
    /// DMEM scratch bytes stock allocates for the request.
    pub scratch: u16,
    /// `CMD_SET` super-surface offset, when the request writes a member.
    pub set_surface: Option<u32>,
    /// `CMD_SET` member region length, when the request writes a member.
    pub set_region: Option<u32>,
    /// Copy-out super-surface offset, when the request reads a member.
    pub copy_out_surface: Option<u32>,
    /// Copy-out member region length, when the request reads a member.
    pub copy_out_region: Option<u32>,
    /// Payload transport kind.
    pub kind: UploadKind,
    /// Mandatory or optional in the recorded stock replay.
    pub requirement: Requirement,
    /// Envelope provenance.
    pub envelope: ProvenState,
    /// Payload/body provenance.
    pub payload: ProvenState,
}

const fn set(
    stock: u8,
    unit: u8,
    class: u8,
    scratch: u16,
    surface: u32,
    region: u32,
    requirement: Requirement,
    envelope: ProvenState,
    payload: ProvenState,
) -> UploadSpec {
    UploadSpec {
        stock,
        unit,
        function: 0,
        class: Some(class),
        bytes: REQUEST_BYTES as u16,
        scratch,
        set_surface: Some(surface),
        set_region: Some(region),
        copy_out_surface: None,
        copy_out_region: None,
        kind: UploadKind::BoardObjectSet,
        requirement,
        envelope,
        payload,
    }
}

const fn rpc(
    stock: u8,
    unit: u8,
    function: u8,
    bytes: u16,
    scratch: u16,
    kind: UploadKind,
    requirement: Requirement,
    envelope: ProvenState,
    payload: ProvenState,
) -> UploadSpec {
    UploadSpec {
        stock,
        unit,
        function,
        class: None,
        bytes,
        scratch,
        set_surface: None,
        set_region: None,
        copy_out_surface: None,
        copy_out_region: None,
        kind,
        requirement,
        envelope,
        payload,
    }
}

const fn copy_out(
    stock: u8,
    unit: u8,
    class: u8,
    bytes: u16,
    scratch: u16,
    surface: u32,
    region: u32,
    requirement: Requirement,
    envelope: ProvenState,
    payload: ProvenState,
) -> UploadSpec {
    UploadSpec {
        stock,
        unit,
        function: 0,
        class: Some(class),
        bytes,
        scratch,
        set_surface: None,
        set_region: None,
        copy_out_surface: Some(surface),
        copy_out_region: Some(region),
        kind: UploadKind::BoardObjectCopyOut,
        requirement,
        envelope,
        payload,
    }
}

/// The 41 present stock requests in stock order (`#1..#42` without `#14`).
///
/// `#5..#9` PMGR and extras `#10..#13`/`#15` are [`Requirement::Optional`]
/// in the recorded replay; `#16` is required before `#20` `VOLT_LOAD`.
/// `#1..#9` and `#16` have proven payload/body encoders.
#[rustfmt::skip]
pub static P100_UPLOAD_PLAN: [UploadSpec; 41] = [
    // PERF board-object SETs (#1..#4).
    set(1, 0x13, 0x1c, 0x420, 0x1d_1130, 0x8410, Requirement::Required, ProvenState::Proven, ProvenState::Proven),
    set(2, 0x13, 0x1b, 0x110, 0x1c_0200, 0x1_0f30, Requirement::Required, ProvenState::Proven, ProvenState::Proven),
    set(3, 0x13, 0x19, 0x1e0, 0x1a_23b0, 0x1_de50, Requirement::Required, ProvenState::Proven, ProvenState::Proven),
    set(4, 0x13, 0x1a, 0x110, 0x15_a2a0, 0x4_8110, Requirement::Required, ProvenState::Proven, ProvenState::Proven),
    // PMGR board-object SETs (#5..#9), optional in the recorded replay.
    set(5, 0x18, 0x2a, 0x10, 0x01_b6e0, 0x210, Requirement::Optional, ProvenState::Proven, ProvenState::Proven),
    set(6, 0x18, 0x26, 0x30, 0x01_b0d0, 0x610, Requirement::Optional, ProvenState::Proven, ProvenState::Proven),
    set(7, 0x18, 0x27, 0x3f0, 0x01_32b0, 0x7e20, Requirement::Optional, ProvenState::Proven, ProvenState::Proven),
    set(8, 0x18, 0x28, 0x150, 0x02_03b0, 0x3240, Requirement::Optional, ProvenState::Proven, ProvenState::Proven),
    set(9, 0x18, 0x29, 0x1e0, 0x01_bcf0, 0x46c0, Requirement::Optional, ProvenState::Proven, ProvenState::Proven),
    // Extra prerequisites (#10..#13, #15, #16); #14 is never sent.
    set(10, 0x0c, 0x00, 0x20, 0x4_3a60, 0x410, Requirement::Optional, ProvenState::Observed, ProvenState::Unproven),
    rpc(11, 0x0c, 0x01, 0x1c, 0, UploadKind::RpcBody, Requirement::Optional, ProvenState::Observed, ProvenState::Unproven),
    rpc(12, 0x06, 0x01, 0x38, 0, UploadKind::BuiltRpc, Requirement::Optional, ProvenState::Observed, ProvenState::Unproven),
    rpc(13, 0x06, 0x20, 0x1c, 0, UploadKind::BuiltRpc, Requirement::Optional, ProvenState::Observed, ProvenState::Unproven),
    rpc(15, 0x11, 0x00, 0xc0, 0, UploadKind::Perfmon, Requirement::Optional, ProvenState::Observed, ProvenState::Unproven),
    rpc(16, 0x18, 0x04, 0xd4, 0, UploadKind::GpioPins, Requirement::Required, ProvenState::Observed, ProvenState::Proven),
    // VOLT board-object SETs (#17..#19), VOLT_LOAD (#20) and rail reads (#21/#22).
    set(17, 0x0e, 0x13, 0x40, 0x1e_4b50, 0x810, Requirement::Required, ProvenState::Proven, ProvenState::Unproven),
    set(18, 0x0e, 0x12, 0x50, 0x1e_5770, 0xa20, Requirement::Required, ProvenState::Proven, ProvenState::Unproven),
    set(19, 0x0e, 0x14, 0x20, 0x1e_5360, 0x410, Requirement::Required, ProvenState::Proven, ProvenState::Unproven),
    rpc(20, 0x0e, 0x03, 0x10, 0, UploadKind::BuiltRpc, Requirement::Required, ProvenState::Observed, ProvenState::Observed),
    rpc(21, 0x0e, 0x04, 0x18, 0, UploadKind::BuiltRpc, Requirement::Required, ProvenState::Observed, ProvenState::Observed),
    rpc(22, 0x0e, 0x04, 0x18, 0, UploadKind::BuiltRpc, Requirement::Required, ProvenState::Observed, ProvenState::Observed),
    // THERM requests (#23..#29).
    rpc(23, 0x14, 0x06, 0x1c, 0, UploadKind::BuiltRpc, Requirement::Required, ProvenState::Observed, ProvenState::Observed),
    rpc(24, 0x14, 0x03, 0x14, 0, UploadKind::RpcBody, Requirement::Required, ProvenState::Observed, ProvenState::Unproven),
    set(25, 0x14, 0x22, 0x20, 0x3_c4b0, 0x410, Requirement::Required, ProvenState::Proven, ProvenState::Unproven),
    set(26, 0x14, 0x23, 0x30, 0x3_94b0, 0x3000, Requirement::Required, ProvenState::Proven, ProvenState::Unproven),
    set(27, 0x14, 0x24, 0x90, 0x3_cae0, 0x1250, Requirement::Required, ProvenState::Proven, ProvenState::MissingLayout),
    rpc(28, 0x14, 0x0a, 0x14, 0, UploadKind::BuiltRpc, Requirement::Required, ProvenState::Observed, ProvenState::Observed),
    rpc(29, 0x14, 0x04, 0x14, 0, UploadKind::BuiltRpc, Requirement::Required, ProvenState::Observed, ProvenState::Observed),
    // CLK classes 1..5 SETs (#30..#34), CLK_LOAD (#35/#36), class-6 #37.
    set(30, 0x0d, 0x01, 0x190, 0x7_9d30, 0x3270, Requirement::Required, ProvenState::Proven, ProvenState::Unproven),
    set(31, 0x0d, 0x02, 0xb0, 0x7_f3f0, 0xaf80, Requirement::Required, ProvenState::Proven, ProvenState::Unproven),
    set(32, 0x0d, 0x03, 0x40, 0x7_9500, 0x830, Requirement::Required, ProvenState::Proven, ProvenState::Unproven),
    set(33, 0x0d, 0x04, 0x40, 0x7_ebc0, 0x830, Requirement::Required, ProvenState::Proven, ProvenState::Unproven),
    set(34, 0x0d, 0x05, 0x110, 0x8_a370, 0x1_0110, Requirement::Required, ProvenState::Proven, ProvenState::Unproven),
    rpc(35, 0x0d, 0x0a, 0x20, 0, UploadKind::BuiltRpc, Requirement::Required, ProvenState::Proven, ProvenState::Proven),
    rpc(36, 0x0d, 0x0a, 0x20, 0, UploadKind::BuiltRpc, Requirement::Required, ProvenState::Proven, ProvenState::Proven),
    set(37, 0x0d, 0x06, 0xe0, 0x7_cfa0, 0x1c20, Requirement::Required, ProvenState::Proven, ProvenState::Unproven),
    // PERF LOAD/VFE active #38, VFE variable copy-out #39, rail limits #40/#41.
    rpc(38, 0x13, 0x02, 0x14, 0, UploadKind::BuiltRpc, Requirement::Required, ProvenState::Proven, ProvenState::Proven),
    copy_out(39, 0x13, 0x19, 0x14, 0x30, 0x1d_9540, 0x3000, Requirement::Required, ProvenState::Proven, ProvenState::Observed),
    rpc(40, 0x13, 0x0d, 0x214, 0, UploadKind::RpcBody, Requirement::Required, ProvenState::Proven, ProvenState::Unproven),
    rpc(41, 0x13, 0x0e, 0x54, 0, UploadKind::Evaluate, Requirement::Required, ProvenState::Proven, ProvenState::Proven),
    // Class-5 STATUS copy-out #42.
    copy_out(42, 0x0d, 0x05, 0x14, 0x110, 0xb_8c50, 0x5_0110, Requirement::Required, ProvenState::Proven, ProvenState::Observed),
];

/// Whether `stock` is the never-sent request `#14`.
pub const fn is_absent(stock: u8) -> bool {
    stock == ABSENT_STOCK
}

/// Look up one present stock request by index.
///
/// `#14` refuses [`Refusal::AbsentRequest`]; any index outside `#1..#42`
/// refuses [`Refusal::UnknownRequest`].
pub fn plan_for(stock: u8) -> Result<&'static UploadSpec, Refusal> {
    if is_absent(stock) {
        return Err(Refusal::AbsentRequest { stock });
    }
    P100_UPLOAD_PLAN
        .iter()
        .find(|spec| spec.stock == stock)
        .ok_or(Refusal::UnknownRequest { stock })
}

/// Build the stock #35 `CLK_LOAD` VIN request (`unit 0x0d`, function `0x0a`,
/// `0x20` bytes, feature `2` at `+0x10`, action `0x18` at `+0x14`).
///
/// `[O]` the envelope bytes come from the recorded stock board-object replay;
/// the action's static semantics are still pending. Byte 4 is left zero for
/// the transport to set the status preset (`0x1b`).
pub fn build_clk_load_vin_rpc() -> [u8; CLK_LOAD_BYTES] {
    clk_load_rpc(CLK_LOAD_FEATURE_VIN, CLK_LOAD_ACTION_VIN)
}

/// Build the stock #36 `CLK_LOAD` effective-average request (`unit 0x0d`,
/// function `0x0a`, `0x20` bytes, feature `4` at `+0x10`, action `4` at
/// `+0x14`).
///
/// Byte-identical to `gp10x_boost3_governor::build_clk_load_fll_rpc()`, which
/// names the same subtype-4 bytes as an FLL LUT load; P100 semantics are not
/// statically proven yet. Byte 4 is left zero for the transport.
pub fn build_clk_load_average_rpc() -> [u8; CLK_LOAD_BYTES] {
    clk_load_rpc(CLK_LOAD_FEATURE_AVERAGE, CLK_LOAD_ACTION_AVERAGE)
}

fn clk_load_rpc(feature: u8, action: u8) -> [u8; CLK_LOAD_BYTES] {
    let mut rpc = [0u8; CLK_LOAD_BYTES];
    rpc[1] = UNIT_CLK;
    rpc[2] = FUNC_CLK_LOAD;
    rpc[CLK_LOAD_FEATURE_OFFSET] = feature;
    rpc[CLK_LOAD_ACTION_OFFSET] = action;
    rpc
}

/// Build the stock #23 THERM request (`unit 0x14`, function `0x06`, `0x1c`
/// bytes): the RPC header only, body all zero `[O]`. Byte 4 is left zero for
/// the transport.
pub fn build_therm_0x06_rpc() -> [u8; THERM_0X06_BYTES] {
    let mut rpc = [0u8; THERM_0X06_BYTES];
    rpc[1] = UNIT_THERM;
    rpc[2] = FUNC_THERM_0X06;
    rpc
}

/// Build the stock #28 THERM request (`unit 0x14`, function `0x0a`, `0x14`
/// bytes): byte `+0x10` set to `1`, everything else zero `[O]`. Byte 4 is left
/// zero for the transport.
pub fn build_therm_0x0a_rpc() -> [u8; REQUEST_BYTES] {
    let mut rpc = [0u8; REQUEST_BYTES];
    rpc[1] = UNIT_THERM;
    rpc[2] = FUNC_THERM_0X0A;
    rpc[0x10] = 1;
    rpc
}

/// Build the stock #29 THERM request (`unit 0x14`, function `0x04`, `0x14`
/// bytes): byte `+0x10` set to `1`, everything else zero `[O]`. Byte 4 is left
/// zero for the transport.
pub fn build_therm_0x04_rpc() -> [u8; REQUEST_BYTES] {
    let mut rpc = [0u8; REQUEST_BYTES];
    rpc[1] = UNIT_THERM;
    rpc[2] = FUNC_THERM_0X04;
    rpc[0x10] = 1;
    rpc
}

/// Build the stock #37 class-6 `CLK_FREQ_CONTROL` SET request (`unit 0x0d`,
/// class `0x06`, `0x14` bytes). Byte 4 is left zero for the transport.
///
/// The envelope is proven (`group_request`); the class-6 payload is unproven.
pub fn build_class6_set_rpc() -> [u8; REQUEST_BYTES] {
    group_request(UNIT_CLK, CLASS_CLK_FREQ_CONTROL, false)
}

/// Build the stock #38 PERF LOAD / VFE active request (`unit 0x13`,
/// function `0x02`, `0x14` bytes, active flag `1` at `+0x10`).
///
/// Byte-identical to `pmu_vfe::build_gv100_vfe_load_rpc(true)`; this P100
/// wrapper names the stock #38 request. Byte 4 is left zero for the transport.
pub fn build_perf_load_vfe_active_rpc() -> [u8; REQUEST_BYTES] {
    let mut rpc = [0u8; REQUEST_BYTES];
    rpc[1] = UNIT_PERF;
    rpc[2] = FUNC_PERF_VFE_LOAD;
    rpc[VFE_ACTIVE_OFFSET] = 1;
    rpc
}

/// Build the stock #39 VFE variable copy-out request (`unit 0x13`, class
/// `0x19`, copy-out flag 1, `0x14` bytes).
///
/// The copy-out surface header is copied from SET #3 by the transport; this
/// builder supplies only the board-object envelope. Byte 4 is left zero.
pub fn build_vfe_variable_copy_out_rpc() -> [u8; REQUEST_BYTES] {
    group_request(UNIT_PERF, CLASS_VFE_VARIABLE, true)
}

/// Build the stock #41 VFE evaluate GET request (`unit 0x13`, function
/// `0x0e`, `0x54` bytes) with `mask` at `+0x50`.
///
/// `[O]` the mask is #40's first body word; the rest of the request is zero.
/// Byte 4 is left zero for the transport.
pub fn build_vfe_evaluate_get_rpc(mask: u32) -> [u8; VFE_EVALUATE_GET_BYTES] {
    let mut rpc = [0u8; VFE_EVALUATE_GET_BYTES];
    rpc[1] = UNIT_PERF;
    rpc[2] = FUNC_VFE_EQU_MONITOR_GET;
    idx::put_u32(&mut rpc, VFE_EVALUATE_MASK_OFFSET, mask);
    rpc
}

/// Build the stock #40 VFE evaluate SET envelope (`unit 0x13`, function
/// `0x0d`, `0x14` bytes).
///
/// Only this 0x14-byte envelope is proven; the rest of the
/// [`VFE_EVALUATE_SET_BYTES`] (`0x214`) request body is unproven and refused
/// by [`emit_set_payload`]. Byte 4 is left zero for the transport.
pub fn build_vfe_evaluate_set_envelope() -> [u8; REQUEST_BYTES] {
    let mut rpc = [0u8; REQUEST_BYTES];
    rpc[1] = UNIT_PERF;
    rpc[2] = FUNC_VFE_EQU_MONITOR_SET;
    rpc
}

/// Why an upload request, envelope or payload was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    /// The stock index is not in the plan and is not the absent #14.
    UnknownRequest { stock: u8 },
    /// Stock #14 is never sent on P100.
    AbsentRequest { stock: u8 },
    /// A required earlier stock request has not completed.
    NotReady(NotReady),
    /// The request was offered after a later stock request already completed.
    OutOfOrder { stock: u8 },
    /// The request has a SET surface but no proven payload encoder.
    UnprovenPayload { stock: u8 },
    /// The request has an RPC body but no proven body encoder.
    UnprovenBody { stock: u8 },
    /// The VBIOS input table or PMU layout for this request is unknown.
    MissingLayout { stock: u8 },
    /// The VBIOS tables were malformed or refused by the table encoder.
    MalformedTables { stock: u8 },
    /// No proven live upload encoder exists for this SET payload.
    UnprovenEncoder,
    /// No live upload caller or transport is wired.
    NotWired,
}

impl Refusal {
    /// Explicit human-readable reason for a refusal.
    pub fn reason(self) -> &'static str {
        match self {
            Self::UnknownRequest { .. } => "stock request is not part of the P100 upload plan",
            Self::AbsentRequest { .. } => "stock request is never sent on P100",
            Self::NotReady(_) => "required P100 upload step has not completed",
            Self::OutOfOrder { .. } => "stock request offered out of stock order",
            Self::UnprovenPayload { .. } => {
                "P100 SET payload encoder is not proven by a zero-diff oracle"
            }
            Self::UnprovenBody { .. } => "P100 request body encoder is not proven",
            Self::MissingLayout { .. } => "P100 group has no established VBIOS or PMU layout",
            Self::MalformedTables { .. } => "VBIOS tables are malformed for this request",
            Self::UnprovenEncoder => {
                "P100 upload payload or body encoder is not proven by a zero-diff oracle"
            }
            Self::NotWired => "P100 upload has no live caller or transport",
        }
    }
}

/// A stock request step in the upload plan (`#1..#42`, excluding `#14`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct UploadStep(u8);

impl UploadStep {
    /// The step for a stock index.
    pub const fn new(stock: u8) -> Self {
        Self(stock)
    }

    /// The stock index this step names.
    pub const fn stock(self) -> u8 {
        self.0
    }
}

/// Why a stock upload request is not ready.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NotReady {
    /// The named required stock request has not been marked complete.
    UploadStep(UploadStep),
}

impl NotReady {
    /// The stock step this value names.
    pub const fn step(self) -> UploadStep {
        match self {
            Self::UploadStep(step) => step,
        }
    }
}

impl From<NotReady> for Refusal {
    fn from(not_ready: NotReady) -> Self {
        Self::NotReady(not_ready)
    }
}

/// Pure state machine over the 41 present stock requests.
///
/// Requests are recorded in stock order without skipping a mandatory
/// prerequisite: [`mark`](Self::mark) of a later request refuses and records
/// nothing until every earlier [`Requirement::Required`] request is done.
/// Optional requests (`#5..#9` PMGR and extras `#10..#13`/`#15`) may be
/// skipped, but a request still cannot be marked after a later stock request
/// has completed. `#38` requires the mandatory requests in `#1..#37`
/// (including `#16`, `#20..#22` and `#23..#29`); `#42` requires `#34..#41`.
/// No bytes are sent and no transport is consulted.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct P100UploadReadiness {
    done: u64,
}

impl P100UploadReadiness {
    /// No request has completed yet.
    pub const fn new() -> Self {
        Self { done: 0 }
    }

    /// Whether `stock` has been recorded complete.
    pub fn is_done(&self, stock: u8) -> bool {
        stock != 0 && stock <= STOCK_REQUEST_COUNT && self.done & bit(stock) != 0
    }

    /// Record `stock` complete.
    ///
    /// An absent or unknown stock refuses [`Refusal::AbsentRequest`] /
    /// [`Refusal::UnknownRequest`]. A missing mandatory earlier request
    /// refuses [`Refusal::NotReady`] naming the first missing stock and
    /// records nothing. A stock offered after a later request was already
    /// marked refuses [`Refusal::OutOfOrder`] and records nothing. Marking an
    /// already completed request again is a no-op.
    pub fn mark(&mut self, stock: u8) -> Result<(), Refusal> {
        plan_for(stock)?;
        if self.is_done(stock) {
            return Ok(());
        }
        if P100_UPLOAD_PLAN
            .iter()
            .any(|later| later.stock > stock && self.is_done(later.stock))
        {
            return Err(Refusal::OutOfOrder { stock });
        }
        self.require_earlier(stock)?;
        self.done |= bit(stock);
        Ok(())
    }

    /// Whether `stock` is ready: every earlier mandatory request is done and
    /// no later stock request has already completed.
    ///
    /// `#14` refuses [`Refusal::AbsentRequest`]; an unknown index refuses
    /// [`Refusal::UnknownRequest`]. A missing prerequisite refuses
    /// [`Refusal::NotReady`] naming the first missing stock.
    pub fn ready_for(&self, stock: u8) -> Result<(), Refusal> {
        plan_for(stock)?;
        if self.is_done(stock) {
            return Ok(());
        }
        if P100_UPLOAD_PLAN
            .iter()
            .any(|later| later.stock > stock && self.is_done(later.stock))
        {
            return Err(Refusal::OutOfOrder { stock });
        }
        self.require_earlier(stock)
    }

    fn require_earlier(&self, stock: u8) -> Result<(), Refusal> {
        for earlier in P100_UPLOAD_PLAN
            .iter()
            .filter(|earlier| earlier.stock < stock && earlier.requirement == Requirement::Required)
        {
            if !self.is_done(earlier.stock) {
                return Err(NotReady::UploadStep(UploadStep::new(earlier.stock)).into());
            }
        }
        Ok(())
    }
}

const fn bit(stock: u8) -> u64 {
    1u64 << (stock - 1)
}

/// Dispatch the board-object SET payload for `stock` to `sink`.
///
/// Only the nine PERF/PMGR requests `#1..#9` forward to
/// `gp100_pmu_tables::emit` (their VBIOS encoders). The forwarding is
/// validated before writing: `gp100_pmu_tables::emit` writes incrementally
/// and can return `None` after leaving a partly written region, so
/// `emit_set_payload` first runs it against a no-op sink and only then runs it
/// against `sink`. A malformed VBIOS therefore refuses
/// [`Refusal::MalformedTables`] without writing to `sink`. Every other
/// request refuses without writing: the proven VOLT `#17..#19` windows need
/// parsed voltage tables and the `LayoutProvenance::p100` token (they are
/// emitted by `gp100_pmu_volt_upload`, not this Vbios-only dispatcher), the
/// `#16` GPIO pin-table RPC is encoded by `gp100_voltage::encode_gpio_pin_table`
/// in the guarded experiment, the THERM `#25`/`#26` windows need parsed
/// thermal tables and the `LayoutProvenance::p100` token (they are emitted by
/// `gp100_pmu_therm_groups`, not this Vbios-only dispatcher), THERM class
/// `0x24` (`#27`) refuses [`Refusal::MissingLayout`], the other unproven SET
/// surfaces refuse [`Refusal::UnprovenPayload`], and requests without a SET
/// surface refuse [`Refusal::UnprovenBody`]. `#14` refuses
/// [`Refusal::AbsentRequest`].
pub fn emit_set_payload<S: FnMut(u32, u8)>(
    vb: &Vbios<'_>,
    stock: u8,
    sink: &mut S,
) -> Result<(), Refusal> {
    let spec = plan_for(stock)?;
    match spec.stock {
        1..=9 => {
            let index = usize::from(spec.stock - 1);
            let mut validate = |_at: u32, _byte: u8| {};
            if gp100_pmu_tables::emit(vb, index, &mut validate).is_none() {
                return Err(Refusal::MalformedTables { stock: spec.stock });
            }
            gp100_pmu_tables::emit(vb, index, sink)
                .ok_or(Refusal::MalformedTables { stock: spec.stock })
        }
        _ if spec.payload == ProvenState::MissingLayout => {
            Err(Refusal::MissingLayout { stock: spec.stock })
        }
        _ if spec.set_surface.is_some() => Err(Refusal::UnprovenPayload { stock: spec.stock }),
        _ => Err(Refusal::UnprovenBody { stock: spec.stock }),
    }
}

/// Top-level live upload entry point. No transport, command memory or live
/// caller exists: every call refuses and writes nothing to `_sink`.
///
/// A request whose payload or body is proven (`#1..#9`, `#16`, `#35/#36`, `#38`,
/// `#41`) refuses [`Refusal::NotWired`] because no live caller or transport is
/// wired. Every other present request (unproven or observed-only payload or
/// body, missing layout, including `#11`, `#24`, `#27` and `#40`) refuses
/// [`Refusal::UnprovenEncoder`]. `#14` and unknown indices refuse
/// [`Refusal::AbsentRequest`] / [`Refusal::UnknownRequest`].
pub fn live_emit<S: FnMut(u32, u8)>(stock: u8, _sink: &mut S) -> Result<(), Refusal> {
    let spec = plan_for(stock)?;
    match spec.payload {
        ProvenState::Proven => Err(Refusal::NotWired),
        ProvenState::Observed | ProvenState::Unproven | ProvenState::MissingLayout => {
            Err(Refusal::UnprovenEncoder)
        }
    }
}

#[cfg(test)]
#[path = "gp100_pmu_upload_tests.rs"]
mod tests;
