// SPDX-License-Identifier: LicenseRef-MITNC-1.1
//! The start of the PMU's own firmware, and the requests that load FECS and GPCCS.
//!
//! The ACR of driver 580.178.04 only protects the region. The PMU's firmware, which it
//! authenticated and left ready in the PMU, loads the two falcons out of the region when it is
//! asked to. This module starts it, takes its first message, and sends it exactly the requests of
//! [`REQUESTS`]. The default start sends no further request and shuts the transport down. A caller
//! that needs read-only requests afterwards uses [`request_graphics_keeping_transport`] and
//! [`PmuIo`], and shuts the transport down before [`stop`](super::stop); a runtime GR reset sends
//! only the two bootstrap requests again over that transport ([`rebootstrap_graphics`]). The
//! read-only default keeps the strict voltage baseline and accepts only the I2C receive request. A
//! write session adds the explicit clock, voltage and `BOARDOBJ_GRP_CMD` table requests of
//! [`check_write_request`] under a [`VoltageGuard`](super::VoltageGuard); it still writes no power
//! or fan register and has no live caller (stock divergence SD-262). The firmware could change the
//! voltage by itself, so every strict step compares it first.
use super::{
    answer,
    memory::{fetch, store_image, store_zeros, Layout, SURFACE_BYTES, SURFACE_VA},
    note,
    pmu::{bind, instance_word, write_transfers, HALTED, INSTANCE_VALID, TRANSFERS},
    read,
    voltage::{self, Voltage},
    Error, Host, Session, ANSWER_NS, RAIL_COUNT,
};
use crate::{
    gpu::{
        bar0_poll::is_pri_fault_word,
        ga10x_gsp::UFLUSH_FB_FLUSH as BUS_FLUSH,
        gp100_cold_devinit_pio::{MAILBOX1, SCTL},
        gp100_operating_point::{CLK_MEASURE_BYTES, FUNC_CLK_MEASURE},
        legacy_hal::pre_gsp_boot::{
            start_falcon, FECS_FALCON_BASE, GPCCS_FALCON_BASE, PMU_FALCON_BASE,
        },
        ofa_nvjpg::FALCON_SCTL_OFF as FALCON_SCTL,
        pmu_clk_groups::UNIT_CLK,
        pmu_events::Handler,
        pmu_fbq::{
            self, bootstrap_request, region_request, Transport, COMMAND_ELEMENT, FALCON_FECS,
            FALCON_GPCCS, MESSAGE_ELEMENT, MSGQ_HEAD, MSGQ_OFFSET, MSGQ_TAIL, REQUEST_OFFSET,
        },
        pmu_i2c::{FUNC_I2C_RX_QUEUE, UNIT_I2C},
        pmu_irq_service::{BIT_EXTERNAL_ERROR, BIT_HALT, BIT_MESSAGE, IRQSTAT},
        pmu_level::{clock_domain_13_classified, ClockDomain13},
        pmu_ls_start::{
            dmem_bytes, Arguments, ARGUMENT_BYTES, BOOTVEC, CPUCTL, DMA_INDEX_VIRTUAL, DMEMC,
            DMEMD, DMEM_BOUNDARY, HWCFG, INSTANCE, IRQSCLR, MAILBOX0, TRANSFER_INDEX,
        },
        pmu_surface_size::GV100_SUPER_SURFACE_BYTES,
        pmu_volt::{
            FUNC_BOARDOBJ_GRP_CMD, FUNC_VOLT_LOAD, FUNC_VOLT_RAIL_GET_VOLTAGE,
            FUNC_VOLT_SANITY_CHECK, FUNC_VOLT_SET_VOLTAGE, RPC_SIZE_VOLT_LOAD,
            RPC_SIZE_VOLT_RAIL_GET_VOLTAGE, RPC_SIZE_VOLT_SET_VOLTAGE, UNIT_THERM, UNIT_VOLT,
        },
        registers::RegisterIo,
    },
    le::{get, idx},
    mmu::placement::DISPLAY_FUSE,
};
use nv_rs_abi::NvStatus;

/// SCTL 1:0 of a falcon in light-secure mode.
const LIGHT_SECURE: u32 = 1;
/// `INSTANCE` without its reserved bits.
const INSTANCE_BITS: u32 = 0x0fff_ffff | INSTANCE_VALID;

/// Everything this driver ever asks of the PMU's firmware, in this order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Request {
    /// The region the ACR protected: region 1, offset 0.
    Region,
    /// Load a graphics falcon out of the region, after its reset.
    Bootstrap(u32),
}
const REQUESTS: [Request; 3] = [
    Request::Region,
    Request::Bootstrap(FALCON_FECS),
    Request::Bootstrap(FALCON_GPCCS),
];

/// The requests of a runtime GR reset: FECS and GPCCS are loaded again out of the still protected
/// region, without asking for the region again.
const REBOOTSTRAP_REQUESTS: [Request; 2] = [
    Request::Bootstrap(FALCON_FECS),
    Request::Bootstrap(FALCON_GPCCS),
];

/// What [`start`](super::start) needs to start the PMU's firmware.
pub struct PmuFirmware<'a> {
    /// The PMU's entry in the region image, see [`boot_vector`].
    pub boot_vector: u32,
    /// A fresh one. The default start shuts it down after the last request;
    /// [`request_graphics_keeping_transport`] keeps it ready and the caller shuts it down before
    /// `stop`.
    pub transport: &'a mut Transport,
}

/// Where the PMU's bootloader starts: `bl_imem_off` of the header that the region image has for
/// falcon 0. `None` when the image holds no PMU firmware.
pub fn boot_vector(image: &[u8]) -> Option<u32> {
    let word = |at: usize| get::u32(image, at);
    for entry in (0..8).map(|index| index * 24) {
        match word(entry)? {
            u32::MAX => return None,
            // Behind the 192-byte signature and four words.
            0 => return word((word(entry + 4)? as usize).checked_add(192 + 16)?),
            _ => {}
        }
    }
    None
}

/// The ACR leaves the PMU halted, in light-secure mode, and still bound to the instance block that
/// maps the surface.
#[inline(never)]
fn check_handover<H: Host>(host: &mut H, layout: Layout) -> Result<(), Error> {
    let mode = read(host, SCTL)?;
    let state = read(host, CPUCTL)?;
    host.note(note::PMU_SCTL, mode);
    host.note(note::PMU_CPUCTL, state);
    if mode & 3 != LIGHT_SECURE || state & HALTED == 0 {
        return Err(Error::PmuFirmware);
    }
    host.note(note::LOAD_STAGE, 6);
    // A register that does not read differs as well, and is written again.
    let mut repaired = 0;
    if host.read32(INSTANCE)? & INSTANCE_BITS != instance_word(layout.instance()) {
        bind(host, layout.instance())?;
        repaired |= 1;
    }
    let mut kept = true;
    for (register, value) in (TRANSFER_INDEX..).step_by(4).zip(TRANSFERS) {
        kept &= host.read32(register)? == value;
    }
    if !kept {
        write_transfers(host)?;
        repaired |= 2;
    }
    host.note(note::PMU_BIND_REPAIRED, repaired);
    host.note(note::LOAD_STAGE, 7);
    Ok(())
}

/// The clock's registers through [`read`], each word in a note.
struct ClockWords<'a, H> {
    host: &'a mut H,
    error: Error,
}

impl<H: Host> RegisterIo for ClockWords<'_, H> {
    fn read32(&mut self, register: u32) -> Result<u32, NvStatus> {
        let word = read(self.host, register);
        let noted = word.unwrap_or(u32::MAX);
        self.host.note(note::PMU_CLOCK_WORDS, noted);
        word.map_err(|error| {
            self.error = error;
            pmu_fbq::GENERIC
        })
    }

    fn write32(&mut self, _register: u32, _value: u32) -> Result<(), NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }
}

/// The PMU's clock in kHz. Nothing runs in the PMU yet, so no error of this distrusts the card.
#[inline(never)]
fn clock<H: Host>(host: &mut H) -> Result<u32, Error> {
    let mut words = ClockWords {
        host,
        error: Error::Clock,
    };
    match clock_domain_13_classified(&mut words, false, false) {
        Ok(ClockDomain13::Khz(khz)) if khz != 0 => {
            host.note(note::PMU_CLOCK, khz);
            Ok(khz)
        }
        _ => Err(words.error),
    }
}

/// The argument block at the end of the PMU's data memory, as `pmu_ls_start` writes GV100's. That
/// one does not read it back. `pmu_dmem` refuses a block across the boundary, where this one uses
/// the protected mode.
#[inline(never)]
fn write_arguments<H: Host>(host: &mut H) -> Result<(), Error> {
    let khz = clock(host)?;
    let fuse = read(host, DISPLAY_FUSE)?;
    let memory = dmem_bytes(read(host, HWCFG)?);
    let Some(offset) = memory.checked_sub(ARGUMENT_BYTES as u32) else {
        return Err(Error::Firmware);
    };
    let bytes = Arguments {
        cpu_frequency_hz: khz.wrapping_mul(1000),
        surface_address: SURFACE_VA,
        surface_params: DMA_INDEX_VIRTUAL << 29 | GV100_SUPER_SURFACE_BYTES as u32,
        // As on GV100.
        flags: if fuse & 1 == 0 { 4 } else { 0 },
        word_cb0: 0,
    }
    .to_bytes();
    let words = bytes.as_chunks::<4>().0;
    // Above this boundary the port needs its protected mode. One that does not read is taken for
    // none: without its arguments the firmware sends no first message.
    let boundary = answer(host, DMEM_BOUNDARY)?;
    let protected = boundary.is_some_and(|boundary| memory > boundary << 8);
    let mode = if protected { 1 << 28 } else { 0 };
    host.write32(DMEMC, offset & 0xffff | 1 << 24 | mode)?;
    for word in words {
        host.write32(DMEMD, idx::u32(word, 0))?;
        if protected {
            host.read32(DMEMC)?;
        }
    }
    host.write32(DMEMC, offset & 0xffff | 1 << 25)?;
    let (mut wrong, mut hidden) = (0, 0);
    for word in words {
        let value = host.read32(DMEMD)?;
        wrong += u32::from(value != idx::u32(word, 0));
        hidden += u32::from(is_pri_fault_word(value));
    }
    // A light-secure PMU may hide its memory; a word that reads as something else is an error.
    let hidden = hidden == words.len() as u32;
    let noted = if hidden { u32::MAX } else { wrong };
    host.note(note::PMU_ARGUMENTS_WRONG, noted);
    if wrong != 0 && !hidden {
        return Err(Error::Fault);
    }
    host.note(note::LOAD_STAGE, 8);
    Ok(())
}

/// Two seconds with the firmware running, however soon its first message comes: long enough to see
/// a voltage that moves only once the firmware has settled.
#[inline(never)]
fn watch<H: Host>(host: &mut H, surface: u64, before: &Voltage) -> Result<(), Error> {
    let start = host.monotonic_ns();
    let (mut arrived, mut checks) = (false, 0);
    loop {
        voltage::check(host, before)?;
        checks += 1;
        let elapsed = host.monotonic_ns().wrapping_sub(start);
        if !arrived {
            let mut first = [0; 4];
            fetch(host, surface + u64::from(MSGQ_OFFSET), &mut first)?;
            let ends = answer(host, MSGQ_HEAD)?.zip(answer(host, MSGQ_TAIL)?);
            arrived = ends.is_some_and(|(head, tail)| head != tail) || first != [0; 4];
            if arrived {
                host.note(note::PMU_ANSWER_MS, (elapsed / 1_000_000) as u32);
            }
        }
        if elapsed >= ANSWER_NS {
            break;
        }
        host.delay_us(1000);
        host.tick();
    }
    host.note(note::VOLTAGE_CHECKS, checks);
    for register in [CPUCTL, MAILBOX0, MAILBOX1, IRQSTAT] {
        let value = host.read32(register)?;
        host.note(note::PMU_RUNNING, value);
    }
    if !arrived {
        return Err(Error::Timeout);
    }
    if read(host, CPUCTL)? & HALTED != 0 {
        return Err(Error::PmuFirmware);
    }
    Ok(())
}

/// Starts the firmware the ACR left in the PMU and takes its first message. The transport is ready
/// only after `Ok`.
#[inline(never)]
pub fn start<H: Host>(
    host: &mut H,
    session: &mut Session,
    layout: Layout,
    before: &Voltage,
    firmware: &mut PmuFirmware<'_>,
) -> Result<(), Error> {
    voltage::check(host, before)?;
    check_handover(host, layout)?;
    write_arguments(host)?;
    host.note(note::PMU_BOOT_VECTOR, firmware.boot_vector);
    host.write32(BOOTVEC, firmware.boot_vector)?;
    session.pmu_runs = true;
    start_falcon(host, PMU_FALCON_BASE)?;
    host.note(note::LOAD_STAGE, 9);
    watch(host, layout.surface(), before)?;
    if answer(host, IRQSTAT)?.is_some_and(|pending| pending & BIT_MESSAGE != 0) {
        host.write32(IRQSCLR, BIT_MESSAGE)?;
    }
    firmware.transport.set_pascal_command_heads();
    let mut queues = PmuIo::new(host, layout.surface(), before);
    let received = firmware.transport.receive_init(&mut queues);
    let taken = queues.finish(note::PMU_FIRST_MESSAGE, received);
    if taken.is_err() {
        note_queue(host, firmware.transport);
    }
    taken?;
    let value = firmware.transport.falcon_value();
    host.note(note::PMU_FALCON_VALUE, u32::from(value) << 16);
    let checked = voltage::check(host, before);
    if checked.is_err() {
        firmware.transport.shut_down();
    }
    checked?;
    host.note(note::LOAD_STAGE, 10);
    Ok(())
}

fn request_graphics_loop<H: Host>(
    host: &mut H,
    surface: u64,
    before: &Voltage,
    transport: &mut Transport,
) -> Result<(), Error> {
    let mut result = Ok(());
    for (stage, request) in (11..).zip(REQUESTS) {
        result = send(host, surface, before, transport, request);
        if result.is_err() {
            break;
        }
        host.note(note::LOAD_STAGE, stage);
    }
    result
}

fn graphics_sctl<H: Host>(host: &mut H) -> Result<(), Error> {
    for base in [FECS_FALCON_BASE, GPCCS_FALCON_BASE] {
        let value = host.read32(base + FALCON_SCTL)?;
        host.note(note::GRAPHICS_SCTL, value);
    }
    Ok(())
}

/// Sends [`REQUESTS`]. The firmware runs on afterwards, without another request, until the teardown
/// resets the PMU. The transport is shut down on every path.
#[inline(never)]
pub fn request_graphics<H: Host>(
    host: &mut H,
    surface: u64,
    before: &Voltage,
    transport: &mut Transport,
) -> Result<(), Error> {
    let result = request_graphics_loop(host, surface, before, transport);
    note_queue(host, transport);
    transport.shut_down();
    result?;
    graphics_sctl(host)
}

/// Like [`request_graphics`], but keeps the transport ready after `Ok` for read-only post-start
/// requests. On an error it shuts the transport down before returning. The caller shuts it down
/// before `stop`.
#[inline(never)]
pub fn request_graphics_keeping_transport<H: Host>(
    host: &mut H,
    surface: u64,
    before: &Voltage,
    transport: &mut Transport,
) -> Result<(), Error> {
    let result = request_graphics_loop(host, surface, before, transport);
    note_queue(host, transport);
    let result = result.and_then(|()| graphics_sctl(host));
    if result.is_err() {
        transport.shut_down();
    }
    result
}

/// Sends only [`REBOOTSTRAP_REQUESTS`] over the retained transport of the running PMU firmware:
/// no region request, no reset of the PMU and no shutdown of the transport. Each request is
/// preceded and followed by a comparison of the voltage words. A failure returns the error and,
/// when a voltage comparison stopped the PMU, its outcome; the caller marks the session and
/// shuts the transport down at teardown.
#[inline(never)]
pub(super) fn rebootstrap_graphics<H: Host>(
    host: &mut H,
    surface: u64,
    before: &Voltage,
    transport: &mut Transport,
) -> Result<(), (Error, Option<Result<(), Error>>)> {
    let mut result = Ok(());
    for request in REBOOTSTRAP_REQUESTS {
        result = check_transport(transport)
            .map_err(|error| (error, None))
            .and_then(|()| {
                voltage::compare(host, before).map_err(|(error, stopped)| (error, Some(stopped)))
            })
            .and_then(|()| send_runtime(host, surface, before, transport, request));
        if result.is_err() {
            break;
        }
    }
    note_queue(host, transport);
    if result.is_ok() {
        result = graphics_sctl(host).map_err(|error| (error, None));
    }
    result
}

/// One bootstrap request of a runtime GR reset over a retained transport. Unlike [`send`], the
/// reply must be full and clean, the transport ready and neither irregular nor refused messages
/// seen, as for a post-start request; the request is preceded and followed by a voltage check.
#[inline(never)]
fn send_runtime<H: Host>(
    host: &mut H,
    surface: u64,
    before: &Voltage,
    transport: &mut Transport,
    request: Request,
) -> Result<(), (Error, Option<Result<(), Error>>)> {
    let (code, mut bytes) = match request {
        Request::Region => (note::REGION_REQUEST, region_request(1, 0)),
        Request::Bootstrap(falcon) => (note::BOOTSTRAP_REQUEST, bootstrap_request(falcon, true)),
    };
    let mut queues = PmuIo::new(host, surface, before);
    let outcome = transport.execute_outcome(&mut queues, &mut bytes);
    let stopped = queues.voltage_stop();
    let answered = queues.finish(code, outcome.status);
    host.note(note::REPLY_COPY, outcome.reply_copy as u32);
    if let Err(error) = answered {
        return Err((error, stopped));
    }
    let clean = outcome.published
        && outcome.has_clean_caller_reply()
        && transport.is_ready()
        && !transport.has_failed()
        && !transport.is_falcon_halted()
        && transport.irregular_messages == 0
        && transport.rejected_messages == 0;
    if !clean {
        return Err((Error::PmuFirmware, None));
    }
    voltage::compare(host, before).map_err(|(error, stopped)| (error, Some(stopped)))
}

/// What the queue has seen: messages with a number or checksum out of order, refused ones, and the
/// PMU's pending interrupts.
fn note_queue<H: Host>(host: &mut H, transport: &Transport) {
    host.note(note::PMU_MESSAGES, transport.irregular_messages);
    host.note(note::PMU_MESSAGES, transport.rejected_messages);
    let pending = host.read32(IRQSTAT).unwrap_or(u32::MAX);
    host.note(note::PMU_INTERRUPTS, pending);
}

#[inline(never)]
fn send<H: Host>(
    host: &mut H,
    surface: u64,
    before: &Voltage,
    transport: &mut Transport,
    request: Request,
) -> Result<(), Error> {
    let (code, mut bytes) = match request {
        Request::Region => (note::REGION_REQUEST, region_request(1, 0)),
        Request::Bootstrap(falcon) => (note::BOOTSTRAP_REQUEST, bootstrap_request(falcon, true)),
    };
    let mut queues = PmuIo::new(host, surface, before);
    let outcome = transport.execute_outcome(&mut queues, &mut bytes);
    let answered = queues.finish(code, outcome.status);
    // A short reply has no status and counts as success here. Whether the firmware of a real card
    // sends one is not known, so it is noted and no error. A falcon that was not loaded does not
    // get ready, and the start ends with a timeout then.
    host.note(note::REPLY_COPY, outcome.reply_copy as u32);
    answered?;
    // A damaged or refused message was in the queue, whatever the request's own answer says.
    if transport.irregular_messages != 0 || transport.rejected_messages != 0 {
        return Err(Error::PmuFirmware);
    }
    voltage::check(host, before)
}

/// A surface address for `bytes` at `offset`, checked so the copy stays inside the surface and
/// keeps word alignment.
pub(super) fn surface_address(surface: u64, offset: u32, bytes: usize) -> Result<u64, Error> {
    let end = u64::from(offset).checked_add(bytes as u64);
    let aligned = offset.is_multiple_of(4) && bytes.is_multiple_of(4);
    match end {
        Some(end) if end <= SURFACE_BYTES && aligned => Ok(surface + u64::from(offset)),
        _ => Err(Error::PmuFirmware),
    }
}

/// The request limits of the transport and its command memory.
pub(super) fn check_request(request: &[u8], scratch_bytes: usize) -> Result<(), Error> {
    let heap = request
        .len()
        .checked_add(scratch_bytes)
        .and_then(|bytes| bytes.checked_add(0x17));
    let fits = heap.is_some_and(|bytes| (bytes & !3) < COMMAND_ELEMENT as usize);
    let ok = request.len() >= 0x10 && request.len() <= pmu_fbq::REQUEST_BYTES_LIMIT && fits;
    if ok {
        Ok(())
    } else {
        Err(Error::PmuFirmware)
    }
}

/// After the start only the recorded read-only requests are allowed: the I2C receive
/// (`RM_PMU_UNIT_I2C`), `VOLT_RAIL_GET_VOLTAGE` and `CLK_MEASURE`, with the exact length of the
/// latter two. Voltage, clock and board-object writes stay refused.
pub(super) fn check_read_only(request: &[u8]) -> Result<(), Error> {
    let i2c = request.len() >= 3 && request[1] == UNIT_I2C && request[2] == FUNC_I2C_RX_QUEUE;
    let rail = request.len() == RPC_SIZE_VOLT_RAIL_GET_VOLTAGE
        && request[1] == UNIT_VOLT
        && request[2] == FUNC_VOLT_RAIL_GET_VOLTAGE;
    let clk = request.len() == CLK_MEASURE_BYTES
        && request[1] == UNIT_CLK
        && request[2] == FUNC_CLK_MEASURE;
    if i2c || rail || clk {
        Ok(())
    } else {
        Err(Error::PmuFirmware)
    }
}

/// `RM_PMU_UNIT_PERF` and `RM_PMU_UNIT_PMGR` board-object units of the table groups.
const UNIT_PERF: u8 = 0x13;
const UNIT_PMGR: u8 = 0x18;
/// `PMGR` GPIO pin-table RPC (`#16`): fixed `0xd4`-byte body.
const FUNC_PMGR_GPIO_PIN_TABLE: u8 = 0x04;
const PMGR_GPIO_PIN_TABLE_BYTES: usize = 0xd4;
/// `RM_PMU_UNIT_CLK` clock requests, as in `gp100_operating_point`.
const FUNC_CLK_LOAD: u8 = 0x0a;
const FUNC_CLK_SET: u8 = 0x0b;
const CLK_LOAD_BYTES: usize = 0x20;
const CLK_SET_BYTES: usize = 0xd8;
/// `THERM` RPCs of the guarded board-table upload (`#23`, `#28`, `#29`).
const FUNC_THERM_0X06: u8 = 0x06;
const FUNC_THERM_0X0A: u8 = 0x0a;
const FUNC_THERM_0X04: u8 = 0x04;
const THERM_0X06_BYTES: usize = 0x1c;
const THERM_RPC_BYTES: usize = 0x14;
/// `PERF` LOAD/VFE active RPC (`#38`).
const FUNC_PERF_VFE_LOAD: u8 = 0x02;

/// The `BOARDOBJ_GRP_CMD` envelope of a table SET or copy-out request. Byte 4 stays zero for the
/// transport's status preset (`pmu_fbq::STATUS_PRESET`).
pub const GROUP_RPC_BYTES: usize = 0x14;
/// `VOLT_SET_VOLTAGE` and `VOLT_SANITY_CHECK` rail records: count at 0x14, then 0x18-byte records
/// with the rail, target and floor.
const VOLT_RAIL_COUNT_OFFSET: usize = 0x14;
const VOLT_RAIL_RECORDS_OFFSET: usize = 0x18;
const VOLT_RAIL_RECORD_BYTES: usize = 0x18;

/// What a clean request obliges the voltage guard to record or verify after its reply.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Follow {
    None,
    /// `VOLT_SANITY_CHECK`: the rail targets must be in the allowed window, but nothing changed.
    Sanity([Option<(u32, u32)>; RAIL_COUNT]),
    /// `VOLT_SET_VOLTAGE`: the targets become pending until their readbacks match.
    SetVoltage([Option<(u32, u32)>; RAIL_COUNT]),
    /// `VOLT_RAIL_GET_VOLTAGE`: the reply at +0x10 must match the baseline or pending target.
    ReadRail(u8),
}

fn group_allowed(unit: u8, class: u8) -> bool {
    match unit {
        UNIT_VOLT => matches!(class, 0x12..=0x14),
        UNIT_THERM => matches!(class, 0x22..=0x25),
        UNIT_CLK => matches!(class, 0x01..=0x06),
        UNIT_PERF => matches!(class, 0x19..=0x1c),
        UNIT_PMGR => matches!(class, 0x26..=0x2a),
        _ => false,
    }
}

/// Builds a `BOARDOBJ_GRP_CMD` table SET or copy-out envelope for an allowlisted unit and class.
/// `Err(Error::PmuFirmware)` for anything else. The payload and table bytes come from the caller;
/// nothing is fabricated here, and byte 4 is left zero for the transport's status preset.
pub fn boardobj_group_request(
    unit: u8,
    class: u8,
    copy_out: bool,
) -> Result<[u8; GROUP_RPC_BYTES], Error> {
    if !group_allowed(unit, class) {
        return Err(Error::PmuFirmware);
    }
    let mut rpc = [0u8; GROUP_RPC_BYTES];
    rpc[1] = unit;
    rpc[2] = FUNC_BOARDOBJ_GRP_CMD;
    rpc[0x10] = class;
    rpc[0x11] = u8::from(copy_out);
    Ok(rpc)
}

fn parse_volt_rails(request: &[u8]) -> Result<[Option<(u32, u32)>; RAIL_COUNT], Error> {
    if request.len() != RPC_SIZE_VOLT_SET_VOLTAGE {
        return Err(Error::PmuFirmware);
    }
    let count = usize::from(request[VOLT_RAIL_COUNT_OFFSET]);
    if count == 0 || count > RAIL_COUNT {
        return Err(Error::PmuFirmware);
    }
    let mut targets = [None; RAIL_COUNT];
    for slot in 0..count {
        let record = VOLT_RAIL_RECORDS_OFFSET + slot * VOLT_RAIL_RECORD_BYTES;
        let rail = usize::from(request[record]);
        if rail >= RAIL_COUNT || targets[rail].is_some() {
            return Err(Error::PmuFirmware);
        }
        let target = idx::u32(request, record + 4);
        let floor = idx::u32(request, record + 8);
        if target == 0 || floor == 0 || floor > target {
            return Err(Error::PmuFirmware);
        }
        targets[rail] = Some((target, floor));
    }
    Ok(targets)
}

fn check_boardobj_group(request: &[u8]) -> Result<(), Error> {
    let envelope =
        request.len() >= GROUP_RPC_BYTES && request.len() <= pmu_fbq::REQUEST_BYTES_LIMIT;
    let header = request[0] == 0 && request[2] == FUNC_BOARDOBJ_GRP_CMD && request[3] == 0;
    // Byte 4 is the transport's status preset and must stay zero here.
    let copy_out = request[4] == 0 && request[0x11] <= 1;
    if envelope && header && copy_out && group_allowed(request[1], request[0x10]) {
        Ok(())
    } else {
        Err(Error::PmuFirmware)
    }
}

/// The write allowlist of the post-start session: exact clock and voltage RPCs, `BOARDOBJ_GRP_CMD`
/// table SET/copy-out requests for the known group units and classes, and the existing I2C receive
/// request. Any other unit, function, length or envelope is refused before the transport.
pub(super) fn check_write_request(request: &[u8]) -> Result<Follow, Error> {
    if request.len() < 3 || request[0] != 0 {
        return Err(Error::PmuFirmware);
    }
    match (request[1], request[2]) {
        (UNIT_I2C, FUNC_I2C_RX_QUEUE) => Ok(Follow::None),
        (UNIT_VOLT, FUNC_VOLT_SET_VOLTAGE) if request.len() == RPC_SIZE_VOLT_SET_VOLTAGE => {
            Ok(Follow::SetVoltage(parse_volt_rails(request)?))
        }
        (UNIT_VOLT, FUNC_VOLT_SANITY_CHECK) if request.len() == RPC_SIZE_VOLT_SET_VOLTAGE => {
            Ok(Follow::Sanity(parse_volt_rails(request)?))
        }
        (UNIT_VOLT, FUNC_VOLT_LOAD) if request.len() == RPC_SIZE_VOLT_LOAD => Ok(Follow::None),
        (UNIT_PMGR, FUNC_PMGR_GPIO_PIN_TABLE)
            if request.len() == PMGR_GPIO_PIN_TABLE_BYTES && request[3] == 0 && request[4] == 0 =>
        {
            Ok(Follow::None)
        }
        (UNIT_VOLT, FUNC_VOLT_RAIL_GET_VOLTAGE)
            if request.len() == RPC_SIZE_VOLT_RAIL_GET_VOLTAGE =>
        {
            let rail = request[0x14];
            if usize::from(rail) >= RAIL_COUNT {
                return Err(Error::PmuFirmware);
            }
            Ok(Follow::ReadRail(rail))
        }
        (UNIT_CLK, FUNC_CLK_MEASURE) if request.len() == CLK_MEASURE_BYTES => Ok(Follow::None),
        (UNIT_CLK, FUNC_CLK_LOAD) if request.len() == CLK_LOAD_BYTES => Ok(Follow::None),
        (UNIT_CLK, FUNC_CLK_SET) if request.len() == CLK_SET_BYTES => Ok(Follow::None),
        (UNIT_THERM, FUNC_THERM_0X06)
            if request.len() == THERM_0X06_BYTES && request[3] == 0 && request[4] == 0 =>
        {
            Ok(Follow::None)
        }
        (UNIT_THERM, FUNC_THERM_0X0A)
            if request.len() == THERM_RPC_BYTES && request[3] == 0 && request[4] == 0 =>
        {
            Ok(Follow::None)
        }
        (UNIT_THERM, FUNC_THERM_0X04)
            if request.len() == THERM_RPC_BYTES && request[3] == 0 && request[4] == 0 =>
        {
            Ok(Follow::None)
        }
        (UNIT_PERF, FUNC_PERF_VFE_LOAD)
            if request.len() == THERM_RPC_BYTES && request[3] == 0 && request[4] == 0 =>
        {
            Ok(Follow::None)
        }
        (unit, FUNC_BOARDOBJ_GRP_CMD)
            if [UNIT_VOLT, UNIT_THERM, UNIT_CLK, UNIT_PERF, UNIT_PMGR].contains(&unit) =>
        {
            check_boardobj_group(request)?;
            Ok(Follow::None)
        }
        _ => Err(Error::PmuFirmware),
    }
}

/// A ready transport with no failed or irregular message state.
pub(super) fn check_transport(transport: &Transport) -> Result<(), Error> {
    let ready = transport.is_ready()
        && !transport.has_failed()
        && !transport.is_falcon_halted()
        && transport.irregular_messages == 0
        && transport.rejected_messages == 0;
    if ready {
        Ok(())
    } else {
        Err(Error::PmuFirmware)
    }
}

/// The queues of the surface, also used for post-start requests. An event message is refused:
/// none is expected. The strict baseline of the board's voltage words applies to the default start
/// and read-only session; a write session has none here and verifies its rail readbacks through
/// [`VoltageGuard`](super::VoltageGuard).
pub(super) struct PmuIo<'a, H: Host> {
    host: &'a mut H,
    surface: u64,
    voltage: Option<&'a Voltage>,
    /// The first error of `host`, which an `NvStatus` cannot name.
    error: Option<Error>,
    /// The result of the stop that a failed voltage comparison tried.
    voltage_stop: Option<Result<(), Error>>,
}

impl<'a, H: Host> PmuIo<'a, H> {
    pub(super) fn new(host: &'a mut H, surface: u64, voltage: &'a Voltage) -> Self {
        Self {
            host,
            surface,
            voltage: Some(voltage),
            error: None,
            voltage_stop: None,
        }
    }

    /// Queues for a write session, where [`VoltageGuard`](super::VoltageGuard) checks the rail
    /// readbacks instead of the host's strict voltage baseline.
    pub(super) fn new_window(host: &'a mut H, surface: u64) -> Self {
        Self {
            host,
            surface,
            voltage: None,
            error: None,
            voltage_stop: None,
        }
    }

    pub(super) fn keep<T>(&mut self, result: Result<T, Error>) -> Result<T, NvStatus> {
        result.map_err(|error| {
            self.error.get_or_insert(error);
            pmu_fbq::GENERIC
        })
    }

    fn at(&self, offset: u32, bytes: usize) -> Result<u64, NvStatus> {
        surface_address(self.surface, offset, bytes).map_err(|_| NvStatus::INVALID_ARGUMENT)
    }

    /// Compares the voltage words. A failure records the error and how the stop of the PMU went.
    /// A write session has no strict baseline to compare here.
    pub(super) fn check_voltage(&mut self) -> Result<(), Error> {
        let Some(voltage) = self.voltage else {
            return Ok(());
        };
        match voltage::compare(self.host, voltage) {
            Ok(()) => Ok(()),
            Err((error, stopped)) => {
                self.voltage_stop = Some(stopped);
                self.error.get_or_insert(error);
                Err(error)
            }
        }
    }

    /// The result of the PMU stop that a failed voltage comparison tried, if there was one.
    pub(super) fn voltage_stop(&mut self) -> Option<Result<(), Error>> {
        self.voltage_stop.take()
    }

    /// An exchange after the start: a full, clean caller reply, no irregular or refused message,
    /// and the voltage unchanged at the end.
    pub(super) fn call(
        &mut self,
        transport: &mut Transport,
        request: &mut [u8],
        scratch_bytes: usize,
    ) -> Result<(), Error> {
        check_transport(transport)?;
        check_request(request, scratch_bytes)?;
        let outcome = transport.execute_with_scratch_outcome(
            self,
            pmu_fbq::Queue::Low,
            request,
            scratch_bytes,
            None,
        );
        let mut result = match self.error {
            Some(error) => Err(error),
            None => match outcome.status {
                Ok(status) if status == NvStatus::OK => Ok(()),
                Ok(status) if status == pmu_fbq::TIMEOUT => Err(Error::Timeout),
                _ => Err(Error::PmuFirmware),
            },
        };
        let clean = outcome.published
            && outcome.has_clean_caller_reply()
            && transport.is_ready()
            && !transport.has_failed()
            && !transport.is_falcon_halted()
            && transport.irregular_messages == 0
            && transport.rejected_messages == 0;
        if result.is_ok() && !clean {
            result = Err(Error::PmuFirmware);
        }
        if result.is_ok() {
            result = self.check_voltage();
        }
        if let Err(error) = result {
            self.error.get_or_insert(error);
            return Err(error);
        }
        Ok(())
    }

    /// An exchange after the start whose clean reply may carry a firmware refusal: the
    /// transport, full caller reply, framing and voltage must all be good, and the reply's
    /// status word and firmware status byte are returned as they are. A transport timeout,
    /// irregular reply or voltage failure returns the error and records it like [`Self::call`].
    pub(super) fn call_reply(
        &mut self,
        transport: &mut Transport,
        request: &mut [u8],
        scratch_bytes: usize,
    ) -> Result<(NvStatus, u8), Error> {
        check_transport(transport)?;
        check_request(request, scratch_bytes)?;
        let outcome = transport.execute_with_scratch_outcome(
            self,
            pmu_fbq::Queue::Low,
            request,
            scratch_bytes,
            None,
        );
        if let Some(error) = self.error {
            return Err(error);
        }
        let status = match outcome.status {
            Ok(status) if status == pmu_fbq::TIMEOUT => return Err(Error::Timeout),
            Err(status) if status == pmu_fbq::TIMEOUT => return Err(Error::Timeout),
            Ok(status) => status,
            Err(_) => return Err(Error::PmuFirmware),
        };
        let clean = outcome.published
            && outcome.has_clean_caller_reply()
            && transport.is_ready()
            && !transport.has_failed()
            && !transport.is_falcon_halted()
            && transport.irregular_messages == 0
            && transport.rejected_messages == 0;
        if !clean {
            return Err(Error::PmuFirmware);
        }
        self.check_voltage()?;
        Ok((status, request.get(5).copied().unwrap_or(0)))
    }

    /// Reads surface bytes after a request. Bounds and alignment are checked first.
    pub(super) fn read_surface(&mut self, offset: u32, out: &mut [u8]) -> Result<(), Error> {
        let address = surface_address(self.surface, offset, out.len())?;
        match fetch(self.host, address, out) {
            Ok(()) => Ok(()),
            Err(error) => {
                self.error.get_or_insert(error);
                Err(error)
            }
        }
    }

    /// Writes pre-encoded surface bytes in a write session. Bounds, word alignment and a non-empty
    /// whole number of words are checked first.
    pub(super) fn write_surface(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Error> {
        if bytes.is_empty() {
            return Err(Error::PmuFirmware);
        }
        let address = surface_address(self.surface, offset, bytes.len())?;
        match store_image(self.host, address, bytes) {
            Ok(()) => Ok(()),
            Err(error) => {
                self.error.get_or_insert(error);
                Err(error)
            }
        }
    }

    /// Notes how an exchange went: its status, with bit 16 for a failure on this side.
    pub(super) fn finish(self, code: u32, result: Result<NvStatus, NvStatus>) -> Result<(), Error> {
        let value = match result {
            Ok(status) => status.0,
            Err(status) => 1 << 16 | status.0,
        };
        self.host.note(code, value);
        match (self.error, result) {
            (Some(error), _) => Err(error),
            (None, Ok(NvStatus::OK)) => Ok(()),
            (None, Ok(pmu_fbq::TIMEOUT)) => Err(Error::Timeout),
            (None, _) => Err(Error::PmuFirmware),
        }
    }
}

impl<H: Host> pmu_fbq::Io for PmuIo<'_, H> {
    type Timeout = u64;

    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        let value = read(self.host, offset);
        self.keep(value)
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.host.write32(offset, value)
    }

    fn surface_read(&mut self, offset: u32, out: &mut [u8]) -> Result<(), NvStatus> {
        let address = self.at(offset, out.len())?;
        let result = fetch(self.host, address, out);
        self.keep(result)
    }

    fn surface_write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), NvStatus> {
        let address = self.at(offset, bytes.len())?;
        let result = store_image(self.host, address, bytes);
        self.keep(result)
    }

    /// In place: an element is too large for the kernel's stack.
    fn surface_write_command(
        &mut self,
        offset: u32,
        header: &[u8; REQUEST_OFFSET as usize],
        request: &[u8],
    ) -> Result<(), NvStatus> {
        let used = header.len() + request.len();
        let Some(rest) = (COMMAND_ELEMENT as usize).checked_sub(used) else {
            return Err(NvStatus::INVALID_ARGUMENT);
        };
        self.surface_write(offset, header)?;
        self.surface_write(offset + REQUEST_OFFSET, request)?;
        let address = self.at(offset + used as u32, rest)?;
        let result = store_zeros(self.host, address, rest as u64);
        self.keep(result)
    }

    /// The command must be in video memory before the queue head tells the PMU of it.
    fn bus_flush(&mut self) -> Result<(), NvStatus> {
        let mut word = [0; 4];
        self.surface_read(0, &mut word)?;
        self.host.write32(BUS_FLUSH, 1)?;
        let start = self.host.monotonic_ns();
        loop {
            match answer(self.host, BUS_FLUSH) {
                Ok(Some(value)) if value & 3 == 0 => return Ok(()),
                Ok(_) => {}
                Err(error) => return self.keep(Err(error)),
            }
            let checked = self.check_voltage();
            self.keep(checked)?;
            if self.host.monotonic_ns().wrapping_sub(start) >= ANSWER_NS {
                return self.keep(Err(Error::Timeout));
            }
            self.host.tick();
        }
    }

    fn timeout_start(&mut self) -> Result<u64, NvStatus> {
        Ok(self.host.monotonic_ns())
    }

    /// Every pass of a wait compares the voltage first.
    fn timeout_check(&mut self, started: &mut u64, _line: u32) -> Result<NvStatus, NvStatus> {
        let checked = self.check_voltage();
        self.keep(checked)?;
        self.host.tick();
        let elapsed = self.host.monotonic_ns().wrapping_sub(*started);
        Ok(if elapsed >= ANSWER_NS {
            pmu_fbq::TIMEOUT
        } else {
            NvStatus::OK
        })
    }

    fn interrupt_pass(&mut self) -> Result<bool, NvStatus> {
        let answer = answer(self.host, IRQSTAT);
        let pending = self.keep(answer)?.unwrap_or(0);
        if pending & BIT_HALT != 0 {
            return self.keep(Err(Error::PmuFirmware));
        }
        Ok(pending & (BIT_MESSAGE | BIT_EXTERNAL_ERROR) != 0)
    }

    fn init_done(&mut self) -> Result<(), NvStatus> {
        Ok(())
    }

    fn gpu_section(&mut self, _begin: bool) -> Result<(), NvStatus> {
        Ok(())
    }

    fn falcon_lookup(&mut self, _falcon: u32) -> Result<Option<bool>, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }

    fn event_time(&mut self) -> Result<u32, NvStatus> {
        Ok(self.host.monotonic_ns() as u32)
    }

    fn event(
        &mut self,
        _handler: Option<&'static Handler>,
        message: &[u8; MESSAGE_ELEMENT as usize],
    ) -> Result<NvStatus, NvStatus> {
        let kind = u32::from(message[5]) << 8 | u32::from(message[6]);
        self.host.note(note::PMU_EVENT, kind);
        self.keep(Err(Error::PmuFirmware))
    }
}

#[cfg(test)]
#[path = "firmware_tests.rs"]
mod tests;
