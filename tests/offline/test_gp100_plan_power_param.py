#!/usr/bin/env python3
"""Offline checks of the default-auto `gp100_plan` and opt-in `gp100_pwr_cap` module parameters, wiring and refusals."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
OWNER = ROOT / "kernel-open/nvidia/gpu_owner.c"
HEADER = ROOT / "kernel-open/nvidia/gpu_owner.h"
ADAPTER = ROOT / "src/nvidia/kernel/adapter_start.rs"
SIGNED_GR = ROOT / "src/nvidia/kernel/gp100_signed_gr.rs"
PLAN = ROOT / "src/nvidia/kernel/gp100_plan.rs"
CORE_PLAN = ROOT / "src/nvidia/src/gpu/gp100_plan.rs"
RMAPI_GPU = ROOT / "src/nvidia/src/rmapi/gpu.rs"
RMAPI_NODE = ROOT / "src/nvidia/kernel/rmapi_node.rs"
CONTROL_TABLE = ROOT / "src/nvidia/src/rmapi/control_table.rs"
FFI = ROOT / "tests/kernel-unit/ffi.c"
KERNEL_TESTS = ROOT / "src/nvidia/kernel/gp100_signed_gr_tests.rs"
PLAN_TESTS = ROOT / "src/nvidia/kernel/gp100_plan_tests.rs"
CORE_MOVE = ROOT / "src/nvidia/src/gpu/gp100_clock_move.rs"
DOCS = ROOT / "docs/MODULE_PARAMETERS.md"
DIVERGENCES = ROOT / "docs/STOCK_DIVERGENCES.md"
BRINGUP = ROOT / "docs/GPU_BRINGUP_GUIDE.md"


def function_body(text: str, signature: str) -> str:
    start = text.index(signature)
    return text[start : text.index("\n}\n", start) + 3]


class Gp100PlanPowerParamTests(unittest.TestCase):
    def test_default_auto_tri_state_param_and_docs(self) -> None:
        owner = OWNER.read_text(encoding="utf-8")
        # gp100_plan is tri-state now (2 auto default, 1 force, 0 off); rails/pwr_cap/idle/cilp
        # stay at their default-off values.
        self.assertIn("static unsigned int gp100_plan = 2;", owner)
        self.assertIn(
            "module_param_cb(gp100_plan, &nv_rs_gp100_plan_ops, &gp100_plan, 0400);", owner
        )
        self.assertIn("MODULE_PARM_DESC(gp100_plan,", owner)
        self.assertIn(
            "unsigned int nv_rs_gp100_plan(void) { return READ_ONCE(gp100_plan); }", owner
        )
        # Bool compat: digits 0/1/2 single char only, letters via kstrtobool (noarg name = 1).
        self.assertIn("static int nv_rs_gp100_plan_set(", owner)
        self.assertIn("if (mode > 2 || (val[1] && strcmp(val + 1,", owner)
        self.assertIn("int error = kstrtobool(val, &on);", owner)
        self.assertIn(".flags = KERNEL_PARAM_OPS_FL_NOARG,", owner)
        for name, accessor in (
            ("gp100_plan_rails", "bool nv_rs_gp100_plan_rails(void) { return gp100_plan_rails; }"),
            ("gp100_pwr_cap", "bool nv_rs_gp100_pwr_cap(void) { return gp100_pwr_cap; }"),
        ):
            self.assertIn(f"static bool {name};\nmodule_param({name}, bool, 0400);", owner)
            self.assertIn(f"MODULE_PARM_DESC({name},", owner)
            self.assertIn(accessor, owner)
        self.assertIn("static unsigned int gp100_cilp;\nmodule_param(gp100_cilp, uint, 0400);", owner)
        self.assertIn(
            "static unsigned int gp100_idle_s;\nmodule_param(gp100_idle_s, uint, 0400);",
            owner,
        )
        self.assertIn("MODULE_PARM_DESC(gp100_idle_s,", owner)
        self.assertIn(
            "unsigned int nv_rs_gp100_idle_s(void) { return gp100_idle_s; }", owner
        )
        header = HEADER.read_text(encoding="utf-8")
        self.assertIn("unsigned int nv_rs_gp100_plan(void);", header)
        self.assertIn("bool nv_rs_gp100_plan_rails(void);", header)
        self.assertIn("bool nv_rs_gp100_pwr_cap(void);", header)
        self.assertIn("unsigned int nv_rs_gp100_idle_s(void);", header)
        # Signed-gr P2 doc wording: the shutdown refusal is any nonzero mode on every GP100.
        self.assertIn("nonzero (1 force or 2 auto)", header)
        self.assertIn("every GP100 board (15f0..15ff)", header)

        # The RM controls that the plan gates stay administrator-only (flags 0x44).
        table = CONTROL_TABLE.read_text(encoding="utf-8")
        for line in (
            "m(0x4b01b3, 0x2080e086, 0x44, 0, 3, 58524),",
            "m(0x4b01b3, 0x2080e0a6, 0x44, 0, 34720, 58556),",
            "m(0x4b01b3, 0x2080e61e, 0x44, 0, 12, 58597),",
        ):
            self.assertIn(line, table)

        ffi = FFI.read_text(encoding="utf-8")
        self.assertIn("void fixture_gp100_plan_set(unsigned int mode)", ffi)
        self.assertIn("unsigned int nv_rs_gp100_plan(void) { return fixture_gp100_plan; }", ffi)
        for name in ("gp100_plan_rails", "gp100_pwr_cap"):
            self.assertIn(f"void fixture_{name}_set(bool on)", ffi)
            self.assertIn(f"bool nv_rs_{name}(void) {{ return fixture_{name}; }}", ffi)
        self.assertIn("void fixture_gp100_idle_s_set(u32 value)", ffi)
        self.assertIn("u32 nv_rs_gp100_idle_s(void) { return fixture_gp100_idle_s; }", ffi)
        tests = KERNEL_TESTS.read_text(encoding="utf-8")
        self.assertIn("fixture_gp100_plan_set(mode: u32)", tests)
        self.assertIn("fixture_gp100_plan_rails_set(on: bool)", tests)
        self.assertIn("fixture_gp100_pwr_cap_set(on: bool)", tests)

        docs = DOCS.read_text(encoding="utf-8")
        self.assertIn("`gp100_plan=2`", docs)
        self.assertIn("`0` (off, explicit opt-out)", docs)
        self.assertIn("`1` (force, the historical opt-in)", docs)
        self.assertIn("10de:15f8", docs)
        self.assertIn("`gp100_plan_rails=0`", docs)
        self.assertIn("`gp100_idle_s=0`", docs)
        self.assertIn("`gp100_pwr_cap=0`", docs)
        self.assertIn("read-only `0400`", docs)
        self.assertIn("TableSetup::Required", docs)
        self.assertIn("not yet been validated", docs)
        divergences = DIVERGENCES.read_text(encoding="utf-8")
        self.assertIn("gp100_plan=2", divergences)
        self.assertIn("gp100_plan=1", divergences)
        self.assertIn("gp100_pwr_cap=1", divergences)
        self.assertIn("has_power_governor", divergences)
        self.assertIn("gp100_idle_s", divergences)
        self.assertIn("every GP100 board (`15f0..15ff`)", divergences)
        core = CORE_PLAN.read_text(encoding="utf-8")
        self.assertIn("pub enum PlanMode", core)
        self.assertIn("pub const P100_DEVICE_ID: u16 = 0x15f8;", core)
        self.assertIn("pub const fn from_param(value: u32) -> Option<Self>", core)
        self.assertIn("pub const fn admits(self, pci_device: u16) -> bool", core)
        bringup = BRINGUP.read_text(encoding="utf-8")
        for note in ("`4c470029`", "`4c47002a`", "`4c47002b`", "`4c47002c`", "`4c47002d`"):
            self.assertIn(note, bringup)

    def test_live_fuses_feed_validation_only_when_plan_enabled(self) -> None:
        plan = PLAN.read_text(encoding="utf-8")
        self.assertIn("gp100_vfe_fuses::read_live_fuses", plan)
        self.assertIn("PlanRefusal::Snapshot(7)", plan)
        self.assertIn("0xfd00_0002", plan)
        self.assertIn("0xfe00_0002", plan)
        self.assertIn("move_card_fused(", plan)
        self.assertIn("derive_rung_target(", plan)
        self.assertNotIn("move_card_defaults", plan)
        self.assertNotIn("validate_defaults", plan)
        self.assertNotIn("target_rails_checked_live(", plan)

        move = CORE_MOVE.read_text(encoding="utf-8")
        self.assertIn("pub fn move_card_fused<", move)

        tests = PLAN_TESTS.read_text(encoding="utf-8")
        self.assertIn("fn derived_rails_opt_in_raises_the_boot_rung_clamp", tests)
        self.assertIn("fn derived_rails_proof_refusal_fails_closed_without_a_move", tests)
        self.assertIn("fn live_fuses_refused_hold_the_move_and_trip", tests)
        self.assertIn("fn live_fuses_success_reads_each_vfe_fuse_register_once", tests)
        self.assertIn("fn a_disabled_or_unstarted_plan_reads_no_fuse_registers", tests)

    def test_c_setter_accepts_only_0_1_2_and_bool_letters(self) -> None:
        source = "\n".join(
            (
                "#include <assert.h>",
                "#include <stdbool.h>",
                "#include <string.h>",
                "#include <ctype.h>",
                "#define READ_ONCE(x) (x)",
                "#define WRITE_ONCE(dst, v) ((dst) = (v))",
                "static int kstrtobool(const char *s, bool *res) {",
                "    if (!strcmp(s, \"y\") || !strcmp(s, \"yes\") || !strcmp(s, \"on\") || !strcmp(s, \"1\")) { *res = true; return 0; }",
                "    if (!strcmp(s, \"n\") || !strcmp(s, \"no\") || !strcmp(s, \"off\") || !strcmp(s, \"0\")) { *res = false; return 0; }",
                "    return -22;",
                "}",
                "struct kernel_param { void *arg; };",
                "static unsigned int gp100_plan = 2;",
                "static int nv_rs_gp100_plan_set(const char *val, const struct kernel_param *kp)",
                "{",
                "    unsigned int mode = 1;",
                "    if (val && isdigit(*val)) {",
                "        mode = *val - '0';",
                "        if (mode > 2 || (val[1] && strcmp(val + 1, \"\\n\")))",
                "            return -22;",
                "    } else if (val) {",
                "        bool on; int error = kstrtobool(val, &on);",
                "        if (error) return error;",
                "        if (on) mode = 1; else mode = 0;",
                "    }",
                "    WRITE_ONCE(*(unsigned int *)kp->arg, mode);",
                "    return 0;",
                "}",
                "unsigned int nv_rs_gp100_plan(void) { return READ_ONCE(gp100_plan); }",
                "int main(void) {",
                "    struct kernel_param kp = { &gp100_plan };",
                "    assert(nv_rs_gp100_plan() == 2);",
                "    assert(nv_rs_gp100_plan_set(\"0\", &kp) == 0 && nv_rs_gp100_plan() == 0);",
                "    assert(nv_rs_gp100_plan_set(\"1\", &kp) == 0 && nv_rs_gp100_plan() == 1);",
                "    assert(nv_rs_gp100_plan_set(\"2\", &kp) == 0 && nv_rs_gp100_plan() == 2);",
                "    assert(nv_rs_gp100_plan_set(\"3\", &kp) != 0 && nv_rs_gp100_plan() == 2);",
                "    assert(nv_rs_gp100_plan_set(\"02\", &kp) != 0 && nv_rs_gp100_plan() == 2);",
                "    assert(nv_rs_gp100_plan_set(\"off\", &kp) == 0 && nv_rs_gp100_plan() == 0);",
                "    assert(nv_rs_gp100_plan_set(\"on\", &kp) == 0 && nv_rs_gp100_plan() == 1);",
                "    assert(nv_rs_gp100_plan_set(NULL, &kp) == 0 && nv_rs_gp100_plan() == 1);",
                "    return 0;",
                "}",
            )
        )
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "gp100_plan_param.c"
            binary = Path(tmp) / "gp100_plan_param"
            src.write_text(source, encoding="utf-8")
            subprocess.run(
                [os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(binary)],
                check=True,
            )
            subprocess.run([str(binary)], check=True, timeout=5)

    def test_rails_and_power_cap_accessors_stay_bool_and_default_false(self) -> None:
        owner = OWNER.read_text(encoding="utf-8")
        accessors = (
            "bool nv_rs_gp100_plan_rails(void) { return gp100_plan_rails; }",
            "bool nv_rs_gp100_pwr_cap(void) { return gp100_pwr_cap; }",
        )
        for accessor in accessors:
            self.assertIn(accessor, owner)
        source = "\n".join(
            (
                "#include <assert.h>",
                "#include <stdbool.h>",
                "static bool gp100_plan_rails;",
                "static bool gp100_pwr_cap;",
                *accessors,
                "int main(void) {",
                "    assert(!nv_rs_gp100_plan_rails());",
                "    assert(!nv_rs_gp100_pwr_cap());",
                "    gp100_plan_rails = true;",
                "    assert(nv_rs_gp100_plan_rails());",
                "    assert(!nv_rs_gp100_pwr_cap());",
                "    gp100_pwr_cap = true;",
                "    assert(nv_rs_gp100_pwr_cap());",
                "    return 0;",
                "}",
            )
        )
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "gp100_plan_power_param.c"
            binary = Path(tmp) / "gp100_plan_power_param"
            src.write_text(source, encoding="utf-8")
            subprocess.run(
                [os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(binary)],
                check=True,
            )
            subprocess.run([str(binary)], check=True, timeout=5)

    def test_core_refusals_and_readiness_predicate(self) -> None:
        core = CORE_PLAN.read_text(encoding="utf-8")
        ready = function_body(core, "    pub const fn plan_ready(&self) -> bool {")
        for part in (
            "self.enabled",
            "self.ready",
            "self.held_rung != NO_RUNG",
            "!self.guard_trip",
            "!self.distrusted",
        ):
            self.assertIn(part, ready)
        governing = function_body(core, "    pub const fn power_governor_ready(&self) -> bool {")
        self.assertIn("self.plan_ready() && self.pwr_cap && self.reading_fresh", governing)

        set_clock = function_body(core, "pub fn set_app_clock(state: &mut State, params: &mut [u8]) -> NvStatus {")
        self.assertIn("if !state.plan_ready()", set_clock)
        self.assertIn("return status::NOT_SUPPORTED", set_clock)
        self.assertIn("state.app_clock.requested_mhz2 = mhz2", set_clock)
        set_enable = function_body(
            core, "pub fn set_app_clock_enable(state: &mut State, params: &mut [u8]) -> NvStatus {"
        )
        self.assertIn("if !state.plan_ready()", set_enable)
        self.assertIn("return status::NOT_SUPPORTED", set_enable)
        self.assertIn("state.app_clock.enabled = enabled", set_enable)
        vpstates = function_body(
            core, "pub fn vpstates_control(state: &State, params: &mut [u8]) -> NvStatus {"
        )
        self.assertIn("if state.plan_ready()", vpstates)
        self.assertIn("perf_vpstates_control_gp100(params)", vpstates)
        self.assertIn("self.up_failures.expire(input.now_ms)", core)
        self.assertIn("blocked.expired(input.now_ms)", core)

        rmapi = RMAPI_GPU.read_text(encoding="utf-8")
        self.assertIn(
            "ctrl_ext2::CMD_PERF_E0_E0A6 if is_gp100_recorded_board(gpu) => {\n"
            "                crate::gpu::gp100_plan::set_app_clock(&mut gpu.gp100_plan, params)",
            rmapi,
        )
        self.assertIn(
            "ctrl_ext2::CMD_PERF_E0_E086 if is_gp100_recorded_board(gpu) => {\n"
            "                crate::gpu::gp100_plan::set_app_clock_enable(&mut gpu.gp100_plan, params)",
            rmapi,
        )
        self.assertIn(
            "is_gp100_recorded_board(self) && self.gp100_plan.power_governor_ready()", rmapi
        )
        self.assertIn(
            "CMD_PERF_VPSTATES_GET_CONTROL if gpu.is_gp100() => {\n"
            "                crate::gpu::gp100_plan::vpstates_control(&gpu.gp100_plan, params)",
            rmapi,
        )

    def test_kernel_wiring_start_tick_teardown_and_deactivation(self) -> None:
        adapter = ADAPTER.read_text(encoding="utf-8")
        call = "start_gp100_plan("
        self.assertEqual(adapter.count("let gp100_plan_started = start_gp100_plan("), 1)
        board = adapter.index("match start_gp100_pmu_board_power(")
        plan = adapter.index("let gp100_plan_started = start_gp100_plan(")
        park = adapter.index("match nv_rs_runtime_park_wait(pci) {", plan)
        self.assertLess(board, plan)
        self.assertLess(plan, park)
        # Tri-state checked before any GP100 work, fail closed on out-of-range; non-GP100
        # stays Off. The fail-closed `?` sits at the top of the pre-GSP open, before the
        # firmware request, the signed slot and runtime activation, so an invalid value fails
        # the open before any firmware starts or teardown can be bypassed; the start site
        # re-reads the same immutable parameter without a `?` (off fallback, unreachable after
        # the early check).
        self.assertEqual(adapter.count("crate::gp100_plan::mode().ok_or(-22)?"), 1)
        mode_read = adapter.index("crate::gp100_plan::mode().ok_or(-22)?")
        firmware_request = adapter.index("LoadedPack::request_legacy(pci")
        signed_request = adapter.index("request_signed_slot(pci")
        self.assertLess(mode_read, firmware_request)
        self.assertLess(mode_read, signed_request)
        self.assertLess(signed_request, plan)
        self.assertNotIn("crate::gp100_plan::mode().ok_or(-22)", adapter[plan:])
        self.assertIn(
            ".unwrap_or(nv_rs_core::gpu::gp100_plan::PlanMode::Off)", adapter
        )
        self.assertIn("nv_rs_core::gpu::gp100_plan::PlanMode::Off", adapter)
        start = function_body(adapter, "fn start_gp100_plan(")
        self.assertNotIn("crate::gp100_plan::mode()", start)
        self.assertIn("mode: nv_rs_core::gpu::gp100_plan::PlanMode", start)
        self.assertIn("mode.admits(pci_device)", start)
        self.assertIn("if !enabled", start)
        self.assertIn("crate::gp100_signed_gr::power_cap_enabled()", start)
        self.assertIn("PLAN_REFUSAL_NO_SESSION", start)
        self.assertIn("copy_prom(pci)", start)
        self.assertIn("lease.lock_register_io()", start)
        self.assertIn("read_temperature", start)

        tick = function_body(adapter, "fn gp100_runtime_tick(")
        self.assertIn("now_ns >= *plan_next_ns || power_due", tick)
        self.assertIn("if !power_due && !plan_due", tick)
        self.assertIn("if plan_started && plan_due", tick)
        self.assertIn("poll_tick = Some(fresh)", tick)
        self.assertIn("else if plan_due && !power_active", tick)
        self.assertIn("poll_tick = Some(None)", tick)
        self.assertNotIn("} else if plan_due {\n            // No board power poll", tick)
        self.assertIn("gp100_plan_view(pci)", tick)
        self.assertIn("update_gp100_plan_status", tick)

        plan_kernel = PLAN.read_text(encoding="utf-8")
        self.assertIn("PLAN_PROM_BYTES: usize = 0x2_0000", plan_kernel)
        self.assertIn("TableSetup::Required", plan_kernel)
        self.assertIn("parse_into(&gp100rom)", plan_kernel)
        self.assertIn("plan_from_parsed(", plan_kernel)
        self.assertIn("transport_ready", plan_kernel)
        self.assertIn("session_failed || !transport_ready", plan_kernel)
        self.assertIn("ready: !session_distrusted && transport_ready && !guard_trip", plan_kernel)
        self.assertIn("fn idle_look<H: Host>", plan_kernel)
        self.assertIn("gp100_idle::look(", plan_kernel)
        self.assertIn("gp100_idle::DEVICE_INFO", plan_kernel)
        self.assertIn("temperature_c", plan_kernel)

        signed = SIGNED_GR.read_text(encoding="utf-8")
        enable = function_body(signed, "    pub(super) fn enable_plan(")
        self.assertIn("crate::gp100_plan::Plan::new(", enable)
        self.assertIn("idle_after_ms()", enable)
        self.assertIn("transport_ready(transport)", enable)
        self.assertIn(".status(distrusted, transport_ready)", enable)
        tick_fn = function_body(signed, "    pub(super) fn plan_tick(")
        self.assertIn("plan_heap.get().tick(", tick_fn)
        self.assertIn("plan_heap.as_ref().status(distrusted, transport_ready)", tick_fn)
        retire = function_body(signed, "pub(super) fn retire(")
        restore_at = retire.index("plan.get().restore(")
        finish_at = retire.index("finish_plan_restore(pci, restored, pmu_runs)?;")
        shut_at = retire.index("pmu.get().transport.shut_down()")
        release_at = retire.index("release(pci, guard, session, unload)")
        self.assertLess(restore_at, finish_at)
        self.assertLess(finish_at, shut_at)
        self.assertLess(shut_at, release_at)
        self.assertIn("let pmu_runs = pmu.get().session.pmu_runs();", retire)
        finish_restore = function_body(signed, "fn finish_plan_restore(")
        self.assertIn("refuse(pci, Stop::Restore)", finish_restore)
        self.assertIn("return Err(-5)", finish_restore)
        shut_down = function_body(signed, "    pub(super) fn shut_down_transport(&mut self) {")
        self.assertIn("pmu.plan = None", shut_down)
        self.assertIn("pmu.plan_rom = None", shut_down)

        node = RMAPI_NODE.read_text(encoding="utf-8")
        self.assertIn(
            "facts.gp100_plan = nv_rs_core::gpu::gp100_plan::State::NEW;", node
        )


if __name__ == "__main__":
    unittest.main()
