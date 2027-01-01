#!/usr/bin/env python3
"""Offline checks for the tri-state `gp100_cold_post` module parameter (2 auto / 1 force / 0 off)."""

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
DEVINIT = ROOT / "src/nvidia/kernel/gp100_devinit.rs"
CORE = ROOT / "src/nvidia/src/gpu/gp100_cold_post.rs"
FFI = ROOT / "tests/kernel-unit/ffi.c"
DOCS = ROOT / "docs/MODULE_PARAMETERS.md"
DIVERGENCES = ROOT / "docs/STOCK_DIVERGENCES.md"
INSTALL = ROOT / "docs/INSTALL.md"


class Gp100ColdPostParamTests(unittest.TestCase):
    def test_default_auto_tri_state_param_and_docs(self) -> None:
        owner = OWNER.read_text(encoding="utf-8")
        self.assertIn("static unsigned int gp100_cold_post = 2;", owner)
        self.assertIn(
            "module_param_cb(gp100_cold_post, &nv_rs_gp100_cold_post_ops, &gp100_cold_post, 0400);",
            owner,
        )
        self.assertIn("MODULE_PARM_DESC(gp100_cold_post,", owner)
        self.assertIn(
            "unsigned int nv_rs_gp100_cold_post(void) { return READ_ONCE(gp100_cold_post); }",
            owner,
        )
        # Bool compat: digits 0/1/2 single char only, letters via kstrtobool (noarg name = 1).
        self.assertIn("static int nv_rs_gp100_cold_post_set(", owner)
        self.assertIn("if (mode > 2 || (val[1] && strcmp(val + 1,", owner)
        self.assertIn("int error = kstrtobool(val, &on);", owner)
        self.assertIn(".flags = KERNEL_PARAM_OPS_FL_NOARG,", owner)
        self.assertIn(
            "unsigned int nv_rs_gp100_cold_post(void);", HEADER.read_text(encoding="utf-8")
        )
        ffi = FFI.read_text(encoding="utf-8")
        self.assertIn(
            "unsigned int nv_rs_gp100_cold_post(void) { return fixture_gp100_cold_post; }",
            ffi,
        )

        docs = DOCS.read_text(encoding="utf-8")
        self.assertIn("`gp100_cold_post=2`", docs)
        self.assertIn("`0` (off, explicit opt-out)", docs)
        self.assertIn("`1` (force, the historical opt-in)", docs)
        self.assertIn("10de:15f8", docs)
        self.assertIn("gp100_cold_post=2", DIVERGENCES.read_text(encoding="utf-8"))
        self.assertIn("gp100_cold_post=2", INSTALL.read_text(encoding="utf-8"))
        self.assertIn("gp100_cold_post=0", INSTALL.read_text(encoding="utf-8"))

        core = CORE.read_text(encoding="utf-8")
        self.assertIn("pub enum ColdPostMode", core)
        self.assertIn("pub const P100_DEVICE_ID: u16 = 0x15f8;", core)
        self.assertIn("pub const fn from_param(value: u32) -> Option<Self>", core)
        self.assertIn("pub const fn admits(self, pci_device: u16) -> bool", core)
        self.assertIn("pub const fn resets_pmu_before_acr(", core)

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
                "static unsigned int gp100_cold_post = 2;",
                "static int nv_rs_gp100_cold_post_set(const char *val, const struct kernel_param *kp)",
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
                "unsigned int nv_rs_gp100_cold_post(void) { return READ_ONCE(gp100_cold_post); }",
                "int main(void) {",
                "    struct kernel_param kp = { &gp100_cold_post };",
                "    assert(nv_rs_gp100_cold_post() == 2);",
                "    assert(nv_rs_gp100_cold_post_set(\"0\", &kp) == 0 && nv_rs_gp100_cold_post() == 0);",
                "    assert(nv_rs_gp100_cold_post_set(\"1\", &kp) == 0 && nv_rs_gp100_cold_post() == 1);",
                "    assert(nv_rs_gp100_cold_post_set(\"2\", &kp) == 0 && nv_rs_gp100_cold_post() == 2);",
                "    assert(nv_rs_gp100_cold_post_set(\"3\", &kp) != 0 && nv_rs_gp100_cold_post() == 2);",
                "    assert(nv_rs_gp100_cold_post_set(\"02\", &kp) != 0 && nv_rs_gp100_cold_post() == 2);",
                "    assert(nv_rs_gp100_cold_post_set(\"off\", &kp) == 0 && nv_rs_gp100_cold_post() == 0);",
                "    assert(nv_rs_gp100_cold_post_set(\"on\", &kp) == 0 && nv_rs_gp100_cold_post() == 1);",
                "    assert(nv_rs_gp100_cold_post_set(NULL, &kp) == 0 && nv_rs_gp100_cold_post() == 1);",
                "    return 0;",
                "}",
            )
        )
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "gp100_cold_post_param.c"
            binary = Path(tmp) / "gp100_cold_post_param"
            src.write_text(source, encoding="utf-8")
            subprocess.run(
                [
                    os.environ.get("CC", "cc"),
                    "-std=c11",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    str(src),
                    "-o",
                    str(binary),
                ],
                check=True,
            )
            subprocess.run([str(binary)], check=True, timeout=5)

    def test_adapter_wiring_auto_force_off(self) -> None:
        adapter = ADAPTER.read_text(encoding="utf-8")
        # Single early tri-state read, fail closed on out-of-range.
        self.assertIn("ColdPostMode::from_param(unsafe {", adapter)
        self.assertIn(".ok_or(-22)?", adapter)
        self.assertIn("let mut gp100_posted_this_load = false;", adapter)
        # Cold-post gate: Auto admits 15f8 only (via admits), Force any GP100, Off never.
        self.assertIn("gp100_cold_post_mode.admits(lease.device()?)", adapter)
        self.assertIn(
            "match crate::gp100_devinit::post_if_cold(&mut guard) {\n"
            "            Ok(posted) => gp100_posted_this_load = posted,\n"
            "            Err(error) => {\n"
            "                restore_retained_refusal_baselines(lease, pci, &mut guard);\n"
            "                return Err(error);\n"
            "            }\n"
            "        }",
            adapter,
        )
        # ACR reset gate delegated to the pure mode (Auto needs an actual post).
        self.assertIn("cold_post.resets_pmu_before_acr(posted_this_load)", adapter)
        # VRAM hint: admitted boards suppress the hint (already tried), others name it.
        self.assertIn("gp100_cold_post_mode.admits(pci_device)", adapter)
        # signed-GR stays auto on 15f8; gp100_plan is tri-state auto on 15f8.
        owner = OWNER.read_text(encoding="utf-8")
        self.assertIn("static unsigned int gp100_signed_gr = 2;", owner)
        self.assertIn("static unsigned int gp100_plan = 2;", owner)
        # devinit kernel fn reports Posted.
        devinit = DEVINIT.read_text(encoding="utf-8")
        self.assertIn("pub(crate) fn post_if_cold(guard: &mut LockedGpuRegisters) -> Result<bool, i32>", devinit)
        self.assertIn("Ok(true)", devinit)
        self.assertIn("Ok(false)", devinit)


if __name__ == "__main__":
    unittest.main()
