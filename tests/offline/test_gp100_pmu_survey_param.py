#!/usr/bin/env python3
"""Offline check of the opt-in `gp100_pmu_survey` module parameter, accessor and start wiring."""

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
FFI = ROOT / "tests/kernel-unit/ffi.c"
DOCS = ROOT / "docs/MODULE_PARAMETERS.md"
DIVERGENCES = ROOT / "docs/STOCK_DIVERGENCES.md"
BRINGUP = ROOT / "docs/GPU_BRINGUP_GUIDE.md"


class Gp100PmuSurveyParamTests(unittest.TestCase):
    def test_default_off_read_only_and_declared(self) -> None:
        owner = OWNER.read_text(encoding="utf-8")
        accessor = "bool nv_rs_gp100_pmu_survey(void) { return gp100_pmu_survey; }"
        self.assertIn("static bool gp100_pmu_survey;\nmodule_param(gp100_pmu_survey, bool, 0400);", owner)
        self.assertIn("MODULE_PARM_DESC(gp100_pmu_survey,", owner)
        self.assertIn(accessor, owner)
        self.assertIn("bool nv_rs_gp100_pmu_survey(void);", HEADER.read_text(encoding="utf-8"))
        ffi = FFI.read_text(encoding="utf-8")
        self.assertIn("void fixture_gp100_pmu_survey_set(bool on)", ffi)
        self.assertIn("bool nv_rs_gp100_pmu_survey(void) { return fixture_gp100_pmu_survey; }", ffi)

        docs = DOCS.read_text(encoding="utf-8")
        self.assertIn("`gp100_pmu_survey=0`", docs)
        self.assertIn("`VOLT_RAIL_GET_VOLTAGE`", docs)
        self.assertIn("`CLK_MEASURE`", docs)
        divergences = DIVERGENCES.read_text(encoding="utf-8")
        self.assertIn("gp100_pmu_survey=1", divergences)
        bringup = BRINGUP.read_text(encoding="utf-8")
        self.assertIn("`4c470027`", bringup)
        self.assertIn("`4c470028`", bringup)

        source = "\n".join((
            "#include <assert.h>",
            "#include <stdbool.h>",
            "static bool gp100_pmu_survey;",
            accessor,
            "int main(void) {",
            "    assert(!nv_rs_gp100_pmu_survey());",
            "    gp100_pmu_survey = true;",
            "    assert(nv_rs_gp100_pmu_survey());",
            "    return 0;",
            "}",
        ))
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "gp100_pmu_survey_param.c"
            binary = Path(tmp) / "gp100_pmu_survey_param"
            src.write_text(source, encoding="utf-8")
            subprocess.run(
                [os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(binary)],
                check=True,
            )
            subprocess.run([str(binary)], check=True, timeout=5)

    def test_one_shot_start_call_is_ordered_after_board_power_and_before_the_park_loop(self) -> None:
        adapter = ADAPTER.read_text(encoding="utf-8")
        call = "start_gp100_pmu_survey(lease, pci, &mut signed);"
        self.assertEqual(adapter.count(call), 1)
        board_call = "match start_gp100_pmu_board_power("
        board = adapter.index(board_call)
        survey = adapter.index(call)
        park = adapter.index("match nv_rs_runtime_park_wait(pci) {", survey)
        self.assertLess(board, survey)
        self.assertLess(survey, park)
        helper = adapter.index("fn start_gp100_pmu_survey(")
        body = adapter[helper : adapter.index("\n}\n", helper) + 3]
        self.assertIn("pmu_survey_enabled()", body)
        self.assertIn("running_mut()", body)
        self.assertIn("survey_pmu(&mut guard)", body)
        self.assertNotIn("shut_down_transport", body)
        self.assertNotIn("secure_boot::stop", body)


if __name__ == "__main__":
    unittest.main()
