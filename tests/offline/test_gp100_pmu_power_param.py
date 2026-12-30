#!/usr/bin/env python3
"""Offline check of the opt-in `gp100_pmu_i2c` module parameter and its C accessor."""

from __future__ import annotations

import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
OWNER = ROOT / "kernel-open/nvidia/gpu_owner.c"
HEADER = ROOT / "kernel-open/nvidia/gpu_owner.h"
DOCS = ROOT / "docs/MODULE_PARAMETERS.md"


class Gp100PmuPowerParamTests(unittest.TestCase):
    def test_default_off_read_only_and_declared(self) -> None:
        owner = OWNER.read_text(encoding="utf-8")
        accessor = "bool nv_rs_gp100_pmu_i2c(void) { return gp100_pmu_i2c; }"
        self.assertIn("static bool gp100_pmu_i2c;\nmodule_param(gp100_pmu_i2c, bool, 0400);", owner)
        self.assertIn("MODULE_PARM_DESC(gp100_pmu_i2c,", owner)
        self.assertIn(accessor, owner)
        self.assertIn("bool nv_rs_gp100_pmu_i2c(void);", HEADER.read_text(encoding="utf-8"))
        docs = DOCS.read_text(encoding="utf-8")
        self.assertIn("`gp100_pmu_i2c=0`", docs)
        self.assertIn("read-only `RM_PMU_UNIT_I2C`", docs)

        source = "\n".join((
            "#include <assert.h>",
            "#include <stdbool.h>",
            "static bool gp100_pmu_i2c;",
            accessor,
            "int main(void) {",
            "    assert(!nv_rs_gp100_pmu_i2c());",
            "    gp100_pmu_i2c = true;",
            "    assert(nv_rs_gp100_pmu_i2c());",
            "    return 0;",
            "}",
        ))
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(tmp) / "gp100_pmu_i2c_param.c"
            binary = Path(tmp) / "gp100_pmu_i2c_param"
            src.write_text(source, encoding="utf-8")
            subprocess.run(
                [os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror", str(src), "-o", str(binary)],
                check=True,
            )
            subprocess.run([str(binary)], check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()
