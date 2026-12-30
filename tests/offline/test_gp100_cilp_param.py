#!/usr/bin/env python3
"""Offline checks for the opt-in GP100 CILP module parameter and its documentation."""

from __future__ import annotations

from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[2]


class Gp100CilpParamTests(unittest.TestCase):
    def test_kernel_parameter_default_accessor_and_docs(self) -> None:
        owner = (ROOT / "kernel-open/nvidia/gpu_owner.c").read_text(encoding="utf-8")
        self.assertIn(
            "static unsigned int gp100_cilp;\nmodule_param(gp100_cilp, uint, 0400);",
            owner,
        )
        self.assertIn("unsigned int nv_rs_gp100_cilp(void) { return gp100_cilp; }", owner)
        header = (ROOT / "kernel-open/nvidia/gpu_owner.h").read_text(encoding="utf-8")
        self.assertIn("unsigned int nv_rs_gp100_cilp(void);", header)

        params = (ROOT / "docs/MODULE_PARAMETERS.md").read_text(encoding="utf-8")
        self.assertIn("`gp100_cilp=0`", params)
        self.assertIn("read-only `0400`", params)

        guide = (ROOT / "docs/GPU_BRINGUP_GUIDE.md").read_text(encoding="utf-8")
        for note in ("43490010", "43490011", "43490012", "43490013", "43490014"):
            self.assertIn(note, guide)

        divergences = (ROOT / "docs/STOCK_DIVERGENCES.md").read_text(encoding="utf-8")
        self.assertIn("### SD-263:", divergences)
        self.assertIn("gp100_cilp=1", divergences)


if __name__ == "__main__":
    unittest.main()
