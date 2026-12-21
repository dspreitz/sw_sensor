"""Tests for the warning limit of scripts/ci_build.py (--max-warnings).

The diagnostic lines have the format of arm-none-eabi-gcc 14.3, as in the
build log of compile.log.
"""

import os
import sys
import unittest
from pathlib import Path

sys.path.insert(0, os.environ.get("SW_STM32_SCRIPTS",
                                  str(Path(__file__).resolve().parents[2] / "scripts")))
import ci_build  # noqa: E402

COMPILER_STDERR = """\
../Communication/uSD_helpers.cpp: In function 'void write_crash_dump(char*, int)':
../Communication/uSD_helpers.cpp:602:15: warning: conversion from 'double' to 'float' may change value [-Wfloat-conversion]
  602 |     value *= 180.0 / M_PI_F;
../Communication/GNSS_driver.cpp:252:12: warning: declaration of 'result' shadows a previous local [-Wshadow]
../Core/Src/main.c:10:1: error: expected ';' before '}' token
"""

LINKER_STDERR = """\
/opt/arm/bin/ld: warning: sw_sensor.elf has a LOAD segment with RWX permissions
/opt/arm/bin/ld: note: some other note
"""


def diags(stderr):
    return sorted({(m.group("kind"), m.group("flag") or "(no flag)", m.group("file"),
                    int(m.group("line")), m.group("msg"))
                   for m in ci_build.DIAG.finditer(stderr)})


class Parsing(unittest.TestCase):
    def test_compiler_warnings_and_errors(self):
        d = diags(COMPILER_STDERR)
        self.assertEqual([x[0] for x in d], ["error", "warning", "warning"])
        self.assertIn(("warning", "-Wshadow", "../Communication/GNSS_driver.cpp", 252,
                       "declaration of 'result' shadows a previous local"), d)

    def test_linker_warnings(self):
        self.assertEqual(ci_build.LINK_WARNING.findall(LINKER_STDERR),
                         ["/opt/arm/bin/ld: warning: sw_sensor.elf has a LOAD segment with RWX permissions"])


class Limit(unittest.TestCase):
    compiler = diags(COMPILER_STDERR)  # 2 warnings, 1 error
    linker = ci_build.LINK_WARNING.findall(LINKER_STDERR)  # 1 warning

    def test_no_limit(self):
        self.assertEqual(ci_build.check_warnings(self.compiler, self.linker, None), ([], False))

    def test_within_limit(self):
        self.assertEqual(ci_build.check_warnings(self.compiler, self.linker, 3), ([], False))

    def test_zero_without_warnings(self):
        self.assertEqual(ci_build.check_warnings([], [], 0), ([], False))

    def test_errors_are_not_counted(self):
        errors = [d for d in self.compiler if d[0] == "error"]
        self.assertEqual(ci_build.check_warnings(errors, [], 0), ([], False))

    def test_above_limit_lists_every_warning(self):
        lines, exceeded = ci_build.check_warnings(self.compiler, self.linker, 2)
        self.assertTrue(exceeded)
        self.assertEqual(lines[0], "ERROR: 3 compiler and linker warnings, at most 2 allowed:")
        self.assertEqual(len(lines), 4)
        self.assertTrue(any("GNSS_driver.cpp:252" in l and "[-Wshadow]" in l for l in lines))
        self.assertTrue(lines[-1].startswith("  (link) "))

    def test_linker_warning_alone_exceeds_zero(self):
        self.assertTrue(ci_build.check_warnings([], self.linker, 0)[1])


if __name__ == "__main__":
    unittest.main()
