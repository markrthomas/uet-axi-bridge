#!/usr/bin/env python3
"""Fail (exit 1) if the cocotb results.xml reports any failure or error, or is
missing. Keeps `make` honest regardless of the cocotb version's own exit code."""
import sys
import xml.etree.ElementTree as ET

path = sys.argv[1] if len(sys.argv) > 1 else "results.xml"
try:
    root = ET.parse(path).getroot()
except (OSError, ET.ParseError) as e:
    print(f"check_results: cannot read {path}: {e}")
    sys.exit(1)

tests = fails = 0
for tc in root.iter("testcase"):
    tests += 1
    if tc.find("failure") is not None or tc.find("error") is not None:
        fails += 1
        print(f"  FAIL: {tc.get('classname')}.{tc.get('name')}")

if tests == 0:
    print(f"check_results: no testcases in {path}")
    sys.exit(1)
print(f"check_results: {tests - fails}/{tests} passed")
sys.exit(1 if fails else 0)
