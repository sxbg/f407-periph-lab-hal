# -*- coding: utf-8 -*-
"""Thin shim: blind-spot lint now lives in the framework.

Run `asm genlint --project .` (subcommand promoted from this script in
task 0015 W1; rules stay project-side at tools/lint_rules.json).
"""
import subprocess
import sys

sys.exit(subprocess.call(["asm", "genlint", "--project", "."]))
