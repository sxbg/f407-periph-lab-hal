# -*- coding: utf-8 -*-
"""Thin shim: the gated dev chain now lives in the framework.

Run `asm flow --project . [--to GATE]` (subcommand promoted from this
script in task 0015 W1).
"""
import subprocess
import sys

args = ["asm", "flow", "--project", "."]
if "--to" in sys.argv:
    args += ["--to", sys.argv[sys.argv.index("--to") + 1]]
sys.exit(subprocess.call(args))
