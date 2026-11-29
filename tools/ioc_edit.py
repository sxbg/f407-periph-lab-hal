# -*- coding: utf-8 -*-
"""Thin shim: the canonical .ioc editor now lives in the framework.

Run `asm ioc-edit --project . --spec spec.json` (subcommand promoted
from this script in task 0015 W1; spec format unchanged).
"""
import subprocess
import sys

if len(sys.argv) < 3:
    print("usage: python -I tools/ioc_edit.py <ioc-path> <spec.json>")
    print("       (ioc-path ignored by the shim; the project ioc is used)")
    sys.exit(1)
sys.exit(subprocess.call(
    ["asm", "ioc-edit", "--project", ".", "--spec", sys.argv[2]]))
