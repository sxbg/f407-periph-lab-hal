# -*- coding: utf-8 -*-
"""Thin shim: post-regen surgery now lives in the framework.

Run `asm surgery --project . [--dry-run]` (subcommand promoted from this
script in task 0015 W1; algorithm identical, manifest stays project-side
at tools/surgery_manifest.json). Kept so existing docs/muscle memory work.
"""
import subprocess
import sys

args = ["asm", "surgery", "--project", "."]
if "--dry-run" in sys.argv:
    args.append("--dry-run")
sys.exit(subprocess.call(args))
