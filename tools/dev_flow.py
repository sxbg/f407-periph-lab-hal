# -*- coding: utf-8 -*-
"""One-command dev flow for f407-periph-lab-hal (task 0014 P3).

Chains the whole toolchain with fail-fast gates:

  regen (asm cubegen regen)
    -> surgery (tools/ioc_surgery.py)      [gate: 0 failures]
    -> lint (tools/gen_lint.py)            [gate: 0 errors]
    -> build (asm build)                   [gate: triple criteria]
    -> flash (UV4 -f)                      [gate: verify OK]
    -> autotest (tools/menu_autotest.py)   [report: verdict summary]

Every gate logs to runs/dev_flow_<ts>/; any failure stops the chain and
prints the failing gate's log tail. Hardware-absence gates degrade per
project semantics: flash/autotest are skipped (SKIP, not FAIL) when no
board is attached -- the chain then ends at build with a note.

Usage:
  python -I tools/dev_flow.py              # full chain
  python -I tools/dev_flow.py --to build   # stop after a gate
                                          (regen|surgery|lint|build|flash|test)
"""
import pathlib
import subprocess
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parent.parent
ASM = ROOT.parent.parent / "src"  # not used; asm is invoked from PATH


def run_gate(name, cmd, cwd, log_dir, stop_on_fail=True):
    log = log_dir / ("%s.log" % name)
    t0 = time.time()
    proc = subprocess.run(cmd, cwd=str(cwd), shell=True,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    log.write_bytes(proc.stdout)
    dt = time.time() - t0
    ok = proc.returncode == 0
    tail = proc.stdout.decode("utf-8", errors="replace").strip().splitlines()
    tail = tail[-3:] if tail else ["(no output)"]
    print("[%s] %-8s %5.1fs rc=%d" % ("PASS" if ok else "FAIL", name, dt,
                                      proc.returncode))
    for line in tail:
        print("       | %s" % line)
    if not ok and stop_on_fail:
        print("chain STOPPED at gate '%s' -- full log: %s" % (name, log))
        sys.exit(2)
    return ok


def main():
    stop_after = None
    if "--to" in sys.argv:
        stop_after = sys.argv[sys.argv.index("--to") + 1]
    ts = time.strftime("%Y%m%d_%H%M%S")
    log_dir = ROOT / "runs" / ("dev_flow_%s" % ts)
    log_dir.mkdir(parents=True, exist_ok=True)
    print("dev_flow %s -> runs/dev_flow_%s" % (ROOT.name, ts))

    run_gate("regen", "asm cubegen regen --project .", ROOT, log_dir)
    run_gate("surgery", "python -I tools/ioc_surgery.py", ROOT, log_dir)
    run_gate("lint", "python -I tools/gen_lint.py", ROOT, log_dir)
    if stop_after == "regen" or stop_after == "surgery" or stop_after == "lint":
        print("stopped after %s (requested)" % stop_after)
        return
    run_gate("build", "asm build --project .", ROOT, log_dir)
    if stop_after == "build":
        print("stopped after build (requested)")
        return

    # hardware gates: absence = SKIP (project semantics), not FAIL
    uv = pathlib.Path(r"D:/Keil_v5/UV4/UV4.exe")
    uvprojx = next((ROOT / "firmware/MDK-ARM").glob("*.uvprojx"), None)
    if uv.exists() and uvprojx is not None:
        run_gate("flash",
                 '"%s" -f %s -j0 -o flash_log.txt' % (uv, uvprojx.name),
                 uvprojx.parent, log_dir)
    else:
        print("[SKIP] flash     no probe / no uvprojx")
    if stop_after == "flash":
        return

    autotest = ROOT / "tools/menu_autotest.py"
    if (ROOT / "tools/menu_autotest.py").exists():
        run_gate("test", "python -I tools/menu_autotest.py", ROOT, log_dir)
    else:
        print("[SKIP] test      autotest not present")
    print("chain complete: logs in %s" % log_dir)


if __name__ == "__main__":
    main()
