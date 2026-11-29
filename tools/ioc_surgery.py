# -*- coding: utf-8 -*-
"""Idempotent post-regen surgery for CubeMX-generated projects (task 0014 P0).

Manifest-driven: every patch is declared in surgery_manifest.json with an
id, a file, an action, and a presence marker/guard. Running this script
after `asm cubegen regen` restores everything the generator breaks or
wipes -- with zero manual edits and no double-application.

Patch types:
  remove_function  delete the /** ... */ comment block + function body
                   containing `anchor` (walks back to '/**', forward to '}')
  insert_after     insert content lines after the exact anchor line
                   (USER CODE regions -- regen-stable by design)
  copy_files       restore files the generator wiped (RTT middleware)

Idempotency: a patch whose marker (insert) or guard_absent (remove) says
it is already applied is SKIPPED; a missing anchor is a loud failure
(exit 2) -- silent no-ops are how blind spots hide.

Byte discipline: files are read/written as bytes, lines split/joined on
CRLF (CubeMX output convention); inserted lines carry their own indent.
Post-write sanity: no NUL bytes, per-line double-quote parity.

Usage:
  python -I tools/ioc_surgery.py             # apply
  python -I tools/ioc_surgery.py --dry-run   # report only
"""
import hashlib
import json
import pathlib
import shutil
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
MANIFEST = pathlib.Path(__file__).resolve().parent / "surgery_manifest.json"

CRLF = b"\r\n"


def read_lines(path):
    raw = path.read_bytes()
    if b"\x00" in raw:
        raise SystemExit("FATAL: NUL byte in %s" % path)
    lines = raw.split(CRLF)
    if lines and lines[-1] == b"":
        lines.pop()
    return lines


def write_lines(path, lines):
    body = CRLF.join(lines) + CRLF
    # sanity: quote parity per line, no NUL
    for i, ln in enumerate(body.split(CRLF)):
        if ln.count(b'"') % 2 != 0:
            raise SystemExit("FATAL: odd quote count L%d in %s" % (i + 1, path))
    if b"\x00" in body:
        raise SystemExit("FATAL: NUL produced for %s" % path)
    path.write_bytes(body)


def apply_remove_function(patch, dry):
    path = ROOT / patch["file"]
    raw = path.read_bytes()
    if patch["guard_absent"].encode("ascii") not in raw:
        return "SKIP", "already absent"
    lines = read_lines(path)
    ai = None
    for i, ln in enumerate(lines):
        if patch["anchor"].encode("ascii") in ln:
            ai = i
            break
    if ai is None:
        return "MISSING", "anchor not found"
    start = ai
    while start > 0 and lines[start].strip() != b"/**":
        start -= 1
    if lines[start].strip() != b"/**":
        return "MISSING", "comment block open not found"
    end = None
    for j in range(ai, len(lines)):
        if lines[j] == b"}":
            end = j
            break
    if end is None:
        return "MISSING", "closing brace not found"
    if not dry:
        del lines[start:end + 1]
        write_lines(path, lines)
    return "APPLIED", "removed L%d..L%d" % (start + 1, end + 1)


def apply_insert_after(patch, dry):
    path = ROOT / patch["file"]
    raw = path.read_bytes()
    if patch["marker"].encode("utf-8") in raw:
        return "SKIP", "marker present"
    lines = read_lines(path)
    anchor = patch["anchor"].encode("utf-8")
    ai = None
    for i, ln in enumerate(lines):
        if ln.strip() == anchor:
            ai = i
            break
    if ai is None:
        return "MISSING", "anchor line not found"
    content = [ln.encode("utf-8") for ln in patch["lines"]]
    if not dry:
        lines[ai + 1:ai + 1] = content
        write_lines(path, lines)
    return "APPLIED", "inserted %d lines after L%d" % (len(content), ai + 1)


def apply_copy_files(patch, dry):
    n = 0
    for ent in patch["entries"]:
        src = pathlib.Path(ent["from"])
        dst = ROOT / ent["to"]
        if dst.exists():
            if hashlib.sha256(src.read_bytes()).hexdigest() == \
               hashlib.sha256(dst.read_bytes()).hexdigest():
                continue
        if not dry:
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(src, dst)
        n += 1
    if n == 0:
        return "SKIP", "all %d files present" % len(patch["entries"])
    return "APPLIED", "restored %d/%d files" % (n, len(patch["entries"]))


HANDLERS = {
    "remove_function": apply_remove_function,
    "insert_after": apply_insert_after,
    "copy_files": apply_copy_files,
}


def main():
    dry = "--dry-run" in sys.argv
    manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
    failures = 0
    print("ioc_surgery: %s (%d patches)" % ("DRY-RUN" if dry else "APPLY",
                                            len(manifest["patches"])))
    for patch in manifest["patches"]:
        handler = HANDLERS.get(patch["type"])
        if handler is None:
            print("[MISSING] %-22s unknown type %s" % (patch["id"], patch["type"]))
            failures += 1
            continue
        try:
            status, detail = handler(patch, dry)
        except FileNotFoundError as exc:
            status, detail = "MISSING", str(exc)
        print("[%s] %-22s %s" % (status, patch["id"], detail))
        if status == "MISSING":
            failures += 1
    print("done: %d failure(s)" % failures)
    return 2 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
