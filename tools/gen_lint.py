# -*- coding: utf-8 -*-
"""Post-generation blind-spot lint (task 0014 P1).

Two detection layers over the CubeMX-generated Core/Src output:

1. Rule-based (lint_rules.json): exact patterns proven WRONG regardless
   of .ioc values on CubeMX 6.11 (knowledge #17/#18). Each hit reports
   the known countermeasure -- the point is loud visibility, not panic.

2. Generic empty-IRQ-handler scan (built in): every *_IRQHandler in
   stm32f4xx_it.c whose body holds nothing but USER CODE comment
   regions and blank lines. An empty body means the NVIC vector is
   enabled but nobody clears the flag -- the IRQ-storm blind-spot
   family (DMA/EXTI were its first three members). This catches FUTURE
   members the manifest does not know yet; the fix is a new manifest
   patch (see surgery_manifest.json siblings for the pattern).

Exit codes: 0 = clean (or warnings only), 2 = errors (empty handlers).
Usage: python -I tools/gen_lint.py [--root PATH] (default: project root)
"""
import json
import pathlib
import re
import sys

DEFAULT_ROOT = pathlib.Path(__file__).resolve().parent.parent
RULES = pathlib.Path(__file__).resolve().parent / "lint_rules.json"
IT_C = "firmware/Core/Src/stm32f4xx_it.c"

HANDLER_RE = re.compile(r"void\s+(\w+_IRQHandler)\s*\(void\)\s*\{")


def empty_handlers(it_path):
    """Return handler names whose body is only comments/blank lines."""
    text = it_path.read_text(encoding="utf-8", errors="replace")
    found = []
    for m in HANDLER_RE.finditer(text):
        name = m.group(1)
        depth = 1
        i = m.end()
        body_chars = 0
        while i < len(text) and depth > 0:
            ch = text[i]
            if ch == "{":
                depth += 1
                body_chars += 1
            elif ch == "}":
                depth -= 1
            elif ch == "\n":
                pass
            else:
                body_chars += 1
            i += 1
        # strip comment-only bodies: remove /* ... */ and // ... content
        body = text[m.end():i - 1]
        body_nc = re.sub(r"/\*.*?\*/", "", body, flags=re.S)
        body_nc = re.sub(r"//[^\n]*", "", body_nc)
        if body_nc.strip() == "":
            found.append(name)
    return found


def main():
    root = DEFAULT_ROOT
    if "--root" in sys.argv:
        root = pathlib.Path(sys.argv[sys.argv.index("--root") + 1])
    rules = json.loads(RULES.read_text(encoding="utf-8"))

    errors = 0
    warnings = 0
    print("gen_lint: %s" % root)

    # layer 1: rule patterns
    for rule in rules["rules"]:
        target = root / rule["file"]
        if not target.exists():
            # partial tree (e.g. injection fixture): skip, not an error --
            # the it.c generic scan still guards the handler family.
            print("[SKIP] %-24s file not in tree: %s" % (rule["id"], rule["file"]))
            continue
        if rule["pattern"] in target.read_text(encoding="utf-8", errors="replace"):
            print("[%s] %-24s %s" % (rule["level"], rule["id"], rule["message"]))
            print("        countermeasure: %s" % rule["countermeasure"])
            if rule["level"] == "ERROR":
                errors += 1
            else:
                warnings += 1

    # layer 2: generic empty IRQ handler scan
    it = root / IT_C
    if not it.exists():
        print("[ERROR] itc-scan            %s missing" % IT_C)
        errors += 1
    else:
        for name in empty_handlers(it):
            print("[ERROR] empty-handler       %s: vector enabled, flag never "
                  "cleared (IRQ-storm family; add a surgery manifest patch)"
                  % name)
            errors += 1

    print("done: %d error(s), %d warning(s)" % (errors, warnings))
    return 2 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
