#!/usr/bin/env python3
"""Enforce the AetherVoxel dependency rule.

Feature plugins (Plugins/AV*/ except AVCore) may depend only on engine modules and AVCore.
Checked in three places, because any one of them is enough to couple two plugins:
  1. <Plugin>.uplugin "Plugins" list
  2. <Module>.Build.cs dependency module names
  3. #include directives that reach into another feature plugin's headers
AVCore itself may not depend on any AV plugin. Exit code 1 on any violation.
"""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PLUGINS = ROOT / "Plugins"
CORE = "AVCore"


def av_plugins() -> list[str]:
    return sorted(p.name for p in PLUGINS.iterdir() if p.is_dir() and p.name.startswith("AV"))


def main() -> int:
    names = av_plugins()
    feature = [n for n in names if n != CORE]
    errors: list[str] = []

    # Headers each feature plugin exports, so includes can be traced to their owner.
    header_owner: dict[str, str] = {}
    for n in feature:
        for h in (PLUGINS / n / "Source").rglob("Public/**/*.h"):
            rel = h.relative_to(next(p for p in h.parents if p.name == "Public"))
            header_owner[str(rel).replace("\\", "/")] = n

    for n in names:
        allowed = set() if n == CORE else {CORE}
        uplugin = PLUGINS / n / f"{n}.uplugin"
        data = json.loads(uplugin.read_text())
        for dep in data.get("Plugins", []):
            dn = dep.get("Name", "")
            if dn.startswith("AV") and dn not in allowed:
                errors.append(f"{uplugin.relative_to(ROOT)}: plugin dependency on {dn}")

        for build in (PLUGINS / n / "Source").rglob("*.Build.cs"):
            text = build.read_text()
            for dn in sorted(set(re.findall(r'"(AV[A-Za-z0-9_]+)"', text))):
                if dn in names and dn not in allowed and dn != build.stem.split(".")[0]:
                    errors.append(f"{build.relative_to(ROOT)}: module dependency on {dn}")

        for src in (PLUGINS / n / "Source").rglob("*"):
            if src.suffix not in {".h", ".cpp", ".inl"}:
                continue
            for lineno, line in enumerate(src.read_text(errors="replace").splitlines(), 1):
                m = re.match(r'\s*#\s*include\s+"([^"]+)"', line)
                if not m:
                    continue
                owner = header_owner.get(m.group(1))
                if owner and owner != n:
                    errors.append(f"{src.relative_to(ROOT)}:{lineno}: includes {m.group(1)} from {owner}")

    if errors:
        print("Dependency rule violations (feature plugins may depend only on AVCore):")
        for e in errors:
            print("  " + e)
        return 1
    print(f"OK: {len(feature)} feature plugins depend only on {CORE}; {CORE} depends on no AV plugin.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
