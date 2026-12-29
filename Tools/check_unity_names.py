#!/usr/bin/env python3
"""Finds names that clash when Unreal compiles a module's .cpp files as one (unity build).

Statics and anonymous namespaces are private to a file only until files are joined: the same name in two files of a
module stops the build. This looks at the names declared at file or namespace scope, without compiling anything.
"""
from __future__ import annotations

import collections
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MACROS = ("DECLARE_", "DEFINE_", "IMPLEMENT_", "UE_", "PRAGMA_", "TRACE_")


def declared(text: str):
    """(namespace, name, what it is) of everything declared outside functions and types."""
    text = re.sub(r"//[^\n]*|/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r'"(\\.|[^"\\\n])*"', '""', text)
    for m in re.finditer(r"^[ \t]*#[ \t]*define[ \t]+(\w+)", text, re.M):
        if not re.search(r"#[ \t]*undef[ \t]+" + m.group(1), text):
            yield "", m.group(1), "macro"
    text = re.sub(r"^[ \t]*#(?:[^\n]*\\\n)*[^\n]*", "", text, flags=re.M)
    scopes, inside, head = [], 0, ""
    for ch in text:
        if ch == "{":
            opened = head.strip()
            if inside == 0:
                space = re.search(r"\bnamespace\b\s*([\w:]*)\s*$", opened)
                if space:
                    scopes.append(space.group(1))
                    head = ""
                    continue
                name = "::".join(s for s in scopes if s)
                kind = re.search(r"\b(?:struct|class|enum(?: class)?)\s+(\w+)[^()=]*$", opened)
                if kind:
                    yield name, kind.group(1), "type"
                elif "(" in opened and "=" not in opened.split("(")[0]:
                    before = opened.split("(")[0].split()
                    if before and "::" not in before[-1]:
                        # Overloads may share a name.
                        yield name, before[-1].strip("*&"), re.sub(r"\b\w+\s*(?=[,)])|\s+", "", opened[opened.index("("):])
                else:
                    var = re.search(r"(\w+)\s*(?:\[[^\]]*\])?\s*=?\s*$", opened)
                    if var:
                        yield name, var.group(1), "variable"
            inside += 1
            head = ""
        elif ch == "}":
            if inside:
                inside -= 1
            elif scopes:
                scopes.pop()
            head = ""
        elif ch == ";":
            line = head.strip()
            if inside == 0 and line and not line.startswith(("using", "friend", "extern", "template")) and not line.startswith(MACROS):
                name = "::".join(s for s in scopes if s)
                alias = re.match(r"namespace\s+(\w+)\s*=\s*(.*)", line, re.S)
                if alias:
                    yield name, alias.group(1), "alias of " + alias.group(2)
                else:
                    var = re.search(r"(\w+)\s*(?:\[[^\]]*\])?\s*$", re.sub(r"\(.*", "", line.split("=")[0], flags=re.S))
                    if var and not re.match(r"(?:struct|class|enum)\b[^=(]*$", line):
                        yield name, var.group(1), "variable" if "=" in line or "(" in line else "declaration"
            head = ""
        else:
            head += ch


def main() -> int:
    failed = 0
    modules = sorted(p for p in ROOT.glob("Plugins/*/Source/*") if p.is_dir())
    for module in modules:
        found = collections.defaultdict(set)
        for path in module.rglob("*.cpp"):
            for space, name, kind in declared(path.read_text(encoding="utf-8", errors="replace")):
                found[(space, name)].add((path.name, kind))
        for (space, name), places in sorted(found.items()):
            files = {f for f, _ in places}
            kinds = collections.Counter(k for _, k in places)
            if len(files) < 2 or (all(k.startswith(("(", "alias")) for k in kinds) and (max(kinds.values()) < 2 or len(kinds) == 1 and next(iter(kinds)).startswith("alias"))):
                continue
            failed += 1
            print("ERROR: %s: %s%s is in %s" % (module.name, space + "::" if space else "", name, ", ".join(sorted(files))))
    print("names in unity builds: %d modules, %s" % (len(modules), "%d clashes" % failed if failed else "ok"))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
