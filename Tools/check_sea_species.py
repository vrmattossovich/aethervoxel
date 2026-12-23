#!/usr/bin/env python3
"""Check that the names in the planet presets exist in the sea-life library.

Planets (AVPlanetGen) name their sea animals and reef plants; AVLife draws them. The plugins may not
include each other, so a typo would only show as a missing fish in the game. Exit code 1 on a mismatch.
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PRESETS = ROOT / "Plugins/AVPlanetGen/Source/AVPlanetGen/Public/PlanetGen/AVPGPresets.h"
LIBRARY = ROOT / "Plugins/AVLife/Source/AVLife/Public/Pure/AVSeaSpecies.h"

# Sea-bed things that are drawn from the general vegetation library instead.
ELSEWHERE = {"Sea Boulder"}


def main() -> int:
    presets = PRESETS.read_text(encoding="utf-8")
    library = LIBRARY.read_text(encoding="utf-8")
    animals = set(re.findall(r'\bAdd\("([^"]+)"', library))
    plants = set(re.findall(r'\{"([^"]+)", &Build', library))
    used_animals = set(re.findall(r'\bSea\("([^"]+)"', presets))
    used_plants = set(re.findall(r'SeaVeg\(Veg\("([^"]+)"', presets)) - ELSEWHERE
    errors = []
    if not animals or not plants or not used_animals or not used_plants:
        errors.append("nothing parsed: did the preset or library syntax change?")
    errors += [f"animal '{n}' is not in the AVLife library" for n in sorted(used_animals - animals)]
    errors += [f"reef plant '{n}' is not in the AVLife library" for n in sorted(used_plants - plants)]
    for e in errors:
        print("ERROR:", e)
    if not errors:
        print(f"sea life: {len(used_animals)} of {len(animals)} animals and {len(used_plants)} of {len(plants)} reef plants used, OK")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
