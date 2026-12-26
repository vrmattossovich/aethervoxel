# Terrain maps

A home planet drawn as a map instead of noise. The game reads `Content/AVPlanets/*.avmap`; the archetype names the file
(`Terrain.Map.File`). How it is read and used: `PlanetGen/AVPGTerrainMap.h` and `Docs/HomeMap.md`.

Aster, the home planet, was made from the "Aster Planet Topology" package:

    python Tools/PlanetMap/prepare_aster.py <unpacked package> <work folder>      (needs numpy and Pillow)
    cmake -S Tools/PlanetGenTests -B build-pg -DCMAKE_BUILD_TYPE=Release
    cmake --build build-pg
    build-pg/av_map_bake <work folder> Content/AVPlanets/Aster.avmap

After a change of the map, the seed or the generator run `av_planetgen_tests`: it prints the new `GoldenMapHash`.
