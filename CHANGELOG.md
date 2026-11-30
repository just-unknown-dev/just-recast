## 0.1.0

### Added

* Recast Navigation v1.6.0 (Recast, Detour, DetourCrowd, DetourTileCache; zlib licence, in `src/recast/`) compiled from source by the build hook, with a C layer of our own (`src/jr/`): nothing is built unless the app sets `build: true` under `hooks: user_defines: just_recast:`.
* `NavMeshInput` and `NavMeshConfig`: a tiled navmesh with a tile cache baked from triangles (walkable or only blocking), convex area volumes (an area id, or 0 to cut the mesh) and off-mesh links (jumps, drops, ladders). Plain data, so a bake can run in another isolate. Tile layers are stored PackBits-compressed.
* `NavWorld`: a loaded navmesh. Nearest point, straight paths (with partial results and off-mesh link flags), navmesh raycasts, random points (within a radius, reachable), distance to the nearest wall, every wall edge (for cover points), the triangles to draw it, area costs.
* Moving obstacles (upright cylinders, turned boxes): the tiles they cover are rebuilt a few at a time in `update`.
* A crowd (Detour's): agents with avoidance of four qualities and separation, move targets or velocities, and `syncAgent`, which slides an agent to where a physics body actually is, for agents whose bodies move them. `readAgents` reads every agent at once.
* Stairs within the climb are walkable however steep the flight: the bake filters ledges as Recast does (a drop to a neighbour higher than the climb) but without Recast's steep-slope test, which on 0.2 m risers 0.31 m apart unmarked whole rows of steps. Recast's own sources are unchanged.
