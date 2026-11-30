/// Recast Navigation v1.6.0 for Dart: navmeshes baked from triangles (tiled,
/// with a tile cache), path, nearest-point, raycast and wall queries, moving
/// obstacles, off-mesh links and crowds with local avoidance.
///
/// ```dart
/// final input = NavMeshInput()..addTriangles(vertices, indices);
/// final bake = input.bake(const NavMeshConfig());     // or in Isolate.run
/// final world = NavWorld.load(bake.data, maxAgents: 32);
/// final path = Float32List(NavWorld.maxPathPoints * 3);
/// final count = world.findPath(0, 0, 0, 10, 0, 10, path);
/// ```
library;

export 'src/recast.dart';
