# Just Recast

[Recast Navigation](https://github.com/recastnavigation/recastnavigation) v1.6.0 for Dart: navmeshes baked from triangles, path and raycast queries, moving obstacles, off-mesh links and crowds. Recast and Detour are compiled from source (`src/recast/`, zlib licence) by the package's build hook, with a small C layer of our own (`src/jr/`). Plain Dart: it works in Flutter apps and Dart programs alike, and depends on no engine.

```yaml
# The app's pubspec.yaml
dependencies:
  just_recast: ^0.1.0
hooks:
  user_defines:
    just_recast:
      build: true # without this nothing is compiled or shipped
```

```dart
import 'dart:isolate';
import 'dart:typed_data';
import 'package:just_recast/just_recast.dart';

final input = NavMeshInput()
  ..addTriangles(vertices, indices)                 // xyz, y up; ground counter-clockwise from above
  ..addVolume(outline, -1, 3, 5)                    // a convex area with id 5 (0 cuts the mesh)
  ..addLink(ledge, ground, bidirectional: false);   // a drop
final bake = await Isolate.run(() => input.bake(const NavMeshConfig(agentRadius: 0.35)));
// save bake.data; later:
final world = NavWorld.load(bake.data, maxAgents: 32);

final path = Float32List(NavWorld.maxPathPoints * 3);
final points = world.findPath(0, 0, 0, 20, 0, 12, path);

final crate = world.addBoxObstacle(4, 0.5, 4, 0.5, 0.5, 0.5, 0);
final agent = world.addAgent(0, 0, 0, maxSpeed: 3.5);
world.setAgentTarget(agent, 20, 0, 12);
world.update(1 / 60);                 // obstacle tiles and the crowd
final agents = world.readAgents();    // NavAgentSlot.stride floats an agent
```

The tiled navmesh rebuilds only the tiles a moving obstacle touches, a few each `update`, so a pushed crate or a closed door costs a fraction of a frame. Queries reuse scratch memory and allocate nothing. Measured on a desktop (Windows, this package's tests): a 40 x 40 m level bakes in about 6 ms, a path takes about 8 µs.

It runs where Dart has native code: Windows, macOS, Linux, Android and iOS. Not the web.
