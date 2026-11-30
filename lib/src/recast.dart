import 'dart:ffi';
import 'dart:typed_data';

import 'package:ffi/ffi.dart';

import 'native/bindings.dart' as n;

/// Recast Navigation in this process: whether its native library is in the
/// build.
abstract final class Recast {
  static bool _checked = false;
  static String? _reason;

  /// Null when the library is there, otherwise why it is not — most often
  /// that the app did not ask for it to be built.
  static String? check() {
    if (_checked) return _reason;
    _checked = true;
    try {
      n.jr_version();
    } on Object catch (error) {
      _reason =
          'the just_recast native library is not in this build. Add `build: '
          'true` under `hooks: user_defines: just_recast:` in the app\'s '
          'pubspec.yaml. ($error)';
    }
    return _reason;
  }

  /// Whether the library is there.
  static bool get isAvailable => check() == null;

  /// Recast Navigation's version, `major.minor.patch`; null when it is not
  /// available.
  static String? get version {
    if (!isAvailable) return null;
    final v = n.jr_version();
    return '${v >> 16}.${(v >> 8) & 0xFF}.${v & 0xFF}';
  }

  /// How many worlds are alive in this process (for leak checks).
  static int get liveWorlds => isAvailable ? n.jr_live_worlds() : 0;
}

/// How a navmesh is baked, for agents of one size. Lengths in metres.
class NavMeshConfig {
  const NavMeshConfig({
    this.cellSize = 0.25,
    this.cellHeight = 0.15,
    this.agentHeight = 1.8,
    this.agentRadius = 0.35,
    this.agentMaxClimb = 0.45,
    this.agentMaxSlope = 45,
    this.regionMinSize = 8,
    this.regionMergeSize = 20,
    this.edgeMaxLength = 12,
    this.edgeMaxError = 1.3,
    this.detailSampleDistance = 6,
    this.detailSampleMaxError = 1,
    this.tileSize = 48,
    this.maxObstacles = 256,
    this.expectedLayersPerTile = 4,
    this.boundsMin,
    this.boundsMax,
  });

  /// The voxel's width and height: finer bakes slower and fits tighter.
  final double cellSize, cellHeight;

  /// The tallest and widest agent: ceilings lower than [agentHeight] and
  /// gaps narrower than twice [agentRadius] are not walkable, and the mesh
  /// keeps [agentRadius] from walls.
  final double agentHeight, agentRadius;

  /// The highest step it walks up, and the steepest slope (degrees).
  final double agentMaxClimb, agentMaxSlope;

  /// Islands smaller than [regionMinSize]² cells are dropped; regions
  /// smaller than [regionMergeSize]² are merged into their neighbours.
  final double regionMinSize, regionMergeSize;

  /// The longest polygon edge (metres) and how far an edge may stray from
  /// the voxels (cells).
  final double edgeMaxLength, edgeMaxError;

  /// Height detail: sample spacing (cells; 0 for none) and error (cells).
  final double detailSampleDistance, detailSampleMaxError;

  /// Cells per tile side: a moving obstacle rebuilds the tiles it touches.
  final int tileSize;

  /// Moving obstacles at once.
  final int maxObstacles;

  /// Storeys a tile may hold.
  final int expectedLayersPerTile;

  /// The bake's bounds (xyz, y up); null for the input's.
  final Float32List? boundsMin, boundsMax;
}

/// What a bake produced: the navmesh to load ([NavWorld.load]) and how it
/// went.
class NavMeshBake {
  const NavMeshBake(this.data, this.milliseconds, this.tilesX, this.tilesZ, this.layers, this.triangles);

  /// The navmesh, to save as it is and load later.
  final Uint8List data;

  /// How long the bake took.
  final double milliseconds;

  /// Tiles across and along, and the walkable layers stored in them.
  final int tilesX, tilesZ, layers;

  /// Triangles it was baked from.
  final int triangles;

  @override
  String toString() =>
      'NavMeshBake(${milliseconds.toStringAsFixed(1)} ms, ${tilesX}x$tilesZ tiles, $layers layers, '
      '${(data.length / 1024).toStringAsFixed(1)} KiB, $triangles triangles)';
}

/// The geometry, areas and links a navmesh is baked from — plain data, so a
/// bake can run in another isolate (`Isolate.run(() => input.bake(config))`).
/// Points are xyz, y up.
class NavMeshInput {
  final List<(Float32List, Int32List, bool)> _tris = [];
  final List<(Float32List, double, double, int)> _volumes = [];
  final List<(Float32List, Float32List, double, bool, int, int)> _links = [];

  /// Triangles: [vertices] (xyz) indexed by [indices] (three a triangle,
  /// counter-clockwise seen from above for ground). Not [walkable]: they
  /// only block.
  void addTriangles(Float32List vertices, Int32List indices, {bool walkable = true}) {
    if (indices.length < 3 || vertices.length < 9) return;
    _tris.add((vertices, indices, walkable));
  }

  /// A convex area: [outline] (xyz points; y ignored) between [minY] and
  /// [maxY], whose polygons get [area] (1-62; 0 cuts them out).
  void addVolume(Float32List outline, double minY, double maxY, int area) {
    if (outline.length < 9) return;
    _volumes.add((outline, minY, maxY, area));
  }

  /// An off-mesh link from [a] to [b] (xyz): a jump, a drop, a ladder.
  void addLink(Float32List a, Float32List b, {double radius = 0.4, bool bidirectional = true, int area = 1, int id = 0}) {
    _links.add((a, b, radius, bidirectional, area, id));
  }

  /// Triangles added.
  int get triangleCount => _tris.fold(0, (s, t) => s + t.$2.length ~/ 3);

  /// Bakes it. Throws [StateError] when the library is not in the build or
  /// nothing walkable was found.
  NavMeshBake bake(NavMeshConfig config) {
    final reason = Recast.check();
    if (reason != null) throw StateError(reason);
    final input = n.jr_input_create();
    final cfg = calloc<n.jr_config>();
    final out = calloc<Pointer<Uint8>>();
    final size = calloc<Int32>();
    final stats = calloc<Float>(6);
    try {
      for (final (v, i, walkable) in _tris) {
        final pv = _floats(v), pi = _ints(i);
        n.jr_input_add_triangles(input, pv, v.length ~/ 3, pi, i.length ~/ 3, walkable ? 1 : 0);
        malloc.free(pv);
        malloc.free(pi);
      }
      for (final (outline, minY, maxY, area) in _volumes) {
        final p = _floats(outline);
        n.jr_input_add_volume(input, p, outline.length ~/ 3, minY, maxY, area);
        malloc.free(p);
      }
      for (final (a, b, radius, both, area, id) in _links) {
        final pa = _floats(a), pb = _floats(b);
        n.jr_input_add_link(input, pa, pb, radius, both ? 1 : 0, area, id);
        malloc.free(pa);
        malloc.free(pb);
      }
      final c = cfg.ref
        ..cell_size = config.cellSize
        ..cell_height = config.cellHeight
        ..agent_height = config.agentHeight
        ..agent_radius = config.agentRadius
        ..agent_max_climb = config.agentMaxClimb
        ..agent_max_slope = config.agentMaxSlope
        ..region_min_size = config.regionMinSize
        ..region_merge_size = config.regionMergeSize
        ..edge_max_len = config.edgeMaxLength
        ..edge_max_error = config.edgeMaxError
        ..detail_sample_dist = config.detailSampleDistance
        ..detail_sample_max_error = config.detailSampleMaxError
        ..tile_size = config.tileSize
        ..max_obstacles = config.maxObstacles
        ..expected_layers_per_tile = config.expectedLayersPerTile;
      final lo = config.boundsMin, hi = config.boundsMax;
      for (var k = 0; k < 3; k++) {
        c.bmin[k] = lo != null && hi != null ? lo[k] : 0;
        c.bmax[k] = lo != null && hi != null ? hi[k] : 0;
      }
      if (n.jr_bake(input, cfg, out, size, stats) == 0) {
        throw StateError('nothing walkable to bake ($triangleCount triangles).');
      }
      final data = Uint8List.fromList(out.value.asTypedList(size.value));
      n.jr_free(out.value.cast());
      final s = stats.asTypedList(6);
      return NavMeshBake(data, s[0], s[1].round(), s[2].round(), s[3].round(), s[5].round());
    } finally {
      n.jr_input_destroy(input);
      calloc.free(cfg);
      calloc.free(out);
      calloc.free(size);
      calloc.free(stats);
    }
  }

  static Pointer<Float> _floats(Float32List v) {
    final p = malloc<Float>(v.length);
    p.asTypedList(v.length).setAll(0, v);
    return p;
  }

  static Pointer<Int32> _ints(Int32List v) {
    final p = malloc<Int32>(v.length);
    p.asTypedList(v.length).setAll(0, v);
    return p;
  }
}

/// How big a loaded navmesh is.
typedef NavStats = ({int tiles, int polygons, int links, int obstacles, int agents});

/// An agent's state, as [NavWorld.readAgents] lays it out: 16 floats each.
abstract final class NavAgentSlot {
  static const int stride = 16;
  static const int active = 0, state = 1, targetState = 2;
  static const int position = 3, velocity = 6, desiredVelocity = 9;
  static const int remaining = 12, corner = 13;

  /// [state]: walking on the navmesh, or crossing an off-mesh link.
  static const int walking = 1, onLink = 2;
}

/// A loaded navmesh: its queries, its moving obstacles and a crowd of up to
/// `maxAgents` agents. Points are xyz, y up. Queries reuse scratch memory:
/// they allocate nothing.
class NavWorld implements Finalizable {
  NavWorld._(this._w, this.maxAgents) : _scratch = malloc<Float>(_scratchFloats) {
    _agents = malloc<Float>(maxAgents * NavAgentSlot.stride + 1);
    _flags = malloc<Uint8>(maxPathPoints);
    _ints = malloc<Int32>(8);
    _finalizer.attach(this, _w.cast(), detach: this);
    for (final p in [_scratch.cast<Void>(), _agents.cast<Void>(), _flags.cast<Void>(), _ints.cast<Void>()]) {
      _memory.attach(this, p, detach: this);
    }
  }

  /// Loads a baked navmesh ([NavMeshBake.data]) with room for [maxAgents]
  /// crowd agents no wider than [maxAgentRadius]. Throws [StateError] when
  /// the library is missing or [data] is not a navmesh.
  factory NavWorld.load(Uint8List data, {int maxAgents = 64, double maxAgentRadius = 0.6}) {
    final reason = Recast.check();
    if (reason != null) throw StateError(reason);
    final p = malloc<Uint8>(data.length);
    p.asTypedList(data.length).setAll(0, data);
    final w = n.jr_world_create(p, data.length, maxAgents, maxAgentRadius);
    malloc.free(p);
    if (w == nullptr) throw StateError('not a just_recast navmesh (or it is from another version).');
    return NavWorld._(w, maxAgents);
  }

  static final _finalizer = NativeFinalizer(Native.addressOf<NativeFunction<Void Function(Pointer<n.jr_world>)>>(n.jr_world_destroy).cast());
  static final _memory = NativeFinalizer(malloc.nativeFree);

  /// The most points [findPath] returns.
  static const int maxPathPoints = 256;
  static const int _scratchFloats = 12 + maxPathPoints * 3;

  final Pointer<n.jr_world> _w;
  final Pointer<Float> _scratch;
  late final Pointer<Float> _agents;
  late final Pointer<Uint8> _flags;
  late final Pointer<Int32> _ints;
  bool _disposed = false;

  /// Crowd agents it has room for.
  final int maxAgents;

  /// Whether the last [findPath] stopped short of its end.
  bool lastPathPartial = false;

  Pointer<Float> get _a => _scratch;
  Pointer<Float> get _b => _scratch + 3;
  Pointer<Float> get _c => _scratch + 6;
  Pointer<Float> get _d => _scratch + 9;
  Pointer<Float> get _path => _scratch + 12;

  void _set(Pointer<Float> p, double x, double y, double z) {
    p[0] = x;
    p[1] = y;
    p[2] = z;
  }

  /// Rebuilds a few of the tiles moving obstacles changed, and steps the
  /// crowd by [dt]. True while tiles are still waiting.
  bool update(double dt, {bool crowd = true}) => !_disposed && n.jr_world_update(_w, dt, crowd ? 1 : 0) != 0;

  /// Its tiles, polygons, links, obstacles and agents.
  NavStats get stats {
    n.jr_world_stats(_w, _ints);
    return (tiles: _ints[0], polygons: _ints[1], links: _ints[2], obstacles: _ints[3], agents: _ints[4]);
  }

  /// What walking [area] costs (1 for plain ground): paths prefer cheap
  /// areas; agents of the crowd too.
  void setAreaCost(int area, double cost) => n.jr_world_set_area_cost(_w, area, cost);

  /// The nearest point on the navmesh within ([ex], [ey], [ez]) of
  /// ([x], [y], [z]); null when none.
  (double, double, double)? nearest(double x, double y, double z, {double ex = 2, double ey = 4, double ez = 2}) {
    _set(_a, x, y, z);
    _set(_b, ex, ey, ez);
    if (n.jr_nearest(_w, _a, _b, _c) == 0) return null;
    return (_c[0], _c[1], _c[2]);
  }

  /// A path from start to end into [out] (xyz a point, at most
  /// [maxPathPoints]); each point's flags into [flags] (1 start, 2 end, 4
  /// an off-mesh link starts there). Returns the point count; 0 when there
  /// is no path. [lastPathPartial]: it could not reach the end.
  int findPath(double x0, double y0, double z0, double x1, double y1, double z1, Float32List out, {Uint8List? flags}) {
    final max = (out.length ~/ 3).clamp(0, maxPathPoints);
    _set(_a, x0, y0, z0);
    _set(_b, x1, y1, z1);
    final count = n.jr_find_path(_w, _a, _b, _path, _flags, max, _ints);
    lastPathPartial = _ints[0] != 0;
    if (count > 0) {
      out.setRange(0, count * 3, _path.asTypedList(count * 3));
      if (flags != null) flags.setRange(0, count.clamp(0, flags.length), _flags.asTypedList(count));
    }
    return count;
  }

  /// Walks the navmesh straight from start toward end: how far along (0-1)
  /// it hits a wall, or null when it gets there. The wall's normal goes into
  /// [normal] (3 floats) when given.
  double? raycast(double x0, double y0, double z0, double x1, double y1, double z1, {Float32List? normal}) {
    _set(_a, x0, y0, z0);
    _set(_b, x1, y1, z1);
    final hit = n.jr_raycast(_w, _a, _b, _c, _d) != 0;
    if (!hit) return null;
    if (normal != null) normal.setAll(0, _d.asTypedList(3));
    return _c[0];
  }

  /// A random point on the navmesh — within [radius] of (x, y, z), and
  /// reachable from it, when [radius] > 0. [seed] varies it.
  (double, double, double)? randomPoint({double x = 0, double y = 0, double z = 0, double radius = 0, int seed = 1}) {
    _set(_a, x, y, z);
    if (n.jr_random_point(_w, _a, radius, seed, _c) == 0) return null;
    return (_c[0], _c[1], _c[2]);
  }

  /// How far the nearest wall is from (x, y, z), looking [maxRadius] away;
  /// the wall point and its normal into [point] and [normal] when given.
  double distanceToWall(double x, double y, double z, double maxRadius, {Float32List? point, Float32List? normal}) {
    _set(_a, x, y, z);
    final d = n.jr_distance_to_wall(_w, _a, maxRadius, _c, _d);
    if (point != null) point.setAll(0, _c.asTypedList(3));
    if (normal != null) normal.setAll(0, _d.asTypedList(3));
    return d;
  }

  /// Every wall edge of the navmesh: 6 floats each (two points).
  Float32List wallEdges() {
    final count = n.jr_wall_edges(_w, nullptr, 0);
    final p = malloc<Float>(count * 6 + 6);
    try {
      final got = n.jr_wall_edges(_w, p, count);
      return Float32List.fromList(p.asTypedList(got * 6));
    } finally {
      malloc.free(p);
    }
  }

  /// The navmesh's triangles (9 floats each) and their areas, for drawing.
  (Float32List, Uint8List) debugTriangles() {
    final count = n.jr_debug_triangles(_w, nullptr, nullptr, 0);
    final p = malloc<Float>(count * 9 + 9);
    final a = malloc<Uint8>(count + 1);
    try {
      final got = n.jr_debug_triangles(_w, p, a, count);
      return (Float32List.fromList(p.asTypedList(got * 9)), Uint8List.fromList(a.asTypedList(got)));
    } finally {
      malloc.free(p);
      malloc.free(a);
    }
  }

  /// An upright cylinder obstacle standing at (x, y, z): its handle, or 0.
  /// The tiles it covers are rebuilt over the next [update]s.
  int addCylinderObstacle(double x, double y, double z, double radius, double height) {
    _set(_a, x, y, z);
    return n.jr_obstacle_cylinder(_w, _a, radius, height);
  }

  /// A box obstacle centred at (x, y, z), half as big as (hx, hy, hz),
  /// turned [yRadians] about the up axis.
  int addBoxObstacle(double x, double y, double z, double hx, double hy, double hz, double yRadians) {
    _set(_a, x, y, z);
    _set(_b, hx, hy, hz);
    return n.jr_obstacle_box(_w, _a, _b, yRadians);
  }

  /// Removes obstacle [handle].
  bool removeObstacle(int handle) => n.jr_obstacle_remove(_w, handle) != 0;

  /// Adds a crowd agent at (x, y, z): its index, or -1 when the crowd is
  /// full. [quality] 0-3 is its avoidance's (3 best, dearest).
  int addAgent(double x, double y, double z, {double radius = 0.35, double height = 1.8, double maxSpeed = 3.5, double maxAcceleration = 8, double separation = 2, int quality = 2}) {
    _set(_a, x, y, z);
    return n.jr_agent_add(_w, _a, radius, height, maxSpeed, maxAcceleration, separation, quality);
  }

  void removeAgent(int agent) => n.jr_agent_remove(_w, agent);

  void setAgentSpeed(int agent, double maxSpeed, double maxAcceleration) => n.jr_agent_set_speed(_w, agent, maxSpeed, maxAcceleration);

  /// Sends [agent] toward (x, y, z) — the navmesh point nearest it. False
  /// when nothing walkable is near.
  bool setAgentTarget(int agent, double x, double y, double z) {
    _set(_a, x, y, z);
    return n.jr_agent_target(_w, agent, _a) != 0;
  }

  /// Steers [agent] with a velocity instead of a target.
  void setAgentVelocity(int agent, double x, double y, double z) {
    _set(_a, x, y, z);
    n.jr_agent_velocity(_w, agent, _a);
  }

  /// Stops [agent] (it drops its target).
  void stopAgent(int agent) => n.jr_agent_stop(_w, agent);

  /// Puts [agent] where its body is: it slides there along the navmesh.
  void syncAgent(int agent, double x, double y, double z) {
    _set(_a, x, y, z);
    n.jr_agent_sync(_w, agent, _a);
  }

  /// Every agent slot's state, [NavAgentSlot.stride] floats each (see
  /// [NavAgentSlot]). The list is a view of native memory: read it before
  /// the next [readAgents].
  Float32List readAgents() {
    final count = n.jr_agents_read(_w, _agents, maxAgents);
    return _agents.asTypedList(count * NavAgentSlot.stride);
  }

  /// Frees the world now (it is also freed when it is no longer reachable).
  void dispose() {
    if (_disposed) return;
    _disposed = true;
    _finalizer.detach(this);
    _memory.detach(this);
    n.jr_world_destroy(_w);
    for (final p in [_scratch.cast<Void>(), _agents.cast<Void>(), _flags.cast<Void>(), _ints.cast<Void>()]) {
      malloc.free(p);
    }
  }
}
