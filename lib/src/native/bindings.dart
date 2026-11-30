// Bindings to just_recast's C layer (src/jr/jr.h), resolved through the code
// asset the build hook bundles (hook/build.dart, assetName 'just_recast').
// ignore_for_file: non_constant_identifier_names, camel_case_types
@ffi.DefaultAsset('package:just_recast/just_recast')
library;

import 'dart:ffi' as ffi;

final class jr_config extends ffi.Struct {
  @ffi.Float()
  external double cell_size;
  @ffi.Float()
  external double cell_height;
  @ffi.Float()
  external double agent_height;
  @ffi.Float()
  external double agent_radius;
  @ffi.Float()
  external double agent_max_climb;
  @ffi.Float()
  external double agent_max_slope;
  @ffi.Float()
  external double region_min_size;
  @ffi.Float()
  external double region_merge_size;
  @ffi.Float()
  external double edge_max_len;
  @ffi.Float()
  external double edge_max_error;
  @ffi.Float()
  external double detail_sample_dist;
  @ffi.Float()
  external double detail_sample_max_error;
  @ffi.Int32()
  external int tile_size;
  @ffi.Int32()
  external int max_obstacles;
  @ffi.Int32()
  external int expected_layers_per_tile;
  @ffi.Array(3)
  external ffi.Array<ffi.Float> bmin;
  @ffi.Array(3)
  external ffi.Array<ffi.Float> bmax;
}

final class jr_input extends ffi.Opaque {}

final class jr_world extends ffi.Opaque {}

/// A pointer to floats (xyz points).
typedef FloatPtr = ffi.Pointer<ffi.Float>;

@ffi.Native<ffi.Int32 Function()>()
external int jr_version();

@ffi.Native<ffi.Void Function(ffi.Pointer<ffi.Void>)>()
external void jr_free(ffi.Pointer<ffi.Void> p);

@ffi.Native<ffi.Int32 Function()>()
external int jr_live_worlds();

@ffi.Native<ffi.Pointer<jr_input> Function()>()
external ffi.Pointer<jr_input> jr_input_create();

@ffi.Native<ffi.Void Function(ffi.Pointer<jr_input>)>()
external void jr_input_destroy(ffi.Pointer<jr_input> input);

@ffi.Native<ffi.Void Function(ffi.Pointer<jr_input>, FloatPtr, ffi.Int32, ffi.Pointer<ffi.Int32>, ffi.Int32, ffi.Int32)>()
external void jr_input_add_triangles(
  ffi.Pointer<jr_input> input,
  FloatPtr verts,
  int vertCount,
  ffi.Pointer<ffi.Int32> tris,
  int triCount,
  int walkable,
);

@ffi.Native<ffi.Void Function(ffi.Pointer<jr_input>, FloatPtr, ffi.Int32, ffi.Float, ffi.Float, ffi.Int32)>()
external void jr_input_add_volume(ffi.Pointer<jr_input> input, FloatPtr verts, int vertCount, double hmin, double hmax, int area);

@ffi.Native<ffi.Void Function(ffi.Pointer<jr_input>, FloatPtr, FloatPtr, ffi.Float, ffi.Int32, ffi.Int32, ffi.Uint32)>()
external void jr_input_add_link(ffi.Pointer<jr_input> input, FloatPtr a, FloatPtr b, double radius, int bidirectional, int area, int userId);

@ffi.Native<
  ffi.Int32 Function(ffi.Pointer<jr_input>, ffi.Pointer<jr_config>, ffi.Pointer<ffi.Pointer<ffi.Uint8>>, ffi.Pointer<ffi.Int32>, FloatPtr)
>()
external int jr_bake(
  ffi.Pointer<jr_input> input,
  ffi.Pointer<jr_config> config,
  ffi.Pointer<ffi.Pointer<ffi.Uint8>> outData,
  ffi.Pointer<ffi.Int32> outSize,
  FloatPtr stats,
);

@ffi.Native<ffi.Pointer<jr_world> Function(ffi.Pointer<ffi.Uint8>, ffi.Int32, ffi.Int32, ffi.Float)>()
external ffi.Pointer<jr_world> jr_world_create(ffi.Pointer<ffi.Uint8> data, int size, int maxAgents, double maxAgentRadius);

@ffi.Native<ffi.Void Function(ffi.Pointer<jr_world>)>()
external void jr_world_destroy(ffi.Pointer<jr_world> world);

@ffi.Native<ffi.Int32 Function(ffi.Pointer<jr_world>, ffi.Float, ffi.Int32)>()
external int jr_world_update(ffi.Pointer<jr_world> world, double dt, int updateCrowd);

@ffi.Native<ffi.Void Function(ffi.Pointer<jr_world>, ffi.Pointer<ffi.Int32>)>()
external void jr_world_stats(ffi.Pointer<jr_world> world, ffi.Pointer<ffi.Int32> out);

@ffi.Native<ffi.Void Function(ffi.Pointer<jr_world>, ffi.Int32, ffi.Float)>()
external void jr_world_set_area_cost(ffi.Pointer<jr_world> world, int area, double cost);

@ffi.Native<ffi.Uint32 Function(ffi.Pointer<jr_world>, FloatPtr, FloatPtr, FloatPtr)>()
external int jr_nearest(ffi.Pointer<jr_world> world, FloatPtr pos, FloatPtr halfExtents, FloatPtr outPoint);

@ffi.Native<ffi.Int32 Function(ffi.Pointer<jr_world>, FloatPtr, FloatPtr, FloatPtr, ffi.Pointer<ffi.Uint8>, ffi.Int32, ffi.Pointer<ffi.Int32>)>()
external int jr_find_path(
  ffi.Pointer<jr_world> world,
  FloatPtr start,
  FloatPtr end,
  FloatPtr outPoints,
  ffi.Pointer<ffi.Uint8> outFlags,
  int maxPoints,
  ffi.Pointer<ffi.Int32> partial,
);

@ffi.Native<ffi.Int32 Function(ffi.Pointer<jr_world>, FloatPtr, FloatPtr, FloatPtr, FloatPtr)>()
external int jr_raycast(ffi.Pointer<jr_world> world, FloatPtr start, FloatPtr end, FloatPtr t, FloatPtr hitNormal);

@ffi.Native<ffi.Int32 Function(ffi.Pointer<jr_world>, FloatPtr, ffi.Float, ffi.Uint32, FloatPtr)>()
external int jr_random_point(ffi.Pointer<jr_world> world, FloatPtr center, double radius, int seed, FloatPtr outPoint);

@ffi.Native<ffi.Float Function(ffi.Pointer<jr_world>, FloatPtr, ffi.Float, FloatPtr, FloatPtr)>()
external double jr_distance_to_wall(ffi.Pointer<jr_world> world, FloatPtr pos, double maxRadius, FloatPtr hitPoint, FloatPtr hitNormal);

@ffi.Native<ffi.Int32 Function(ffi.Pointer<jr_world>, FloatPtr, ffi.Int32)>()
external int jr_wall_edges(ffi.Pointer<jr_world> world, FloatPtr out, int max);

@ffi.Native<ffi.Int32 Function(ffi.Pointer<jr_world>, FloatPtr, ffi.Pointer<ffi.Uint8>, ffi.Int32)>()
external int jr_debug_triangles(ffi.Pointer<jr_world> world, FloatPtr out, ffi.Pointer<ffi.Uint8> outAreas, int max);

@ffi.Native<ffi.Uint32 Function(ffi.Pointer<jr_world>, FloatPtr, ffi.Float, ffi.Float)>()
external int jr_obstacle_cylinder(ffi.Pointer<jr_world> world, FloatPtr pos, double radius, double height);

@ffi.Native<ffi.Uint32 Function(ffi.Pointer<jr_world>, FloatPtr, FloatPtr, ffi.Float)>()
external int jr_obstacle_box(ffi.Pointer<jr_world> world, FloatPtr center, FloatPtr halfExtents, double yRadians);

@ffi.Native<ffi.Int32 Function(ffi.Pointer<jr_world>, ffi.Uint32)>()
external int jr_obstacle_remove(ffi.Pointer<jr_world> world, int obstacle);

@ffi.Native<ffi.Int32 Function(ffi.Pointer<jr_world>, FloatPtr, ffi.Float, ffi.Float, ffi.Float, ffi.Float, ffi.Float, ffi.Int32)>()
external int jr_agent_add(
  ffi.Pointer<jr_world> world,
  FloatPtr pos,
  double radius,
  double height,
  double maxSpeed,
  double maxAccel,
  double separation,
  int quality,
);

@ffi.Native<ffi.Void Function(ffi.Pointer<jr_world>, ffi.Int32)>()
external void jr_agent_remove(ffi.Pointer<jr_world> world, int agent);

@ffi.Native<ffi.Void Function(ffi.Pointer<jr_world>, ffi.Int32, ffi.Float, ffi.Float)>()
external void jr_agent_set_speed(ffi.Pointer<jr_world> world, int agent, double maxSpeed, double maxAccel);

@ffi.Native<ffi.Int32 Function(ffi.Pointer<jr_world>, ffi.Int32, FloatPtr)>()
external int jr_agent_target(ffi.Pointer<jr_world> world, int agent, FloatPtr target);

@ffi.Native<ffi.Void Function(ffi.Pointer<jr_world>, ffi.Int32, FloatPtr)>()
external void jr_agent_velocity(ffi.Pointer<jr_world> world, int agent, FloatPtr velocity);

@ffi.Native<ffi.Void Function(ffi.Pointer<jr_world>, ffi.Int32)>()
external void jr_agent_stop(ffi.Pointer<jr_world> world, int agent);

@ffi.Native<ffi.Void Function(ffi.Pointer<jr_world>, ffi.Int32, FloatPtr)>()
external void jr_agent_sync(ffi.Pointer<jr_world> world, int agent, FloatPtr pos);

@ffi.Native<ffi.Int32 Function(ffi.Pointer<jr_world>, FloatPtr, ffi.Int32)>()
external int jr_agents_read(ffi.Pointer<jr_world> world, FloatPtr out, int maxAgents);
