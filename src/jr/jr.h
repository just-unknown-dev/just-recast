/*
 * just_recast's C layer over Recast Navigation v1.6.0 (src/recast): baking a
 * tiled navmesh with a tile cache from triangles, area volumes and off-mesh
 * links; loading it into a world with a query, moving obstacles and a crowd.
 *
 * Coordinates are Recast's: y up, metres. Arrays of points are xyz floats.
 * Every function is safe to call with a null world (it does nothing).
 */
#ifndef JR_H
#define JR_H

#include <stdint.h>

#if defined(_WIN32)
#  if defined(JR_BUILD)
#    define JR_API __declspec(dllexport)
#  else
#    define JR_API __declspec(dllimport)
#  endif
#else
#  define JR_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ---- what to bake from ---------------------------------------------------- */

/* How the navmesh is baked. Lengths in metres, slope in degrees. */
typedef struct jr_config {
  float cell_size;          /* voxel width (0.2-0.3 for a person)            */
  float cell_height;        /* voxel height (0.1-0.2)                        */
  float agent_height;       /* the tallest agent                            */
  float agent_radius;       /* the widest agent: walls are kept this far    */
  float agent_max_climb;    /* steps it walks up                             */
  float agent_max_slope;    /* steepest ground it walks, degrees            */
  float region_min_size;    /* smallest island kept, cells (8)              */
  float region_merge_size;  /* regions below this are merged, cells (20)    */
  float edge_max_len;       /* longest polygon edge, metres (12)            */
  float edge_max_error;     /* how far an edge may stray, cells (1.3)       */
  float detail_sample_dist; /* detail mesh sampling, cells (6; 0 = none)    */
  float detail_sample_max_error; /* detail height error, cells (1)          */
  int tile_size;            /* cells per tile side (48)                     */
  int max_obstacles;        /* moving obstacles at once (256)               */
  int expected_layers_per_tile; /* storeys a tile holds (4)                 */
  float bmin[3], bmax[3];   /* bounds; bmin == bmax: the input's            */
} jr_config;

typedef struct jr_input jr_input;

JR_API jr_input* jr_input_create(void);
JR_API void jr_input_destroy(jr_input* input);

/* Triangles to bake. walkable 0: they only block (props, walls that are
 * never walked on), 1: their walkable-sloped faces can be walked. */
JR_API void jr_input_add_triangles(jr_input* input, const float* verts, int vert_count,
                                   const int32_t* tris, int tri_count, int walkable);

/* A convex area (its outline, xyz points of which y is ignored, between
 * hmin and hmax) whose polygons get [area] (1-62; 0 makes it unwalkable). */
JR_API void jr_input_add_volume(jr_input* input, const float* verts, int vert_count,
                                float hmin, float hmax, int area);

/* An off-mesh link from [a] to [b] (a jump, a drop, a ladder). */
JR_API void jr_input_add_link(jr_input* input, const float* a, const float* b, float radius,
                              int bidirectional, int area, uint32_t user_id);

/* Bakes [input]. On success returns 1 and a buffer (free with jr_free) that
 * jr_world_create loads; stats (may be null) gets
 * [milliseconds, tiles across, tiles along, layers, bytes, triangles]. */
JR_API int jr_bake(const jr_input* input, const jr_config* config,
                   unsigned char** out_data, int* out_size, float* stats);

JR_API void jr_free(void* p);
JR_API int jr_version(void);

/* ---- a world: the navmesh, its query, obstacles, a crowd ------------------ */

typedef struct jr_world jr_world;

/* Loads a baked buffer (it is copied). Null when it is not one. */
JR_API jr_world* jr_world_create(const unsigned char* data, int size, int max_agents,
                                 float max_agent_radius);
JR_API void jr_world_destroy(jr_world* world);
JR_API int jr_live_worlds(void);

/* Steps the moving obstacles' tile rebuilds (a few tiles a call) and the
 * crowd. Returns 1 while tiles are still waiting to be rebuilt. */
JR_API int jr_world_update(jr_world* world, float dt, int update_crowd);

/* [tiles, polygons, links, obstacles, agents] into out (5 ints). */
JR_API void jr_world_stats(const jr_world* world, int32_t* out);

/* The cost of walking each area (index 0-63; 1 = ground). */
JR_API void jr_world_set_area_cost(jr_world* world, int area, float cost);

/* ---- queries -------------------------------------------------------------- */

/* The nearest point on the navmesh within half_extents of pos. Returns its
 * polygon (0 when none). */
JR_API uint32_t jr_nearest(jr_world* world, const float* pos, const float* half_extents,
                           float* out_point);

/* A path from start to end as straight segments: up to max points into
 * out_points (xyz), with each point's flags in out_flags (may be null; 1
 * start, 2 end, 4 an off-mesh link starts here). Returns the point count;
 * *partial is 1 when the end could not be reached (the path goes as near
 * as it can). 0: no path. */
JR_API int jr_find_path(jr_world* world, const float* start, const float* end,
                        float* out_points, uint8_t* out_flags, int max_points, int* partial);

/* Walks the navmesh in a straight line from start toward end. Returns 1 if
 * it hits a wall first: *t is how far along (0-1), hit_normal its normal. */
JR_API int jr_raycast(jr_world* world, const float* start, const float* end, float* t,
                      float* hit_normal);

/* A random point on the navmesh, or within radius of center when radius > 0
 * (connected to it). seed varies the draw. Returns 0 when none. */
JR_API int jr_random_point(jr_world* world, const float* center, float radius, uint32_t seed,
                           float* out_point);

/* How far the nearest wall is from pos (within max_radius): returns the
 * distance, the wall point and its normal. */
JR_API float jr_distance_to_wall(jr_world* world, const float* pos, float max_radius,
                                 float* hit_point, float* hit_normal);

/* Every wall edge of the navmesh (its boundary), 6 floats each. Returns how
 * many there are; writes at most max. */
JR_API int jr_wall_edges(jr_world* world, float* out, int max);

/* The navmesh's triangles for drawing it: 9 floats each, and each one's
 * area in out_areas (may be null). Returns the count; writes at most max. */
JR_API int jr_debug_triangles(jr_world* world, float* out, uint8_t* out_areas, int max);

/* ---- moving obstacles ----------------------------------------------------- */

/* An upright cylinder standing at pos. Returns its handle (0: failed). */
JR_API uint32_t jr_obstacle_cylinder(jr_world* world, const float* pos, float radius,
                                     float height);
/* A box turned y_radians about the up axis. */
JR_API uint32_t jr_obstacle_box(jr_world* world, const float* center, const float* half_extents,
                                float y_radians);
JR_API int jr_obstacle_remove(jr_world* world, uint32_t obstacle);

/* ---- the crowd ------------------------------------------------------------ */

/* Adds an agent at pos. quality 0-3 is its avoidance's (3 best). Returns its
 * index, or -1. */
JR_API int jr_agent_add(jr_world* world, const float* pos, float radius, float height,
                        float max_speed, float max_accel, float separation, int quality);
JR_API void jr_agent_remove(jr_world* world, int agent);
JR_API void jr_agent_set_speed(jr_world* world, int agent, float max_speed, float max_accel);
/* Moves toward target (on the navmesh near it). Returns 0 when nowhere near. */
JR_API int jr_agent_target(jr_world* world, int agent, const float* target);
JR_API void jr_agent_velocity(jr_world* world, int agent, const float* velocity);
JR_API void jr_agent_stop(jr_world* world, int agent);
/* Puts the agent where its body is (it slides there along the navmesh). */
JR_API void jr_agent_sync(jr_world* world, int agent, const float* pos);

/* Per agent index 0..count-1 into out, 16 floats each: active, state (0
 * invalid, 1 walking, 2 on a link), target state (0 none, 1 failed, 2
 * valid, 3 requesting, 4 waiting, 5 waiting for a path, 6 velocity),
 * position xyz, velocity xyz, wanted velocity xyz, remaining distance to
 * the target, next corner xyz. Returns the agent slots (max agents). */
JR_API int jr_agents_read(jr_world* world, float* out, int max_agents);

#ifdef __cplusplus
}
#endif

#endif /* JR_H */
