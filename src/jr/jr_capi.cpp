// just_recast's C layer (jr.h) over Recast Navigation v1.6.0.
//
// The bake follows Recast's own "temp obstacles" sample (RecastDemo,
// Sample_TempObstacles.cpp, zlib licence): each tile's walkable layers are
// rasterised, eroded by the agent's radius, marked with the area volumes and
// stored in a tile cache, from which Detour builds navmesh tiles — again
// whenever a moving obstacle covers or uncovers them. The sample's FastLZ is
// replaced by PackBits and its chunky mesh by a per-tile triangle grid.

#ifndef JR_BUILD
#define JR_BUILD
#endif
#include "jr.h"

#include <Recast.h>
#include <DetourAlloc.h>
#include <DetourCommon.h>
#include <DetourNavMesh.h>
#include <DetourNavMeshBuilder.h>
#include <DetourNavMeshQuery.h>
#include <DetourTileCache.h>
#include <DetourTileCacheBuilder.h>
#include <DetourCrowd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <new>
#include <vector>

namespace {

constexpr int kMagic = 'J' << 24 | 'R' << 16 | 'N' << 8 | 'V';  // 'JRNV'
constexpr int kVersion = 1;
constexpr int kMaxLayers = 32;
constexpr int kMaxPathPolys = 1024;
constexpr unsigned char kAreaGround = 1;
constexpr unsigned short kFlagWalk = 1;
constexpr unsigned short kFlagLink = 2;

std::atomic<int> g_liveWorlds{0};

struct LinkRec {
  float a[3], b[3];
  float rad;
  unsigned char dir, area;
  unsigned short flags;
  unsigned int id;
};

struct VolumeRec {
  std::vector<float> verts;
  float hmin, hmax;
  unsigned char area;
};

// PackBits: a byte n < 128 is followed by n + 1 bytes as they are; n > 128
// by one byte repeated 257 - n times. Tile layers are long runs of a few
// values, so this halves them or better at no cost.
struct PackBits : public dtTileCacheCompressor {
  int maxCompressedSize(const int n) override { return n + n / 128 + 2; }

  dtStatus compress(const unsigned char* in, const int n, unsigned char* out, const int maxOut,
                    int* outSize) override {
    int o = 0, i = 0;
    while (i < n) {
      int run = 1;
      while (i + run < n && run < 128 && in[i + run] == in[i]) ++run;
      if (run >= 3) {
        if (o + 2 > maxOut) return DT_FAILURE | DT_BUFFER_TOO_SMALL;
        out[o++] = (unsigned char)(257 - run);
        out[o++] = in[i];
        i += run;
        continue;
      }
      // literals: until a run of 3 begins (or 128 of them)
      int start = i, len = 0;
      while (i < n && len < 128) {
        if (i + 2 < n && in[i] == in[i + 1] && in[i] == in[i + 2]) break;
        ++i;
        ++len;
      }
      if (o + 1 + len > maxOut) return DT_FAILURE | DT_BUFFER_TOO_SMALL;
      out[o++] = (unsigned char)(len - 1);
      std::memcpy(out + o, in + start, len);
      o += len;
    }
    *outSize = o;
    return DT_SUCCESS;
  }

  dtStatus decompress(const unsigned char* in, const int n, unsigned char* out, const int maxOut,
                      int* outSize) override {
    int o = 0, i = 0;
    while (i < n) {
      const int c = in[i++];
      if (c < 128) {
        const int len = c + 1;
        if (i + len > n || o + len > maxOut) return DT_FAILURE;
        std::memcpy(out + o, in + i, len);
        i += len;
        o += len;
      } else if (c > 128) {
        const int len = 257 - c;
        if (i >= n || o + len > maxOut) return DT_FAILURE;
        std::memset(out + o, in[i++], len);
        o += len;
      }
    }
    *outSize = o;
    return DT_SUCCESS;
  }
};

// The tile cache's scratch memory while it builds a tile.
struct LinearAllocator : public dtTileCacheAlloc {
  unsigned char* buffer = nullptr;
  size_t capacity = 0, top = 0, high = 0;

  explicit LinearAllocator(size_t cap) {
    buffer = (unsigned char*)dtAlloc(cap, DT_ALLOC_PERM);
    capacity = buffer ? cap : 0;
  }
  ~LinearAllocator() override { dtFree(buffer); }
  void reset() override {
    if (top > high) high = top;
    top = 0;
  }
  void* alloc(const size_t size) override {
    const size_t aligned = (size + 15) & ~size_t(15);
    if (!buffer || top + aligned > capacity) return nullptr;
    void* p = buffer + top;
    top += aligned;
    return p;
  }
  void free(void*) override {}
};

// Areas and flags of a tile's polygons as Detour builds it, and the off-mesh
// links that start in it.
struct MeshProcess : public dtTileCacheMeshProcess {
  const std::vector<float>* linkVerts = nullptr;
  const std::vector<float>* linkRads = nullptr;
  const std::vector<unsigned char>* linkDirs = nullptr;
  const std::vector<unsigned char>* linkAreas = nullptr;
  const std::vector<unsigned short>* linkFlags = nullptr;
  const std::vector<unsigned int>* linkIds = nullptr;

  void process(dtNavMeshCreateParams* params, unsigned char* polyAreas,
               unsigned short* polyFlags) override {
    for (int i = 0; i < params->polyCount; ++i) {
      if (polyAreas[i] == DT_TILECACHE_WALKABLE_AREA) polyAreas[i] = kAreaGround;
      polyFlags[i] = polyAreas[i] ? kFlagWalk : 0;
    }
    if (linkRads && !linkRads->empty()) {
      params->offMeshConVerts = linkVerts->data();
      params->offMeshConRad = linkRads->data();
      params->offMeshConDir = linkDirs->data();
      params->offMeshConAreas = linkAreas->data();
      params->offMeshConFlags = linkFlags->data();
      params->offMeshConUserID = linkIds->data();
      params->offMeshConCount = (int)linkRads->size();
    }
  }
};

// Recast's rcFilterLedgeSpans, but for its "steep slope" test: a span stays
// walkable unless a drop to a neighbour is more than walkableClimb.
//
// Recast also unmarks a span whose lowest and highest reachable neighbours
// differ by more than walkableClimb. On stairs a cell between two risers
// sees one riser down and one up: 26 steps rising 5.3 m in 8 m (0.204 m
// each, a run of 0.31 m against 0.2 m cells) read as 0.5 m there against a
// 0.4 m climb, and whole rows of the flight went, cutting it off from its
// top. Each step is within the climb, so the flight is walkable; how steep
// a surface may be is already the walkable slope's to say, per triangle.
static void filterLedgeSpans(const int walkableHeight, const int walkableClimb, rcHeightfield& hf) {
  const int w = hf.width, h = hf.height;
  const int kMaxHeight = 0xffff;
  for (int z = 0; z < h; ++z) {
    for (int x = 0; x < w; ++x) {
      for (rcSpan* s = hf.spans[x + z * w]; s; s = s->next) {
        if (s->area == RC_NULL_AREA) continue;
        const int bot = (int)s->smax;
        const int top = s->next ? (int)s->next->smin : kMaxHeight;
        int minDrop = kMaxHeight;
        for (int dir = 0; dir < 4 && minDrop >= -walkableClimb; ++dir) {
          const int dx = x + rcGetDirOffsetX(dir), dz = z + rcGetDirOffsetY(dir);
          if (dx < 0 || dz < 0 || dx >= w || dz >= h) {
            minDrop = rcMin(minDrop, -walkableClimb - bot);
            continue;
          }
          // from minus infinity to the first span, then between spans
          const rcSpan* n = hf.spans[dx + dz * w];
          int nBot = -walkableClimb;
          int nTop = n ? (int)n->smin : kMaxHeight;
          if (rcMin(top, nTop) - rcMax(bot, nBot) > walkableHeight) minDrop = rcMin(minDrop, nBot - bot);
          for (; n; n = n->next) {
            nBot = (int)n->smax;
            nTop = n->next ? (int)n->next->smin : kMaxHeight;
            if (rcMin(top, nTop) - rcMax(bot, nBot) > walkableHeight) minDrop = rcMin(minDrop, nBot - bot);
          }
        }
        if (minDrop < -walkableClimb) s->area = RC_NULL_AREA;
      }
    }
  }
}

struct BlobHeader {
  int magic;
  int version;
  int tileCount;
  int linkCount;
  dtNavMeshParams mesh;
  dtTileCacheParams cache;
};

template <typename T>
void put(std::vector<unsigned char>& out, const T& value) {
  const size_t at = out.size();
  out.resize(at + sizeof(T));
  std::memcpy(out.data() + at, &value, sizeof(T));
}

// A small, fast generator for random points.
thread_local uint32_t g_rand = 0x9E3779B9u;
float frand() {
  g_rand ^= g_rand << 13;
  g_rand ^= g_rand >> 17;
  g_rand ^= g_rand << 5;
  return (g_rand & 0xFFFFFF) / float(0x1000000);
}

}  // namespace

struct jr_input {
  std::vector<float> verts;
  std::vector<int> tris;
  std::vector<unsigned char> walkable;
  std::vector<VolumeRec> volumes;
  std::vector<LinkRec> links;
};

struct jr_world {
  dtNavMesh* nav = nullptr;
  dtTileCache* cache = nullptr;
  dtNavMeshQuery* query = nullptr;
  dtCrowd* crowd = nullptr;
  dtQueryFilter filter;
  LinearAllocator talloc{2 * 1024 * 1024};
  PackBits comp;
  MeshProcess proc;
  std::vector<float> linkVerts, linkRads;
  std::vector<unsigned char> linkDirs, linkAreas;
  std::vector<unsigned short> linkFlags;
  std::vector<unsigned int> linkIds;
  int maxAgents = 0;
  int obstacles = 0;

  ~jr_world() {
    dtFreeCrowd(crowd);
    dtFreeNavMeshQuery(query);
    dtFreeTileCache(cache);
    dtFreeNavMesh(nav);
  }
};

extern "C" {

JR_API int jr_version(void) { return (1 << 16) | (6 << 8) | 0; }

JR_API void jr_free(void* p) { dtFree(p); }

JR_API int jr_live_worlds(void) { return g_liveWorlds.load(); }

// ---- input --------------------------------------------------------------------

JR_API jr_input* jr_input_create(void) { return new (std::nothrow) jr_input(); }

JR_API void jr_input_destroy(jr_input* input) { delete input; }

JR_API void jr_input_add_triangles(jr_input* input, const float* verts, int vert_count,
                                   const int32_t* tris, int tri_count, int walkable) {
  if (!input || !verts || !tris || vert_count <= 0 || tri_count <= 0) return;
  const int base = (int)(input->verts.size() / 3);
  input->verts.insert(input->verts.end(), verts, verts + vert_count * 3);
  input->tris.reserve(input->tris.size() + tri_count * 3);
  for (int i = 0; i < tri_count * 3; ++i) {
    const int v = tris[i];
    input->tris.push_back((v >= 0 && v < vert_count) ? base + v : base);
  }
  input->walkable.insert(input->walkable.end(), tri_count, walkable ? 1 : 0);
}

JR_API void jr_input_add_volume(jr_input* input, const float* verts, int vert_count, float hmin,
                                float hmax, int area) {
  if (!input || !verts || vert_count < 3) return;
  VolumeRec v;
  v.verts.assign(verts, verts + vert_count * 3);
  v.hmin = hmin;
  v.hmax = hmax;
  v.area = (unsigned char)(area < 0 ? 0 : area > 62 ? 62 : area);
  input->volumes.push_back(std::move(v));
}

JR_API void jr_input_add_link(jr_input* input, const float* a, const float* b, float radius,
                              int bidirectional, int area, uint32_t user_id) {
  if (!input || !a || !b) return;
  LinkRec l;
  dtVcopy(l.a, a);
  dtVcopy(l.b, b);
  l.rad = radius > 0 ? radius : 0.5f;
  l.dir = bidirectional ? DT_OFFMESH_CON_BIDIR : 0;
  l.area = (unsigned char)(area <= 0 ? kAreaGround : area > 62 ? 62 : area);
  l.flags = kFlagWalk | kFlagLink;
  l.id = user_id;
  input->links.push_back(l);
}

// ---- the bake -----------------------------------------------------------------

JR_API int jr_bake(const jr_input* input, const jr_config* c, unsigned char** out_data,
                   int* out_size, float* stats) {
  if (!input || !c || !out_data || !out_size || input->tris.empty()) return 0;
  const auto t0 = std::chrono::steady_clock::now();
  rcContext ctx(false);

  const float* verts = input->verts.data();
  const int nverts = (int)(input->verts.size() / 3);
  const int ntris = (int)(input->tris.size() / 3);

  float bmin[3], bmax[3];
  if (c->bmin[0] == c->bmax[0] && c->bmin[1] == c->bmax[1] && c->bmin[2] == c->bmax[2]) {
    rcCalcBounds(verts, nverts, bmin, bmax);
  } else {
    rcVcopy(bmin, c->bmin);
    rcVcopy(bmax, c->bmax);
  }

  rcConfig cfg;
  std::memset(&cfg, 0, sizeof(cfg));
  cfg.cs = c->cell_size;
  cfg.ch = c->cell_height;
  cfg.walkableSlopeAngle = c->agent_max_slope;
  cfg.walkableHeight = (int)std::ceil(c->agent_height / cfg.ch);
  cfg.walkableClimb = (int)std::floor(c->agent_max_climb / cfg.ch);
  cfg.walkableRadius = (int)std::ceil(c->agent_radius / cfg.cs);
  cfg.maxEdgeLen = (int)(c->edge_max_len / cfg.cs);
  cfg.maxSimplificationError = c->edge_max_error;
  cfg.minRegionArea = (int)rcSqr(c->region_min_size);
  cfg.mergeRegionArea = (int)rcSqr(c->region_merge_size);
  cfg.maxVertsPerPoly = DT_VERTS_PER_POLYGON;
  cfg.tileSize = c->tile_size > 8 ? c->tile_size : 48;
  cfg.borderSize = cfg.walkableRadius + 3;
  cfg.width = cfg.tileSize + cfg.borderSize * 2;
  cfg.height = cfg.tileSize + cfg.borderSize * 2;
  cfg.detailSampleDist = c->detail_sample_dist < 0.9f ? 0 : cfg.cs * c->detail_sample_dist;
  cfg.detailSampleMaxError = cfg.ch * c->detail_sample_max_error;
  rcVcopy(cfg.bmin, bmin);
  rcVcopy(cfg.bmax, bmax);

  int gw = 0, gh = 0;
  rcCalcGridSize(bmin, bmax, cfg.cs, &gw, &gh);
  const int ts = cfg.tileSize;
  const int tw = (gw + ts - 1) / ts;
  const int th = (gh + ts - 1) / ts;
  const float tcs = ts * cfg.cs;
  const float pad = cfg.borderSize * cfg.cs;

  // Each tile's triangles (with its border).
  std::vector<std::vector<int>> buckets((size_t)tw * th);
  for (int t = 0; t < ntris; ++t) {
    const float* a = &verts[input->tris[t * 3] * 3];
    const float* b = &verts[input->tris[t * 3 + 1] * 3];
    const float* d = &verts[input->tris[t * 3 + 2] * 3];
    const float minx = dtMin(a[0], dtMin(b[0], d[0])), maxx = dtMax(a[0], dtMax(b[0], d[0]));
    const float minz = dtMin(a[2], dtMin(b[2], d[2])), maxz = dtMax(a[2], dtMax(b[2], d[2]));
    int x0 = (int)std::floor((minx - bmin[0] - pad) / tcs), x1 = (int)std::floor((maxx - bmin[0] + pad) / tcs);
    int z0 = (int)std::floor((minz - bmin[2] - pad) / tcs), z1 = (int)std::floor((maxz - bmin[2] + pad) / tcs);
    x0 = dtClamp(x0, 0, tw - 1);
    x1 = dtClamp(x1, 0, tw - 1);
    z0 = dtClamp(z0, 0, th - 1);
    z1 = dtClamp(z1, 0, th - 1);
    for (int z = z0; z <= z1; ++z)
      for (int x = x0; x <= x1; ++x) buckets[(size_t)z * tw + x].push_back(t);
  }

  PackBits comp;
  std::vector<std::vector<unsigned char>> layers;
  std::vector<int> tileTris;
  std::vector<unsigned char> areas;

  for (int ty = 0; ty < th; ++ty) {
    for (int tx = 0; tx < tw; ++tx) {
      const std::vector<int>& bucket = buckets[(size_t)ty * tw + tx];
      if (bucket.empty()) continue;
      rcConfig tcfg = cfg;
      tcfg.bmin[0] = cfg.bmin[0] + tx * tcs - pad;
      tcfg.bmin[2] = cfg.bmin[2] + ty * tcs - pad;
      tcfg.bmax[0] = cfg.bmin[0] + (tx + 1) * tcs + pad;
      tcfg.bmax[2] = cfg.bmin[2] + (ty + 1) * tcs + pad;

      rcHeightfield* solid = rcAllocHeightfield();
      rcCompactHeightfield* chf = nullptr;
      rcHeightfieldLayerSet* lset = nullptr;
      bool ok = solid && rcCreateHeightfield(&ctx, *solid, tcfg.width, tcfg.height, tcfg.bmin,
                                             tcfg.bmax, tcfg.cs, tcfg.ch);
      if (ok) {
        const int n = (int)bucket.size();
        tileTris.resize((size_t)n * 3);
        areas.assign((size_t)n, 0);
        for (int i = 0; i < n; ++i)
          for (int k = 0; k < 3; ++k) tileTris[(size_t)i * 3 + k] = input->tris[(size_t)bucket[i] * 3 + k];
        rcMarkWalkableTriangles(&ctx, tcfg.walkableSlopeAngle, verts, nverts, tileTris.data(), n,
                                areas.data());
        for (int i = 0; i < n; ++i)
          if (!input->walkable[bucket[i]]) areas[i] = RC_NULL_AREA;
        ok = rcRasterizeTriangles(&ctx, verts, nverts, tileTris.data(), areas.data(), n, *solid,
                                  tcfg.walkableClimb);
      }
      if (ok) {
        rcFilterLowHangingWalkableObstacles(&ctx, tcfg.walkableClimb, *solid);
        filterLedgeSpans(tcfg.walkableHeight, tcfg.walkableClimb, *solid);
        rcFilterWalkableLowHeightSpans(&ctx, tcfg.walkableHeight, *solid);
        chf = rcAllocCompactHeightfield();
        ok = chf && rcBuildCompactHeightfield(&ctx, tcfg.walkableHeight, tcfg.walkableClimb, *solid, *chf) &&
             rcErodeWalkableArea(&ctx, tcfg.walkableRadius, *chf);
      }
      if (ok) {
        for (const VolumeRec& v : input->volumes)
          rcMarkConvexPolyArea(&ctx, v.verts.data(), (int)(v.verts.size() / 3), v.hmin, v.hmax,
                               v.area, *chf);
        lset = rcAllocHeightfieldLayerSet();
        ok = lset && rcBuildHeightfieldLayers(&ctx, *chf, tcfg.borderSize, tcfg.walkableHeight, *lset);
      }
      if (ok) {
        for (int i = 0; i < rcMin(lset->nlayers, kMaxLayers); ++i) {
          const rcHeightfieldLayer* layer = &lset->layers[i];
          dtTileCacheLayerHeader header;
          header.magic = DT_TILECACHE_MAGIC;
          header.version = DT_TILECACHE_VERSION;
          header.tx = tx;
          header.ty = ty;
          header.tlayer = i;
          dtVcopy(header.bmin, layer->bmin);
          dtVcopy(header.bmax, layer->bmax);
          header.width = (unsigned char)layer->width;
          header.height = (unsigned char)layer->height;
          header.minx = (unsigned char)layer->minx;
          header.maxx = (unsigned char)layer->maxx;
          header.miny = (unsigned char)layer->miny;
          header.maxy = (unsigned char)layer->maxy;
          header.hmin = (unsigned short)layer->hmin;
          header.hmax = (unsigned short)layer->hmax;
          unsigned char* data = nullptr;
          int size = 0;
          if (dtStatusSucceed(dtBuildTileCacheLayer(&comp, &header, layer->heights, layer->areas,
                                                    layer->cons, &data, &size))) {
            layers.emplace_back(data, data + size);
            dtFree(data);
          }
        }
      }
      rcFreeHeightfieldLayerSet(lset);
      rcFreeCompactHeightfield(chf);
      rcFreeHeightField(solid);
    }
  }
  if (layers.empty()) return 0;

  // Tile cache and navmesh parameters, as the sample sets them.
  const int expected = c->expected_layers_per_tile > 0 ? c->expected_layers_per_tile : 4;
  int tileBits = rcMin((int)dtIlog2(dtNextPow2((unsigned)(tw * th * expected))), 14);
  if (tileBits < 1) tileBits = 1;
  const int polyBits = 22 - tileBits;

  BlobHeader h;
  std::memset(&h, 0, sizeof(h));
  h.magic = kMagic;
  h.version = kVersion;
  h.tileCount = (int)layers.size();
  h.linkCount = (int)input->links.size();
  rcVcopy(h.mesh.orig, bmin);
  h.mesh.tileWidth = tcs;
  h.mesh.tileHeight = tcs;
  h.mesh.maxTiles = 1 << tileBits;
  h.mesh.maxPolys = 1 << polyBits;
  rcVcopy(h.cache.orig, bmin);
  h.cache.cs = cfg.cs;
  h.cache.ch = cfg.ch;
  h.cache.width = ts;
  h.cache.height = ts;
  h.cache.walkableHeight = c->agent_height;
  h.cache.walkableRadius = c->agent_radius;
  h.cache.walkableClimb = c->agent_max_climb;
  h.cache.maxSimplificationError = c->edge_max_error;
  h.cache.maxTiles = tw * th * expected;
  h.cache.maxObstacles = c->max_obstacles > 0 ? c->max_obstacles : 256;

  std::vector<unsigned char> out;
  put(out, h);
  for (const LinkRec& l : input->links) put(out, l);
  for (const auto& layer : layers) {
    put(out, (int)layer.size());
    out.insert(out.end(), layer.begin(), layer.end());
    while (out.size() % 4) out.push_back(0);
  }
  unsigned char* buf = (unsigned char*)dtAlloc(out.size(), DT_ALLOC_PERM);
  if (!buf) return 0;
  std::memcpy(buf, out.data(), out.size());
  *out_data = buf;
  *out_size = (int)out.size();
  if (stats) {
    const auto t1 = std::chrono::steady_clock::now();
    stats[0] = std::chrono::duration<float, std::milli>(t1 - t0).count();
    stats[1] = (float)tw;
    stats[2] = (float)th;
    stats[3] = (float)layers.size();
    stats[4] = (float)out.size();
    stats[5] = (float)ntris;
  }
  return 1;
}

// ---- the world ----------------------------------------------------------------

static void setAvoidance(dtCrowd* crowd) {
  dtObstacleAvoidanceParams p;
  std::memcpy(&p, crowd->getObstacleAvoidanceParams(0), sizeof(p));
  p.velBias = 0.5f;
  p.adaptiveDivs = 5;
  p.adaptiveRings = 2;
  p.adaptiveDepth = 1;
  crowd->setObstacleAvoidanceParams(0, &p);
  p.adaptiveDepth = 2;
  crowd->setObstacleAvoidanceParams(1, &p);
  p.adaptiveDivs = 7;
  p.adaptiveDepth = 3;
  crowd->setObstacleAvoidanceParams(2, &p);
  p.adaptiveRings = 3;
  crowd->setObstacleAvoidanceParams(3, &p);
}

JR_API jr_world* jr_world_create(const unsigned char* data, int size, int max_agents,
                                 float max_agent_radius) {
  if (!data || size < (int)sizeof(BlobHeader)) return nullptr;
  BlobHeader h;
  std::memcpy(&h, data, sizeof(h));
  if (h.magic != kMagic || h.version != kVersion) return nullptr;
  size_t at = sizeof(h);
  if (at + (size_t)h.linkCount * sizeof(LinkRec) > (size_t)size) return nullptr;

  jr_world* w = new (std::nothrow) jr_world();
  if (!w) return nullptr;
  for (int i = 0; i < h.linkCount; ++i) {
    LinkRec l;
    std::memcpy(&l, data + at, sizeof(l));
    at += sizeof(l);
    w->linkVerts.insert(w->linkVerts.end(), l.a, l.a + 3);
    w->linkVerts.insert(w->linkVerts.end(), l.b, l.b + 3);
    w->linkRads.push_back(l.rad);
    w->linkDirs.push_back(l.dir);
    w->linkAreas.push_back(l.area);
    w->linkFlags.push_back(l.flags);
    w->linkIds.push_back(l.id);
  }
  w->proc.linkVerts = &w->linkVerts;
  w->proc.linkRads = &w->linkRads;
  w->proc.linkDirs = &w->linkDirs;
  w->proc.linkAreas = &w->linkAreas;
  w->proc.linkFlags = &w->linkFlags;
  w->proc.linkIds = &w->linkIds;

  w->nav = dtAllocNavMesh();
  w->cache = dtAllocTileCache();
  w->query = dtAllocNavMeshQuery();
  bool ok = w->nav && w->cache && w->query && dtStatusSucceed(w->nav->init(&h.mesh)) &&
            dtStatusSucceed(w->cache->init(&h.cache, &w->talloc, &w->comp, &w->proc));
  std::vector<dtCompressedTileRef> refs;
  for (int i = 0; ok && i < h.tileCount; ++i) {
    if (at + sizeof(int) > (size_t)size) {
      ok = false;
      break;
    }
    int n = 0;
    std::memcpy(&n, data + at, sizeof(int));
    at += sizeof(int);
    if (n <= 0 || at + (size_t)n > (size_t)size) {
      ok = false;
      break;
    }
    unsigned char* tile = (unsigned char*)dtAlloc(n, DT_ALLOC_PERM);
    if (!tile) {
      ok = false;
      break;
    }
    std::memcpy(tile, data + at, n);
    at += n;
    while (at % 4) ++at;
    dtCompressedTileRef ref = 0;
    if (dtStatusFailed(w->cache->addTile(tile, n, DT_COMPRESSEDTILE_FREE_DATA, &ref))) {
      dtFree(tile);
      continue;
    }
    refs.push_back(ref);
  }
  if (ok) {
    for (dtCompressedTileRef ref : refs) w->cache->buildNavMeshTile(ref, w->nav);
    ok = dtStatusSucceed(w->query->init(w->nav, 4096));
  }
  if (ok && max_agents > 0) {
    w->crowd = dtAllocCrowd();
    ok = w->crowd && w->crowd->init(max_agents, max_agent_radius > 0 ? max_agent_radius : 0.6f, w->nav);
    if (ok) setAvoidance(w->crowd);
    w->maxAgents = ok ? max_agents : 0;
  }
  if (!ok) {
    delete w;
    return nullptr;
  }
  w->filter.setIncludeFlags(0xffff);
  w->filter.setExcludeFlags(0);
  g_liveWorlds.fetch_add(1);
  return w;
}

JR_API void jr_world_destroy(jr_world* world) {
  if (!world) return;
  delete world;
  g_liveWorlds.fetch_sub(1);
}

JR_API int jr_world_update(jr_world* w, float dt, int update_crowd) {
  if (!w) return 0;
  bool upToDate = true;
  w->cache->update(dt, w->nav, &upToDate);
  if (update_crowd && w->crowd) w->crowd->update(dt, nullptr);
  return upToDate ? 0 : 1;
}

JR_API void jr_world_stats(const jr_world* w, int32_t* out) {
  if (!w || !out) return;
  int tiles = 0, polys = 0;
  const dtNavMesh* nav = w->nav;
  for (int i = 0; i < nav->getMaxTiles(); ++i) {
    const dtMeshTile* t = nav->getTile(i);
    if (!t || !t->header) continue;
    ++tiles;
    polys += t->header->polyCount;
  }
  out[0] = tiles;
  out[1] = polys;
  out[2] = (int)w->linkRads.size();
  out[3] = w->obstacles;
  int agents = 0;
  if (w->crowd)
    for (int i = 0; i < w->crowd->getAgentCount(); ++i)
      if (w->crowd->getAgent(i)->active) ++agents;
  out[4] = agents;
}

JR_API void jr_world_set_area_cost(jr_world* w, int area, float cost) {
  if (!w || area < 0 || area >= DT_MAX_AREAS) return;
  w->filter.setAreaCost(area, cost);
  if (w->crowd) w->crowd->getEditableFilter(0)->setAreaCost(area, cost);
}

// ---- queries ------------------------------------------------------------------

static const float kExtents[3] = {2.0f, 4.0f, 2.0f};

JR_API uint32_t jr_nearest(jr_world* w, const float* pos, const float* half_extents, float* out_point) {
  if (!w || !pos) return 0;
  dtPolyRef ref = 0;
  float p[3];
  dtVcopy(p, pos);
  w->query->findNearestPoly(pos, half_extents ? half_extents : kExtents, &w->filter, &ref, p);
  if (out_point) dtVcopy(out_point, p);
  return (uint32_t)ref;
}

JR_API int jr_find_path(jr_world* w, const float* start, const float* end, float* out_points,
                        uint8_t* out_flags, int max_points, int* partial) {
  if (partial) *partial = 0;
  if (!w || !start || !end || !out_points || max_points < 2) return 0;
  dtPolyRef sref = 0, eref = 0;
  float spos[3], epos[3];
  w->query->findNearestPoly(start, kExtents, &w->filter, &sref, spos);
  w->query->findNearestPoly(end, kExtents, &w->filter, &eref, epos);
  if (!sref || !eref) return 0;
  dtPolyRef path[kMaxPathPolys];
  int n = 0;
  const dtStatus s = w->query->findPath(sref, eref, spos, epos, &w->filter, path, &n, kMaxPathPolys);
  if (dtStatusFailed(s) || n == 0) return 0;
  if (path[n - 1] != eref) {
    if (partial) *partial = 1;
    w->query->closestPointOnPoly(path[n - 1], epos, epos, nullptr);
  }
  std::vector<unsigned char> flags((size_t)max_points);
  std::vector<dtPolyRef> refs((size_t)max_points);
  int count = 0;
  w->query->findStraightPath(spos, epos, path, n, out_points, flags.data(), refs.data(), &count,
                             max_points, 0);
  if (out_flags)
    for (int i = 0; i < count; ++i) out_flags[i] = flags[i];
  return count;
}

JR_API int jr_raycast(jr_world* w, const float* start, const float* end, float* t, float* hit_normal) {
  if (!w || !start || !end) return 0;
  dtPolyRef sref = 0;
  float spos[3];
  w->query->findNearestPoly(start, kExtents, &w->filter, &sref, spos);
  if (!sref) return 0;
  float tt = 0, n[3] = {0, 0, 0};
  dtPolyRef path[64];
  int np = 0;
  w->query->raycast(sref, spos, end, &w->filter, &tt, n, path, &np, 64);
  const int hit = tt < 1.0f ? 1 : 0;
  if (t) *t = hit ? tt : 1.0f;
  if (hit_normal) dtVcopy(hit_normal, n);
  return hit;
}

JR_API int jr_random_point(jr_world* w, const float* center, float radius, uint32_t seed, float* out_point) {
  if (!w || !out_point) return 0;
  g_rand = seed ? seed : 0x9E3779B9u;
  dtPolyRef ref = 0;
  if (center && radius > 0) {
    dtPolyRef sref = 0;
    float spos[3];
    w->query->findNearestPoly(center, kExtents, &w->filter, &sref, spos);
    if (!sref) return 0;
    w->query->findRandomPointAroundCircle(sref, spos, radius, &w->filter, frand, &ref, out_point);
  } else {
    w->query->findRandomPoint(&w->filter, frand, &ref, out_point);
  }
  return ref ? 1 : 0;
}

JR_API float jr_distance_to_wall(jr_world* w, const float* pos, float max_radius, float* hit_point,
                                 float* hit_normal) {
  if (!w || !pos) return -1;
  dtPolyRef ref = 0;
  float p[3];
  w->query->findNearestPoly(pos, kExtents, &w->filter, &ref, p);
  if (!ref) return -1;
  float d = max_radius, hp[3] = {0, 0, 0}, hn[3] = {0, 0, 0};
  w->query->findDistanceToWall(ref, p, max_radius, &w->filter, &d, hp, hn);
  if (hit_point) dtVcopy(hit_point, hp);
  if (hit_normal) dtVcopy(hit_normal, hn);
  return d;
}

JR_API int jr_wall_edges(jr_world* w, float* out, int max) {
  if (!w) return 0;
  int count = 0;
  const dtNavMesh* nav = w->nav;
  float segs[DT_VERTS_PER_POLYGON * 3 * 2 * 4];
  dtPolyRef refs[DT_VERTS_PER_POLYGON * 4];
  for (int i = 0; i < nav->getMaxTiles(); ++i) {
    const dtMeshTile* tile = nav->getTile(i);
    if (!tile || !tile->header) continue;
    const dtPolyRef base = nav->getPolyRefBase(tile);
    for (int p = 0; p < tile->header->polyCount; ++p) {
      if (tile->polys[p].getType() == DT_POLYTYPE_OFFMESH_CONNECTION) continue;
      int n = 0;
      w->query->getPolyWallSegments(base | (dtPolyRef)p, &w->filter, segs, refs, &n,
                                    DT_VERTS_PER_POLYGON * 4);
      for (int k = 0; k < n; ++k) {
        if (refs[k]) continue;  // a portal to another polygon, not a wall
        if (out && count < max) std::memcpy(out + (size_t)count * 6, segs + k * 6, sizeof(float) * 6);
        ++count;
      }
    }
  }
  return count;
}

JR_API int jr_debug_triangles(jr_world* w, float* out, uint8_t* out_areas, int max) {
  if (!w) return 0;
  int count = 0;
  const dtNavMesh* nav = w->nav;
  for (int i = 0; i < nav->getMaxTiles(); ++i) {
    const dtMeshTile* tile = nav->getTile(i);
    if (!tile || !tile->header) continue;
    for (int p = 0; p < tile->header->polyCount; ++p) {
      const dtPoly* poly = &tile->polys[p];
      if (poly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION) continue;
      const dtPolyDetail* pd = &tile->detailMeshes[p];
      for (int j = 0; j < pd->triCount; ++j) {
        const unsigned char* t = &tile->detailTris[(pd->triBase + j) * 4];
        if (out && count < max) {
          for (int k = 0; k < 3; ++k) {
            const float* v = t[k] < poly->vertCount
                                 ? &tile->verts[poly->verts[t[k]] * 3]
                                 : &tile->detailVerts[(pd->vertBase + t[k] - poly->vertCount) * 3];
            dtVcopy(out + (size_t)count * 9 + k * 3, v);
          }
          if (out_areas) out_areas[count] = poly->getArea();
        }
        ++count;
      }
    }
  }
  return count;
}

// ---- obstacles ----------------------------------------------------------------

JR_API uint32_t jr_obstacle_cylinder(jr_world* w, const float* pos, float radius, float height) {
  if (!w || !pos) return 0;
  dtObstacleRef ref = 0;
  if (dtStatusFailed(w->cache->addObstacle(pos, radius, height, &ref))) return 0;
  ++w->obstacles;
  return (uint32_t)ref;
}

JR_API uint32_t jr_obstacle_box(jr_world* w, const float* center, const float* half_extents,
                                float y_radians) {
  if (!w || !center || !half_extents) return 0;
  dtObstacleRef ref = 0;
  if (dtStatusFailed(w->cache->addBoxObstacle(center, half_extents, y_radians, &ref))) return 0;
  ++w->obstacles;
  return (uint32_t)ref;
}

JR_API int jr_obstacle_remove(jr_world* w, uint32_t obstacle) {
  if (!w || !obstacle) return 0;
  if (dtStatusFailed(w->cache->removeObstacle((dtObstacleRef)obstacle))) return 0;
  if (w->obstacles > 0) --w->obstacles;
  return 1;
}

// ---- the crowd ----------------------------------------------------------------

static bool agentOk(jr_world* w, int i) {
  return w && w->crowd && i >= 0 && i < w->crowd->getAgentCount() && w->crowd->getAgent(i)->active;
}

JR_API int jr_agent_add(jr_world* w, const float* pos, float radius, float height, float max_speed,
                        float max_accel, float separation, int quality) {
  if (!w || !w->crowd || !pos) return -1;
  dtCrowdAgentParams ap;
  std::memset(&ap, 0, sizeof(ap));
  ap.radius = radius;
  ap.height = height;
  ap.maxAcceleration = max_accel;
  ap.maxSpeed = max_speed;
  ap.collisionQueryRange = radius * 12.0f;
  ap.pathOptimizationRange = radius * 30.0f;
  ap.separationWeight = separation;
  ap.updateFlags = DT_CROWD_ANTICIPATE_TURNS | DT_CROWD_OPTIMIZE_VIS | DT_CROWD_OPTIMIZE_TOPO |
                   DT_CROWD_OBSTACLE_AVOIDANCE | (separation > 0 ? DT_CROWD_SEPARATION : 0);
  ap.obstacleAvoidanceType = (unsigned char)dtClamp(quality, 0, 3);
  ap.queryFilterType = 0;
  float p[3];
  dtVcopy(p, pos);
  dtPolyRef ref = 0;
  w->query->findNearestPoly(pos, kExtents, &w->filter, &ref, p);
  return w->crowd->addAgent(ref ? p : pos, &ap);
}

JR_API void jr_agent_remove(jr_world* w, int agent) {
  if (agentOk(w, agent)) w->crowd->removeAgent(agent);
}

JR_API void jr_agent_set_speed(jr_world* w, int agent, float max_speed, float max_accel) {
  if (!agentOk(w, agent)) return;
  dtCrowdAgentParams ap = w->crowd->getAgent(agent)->params;
  ap.maxSpeed = max_speed;
  ap.maxAcceleration = max_accel;
  w->crowd->updateAgentParameters(agent, &ap);
}

JR_API int jr_agent_target(jr_world* w, int agent, const float* target) {
  if (!agentOk(w, agent) || !target) return 0;
  dtPolyRef ref = 0;
  float p[3];
  w->query->findNearestPoly(target, kExtents, &w->filter, &ref, p);
  if (!ref) return 0;
  return w->crowd->requestMoveTarget(agent, ref, p) ? 1 : 0;
}

JR_API void jr_agent_velocity(jr_world* w, int agent, const float* velocity) {
  if (agentOk(w, agent) && velocity) w->crowd->requestMoveVelocity(agent, velocity);
}

JR_API void jr_agent_stop(jr_world* w, int agent) {
  if (agentOk(w, agent)) w->crowd->resetMoveTarget(agent);
}

JR_API void jr_agent_sync(jr_world* w, int agent, const float* pos) {
  if (!agentOk(w, agent) || !pos) return;
  dtCrowdAgent* a = w->crowd->getEditableAgent(agent);
  if (a->state != DT_CROWDAGENT_STATE_WALKING) return;
  a->corridor.movePosition(pos, w->query, &w->filter);
  dtVcopy(a->npos, a->corridor.getPos());
}

JR_API int jr_agents_read(jr_world* w, float* out, int max_agents) {
  if (!w || !w->crowd || !out) return 0;
  const int n = dtMin(w->crowd->getAgentCount(), max_agents);
  for (int i = 0; i < n; ++i) {
    const dtCrowdAgent* a = w->crowd->getAgent(i);
    float* o = out + (size_t)i * 16;
    std::memset(o, 0, sizeof(float) * 16);
    if (!a->active) continue;
    o[0] = 1;
    o[1] = (float)a->state;
    o[2] = (float)a->targetState;
    dtVcopy(o + 3, a->npos);
    dtVcopy(o + 6, a->vel);
    dtVcopy(o + 9, a->dvel);
    const bool hasTarget = a->targetState == DT_CROWDAGENT_TARGET_VALID ||
                           a->targetState == DT_CROWDAGENT_TARGET_REQUESTING ||
                           a->targetState == DT_CROWDAGENT_TARGET_WAITING_FOR_QUEUE ||
                           a->targetState == DT_CROWDAGENT_TARGET_WAITING_FOR_PATH;
    o[12] = hasTarget ? dtVdist2D(a->npos, a->targetPos) : 0.0f;
    if (a->ncorners > 0) dtVcopy(o + 13, a->cornerVerts);
    else dtVcopy(o + 13, a->npos);
  }
  return n;
}

}  // extern "C"
