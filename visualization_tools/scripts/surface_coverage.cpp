// surface_coverage: "100 % explored" value of the visualization_tools explored_volume metric.
//
// explored_volume = (#0.2 m cells holding a voxblox surface point) * 0.2^3, where the voxblox
// surface points are TSDF voxels with |distance| < 0.75 * voxel_size and weight > 1e-4
// (TsdfServer::publishTsdfSurfacePoints). Its maximum is therefore the number of TSDF voxels
// that end up within that band when every reachable place has been visited.
//
// This tool emulates that on the ground-truth collision mesh:
//   1. voxelizes the triangles on the voxblox lattice (voxel k spans [k*vs, (k+1)*vs]):
//        O = voxels touched by a triangle (with a per-voxel triangle list for exact hits),
//        C = candidate voxels within cand_thr of a triangle (the only ones that can end up
//            in the surface band; they get TSDF accumulators),
//        B = voxels within surf_thr of a triangle (geometric band, reported for reference);
//   2. for every flight height flood-fills (2D, at that height) the collision-free cells
//      reachable from the spawn point that have ground below within max_drop;
//   3. from viewpoints on a sub-grid of the reachable cells casts the LiDAR beams (exact
//      ray/triangle hit) and integrates every ray like voxblox's FastTsdfIntegrator with the
//      gbplanner rmf_obelix settings: projective sdf, ray weight 1, clearing weight 0.01,
//      weight drop-off behind the surface, truncation 0.6, voxel carving from the origin,
//      rays < min_ray dropped, rays > max_ray turned into clearing rays;
//   4. counts voxels with |sdf| < surf_thr and weight > 1e-4, and maps them to the
//      explored-volume leaf (same 0.2 m lattice -> 1:1), printing count * leaf^3.
//
// Build: g++ -O3 -march=native -fopenmp -o surface_coverage surface_coverage.cpp
// Usage: surface_coverage tris.bin [key=value ...]   (defaults below)
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>
#include <omp.h>

struct V3 { double x, y, z; };
static inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline V3 operator*(V3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
static inline double dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V3 cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

struct Bits {  // bitset with rank support
  std::vector<uint64_t> w;
  std::vector<uint32_t> r;
  void init(size_t n) { w.assign((n + 63) / 64, 0); }
  inline bool get(size_t i) const { return (w[i >> 6] >> (i & 63)) & 1ull; }
  inline void set_atomic(size_t i) { __atomic_fetch_or(&w[i >> 6], 1ull << (i & 63), __ATOMIC_RELAXED); }
  size_t count() const { size_t c = 0; for (auto x : w) c += __builtin_popcountll(x); return c; }
  size_t build_rank() {
    r.resize(w.size()); uint64_t c = 0;
    for (size_t i = 0; i < w.size(); ++i) { r[i] = (uint32_t)c; c += __builtin_popcountll(w[i]); }
    if (c > 0xFFFFFFFFull) { fprintf(stderr, "rank overflow\n"); exit(1); }
    return c;
  }
  inline uint32_t rank(size_t i) const {
    return r[i >> 6] + __builtin_popcountll(w[i >> 6] & ((1ull << (i & 63)) - 1));
  }
};

static double pt_tri_dist2(V3 p, V3 a, V3 b, V3 c) {  // Ericson RTCD 5.1.5
  V3 ab = b - a, ac = c - a, ap = p - a;
  double d1 = dot(ab, ap), d2 = dot(ac, ap);
  if (d1 <= 0 && d2 <= 0) return dot(ap, ap);
  V3 bp = p - b; double d3 = dot(ab, bp), d4 = dot(ac, bp);
  if (d3 >= 0 && d4 <= d3) return dot(bp, bp);
  double vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) { double v = d1 / (d1 - d3); V3 q = a + ab * v - p; return dot(q, q); }
  V3 cp = p - c; double d5 = dot(ab, cp), d6 = dot(ac, cp);
  if (d6 >= 0 && d5 <= d6) return dot(cp, cp);
  double vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) { double w = d2 / (d2 - d6); V3 q = a + ac * w - p; return dot(q, q); }
  double va = d3 * d6 - d5 * d4;
  if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
    double w = (d4 - d3) / ((d4 - d3) + (d5 - d6)); V3 q = b + (c - b) * w - p; return dot(q, q);
  }
  double den = 1.0 / (va + vb + vc); double v = vb * den, w = vc * den;
  V3 q = a + ab * v + ac * w - p; return dot(q, q);
}

static bool axis_test(V3 ax, V3 v0, V3 v1, V3 v2, V3 h) {
  double p0 = dot(ax, v0), p1 = dot(ax, v1), p2 = dot(ax, v2);
  double r = h.x * std::fabs(ax.x) + h.y * std::fabs(ax.y) + h.z * std::fabs(ax.z);
  return !(std::min({p0, p1, p2}) > r || std::max({p0, p1, p2}) < -r);
}
static bool tri_box(V3 c, V3 h, V3 a, V3 b, V3 cc) {  // Akenine-Moller SAT
  V3 v0 = a - c, v1 = b - c, v2 = cc - c;
  V3 e[3] = {v1 - v0, v2 - v1, v0 - v2};
  V3 u[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  for (auto &ei : e) for (auto &uj : u) { V3 ax = cross(uj, ei); if (dot(ax, ax) > 1e-24 && !axis_test(ax, v0, v1, v2, h)) return false; }
  for (auto &uj : u) if (!axis_test(uj, v0, v1, v2, h)) return false;
  return axis_test(cross(e[0], e[1]), v0, v1, v2, h);
}
static inline double ray_tri(V3 o, V3 d, const double *q) {  // Moller-Trumbore, returns t or -1
  V3 a{q[0], q[1], q[2]}, b{q[3], q[4], q[5]}, c{q[6], q[7], q[8]};
  V3 e1 = b - a, e2 = c - a, p = cross(d, e2);
  double det = dot(e1, p);
  if (std::fabs(det) < 1e-14) return -1;
  double inv = 1.0 / det; V3 s = o - a;
  double u = dot(s, p) * inv; if (u < -1e-9 || u > 1 + 1e-9) return -1;
  V3 qv = cross(s, e1);
  double v = dot(d, qv) * inv; if (v < -1e-9 || u + v > 1 + 1e-9) return -1;
  return dot(e2, qv) * inv;
}

int main(int argc, char **argv) {
  if (argc < 2) { fprintf(stderr, "usage: %s tris.bin [key=value ...]\n", argv[0]); return 1; }
  std::map<std::string, std::string> P = {
      {"vs", "0.2"}, {"surf_thr", "0.15"}, {"cand_thr", "0.25"}, {"heights", "0.5,0.8,1.1"},
      {"spawn_x", "0"}, {"spawn_y", "0"}, {"robot_radius", "0.3"}, {"robot_half_h", "0.2"},
      {"sensor_dz", "0.12"}, {"elev_beams", "64"}, {"elev_min_deg", "-45"}, {"elev_max_deg", "45"},
      {"az_beams", "512"}, {"min_ray", "0.5"}, {"max_ray", "50"}, {"trunc", "0.6"},
      {"clear_w", "0.01"}, {"max_weight", "200"}, {"sensor_min", "0.2"}, {"sensor_max", "100"}, {"batch", "32"}, {"vp_stride", "1.0"}, {"max_drop", "15"}, {"xy_min", ""}, {"xy_max", ""},
      {"mask_out", ""}, {"threads", "16"}};
  for (int i = 2; i < argc; ++i) { std::string s = argv[i]; auto e = s.find('='); P[s.substr(0, e)] = s.substr(e + 1); }
  auto D = [&](const char *k) { return atof(P[k].c_str()); };
  omp_set_num_threads(atoi(P["threads"].c_str()));
  const double vs = D("vs"), sthr = D("surf_thr"), cthr = D("cand_thr");

  // ---------------- triangles
  FILE *f = fopen(argv[1], "rb");
  if (!f) { perror("open"); return 1; }
  fseek(f, 0, SEEK_END); size_t nbytes = ftell(f); fseek(f, 0, SEEK_SET);
  const size_t ntri = nbytes / (9 * sizeof(double));
  std::vector<double> T(ntri * 9);
  if (fread(T.data(), sizeof(double), T.size(), f) != T.size()) { fprintf(stderr, "short read\n"); return 1; }
  fclose(f);
  V3 lo{1e18, 1e18, 1e18}, hi{-1e18, -1e18, -1e18};
  for (size_t i = 0; i < ntri * 3; ++i) {
    lo.x = std::min(lo.x, T[3 * i]); lo.y = std::min(lo.y, T[3 * i + 1]); lo.z = std::min(lo.z, T[3 * i + 2]);
    hi.x = std::max(hi.x, T[3 * i]); hi.y = std::max(hi.y, T[3 * i + 1]); hi.z = std::max(hi.z, T[3 * i + 2]);
  }
  const long i0 = (long)std::floor(lo.x / vs) - 3, j0 = (long)std::floor(lo.y / vs) - 3, k0 = (long)std::floor(lo.z / vs) - 3;
  const long nx = (long)std::floor(hi.x / vs) + 4 - i0, ny = (long)std::floor(hi.y / vs) + 4 - j0,
             nz = (long)std::floor(hi.z / vs) + 4 - k0;
  const size_t N = (size_t)nx * ny * nz;
  auto ID = [&](long i, long j, long k) { return ((size_t)k * ny + j) * nx + i; };
  fprintf(stderr, "triangles %zu, grid %ld x %ld x %ld (%.2f G cells)\n", ntri, nx, ny, nz, N / 1e9);

  Bits O, B, C; O.init(N); B.init(N); C.init(N);
  const V3 half{vs / 2 * 1.0001, vs / 2 * 1.0001, vs / 2 * 1.0001};
  auto for_tri_voxels = [&](long t, double pad, auto &&fn) {
    const double *q = &T[9 * t];
    V3 a{q[0], q[1], q[2]}, b{q[3], q[4], q[5]}, c{q[6], q[7], q[8]};
    long ia = (long)std::floor((std::min({a.x, b.x, c.x}) - pad) / vs), ib = (long)std::floor((std::max({a.x, b.x, c.x}) + pad) / vs);
    long ja = (long)std::floor((std::min({a.y, b.y, c.y}) - pad) / vs), jb = (long)std::floor((std::max({a.y, b.y, c.y}) + pad) / vs);
    long ka = (long)std::floor((std::min({a.z, b.z, c.z}) - pad) / vs), kb = (long)std::floor((std::max({a.z, b.z, c.z}) + pad) / vs);
    for (long k = ka; k <= kb; ++k) for (long j = ja; j <= jb; ++j) for (long i = ia; i <= ib; ++i)
      fn(V3{(i + 0.5) * vs, (j + 0.5) * vs, (k + 0.5) * vs}, ID(i - i0, j - j0, k - k0), a, b, c);
  };
#pragma omp parallel for schedule(dynamic, 64)
  for (long t = 0; t < (long)ntri; ++t)
    for_tri_voxels(t, cthr, [&](V3 ctr, size_t id, V3 a, V3 b, V3 c) {
      double d2 = pt_tri_dist2(ctr, a, b, c);
      if (d2 < cthr * cthr) { C.set_atomic(id); if (d2 < sthr * sthr) B.set_atomic(id); }
      if (d2 < 0.76 * vs * vs && tri_box(ctr, half, a, b, c)) O.set_atomic(id);
    });
  const size_t nO = O.build_rank(), nC = C.build_rank(), nB = B.count();
  // CSR: triangles per occupied voxel
  std::vector<uint32_t> off(nO + 1, 0);
#pragma omp parallel for schedule(dynamic, 64)
  for (long t = 0; t < (long)ntri; ++t)
    for_tri_voxels(t, 0.0, [&](V3 ctr, size_t id, V3 a, V3 b, V3 c) {
      if (O.get(id) && tri_box(ctr, half, a, b, c)) __atomic_fetch_add(&off[O.rank(id) + 1], 1u, __ATOMIC_RELAXED);
    });
  for (size_t i = 0; i < nO; ++i) off[i + 1] += off[i];
  std::vector<uint32_t> fillp(off.begin(), off.end() - 1), tri_of(off[nO]);
#pragma omp parallel for schedule(dynamic, 64)
  for (long t = 0; t < (long)ntri; ++t)
    for_tri_voxels(t, 0.0, [&](V3 ctr, size_t id, V3 a, V3 b, V3 c) {
      if (O.get(id) && tri_box(ctr, half, a, b, c)) tri_of[__atomic_fetch_add(&fillp[O.rank(id)], 1u, __ATOMIC_RELAXED)] = (uint32_t)t;
    });
  std::vector<uint32_t>().swap(fillp);
  fprintf(stderr, "occupied voxels %zu (%u tri refs), candidates %zu, geometric band %zu\n", nO, off[nO], nC, nB);

  // ---------------- reachable flight cells
  std::vector<double> heights;
  { std::string s = P["heights"]; size_t p = 0; while (p < s.size()) { size_t e = s.find(',', p); if (e == std::string::npos) e = s.size(); heights.push_back(atof(s.substr(p, e - p).c_str())); p = e + 1; } }
  double xmin = -1e18, ymin = -1e18, xmax = 1e18, ymax = 1e18;
  if (!P["xy_min"].empty()) sscanf(P["xy_min"].c_str(), "%lf,%lf", &xmin, &ymin);
  if (!P["xy_max"].empty()) sscanf(P["xy_max"].c_str(), "%lf,%lf", &xmax, &ymax);
  const long rr = (long)std::ceil(D("robot_radius") / vs - 1e-9);
  std::vector<uint8_t> mask_union((size_t)nx * ny, 0);
  std::vector<std::vector<V3>> vps_h;  // per robot height, in BFS order
  std::vector<double> used_heights;
  const long stride = std::max(1L, (long)std::lround(D("vp_stride") / vs));
  for (size_t h_ = 0; h_ < heights.size(); ++h_) {
    const double h = heights[h_];
    long kz0 = std::max(0L, (long)std::floor((h - D("robot_half_h")) / vs) - k0);
    long kz1 = std::min(nz - 1, (long)std::floor((h + D("robot_half_h")) / vs) - k0);
    long kg0 = std::max(0L, (long)std::floor((h - D("max_drop")) / vs) - k0);
    std::vector<uint8_t> occ((size_t)nx * ny, 0), ground((size_t)nx * ny, 0), freec((size_t)nx * ny, 0);
#pragma omp parallel for
    for (long j = 0; j < ny; ++j) for (long i = 0; i < nx; ++i) {
      bool o = false, g = false;
      for (long k = kz0; k <= kz1 && !o; ++k) o = O.get(ID(i, j, k));
      for (long k = kg0; k < kz0 && !g; ++k) g = O.get(ID(i, j, k));
      occ[(size_t)j * nx + i] = o; ground[(size_t)j * nx + i] = g;
    }
#pragma omp parallel for
    for (long j = rr; j < ny - rr; ++j) for (long i = rr; i < nx - rr; ++i) {
      double x = (i + i0 + 0.5) * vs, y = (j + j0 + 0.5) * vs;
      if (x < xmin || x > xmax || y < ymin || y > ymax || !ground[(size_t)j * nx + i]) continue;
      bool o = false;
      for (long dj = -rr; dj <= rr && !o; ++dj) for (long di = -rr; di <= rr && !o; ++di)
        if (di * di + dj * dj <= rr * rr) o = occ[(size_t)(j + dj) * nx + i + di];
      freec[(size_t)j * nx + i] = !o;
    }
    long si = (long)std::floor(D("spawn_x") / vs) - i0, sj = (long)std::floor(D("spawn_y") / vs) - j0;
    long best = -1; double bd = 1e18; const long R = (long)(3.0 / vs);
    for (long dj = -R; dj <= R; ++dj) for (long di = -R; di <= R; ++di) {
      long i = si + di, j = sj + dj;
      if (i < 0 || j < 0 || i >= nx || j >= ny || !freec[(size_t)j * nx + i]) continue;
      double d = di * di + dj * dj; if (d < bd) { bd = d; best = (long)((size_t)j * nx + i); }
    }
    if (best < 0) { printf("height %.2f m: spawn not in free space, skipped\n", h); continue; }
    // BFS -> viewpoints come out ordered by geodesic distance from the spawn (exploration order)
    std::vector<uint8_t> reach((size_t)nx * ny, 0);
    std::vector<long> q{best}; reach[best] = 1;
    std::vector<V3> hv;
    for (size_t qi = 0; qi < q.size(); ++qi) {
      const long c = q[qi];
      const long i = c % nx, j = c / nx;
      mask_union[c] |= (uint8_t)(1u << h_);
      if (((i + i0) % stride + stride) % stride == 0 && ((j + j0) % stride + stride) % stride == 0)
        hv.push_back({(i + i0 + 0.5) * vs, (j + j0 + 0.5) * vs, h + D("sensor_dz")});
      const long nb[4] = {c - 1, c + 1, c - nx, c + nx};
      const bool ok[4] = {i > 0, i < nx - 1, j > 0, j < ny - 1};
      for (int k = 0; k < 4; ++k) if (ok[k] && freec[nb[k]] && !reach[nb[k]]) { reach[nb[k]] = 1; q.push_back(nb[k]); }
    }
    printf("height %.2f m: reachable area %.1f m^2, viewpoints %zu\n", h, q.size() * vs * vs, hv.size());
    vps_h.push_back(std::move(hv));
    used_heights.push_back(h);
  }
  if (!P["mask_out"].empty()) {  // PGM: 255 reachable, 90 geometry, 0 empty
    FILE *g = fopen(P["mask_out"].c_str(), "wb");
    fprintf(g, "P5\n%ld %ld\n255\n", nx, ny);
    for (long j = ny - 1; j >= 0; --j) for (long i = 0; i < nx; ++i) {
      uint8_t v = mask_union[(size_t)j * nx + i] ? 255 : 0;
      for (long k = 0; k < nz && !v; ++k) if (O.get(ID(i, j, k))) v = 90;
      fputc(v, g);
    }
    fclose(g);
  }

  // ---------------- ray casting + voxblox FastTsdfIntegrator emulation
  // One TSDF per robot (each robot runs its own voxblox); the metric node takes the union of
  // the surface clouds of all robots over time, so a voxel counts if it is in the surface band
  // in any robot's map at any publish instant (checked after every batch of scans).
  const int ne = atoi(P["elev_beams"].c_str()), na = atoi(P["az_beams"].c_str());
  const double emin = D("elev_min_deg") * M_PI / 180, emax = D("elev_max_deg") * M_PI / 180;
  const double rmin = D("min_ray"), rmax = D("max_ray"), tr = D("trunc"), cw = D("clear_w");
  const double sens_min = D("sensor_min"), sens_max = D("sensor_max"), maxw = D("max_weight");
  const long batch = atol(P["batch"].c_str());
  const double de = ne > 1 ? (emax - emin) / (ne - 1) : 0;
  std::vector<uint64_t> acc(nC);                 // packed {float dist, float weight}
  std::vector<uint8_t> ever(nC, 0), ever_h(nC, 0);
  auto pack = [](float d, float w) { uint64_t u; uint32_t a, b; memcpy(&a, &d, 4); memcpy(&b, &w, 4); u = ((uint64_t)b << 32) | a; return u; };
  auto unpack = [](uint64_t u, float &d, float &w) { uint32_t a = (uint32_t)u, b = (uint32_t)(u >> 32); memcpy(&d, &a, 4); memcpy(&w, &b, 4); };
  const double cell = vs * vs * vs;
  const int nthreads = atoi(P["threads"].c_str());

  for (size_t h_ = 0; h_ < vps_h.size(); ++h_) {
    const std::vector<V3> &vps = vps_h[h_];
    std::fill(acc.begin(), acc.end(), 0ull);
    std::fill(ever_h.begin(), ever_h.end(), 0);
    std::vector<std::vector<uint32_t>> touched(nthreads);
    size_t nhit = 0, nclr = 0;
    for (size_t b0 = 0; b0 < vps.size(); b0 += batch) {
      const size_t b1 = std::min(vps.size(), b0 + batch);
#pragma omp parallel reduction(+ : nhit, nclr)
      {
        const int tid = omp_get_thread_num();
        // per-scan exact hash sets (voxblox uses approximate ones of the same purpose)
        const size_t HS = 1u << 21;
        std::vector<uint64_t> hkey(HS), skey(HS);
        std::vector<uint32_t> hgen(HS, 0), sgen(HS, 0);
        uint32_t gen = 0;
        auto ins = [&](std::vector<uint64_t> &key, std::vector<uint32_t> &g, uint64_t k) {  // true if new
          size_t p = (k * 0x9E3779B97F4A7C15ull) >> 43;
          for (int probe = 0; probe < 64; ++probe, p = (p + 1) & (HS - 1)) {
            if (g[p] != gen) { g[p] = gen; key[p] = k; return true; }
            if (key[p] == k) return false;
          }
          return true;  // table crowded: behave like an approximate set
        };
        std::vector<std::pair<double, V3>> pts;
        std::vector<std::pair<size_t, V3>> trav;
#pragma omp for schedule(dynamic, 1)
        for (long v = (long)b0; v < (long)b1; ++v) {
          ++gen;
          const V3 o = vps[v];
          uint64_t hs = (uint64_t)v * 0x9E3779B97F4A7C15ull + h_ * 0x632BE59BD9B4E019ull;
          const double ja = 2 * M_PI / na * ((hs >> 11) % 1000) / 1000.0;
          const double je = de * ((((hs >> 31) % 1000) / 1000.0) - 0.5);
          // 1. LiDAR returns (exact first hit); no-return beams are dropped by the plugin
          pts.clear();
          for (int e = 0; e < ne; ++e) {
            const double el = emin + de * e + je, ce = std::cos(el), se = std::sin(el);
            for (int a = 0; a < na; ++a) {
              const double az = 2 * M_PI * a / na + ja;
              const V3 d{ce * std::cos(az), ce * std::sin(az), se};
              double gx = o.x / vs - i0, gy = o.y / vs - j0, gz = o.z / vs - k0;
              long i = (long)std::floor(gx), j = (long)std::floor(gy), k = (long)std::floor(gz);
              const int sx = d.x > 0 ? 1 : -1, sy = d.y > 0 ? 1 : -1, sz = d.z > 0 ? 1 : -1;
              const double ax = std::max(std::fabs(d.x), 1e-30), ay = std::max(std::fabs(d.y), 1e-30), az_ = std::max(std::fabs(d.z), 1e-30);
              const double tdx = vs / ax, tdy = vs / ay, tdz = vs / az_;
              double tx = (sx > 0 ? (i + 1 - gx) : (gx - i)) * vs / ax;
              double ty = (sy > 0 ? (j + 1 - gy) : (gy - j)) * vs / ay;
              double tz = (sz > 0 ? (k + 1 - gz) : (gz - k)) * vs / az_;
              double t = 0, thit = -1;
              while (i >= 0 && j >= 0 && k >= 0 && i < nx && j < ny && k < nz && t < sens_max) {
                const size_t id = ID(i, j, k);
                const double tnext = std::min({tx, ty, tz});
                if (O.get(id)) {
                  const uint32_t r = O.rank(id);
                  double bt = 1e30;
                  for (uint32_t qq = off[r]; qq < off[r + 1]; ++qq) {
                    double th = ray_tri(o, d, &T[9 * (size_t)tri_of[qq]]);
                    if (th > 1e-9 && th < bt) bt = th;
                  }
                  if (bt <= tnext + 1e-9) { thit = bt; break; }
                }
                t = tnext;
                if (tx < ty && tx < tz) { tx += tdx; i += sx; } else if (ty < tz) { ty += tdy; j += sy; } else { tz += tdz; k += sz; }
              }
              if (thit <= sens_min || thit >= sens_max) continue;  // plugin: (min, max) only
              if (thit < rmin) continue;                           // voxblox: too close
              pts.push_back({thit, d});
            }
          }
          // 2. voxblox "sorted" order: nearest points first
          std::sort(pts.begin(), pts.end(), [](const std::pair<double, V3> &a, const std::pair<double, V3> &b) { return a.first < b.first; });
          for (auto &pd : pts) {
            const double thit = pd.first; const V3 d = pd.second;
            const V3 pG = o + d * thit;
            // start_voxel_approx_set_: skip if another ray of this scan ended in the same vs/2 cell
            const uint64_t sk = ((uint64_t)(std::floor(pG.x * 2 / vs) + (1 << 20)) << 42) ^ ((uint64_t)(std::floor(pG.y * 2 / vs) + (1 << 20)) << 21) ^ (uint64_t)(std::floor(pG.z * 2 / vs) + (1 << 20));
            if (!ins(skey, sgen, sk)) continue;
            const bool clearing = thit > rmax;
            const double tend = clearing ? std::min(std::max(thit - tr, 0.0), rmax) : thit + tr;
            // voxels from origin to ray end (voxblox casts them end -> origin)
            trav.clear();
            {
              double gx = o.x / vs - i0, gy = o.y / vs - j0, gz = o.z / vs - k0;
              long i = (long)std::floor(gx), j = (long)std::floor(gy), k = (long)std::floor(gz);
              const int sx = d.x > 0 ? 1 : -1, sy = d.y > 0 ? 1 : -1, sz = d.z > 0 ? 1 : -1;
              const double ax = std::max(std::fabs(d.x), 1e-30), ay = std::max(std::fabs(d.y), 1e-30), az_ = std::max(std::fabs(d.z), 1e-30);
              const double tdx = vs / ax, tdy = vs / ay, tdz = vs / az_;
              double tx = (sx > 0 ? (i + 1 - gx) : (gx - i)) * vs / ax;
              double ty = (sy > 0 ? (j + 1 - gy) : (gy - j)) * vs / ay;
              double tz = (sz > 0 ? (k + 1 - gz) : (gz - k)) * vs / az_;
              double t = 0;
              while (i >= 0 && j >= 0 && k >= 0 && i < nx && j < ny && k < nz && t <= tend) {
                trav.push_back({ID(i, j, k), V3{(i + i0 + 0.5) * vs, (j + j0 + 0.5) * vs, (k + k0 + 0.5) * vs}});
                t = std::min({tx, ty, tz});
                if (tx < ty && tx < tz) { tx += tdx; i += sx; } else if (ty < tz) { ty += tdy; j += sy; } else { tz += tdz; k += sz; }
              }
            }
            for (long q = (long)trav.size() - 1; q >= 0; --q) {
              const size_t id = trav[q].first;
              const double sdf = thit - dot(trav[q].second - o, d);   // computeDistance
              const bool in_trunc = sdf < tr;
              const bool fresh = ins(hkey, hgen, (uint64_t)id);       // voxel_observed_approx_set_
              if (!fresh && !in_trunc) break;                         // max_consecutive_ray_collisions = 0
              double w;
              if (in_trunc) w = (sdf < -vs) ? std::max(cw, (tr + sdf) / (tr - vs)) : 1.0;
              else w = cw;
              if (!C.get(id)) continue;
              const uint32_t ci = C.rank(id);
              uint64_t old = __atomic_load_n(&acc[ci], __ATOMIC_RELAXED), nw;
              do {
                float dd, ww; unpack(old, dd, ww);
                const float new_w = ww + (float)w;
                if (new_w < 1e-6f) { nw = old; break; }
                float new_d = (float)((sdf * w + dd * ww) / new_w);
                new_d = new_d > 0 ? std::min((float)tr, new_d) : std::max(-(float)tr, new_d);
                nw = pack(new_d, std::min((float)maxw, new_w));
              } while (!__atomic_compare_exchange_n(&acc[ci], &old, nw, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED));
              touched[tid].push_back(ci);
            }
            if (clearing) ++nclr; else ++nhit;
          }
        }
      }
      // publish instant: every touched voxel currently in the band enters the explored cloud
      for (auto &tv : touched) {
        for (uint32_t ci : tv) { float dd, ww; unpack(acc[ci], dd, ww); if (ww > 1e-4f && std::fabs(dd) < sthr) ever_h[ci] = 1; }
        tv.clear();
      }
      if ((b0 / batch) % 20 == 0) fprintf(stderr, "  height %.2f: %zu / %zu viewpoints\n", used_heights[h_], b1, vps.size());
    }
    size_t nfinal = 0, nev = 0;
    for (size_t c = 0; c < nC; ++c) {
      float dd, ww; unpack(acc[c], dd, ww);
      if (ww > 1e-4f && std::fabs(dd) < sthr) ++nfinal;
      if (ever_h[c]) { ++nev; ever[c] = 1; }
    }
    printf("height %.2f m: %zu hit rays, %zu clearing rays | surface at end %.1f m^3 | ever surface %.1f m^3\n",
           used_heights[h_], nhit, nclr, nfinal * cell, nev * cell);
  }
  size_t nU = 0;
  for (size_t c = 0; c < nC; ++c) nU += ever[c];
  printf("geometric band (all faces, |d|<%.2f)   : %.1f m^3\n", sthr, nB * cell);
  printf("union over robots, ever surface         : %zu voxels -> %.1f m^3   <== DENOMINATOR\n", nU, nU * cell);
  return 0;
}
