#include "assembler/TerrainJig.hpp"

#include "assembler/ARMSConfig.hpp"
#include "assembler/Logger.hpp"
#include "assembler/MeshFunctions.hpp"

#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <functional>
#include <queue>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <vector>

// See TerrainJig.hpp for the idea.  All heights here are measured up from the
// slot floor, in mm; 0 means "no material".

namespace {

constexpr double INF = std::numeric_limits<double>::infinity();
constexpr double BIG = 1e20;    // finite stand-in for infinity in the distance transform

struct Field
{
    int nx = 0, ny = 0;
    std::vector<double> v;
    Field() = default;
    Field(int nx_, int ny_, double init) : nx(nx_), ny(ny_), v(size_t(nx_) * ny_, init) {}
    double&       at(int i, int j)       { return v[size_t(j) * nx + i]; }
    double        at(int i, int j) const { return v[size_t(j) * nx + i]; }
    bool          in(int i, int j) const { return i >= 0 && j >= 0 && i < nx && j < ny; }
};

struct Frame
{
    int    nx, ny;
    double cell, x0, y0;           // (x0, y0) is the outer corner of cell (0, 0)
    double cx(int i) const { return x0 + (i + 0.5) * cell; }
    double cy(int j) const { return y0 + (j + 0.5) * cell; }
};

// ---------------------------------------------------------------------------
// Lower envelope.  For each cell, the lowest point of the surface above that
// cell's square.  z is linear over a triangle, so its minimum over the part of
// the triangle inside a square is at a vertex of the clipped polygon — the
// clip makes this exact, with no sampling gaps for thin features.
// ---------------------------------------------------------------------------

struct P3 { double x, y, z; };

struct WorldMesh { std::vector<std::array<double, 3>> vertices; std::vector<std::array<int, 3>> triangles; };

// Triangulate a shape in world millimetres (Tessellator::tessellate is for the
// viewer and returns a centred, metre-scaled copy).
static WorldMesh worldMesh(const TopoDS_Shape& shape, double deflection_mm)
{
    WorldMesh m;
    BRepMesh_IncrementalMesh(shape, deflection_mm).Perform();
    for (TopExp_Explorer exp(shape, TopAbs_FACE); exp.More(); exp.Next())
    {
        const TopoDS_Face& face = TopoDS::Face(exp.Current());
        TopLoc_Location loc;
        Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
        if (tri.IsNull()) continue;
        const int base = int(m.vertices.size());
        const gp_Trsf trsf = loc.IsIdentity() ? gp_Trsf() : loc.Transformation();
        for (int i = 1; i <= tri->NbNodes(); ++i)
        {
            const gp_Pnt q = tri->Node(i).Transformed(trsf);
            m.vertices.push_back({q.X(), q.Y(), q.Z()});
        }
        for (int i = 1; i <= tri->NbTriangles(); ++i)
        {
            int a, b, c;
            tri->Triangle(i).Get(a, b, c);
            m.triangles.push_back({base + a - 1, base + b - 1, base + c - 1});
        }
    }
    return m;
}

static std::vector<P3> clipAxis(const std::vector<P3>& poly, int axis, double bound, bool keep_below)
{
    std::vector<P3> out;
    const size_t n = poly.size();
    if (n == 0) return out;
    auto val    = [&](const P3& p) { return axis == 0 ? p.x : p.y; };
    auto inside = [&](const P3& p) { return keep_below ? val(p) <= bound : val(p) >= bound; };
    for (size_t k = 0; k < n; ++k)
    {
        const P3& a = poly[k];
        const P3& b = poly[(k + 1) % n];
        const bool ia = inside(a), ib = inside(b);
        if (ia) out.push_back(a);
        if (ia != ib)
        {
            const double t = (bound - val(a)) / (val(b) - val(a));
            out.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z)});
        }
    }
    return out;
}

static void rasteriseLowerEnvelope(const WorldMesh& mesh, double dz, double z_floor,
                                   const Frame& fr, Field& L)
{
    for (const auto& t : mesh.triangles)
    {
        std::vector<P3> tri(3);
        for (int k = 0; k < 3; ++k)
        {
            const auto& v = mesh.vertices[t[k]];
            tri[k] = {(v[0] - fr.x0) / fr.cell, (v[1] - fr.y0) / fr.cell, v[2] + dz - z_floor};
        }
        double ylo = INF, yhi = -INF;
        for (const auto& q : tri) { ylo = std::min(ylo, q.y); yhi = std::max(yhi, q.y); }
        const int j0 = std::max(0, int(std::floor(ylo)));
        const int j1 = std::min(fr.ny - 1, int(std::floor(yhi)));
        for (int j = j0; j <= j1; ++j)
        {
            auto row = clipAxis(clipAxis(tri, 1, j, false), 1, j + 1, true);
            if (row.empty()) continue;
            double xlo = INF, xhi = -INF;
            for (const auto& q : row) { xlo = std::min(xlo, q.x); xhi = std::max(xhi, q.x); }
            const int i0 = std::max(0, int(std::floor(xlo)));
            const int i1 = std::min(fr.nx - 1, int(std::floor(xhi)));
            for (int i = i0; i <= i1; ++i)
            {
                auto cellp = clipAxis(clipAxis(row, 0, i, false), 0, i + 1, true);
                for (const auto& q : cellp)
                    L.at(i, j) = std::min(L.at(i, j), q.z);
            }
        }
    }
}

// Minimum of L over every cell whose square comes within `clear` of this one.
// Material at a cell is then at least `clear` (horizontally) from any part of
// the part that is above it.
static Field minFilter(const Field& L, double clear, double cell)
{
    std::vector<std::pair<int, int>> offs;
    const int R = int(std::ceil(clear / cell)) + 1;
    for (int dj = -R; dj <= R; ++dj)
        for (int di = -R; di <= R; ++di)
        {
            const double gx = std::max(0, std::abs(di) - 1) * cell;
            const double gy = std::max(0, std::abs(dj) - 1) * cell;
            if ((di == 0 && dj == 0) || std::hypot(gx, gy) < clear || (clear > 0 && gx == 0 && gy == 0))
                offs.push_back({di, dj});
        }
    Field U(L.nx, L.ny, INF);
    for (int j = 0; j < L.ny; ++j)
        for (int i = 0; i < L.nx; ++i)
        {
            double m = INF;
            for (auto [di, dj] : offs)
                if (L.in(i + di, j + dj)) m = std::min(m, L.at(i + di, j + dj));
            U.at(i, j) = m;
        }
    return U;
}

// ---------------------------------------------------------------------------
// Exact Euclidean distance transform with nearest-feature indices
// (Felzenszwalb & Huttenlocher), in cell units.
// ---------------------------------------------------------------------------

static void dt1d(const std::vector<double>& f, std::vector<double>& d, std::vector<int>& arg)
{
    const int n = int(f.size());
    std::vector<int> v(n);
    std::vector<double> z(n + 1);
    int k = 0;
    v[0] = 0; z[0] = -INF; z[1] = INF;
    auto meet = [&](int q, int r) {
        return ((f[q] + double(q) * q) - (f[r] + double(r) * r)) / (2.0 * q - 2.0 * r);
    };
    for (int q = 1; q < n; ++q)
    {
        double s = meet(q, v[k]);
        while (s <= z[k]) { --k; s = meet(q, v[k]); }   // z[0] = -inf stops this at k = 0
        ++k; v[k] = q; z[k] = s; z[k + 1] = INF;
    }
    k = 0;
    d.assign(n, 0.0); arg.assign(n, 0);
    for (int q = 0; q < n; ++q)
    {
        while (z[k + 1] < q) ++k;
        d[q] = double(q - v[k]) * (q - v[k]) + f[v[k]];
        arg[q] = v[k];
    }
}

struct Nearest { Field dist; std::vector<int> ni, nj; };   // dist in cell units

static Nearest distanceTo(const std::vector<char>& feature, int nx, int ny)
{
    Field d1(nx, ny, 0.0);
    std::vector<int> ax(size_t(nx) * ny);
    std::vector<double> f, d; std::vector<int> arg;
    for (int j = 0; j < ny; ++j)
    {
        f.assign(nx, BIG);
        for (int i = 0; i < nx; ++i) if (feature[size_t(j) * nx + i]) f[i] = 0.0;
        dt1d(f, d, arg);
        for (int i = 0; i < nx; ++i) { d1.at(i, j) = d[i]; ax[size_t(j) * nx + i] = arg[i]; }
    }
    Nearest out{Field(nx, ny, 0.0), std::vector<int>(size_t(nx) * ny), std::vector<int>(size_t(nx) * ny)};
    for (int i = 0; i < nx; ++i)
    {
        f.resize(ny);
        for (int j = 0; j < ny; ++j) f[j] = d1.at(i, j);
        dt1d(f, d, arg);
        for (int j = 0; j < ny; ++j)
        {
            out.dist.at(i, j) = std::sqrt(d[j]);
            out.nj[size_t(j) * nx + i] = arg[j];
            out.ni[size_t(j) * nx + i] = ax[size_t(arg[j]) * nx + i];
        }
    }
    return out;
}

// ---------------------------------------------------------------------------
// Height field -> closed triangle mesh.
//
// Every occupied cell is a column from z = 0 to its height.  Flat areas are
// merged into rectangles and fanned from a centre point; walls are laddered
// between the breakpoints on each vertical grid line, so every edge is shared
// by exactly two triangles (no T-junctions), which slicers and mesh tools need.
// ---------------------------------------------------------------------------

struct V3 { double x, y, z; };

struct TriSink
{
    std::vector<std::array<V3, 3>> tris;
    void add(V3 a, V3 b, V3 c, V3 want)
    {
        const V3 u{b.x - a.x, b.y - a.y, b.z - a.z}, w{c.x - a.x, c.y - a.y, c.z - a.z};
        const V3 n{u.y * w.z - u.z * w.y, u.z * w.x - u.x * w.z, u.x * w.y - u.y * w.x};
        if (n.x * want.x + n.y * want.y + n.z * want.z < 0) std::swap(b, c);
        tris.push_back({a, b, c});
    }
};

// A cell pattern where two diagonally opposite cells are taller than the other
// two would make the solids touch along a line only — a non-manifold edge.
// Lowering the shorter of the tall pair removes it; lowering only ever removes
// material, so it cannot introduce a collision.
static void removeDiagonalContacts(Field& H)
{
    auto h = [&](int i, int j) { return H.in(i, j) ? H.at(i, j) : 0.0; };
    bool changed = true;
    while (changed)
    {
        changed = false;
        for (int j = 0; j <= H.ny; ++j)
            for (int i = 0; i <= H.nx; ++i)
            {
                const int ci[4] = {i - 1, i, i, i - 1}, cj[4] = {j - 1, j - 1, j, j};
                for (int pair = 0; pair < 2; ++pair)
                {
                    const int a = pair, c = pair + 2, b = (pair + 1) % 4, d = (pair + 3) % 4;
                    const double ha = h(ci[a], cj[a]), hc = h(ci[c], cj[c]);
                    const double lo = std::max(h(ci[b], cj[b]), h(ci[d], cj[d]));
                    if (std::min(ha, hc) > lo)
                    {
                        const int k = ha < hc ? a : c;
                        if (H.in(ci[k], cj[k])) { H.at(ci[k], cj[k]) = lo; changed = true; }
                    }
                }
            }
    }
}

static TriSink meshHeightField(const Field& H, const Frame& fr, double z_floor)
{
    TriSink out;
    auto h  = [&](int i, int j) { return H.in(i, j) ? H.at(i, j) : 0.0; };
    auto X  = [&](int i) { return fr.x0 + i * fr.cell; };
    auto Y  = [&](int j) { return fr.y0 + j * fr.cell; };
    auto Z  = [&](double hh) { return z_floor + hh; };

    auto nodeBreaks = [&](int i, int j) {
        std::vector<double> b{0.0, h(i - 1, j - 1), h(i, j - 1), h(i - 1, j), h(i, j)};
        std::sort(b.begin(), b.end());
        b.erase(std::unique(b.begin(), b.end()), b.end());
        return b;
    };

    // Flat faces: greedy rectangles, fanned from their centre through every
    // grid node on their perimeter.
    auto flat = [&](auto key, bool top) {
        std::vector<char> used(size_t(H.nx) * H.ny, 0);
        for (int j = 0; j < H.ny; ++j)
            for (int i = 0; i < H.nx; ++i)
            {
                if (used[size_t(j) * H.nx + i] || h(i, j) <= 0) continue;
                const double k0 = key(i, j);
                int i1 = i;
                while (i1 + 1 < H.nx && !used[size_t(j) * H.nx + i1 + 1] && h(i1 + 1, j) > 0
                       && key(i1 + 1, j) == k0) ++i1;
                int j1 = j;
                while (j1 + 1 < H.ny)
                {
                    bool ok = true;
                    for (int ii = i; ii <= i1 && ok; ++ii)
                        ok = !used[size_t(j1 + 1) * H.nx + ii] && h(ii, j1 + 1) > 0 && key(ii, j1 + 1) == k0;
                    if (!ok) break;
                    ++j1;
                }
                for (int jj = j; jj <= j1; ++jj)
                    for (int ii = i; ii <= i1; ++ii) used[size_t(jj) * H.nx + ii] = 1;

                const double z = top ? Z(k0) : Z(0.0);
                std::vector<V3> ring;
                for (int ii = i; ii <= i1 + 1; ++ii) ring.push_back({X(ii), Y(j), z});
                for (int jj = j + 1; jj <= j1 + 1; ++jj) ring.push_back({X(i1 + 1), Y(jj), z});
                for (int ii = i1; ii >= i; --ii) ring.push_back({X(ii), Y(j1 + 1), z});
                for (int jj = j1; jj > j; --jj) ring.push_back({X(i), Y(jj), z});
                const V3 c{0.5 * (X(i) + X(i1 + 1)), 0.5 * (Y(j) + Y(j1 + 1)), z};
                const V3 want{0, 0, top ? 1.0 : -1.0};
                for (size_t k = 0; k < ring.size(); ++k)
                    out.add(c, ring[k], ring[(k + 1) % ring.size()], want);
            }
    };
    flat([&](int i, int j) { return h(i, j); }, true);
    flat([&](int, int) { return 1.0; }, false);

    // Walls.  Between cells A (behind) and B (in front) across a grid edge
    // whose endpoints are nodes n0 and n1.
    auto wall = [&](double hA, double hB, int n0i, int n0j, int n1i, int n1j, V3 normalAtoB) {
        if (hA == hB) return;
        const double lo = std::min(hA, hB), hi = std::max(hA, hB);
        const V3 want = hA > hB ? normalAtoB : V3{-normalAtoB.x, -normalAtoB.y, -normalAtoB.z};
        auto pick = [&](int ni, int nj) {
            std::vector<double> r;
            for (double b : nodeBreaks(ni, nj)) if (b >= lo && b <= hi) r.push_back(b);
            return r;
        };
        const auto Lb = pick(n0i, n0j), Rb = pick(n1i, n1j);
        auto Lp = [&](size_t k) { return V3{X(n0i), Y(n0j), Z(Lb[k])}; };
        auto Rp = [&](size_t k) { return V3{X(n1i), Y(n1j), Z(Rb[k])}; };
        size_t a = 0, b = 0;
        while (a + 1 < Lb.size() || b + 1 < Rb.size())
        {
            if (b + 1 >= Rb.size() || (a + 1 < Lb.size() && Lb[a + 1] <= Rb[b + 1]))
            { out.add(Lp(a), Rp(b), Lp(a + 1), want); ++a; }
            else
            { out.add(Lp(a), Rp(b), Rp(b + 1), want); ++b; }
        }
    };
    for (int j = 0; j < H.ny; ++j)
        for (int i = 0; i <= H.nx; ++i)
            wall(h(i - 1, j), h(i, j), i, j, i, j + 1, V3{1, 0, 0});
    for (int j = 0; j <= H.ny; ++j)
        for (int i = 0; i < H.nx; ++i)
            wall(h(i, j - 1), h(i, j), i, j, i + 1, j, V3{0, 1, 0});
    return out;
}

static void writeBinaryStl(const TriSink& m, const std::string& path)
{
    std::ofstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("cannot write " + path);
    char header[80] = {0};
    std::strncpy(header, "arms-planner terrain jig", sizeof(header) - 1);
    f.write(header, 80);
    const uint32_t n = uint32_t(m.tris.size());
    f.write(reinterpret_cast<const char*>(&n), 4);
    for (const auto& t : m.tris)
    {
        const V3 u{t[1].x - t[0].x, t[1].y - t[0].y, t[1].z - t[0].z};
        const V3 w{t[2].x - t[0].x, t[2].y - t[0].y, t[2].z - t[0].z};
        V3 nn{u.y * w.z - u.z * w.y, u.z * w.x - u.x * w.z, u.x * w.y - u.y * w.x};
        const double len = std::sqrt(nn.x * nn.x + nn.y * nn.y + nn.z * nn.z);
        if (len > 0) { nn.x /= len; nn.y /= len; nn.z /= len; }
        float buf[12] = {float(nn.x), float(nn.y), float(nn.z)};
        for (int k = 0; k < 3; ++k)
        { buf[3 + 3 * k] = float(t[k].x); buf[4 + 3 * k] = float(t[k].y); buf[5 + 3 * k] = float(t[k].z); }
        f.write(reinterpret_cast<const char*>(buf), sizeof(buf));
        const uint16_t attr = 0;
        f.write(reinterpret_cast<const char*>(&attr), 2);
    }
}

// ---------------------------------------------------------------------------
// Layout helpers for the point-contact styles
// ---------------------------------------------------------------------------

struct P2 { double x, y; };

static double cross2(P2 o, P2 a, P2 b) { return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x); }

static std::vector<P2> convexHull(std::vector<P2> pts)
{
    std::sort(pts.begin(), pts.end(), [](P2 a, P2 b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
    if (pts.size() < 3) return pts;
    std::vector<P2> h(2 * pts.size());
    size_t k = 0;
    for (size_t i = 0; i < pts.size(); ++i)
    { while (k >= 2 && cross2(h[k - 2], h[k - 1], pts[i]) <= 0) --k; h[k++] = pts[i]; }
    for (size_t i = pts.size() - 1, t = k + 1; i-- > 0;)
    { while (k >= t && cross2(h[k - 2], h[k - 1], pts[i]) <= 0) --k; h[k++] = pts[i]; }
    h.resize(k - 1);
    return h;
}

// Signed distance from p to the nearest edge of triangle abc; positive inside.
static double triangleMargin(P2 a, P2 b, P2 c, P2 p)
{
    if (cross2(a, b, c) < 0) std::swap(b, c);
    auto edge = [&](P2 u, P2 v) {
        const double len = std::hypot(v.x - u.x, v.y - u.y);
        return len > 0 ? cross2(u, v, p) / len : -INF;
    };
    return std::min({edge(a, b), edge(b, c), edge(c, a)});
}

// Signed distance from p to the boundary of a convex polygon (as returned by
// convexHull, counter-clockwise); positive inside.
static double hullMargin(const std::vector<P2>& h, P2 p)
{
    if (h.size() < 3) return -INF;
    double m = INF;
    for (size_t k = 0; k < h.size(); ++k)
    {
        const P2 a = h[k], b = h[(k + 1) % h.size()];
        const double len = std::hypot(b.x - a.x, b.y - a.y);
        if (len > 0) m = std::min(m, cross2(a, b, p) / len);
    }
    return m;
}

template <typename T>
static std::vector<T> thin(const std::vector<T>& v, size_t max_n)
{
    if (v.size() <= max_n) return v;
    std::vector<T> out;
    for (size_t k = 0; k < max_n; ++k) out.push_back(v[k * v.size() / max_n]);
    return out;
}

struct V3d { double a, b, c; };
static V3d sub3(V3d p, V3d q) { return {p.a - q.a, p.b - q.b, p.c - q.c}; }
static V3d cross3(V3d p, V3d q) { return {p.b * q.c - p.c * q.b, p.c * q.a - p.a * q.c, p.a * q.b - p.b * q.a}; }
static double dot3(V3d p, V3d q) { return p.a * q.a + p.b * q.b + p.c * q.c; }

// Ferrari-Canny style quality of four planar contact wrenches: the distance
// from the origin to the nearest face of their convex hull (a tetrahedron), or
// 0 if the origin is not strictly inside — i.e. if they do not immobilise the
// part in x, y and yaw.
static double tetraQuality(const V3d w[4])
{
    double q = INF;
    for (int f = 0; f < 4; ++f)
    {
        const V3d a = w[(f + 1) % 4], b = w[(f + 2) % 4], c = w[(f + 3) % 4], d = w[f];
        V3d n = cross3(sub3(b, a), sub3(c, a));
        const double len = std::sqrt(dot3(n, n));
        if (len < 1e-12) return 0.0;
        // A flat tetrahedron has no inside, and its faces have no meaningful
        // orientation — four contacts that all push one way land here.
        const double height = dot3(n, sub3(d, a)) / len;
        if (std::abs(height) < 1e-3) return 0.0;
        if (height < 0) n = {-n.a, -n.b, -n.c};
        const double dist = -dot3(n, a) / len;   // origin's height above the face, toward d
        if (dist <= 0) return 0.0;
        q = std::min(q, dist);
    }
    return q;
}

}  // namespace

// ===========================================================================

double buildTerrainJig(const JigRequest& req, TerrainJigStyle style, const TerrainJigParams& p)
{
    const char* style_name[] = {"conformal nest", "rib nest", "kinematic", "tripod + fence",
                                "rib nest, sparse fence"};

    // The jig's outer edges lie on grid lines, and it is a push fit in its slot,
    // so the pitch is adjusted (from 0.2 to about 0.1995 mm) to put a grid line
    // exactly on each side of the footprint rather than up to a cell inside it.
    const double F    = req.bay_size + p.oversize_mm;   // push fit in the slot
    const int    nF   = std::max(1, int(std::lround(F / p.cell_mm)));
    const double cell = F / nF;

    // ---- the part, seated at its standoff above the tray surface ----
    const WorldMesh part_mesh = worldMesh(req.shape, 0.05);
    if (part_mesh.vertices.empty())
        throw std::runtime_error("terrain jig: could not tessellate " + req.name);
    // ShapeCentroid is a bounding-box centre, and OCCT's bounding box uses the
    // triangulation once a shape has one but the looser exact geometry before.
    // Everything downstream sees the meshed shape, so measure it after meshing,
    // or the part's reported height can be off by the difference (0.5 mm on a
    // curved underside).  It only places the part and centres the jig;
    // stability uses the true centre of mass.
    const gp_Pnt centroid = ShapeCentroid(req.shape);
    const gp_Pnt com3     = ShapeCenterOfMass(req.shape);

    double zmin = INF, zmax = -INF;
    for (const auto& v : part_mesh.vertices) { zmin = std::min(zmin, v[2]); zmax = std::max(zmax, v[2]); }

    const double z_floor = JIG_CENTER_Z - JIG_HEIGHT / 2.0;   // slot floor
    const double dz      = (z_floor + p.slot_depth_mm + p.standoff_mm) - zmin;
    const double part_lo = p.slot_depth_mm + p.standoff_mm;  // part's lowest point, above floor
    const double part_h  = zmax - zmin;
    const double engage  = std::clamp(p.engage_frac * part_h, p.engage_min_mm, p.engage_max_mm);

    // ---- grid: the slot footprint plus a margin for the clearance ----
    const int    pad = int(std::ceil(req.clearance_mm / cell)) + 2;   // margin cells round the footprint
    const int    n   = nF + 2 * pad;
    const Frame  fr{n, n, cell, centroid.X() - 0.5 * F - pad * cell, centroid.Y() - 0.5 * F - pad * cell};

    // Cells wholly inside the rounded-square footprint.
    std::vector<char> foot(size_t(n) * n, 0);
    {
        const double half = 0.5 * F, r = std::min(p.corner_r_mm, half);
        auto inside = [&](double x, double y) {
            const double ax = std::abs(x - centroid.X()), ay = std::abs(y - centroid.Y());
            if (ax > half + 1e-9 || ay > half + 1e-9) return false;
            const double qx = ax - (half - r), qy = ay - (half - r);
            return qx <= 0 || qy <= 0 || qx * qx + qy * qy <= r * r + 1e-9;
        };
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i)
            {
                const double xa = fr.x0 + i * cell, ya = fr.y0 + j * cell;
                foot[size_t(j) * n + i] = inside(xa, ya) && inside(xa + cell, ya)
                                       && inside(xa, ya + cell) && inside(xa + cell, ya + cell);
            }
    }

    // ---- what may not be occupied: below the part, and below finger slots ----
    Field Lpart(n, n, INF), Lkeep(n, n, INF);
    rasteriseLowerEnvelope(part_mesh, dz, z_floor, fr, Lpart);
    for (const auto& slot : req.finger_slots)
        rasteriseLowerEnvelope(worldMesh(slot, 0.05), dz, z_floor, fr, Lkeep);

    // Upart: how high material may rise because of the part alone — this is
    // what supports reach up to.  U adds the finger-slot keep-outs and is the
    // final limit on everything.
    const Field Upart = minFilter(Lpart, req.clearance_mm, cell);
    Field U = Upart;
    {
        const Field Uk = minFilter(Lkeep, req.clearance_mm, cell);
        for (size_t k = 0; k < U.v.size(); ++k) U.v[k] = std::min(U.v[k], Uk.v[k]);
    }

    std::vector<char> shadow(size_t(n) * n), keep(size_t(n) * n), not_foot(size_t(n) * n);
    for (size_t k = 0; k < shadow.size(); ++k)
    {
        shadow[k]   = Lpart.v[k] < INF;
        keep[k]     = Lkeep.v[k] < INF;
        not_foot[k] = !foot[k];
    }
    const Nearest toPart = distanceTo(shadow, n, n);    // distance to the part's shadow
    const Nearest toEdge = distanceTo(not_foot, n, n);  // distance to the footprint edge
    const double  c_eff  = req.clearance_mm + cell;     // where a locating face starts

    // Height of a locating feature (fence or post) at a cell: the part's local
    // bottom plus the engagement, with a lead-in chamfer on the side facing the
    // part.  Capped so a fence under a high overhang does not become a tower —
    // material under an overhang is handled by the supports instead.
    auto locateH = [&](int i, int j) {
        const size_t k = size_t(j) * n + i;
        const double Lnear = Lpart.at(toPart.ni[k], toPart.nj[k]);
        const double d     = toPart.dist.at(i, j) * cell;
        const double top   = std::min(Lnear + engage, part_lo + 1.5 * engage);
        return top - std::max(0.0, p.lead_in_mm - (d - c_eff));
    };

    Field H(n, n, 0.0);

    // ---- base ----
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i)
        {
            if (!foot[size_t(j) * n + i]) continue;
            // An open frame: the rim fills the slot's depth all round, and bars
            // on a square lattice span the inside.  Features that miss the
            // lattice are tied in below, once they are all placed.
            const double ox = std::abs(fr.cx(i) - centroid.X()), oy = std::abs(fr.cy(j) - centroid.Y());
            auto onBar = [&](double o) {
                const double t = std::fmod(o + 0.5 * p.bar_pitch_mm, p.bar_pitch_mm) - 0.5 * p.bar_pitch_mm;
                return std::abs(t) <= 0.5 * p.bar_mm;
            };
            if (toEdge.dist.at(i, j) * cell <= p.rim_mm) H.at(i, j) = p.slot_depth_mm;
            else if (onBar(ox) || onBar(oy))           H.at(i, j) = p.bar_h_mm;
        }

    auto raise = [&](int i, int j, double h) {
        if (H.in(i, j) && foot[size_t(j) * n + i]) H.at(i, j) = std::max(H.at(i, j), h);
    };

    // ---- support ----
    std::vector<P2> pads;
    bool distributed_support = style == TerrainJigStyle::ConformalNest || style == TerrainJigStyle::RibNest
                            || style == TerrainJigStyle::RibNestSparse;

    if (style == TerrainJigStyle::Kinematic || style == TerrainJigStyle::TripodFence)
    {
        // Three pads, placed to leave the centre of mass (and the pick point,
        // if known) as far inside their triangle as possible.  Candidates are
        // where a whole pad fits under the part and inside the footprint,
        // preferring the part's lowest regions so the pads stay short.
        // Narrow parts may not fit a full pad, so smaller ones are tried before
        // giving up on three-point support.
        double pad_r = p.pad_r_mm;
        int pr = int(std::ceil(pad_r / cell));
        auto fits = [&](int i, int j, double max_u) {
            for (int dj = -pr; dj <= pr; ++dj)
                for (int di = -pr; di <= pr; ++di)
                {
                    if (std::hypot(di, dj) * cell > pad_r) continue;
                    const int a = i + di, b = j + dj;
                    if (!H.in(a, b) || !foot[size_t(b) * n + a] || !shadow[size_t(b) * n + a]
                        || keep[size_t(b) * n + a] || U.at(a, b) > max_u) return false;
                }
            return true;
        };
        const int stride = std::max(1, int(std::round(1.0 / cell)));
        const P2 com{com3.X(), com3.Y()};
        const P2 press{req.press_x, req.press_y};
        double best = -INF, best_r = p.pad_r_mm;
        std::array<P2, 3> best_tri{};
        // Try the part's lowest regions first (short pads), then anywhere under
        // it; full-size pads first, then smaller ones for narrow parts.
        bool done = false;
        for (double r_try : {p.pad_r_mm, 0.7 * p.pad_r_mm, 0.5 * p.pad_r_mm})
            for (double max_u : {part_lo + 3.0, INF})
            {
                if (done) break;
                pad_r = r_try;
                pr = int(std::ceil(pad_r / cell));
                std::vector<P2> cand;
                for (int j = 0; j < n; j += stride)
                    for (int i = 0; i < n; i += stride)
                        if (fits(i, j, max_u)) cand.push_back({fr.cx(i), fr.cy(j)});
                if (cand.size() < 3) continue;
                // Hull corners alone are not enough: for a rectangle every corner
                // triangle has the centre on its diagonal.  Mix in interior points.
                auto pts = thin(convexHull(cand), 32);
                for (const P2& q : thin(cand, 72)) pts.push_back(q);
                double best_here = -INF;
                std::array<P2, 3> tri_here{};
                for (size_t a = 0; a < pts.size(); ++a)
                    for (size_t b = a + 1; b < pts.size(); ++b)
                        for (size_t c = b + 1; c < pts.size(); ++c)
                        {
                            double m = triangleMargin(pts[a], pts[b], pts[c], com);
                            if (req.has_press_point)
                                m = std::min(m, triangleMargin(pts[a], pts[b], pts[c], press));
                            if (m > best_here) { best_here = m; tri_here = {pts[a], pts[b], pts[c]}; }
                        }
                if (best_here > best) { best = best_here; best_tri = tri_here; best_r = pad_r; }
                done = best > 1.0;
            }
        pad_r = best_r;
        pr    = int(std::ceil(pad_r / cell));

        if (best > 1.0)
        {
            pads.assign(best_tri.begin(), best_tri.end());
            RCLCPP_INFO(logger(), "  %s: 3 support pads (radius %.1f mm), centre of mass %.1f mm inside "
                        "their triangle%s", req.name.c_str(), pad_r, best,
                        req.has_press_point ? " (pick point included)" : "");
        }
        else
        {
            RCLCPP_WARN(logger(), "  %s: no three-pad support holds the centre of mass stably "
                        "(best margin %.2f mm) — using distributed ribs instead", req.name.c_str(), best);
            distributed_support = true;
        }
        for (const P2& q : pads)
        {
            const int ci = int((q.x - fr.x0) / cell), cj = int((q.y - fr.y0) / cell);
            for (int dj = -pr; dj <= pr; ++dj)
                for (int di = -pr; di <= pr; ++di)
                    if (std::hypot(di, dj) * cell <= pad_r) raise(ci + di, cj + dj, INF);
        }
    }

    if (distributed_support)
    {
        // Support only the lowest part of the underside that the part needs to
        // stand stably — not every overhang, which would raise thin towers up to
        // high features.  The reach above the lowest point grows until the
        // supported area surrounds the centre of mass.
        const P2 com{com3.X(), com3.Y()};
        auto margin_at = [&](double reach) {
            std::vector<P2> pts;
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                {
                    const size_t k = size_t(j) * n + i;
                    if (foot[k] && shadow[k] && !keep[k] && Upart.at(i, j) <= part_lo + reach)
                        pts.push_back({fr.cx(i), fr.cy(j)});
                }
            return hullMargin(convexHull(pts), com);
        };
        const double reaches[] = {3.0, 6.0, 10.0, 15.0, 25.0, INF};
        const double m_all  = margin_at(INF);
        const double target = m_all > 0 ? std::min(3.0, 0.8 * m_all) : m_all - 1e-9;
        if (m_all <= 0)
            RCLCPP_WARN(logger(), "  %s: its centre of mass is %.1f mm outside anything the jig can "
                        "support inside the slot — the part overhangs its slot and may tip",
                        req.name.c_str(), -m_all);
        double reach = INF;
        for (double r : reaches)
            if (margin_at(r) >= target) { reach = r; break; }
        if (reach < INF)
            RCLCPP_INFO(logger(), "  %s: supporting the underside up to %.0f mm above its lowest point",
                        req.name.c_str(), reach);

        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i)
            {
                // Under the part (or within clearance of it) and low enough to support.
                const bool near_part = Upart.at(i, j) < INF && Upart.at(i, j) <= part_lo + reach;
                if (style == TerrainJigStyle::ConformalNest)
                {
                    if (near_part) raise(i, j, INF);
                    continue;
                }
                auto onRib = [&](double v, double c0) {
                    const double t = std::fmod(std::abs(v - c0) + 0.5 * p.rib_pitch_mm, p.rib_pitch_mm)
                                     - 0.5 * p.rib_pitch_mm;
                    return std::abs(t) <= 0.5 * p.rib_mm;
                };
                // Ribs only where they carry the part; the floor already ties
                // the fence to the rim.
                if (near_part && (onRib(fr.cx(i), centroid.X()) || onRib(fr.cy(j), centroid.Y())))
                    raise(i, j, INF);
            }
    }

    // ---- lateral location ----
    auto lateralCell = [&](int i, int j) {   // free of the part's sweep and of finger slots
        const size_t k = size_t(j) * n + i;
        return U.at(i, j) == INF && !keep[k] && foot[k];
    };

    if (style == TerrainJigStyle::ConformalNest)
    {
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i)
                if (lateralCell(i, j) && toPart.dist.at(i, j) * cell <= c_eff + p.wall_band_mm)
                    raise(i, j, locateH(i, j));
    }

    bool use_fence = style == TerrainJigStyle::RibNest || style == TerrainJigStyle::TripodFence
                  || style == TerrainJigStyle::RibNestSparse;

    if (style == TerrainJigStyle::Kinematic)
    {
        // Four posts touching the part's outline, chosen to immobilise it in x,
        // y and yaw as firmly as possible (planar form closure needs four
        // frictionless contacts — Reuleaux; scored with the Ferrari-Canny
        // largest-inscribed-ball metric in normalised wrench space).
        const int    pr     = int(std::ceil(p.post_r_mm / cell));
        const double ring_d = c_eff + p.post_r_mm;
        struct Cand { P2 c, contact, nrm; };
        std::vector<Cand> cand;
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i)
            {
                const double d = toPart.dist.at(i, j) * cell;
                if (d < ring_d || d >= ring_d + cell) continue;
                bool ok = true;
                for (int dj = -pr; dj <= pr && ok; ++dj)
                    for (int di = -pr; di <= pr && ok; ++di)
                        if (std::hypot(di, dj) * cell <= p.post_r_mm)
                            ok = H.in(i + di, j + dj) && lateralCell(i + di, j + dj);
                if (!ok) continue;
                const size_t k = size_t(j) * n + i;
                // A post beside an overhang is capped below it and never
                // touches the part, so keep only posts that rise above the
                // part's underside just inside the contact.  "Just inside"
                // (1.5 mm), not at the outline itself: a chamfered or rounded
                // edge is highest right at the outline, yet a post still
                // catches the slope.
                {
                    const int ci = toPart.ni[k], cj = toPart.nj[k];
                    const int rr = int(std::ceil(1.5 / cell));
                    double l_in = INF;
                    for (int dj = -rr; dj <= rr; ++dj)
                        for (int di = -rr; di <= rr; ++di)
                            if (std::hypot(di, dj) * cell <= 1.5 && Lpart.in(ci + di, cj + dj))
                                l_in = std::min(l_in, Lpart.at(ci + di, cj + dj));
                    if (locateH(i, j) < l_in + 0.5) continue;
                }
                const P2 c{fr.cx(i), fr.cy(j)};
                const P2 q{fr.cx(toPart.ni[k]), fr.cy(toPart.nj[k])};
                const double len = std::hypot(q.x - c.x, q.y - c.y);
                if (len <= 0) continue;
                cand.push_back({c, q, {(q.x - c.x) / len, (q.y - c.y) / len}});
            }
        // Spread the candidates out, then cap their number for the search.
        std::vector<Cand> spread;
        for (const auto& c : cand)
        {
            bool far = true;
            for (const auto& s : spread)
                if (std::hypot(c.c.x - s.c.x, c.c.y - s.c.y) < 1.0) { far = false; break; }
            if (far) spread.push_back(c);
        }
        spread = thin(spread, 64);

        double rho = 0.0; int ns = 0;
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i)
                if (shadow[size_t(j) * n + i])
                { rho += std::pow(fr.cx(i) - com3.X(), 2) + std::pow(fr.cy(j) - com3.Y(), 2); ++ns; }
        rho = ns ? std::max(1.0, std::sqrt(rho / ns)) : 1.0;

        std::vector<V3d> w;
        for (const auto& c : spread)
        {
            const double rx = c.contact.x - com3.X(), ry = c.contact.y - com3.Y();
            w.push_back({c.nrm.x, c.nrm.y, (rx * c.nrm.y - ry * c.nrm.x) / rho});
        }

        // Score every set of four, keeping the best few.
        struct Scored { double q; std::array<size_t, 4> idx; };
        std::vector<Scored> top;
        const size_t keep_n = 256;
        const size_t m = w.size();
        for (size_t a = 0; a < m; ++a)
            for (size_t b = a + 1; b < m; ++b)
                for (size_t c = b + 1; c < m; ++c)
                    for (size_t d = c + 1; d < m; ++d)
                    {
                        const V3d tw[4] = {w[a], w[b], w[c], w[d]};
                        const double q = tetraQuality(tw);
                        if (q <= 0.02) continue;
                        if (top.size() < keep_n || q > top.back().q)
                        {
                            // Insert in order; the list stays short.
                            Scored sc{q, {a, b, c, d}};
                            auto at = std::upper_bound(top.begin(), top.end(), sc,
                                [](const Scored& x, const Scored& y) { return x.q > y.q; });
                            top.insert(at, sc);
                            if (top.size() > keep_n) top.pop_back();
                        }
                    }

        // The contact model sees only the slope at each contact, not the
        // curvature, so it can approve posts that a gear's teeth simply slide
        // past.  Check the best sets directly: nudge the part 1 mm each way and
        // turn it 5 degrees each way, and require every move to hit a post.
        auto postCells = [&](const std::vector<size_t>& idx) {
            std::vector<std::array<double, 3>> cells;   // x, y, height
            for (size_t id : idx)
            {
                const P2 c = spread[id].c;
                const int ci = int((c.x - fr.x0) / cell), cj = int((c.y - fr.y0) / cell);
                for (int dj = -pr; dj <= pr; ++dj)
                    for (int di = -pr; di <= pr; ++di)
                        if (std::hypot(di, dj) * cell <= p.post_r_mm && H.in(ci + di, cj + dj)
                            && lateralCell(ci + di, cj + dj))
                            cells.push_back({fr.cx(ci + di), fr.cy(cj + dj), locateH(ci + di, cj + dj)});
            }
            return cells;
        };
        // A move counts as blocked only if several post cells end up inside the
        // part: a single cell is a graze along a tooth tip or corner, which the
        // grid can report either way.
        auto blocked = [&](const std::vector<std::array<double, 3>>& cells, double dx, double dy, double rot) {
            const double cr = std::cos(-rot), sr = std::sin(-rot);
            int hits = 0;
            for (const auto& c : cells)
            {
                // Where this post cell sits in the part's own (unmoved) frame.
                const double x = c[0] - dx - com3.X(), y = c[1] - dy - com3.Y();
                const double px = com3.X() + cr * x - sr * y, py = com3.Y() + sr * x + cr * y;
                const int i = int(std::floor((px - fr.x0) / cell)), j = int(std::floor((py - fr.y0) / cell));
                if (Lpart.in(i, j) && c[2] > Lpart.at(i, j) + 0.05 && ++hits >= 4) return true;
            }
            return false;
        };
        auto holds = [&](const std::vector<size_t>& idx, bool check_turn) {
            const auto cells = postCells(idx);
            for (int k = 0; k < 8; ++k)
                if (!blocked(cells, std::cos(k * M_PI / 4), std::sin(k * M_PI / 4), 0.0)) return false;
            if (check_turn)
                for (double a : {5.0, -5.0})
                    if (!blocked(cells, 0.0, 0.0, a * M_PI / 180.0)) return false;
            return true;
        };

        double best = 0.0;
        std::vector<size_t> chosen;
        for (const auto& t : top)
        {
            std::vector<size_t> idx(t.idx.begin(), t.idx.end());
            if (holds(idx, true)) { chosen = idx; best = t.q; break; }
        }
        if (!chosen.empty())
        {
            RCLCPP_INFO(logger(), "  %s: 4 locating posts, form-closure quality %.3f (checked by "
                        "moving the part)", req.name.c_str(), best);
        }
        else
        {
            // Typically a part that is round in plan, such as a gear whose teeth
            // slide past any post too large to enter the gaps, or one with no
            // room for posts on some side.  A fence follows the outline closely
            // enough to hold it.
            RCLCPP_WARN(logger(), "  %s: no set of four posts holds the part against sliding and "
                        "turning — using a fence instead", req.name.c_str());
            use_fence = true;
        }
        for (size_t idx : chosen)
        {
            const P2 c = spread[idx].c;
            const int ci = int((c.x - fr.x0) / cell), cj = int((c.y - fr.y0) / cell);
            for (int dj = -pr; dj <= pr; ++dj)
                for (int di = -pr; di <= pr; ++di)
                    if (std::hypot(di, dj) * cell <= p.post_r_mm && H.in(ci + di, cj + dj)
                        && lateralCell(ci + di, cj + dj))
                        raise(ci + di, cj + dj, locateH(ci + di, cj + dj));
        }
    }

    if (use_fence)
    {
        auto inFence = [&](int i, int j) {
            return lateralCell(i, j) && toPart.dist.at(i, j) * cell <= c_eff + p.fence_mm;
        };
        std::function<bool(int, int)> keepFence = [](int, int) { return true; };

        const double coverage = std::clamp(req.fence_coverage, 0.05, 1.0);
        std::vector<char> hole;
        std::vector<double> along;   // distance along the fence, mm
        if (style == TerrainJigStyle::RibNestSparse && coverage < 1.0)
        {
            // Holes in the part (regions enclosed by it) keep their whole
            // fence: there it is a locating pin, and a pin cut into a crescent
            // no longer locates.  Holes are the free cells that cannot be
            // reached from the edge of the grid without crossing the part.
            hole.assign(size_t(n) * n, 1);
            std::vector<std::pair<int, int>> stack;
            auto visit = [&](int i, int j) {
                const size_t k = size_t(j) * n + i;
                if (!H.in(i, j) || shadow[k] || !hole[k]) return;
                hole[k] = 0;
                stack.push_back({i, j});
            };
            for (int t = 0; t < n; ++t) { visit(t, 0); visit(t, n - 1); visit(0, t); visit(n - 1, t); }
            while (!stack.empty())
            {
                auto [i, j] = stack.back(); stack.pop_back();
                visit(i + 1, j); visit(i - 1, j); visit(i, j + 1); visit(i, j - 1);
            }

            // Measure distance along the fence itself, through the band of
            // fence cells, outward from one starting cell per separate piece of
            // fence.  Straight-line distance would undercount a zig-zag outline
            // such as gear teeth.  The fence is then kept where that distance
            // falls in the first `coverage` of each pitch, so segments are
            // coverage x pitch long, measured along the fence.
            along.assign(size_t(n) * n, INF);
            using QE = std::pair<double, int>;
            for (int j0 = 0; j0 < n; ++j0)
                for (int i0 = 0; i0 < n; ++i0)
                {
                    const size_t k0 = size_t(j0) * n + i0;
                    if (!inFence(i0, j0) || hole[k0] || along[k0] < INF) continue;
                    std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
                    along[k0] = 0.0;
                    pq.push({0.0, int(k0)});
                    while (!pq.empty())
                    {
                        auto [d, k] = pq.top(); pq.pop();
                        if (d > along[k]) continue;
                        const int i = k % n, j = k / n;
                        for (int dj = -1; dj <= 1; ++dj)
                            for (int di = -1; di <= 1; ++di)
                            {
                                const int a = i + di, b = j + dj;
                                if ((di == 0 && dj == 0) || !H.in(a, b) || !inFence(a, b)) continue;
                                const size_t kb = size_t(b) * n + a;
                                if (hole[kb]) continue;
                                const double nd = d + cell * std::hypot(di, dj);
                                if (nd < along[kb]) { along[kb] = nd; pq.push({nd, int(kb)}); }
                            }
                    }
                }

            keepFence = [&, coverage](int i, int j) {
                const size_t k = size_t(j) * n + i;
                if (hole[k]) return true;
                return std::fmod(along[k], p.fence_pitch_mm) < coverage * p.fence_pitch_mm;
            };
            size_t band = 0, kept = 0;
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                    if (inFence(i, j) && !hole[size_t(j) * n + i]) { ++band; kept += keepFence(i, j); }
            RCLCPP_INFO(logger(), "  %s: sparse fence, %.0f%% of it kept (asked for %.0f%%) in %.1f mm segments",
                        req.name.c_str(), band ? 100.0 * kept / band : 0.0, 100.0 * coverage,
                        coverage * p.fence_pitch_mm);
        }

        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i)
                if (inFence(i, j) && keepFence(i, j))
                    raise(i, j, locateH(i, j));
    }

    // ---- one piece: tie every loose feature to the frame ----
    // A pad, post or pin that misses the lattice would print as a separate
    // piece.  Join each such island to the nearest part of the jig that is
    // connected to the rim, with a bar along the straight line between them.
    {
        auto occupied = [&](int i, int j) { return foot[size_t(j) * n + i] && H.at(i, j) > 0; };
        for (int round = 0; round < 64; ++round)
        {
            // Label the pieces (4-connected, the way the mesh joins cells).
            std::vector<int> label(size_t(n) * n, -1);
            int pieces = 0, main_piece = -1;
            for (int j0 = 0; j0 < n; ++j0)
                for (int i0 = 0; i0 < n; ++i0)
                {
                    if (!occupied(i0, j0) || label[size_t(j0) * n + i0] >= 0) continue;
                    std::vector<std::pair<int, int>> stack{{i0, j0}};
                    label[size_t(j0) * n + i0] = pieces;
                    bool has_rim = false;
                    while (!stack.empty())
                    {
                        auto [i, j] = stack.back(); stack.pop_back();
                        has_rim |= toEdge.dist.at(i, j) * cell <= p.rim_mm;
                        const int di[4] = {1, -1, 0, 0}, dj[4] = {0, 0, 1, -1};
                        for (int k = 0; k < 4; ++k)
                        {
                            const int a = i + di[k], b = j + dj[k];
                            if (H.in(a, b) && occupied(a, b) && label[size_t(b) * n + a] < 0)
                            { label[size_t(b) * n + a] = pieces; stack.push_back({a, b}); }
                        }
                    }
                    if (has_rim && main_piece < 0) main_piece = pieces;
                    ++pieces;
                }
            if (pieces <= 1 || main_piece < 0) break;

            std::vector<char> main_mask(size_t(n) * n, 0);
            for (size_t k = 0; k < label.size(); ++k) main_mask[k] = label[k] == main_piece;
            const Nearest toMain = distanceTo(main_mask, n, n);

            // The island closest to the frame, and its closest cell.
            double best_d = INF; int bi = -1, bj = -1;
            for (int j = 0; j < n; ++j)
                for (int i = 0; i < n; ++i)
                {
                    const int l = label[size_t(j) * n + i];
                    if (l >= 0 && l != main_piece && toMain.dist.at(i, j) < best_d)
                    { best_d = toMain.dist.at(i, j); bi = i; bj = j; }
                }
            if (bi < 0) break;
            const int ti = toMain.ni[size_t(bj) * n + bi], tj = toMain.nj[size_t(bj) * n + bi];
            const int steps = int(std::ceil(std::hypot(ti - bi, tj - bj))) + 1;
            const int hw = int(std::ceil(0.5 * p.bar_mm / cell));
            for (int s = 0; s <= steps; ++s)
            {
                const double t = double(s) / steps;
                const int ci = int(std::lround(bi + t * (ti - bi))), cj = int(std::lround(bj + t * (tj - bj)));
                for (int dj = -hw; dj <= hw; ++dj)
                    for (int di = -hw; di <= hw; ++di)
                        if (std::hypot(di, dj) * cell <= 0.5 * p.bar_mm + 1e-9)
                            raise(ci + di, cj + dj, std::min(p.bar_h_mm, U.at(ci + di, cj + dj)));
            }
        }
    }

    // ---- never above the part, never outside the slot ----
    for (int j = 0; j < n; ++j)
        for (int i = 0; i < n; ++i)
        {
            double& h = H.at(i, j);
            if (!foot[size_t(j) * n + i]) { h = 0.0; continue; }
            h = std::min(h, U.at(i, j));
        }

    // The removal notch at one corner, matching the existing jigs.
    {
        const P2 corner{centroid.X() - 0.5 * F, centroid.Y() - 0.5 * F};
        for (int j = 0; j < n; ++j)
            for (int i = 0; i < n; ++i)
                if (std::hypot(fr.cx(i) - corner.x, fr.cy(j) - corner.y) <= 3.0)
                    H.at(i, j) = std::min(H.at(i, j), p.slot_depth_mm - 2.0);
    }

    for (double& h : H.v)
        h = h > 0 ? std::floor(h / p.height_step_mm + 1e-9) * p.height_step_mm : 0.0;
    removeDiagonalContacts(H);

    // ---- write ----
    const TriSink mesh = meshHeightField(H, fr, z_floor);
    std::ostringstream path;
    path << req.output_dir << "jig_" << req.name << "_size_" << req.bay_size
         << "_index_" << req.bay_index << ".stl";
    writeBinaryStl(mesh, path.str());

    double volume = 0.0;
    for (double h : H.v) volume += h * cell * cell;
    RCLCPP_INFO(logger(), "  %s: %s jig, %.0f mm3 of material, %zu triangles -> %s",
                req.name.c_str(), style_name[int(style)], volume, mesh.tris.size(), path.str().c_str());

    return centroid.Z() + dz;
}
