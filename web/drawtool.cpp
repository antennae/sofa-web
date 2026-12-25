// SOFA components draw themselves (springs, collision shapes, frames, forces,
// ...) through the DrawTool interface, switched on and off by the scene's
// VisualStyle display flags. Desktop SOFA implements that interface with
// OpenGL. This one records what is drawn, as points, line segments, triangles
// and spheres, for the page to draw with three.js.
#include <sofa/component/visual/VisualStyle.h>
#include <sofa/core/visual/VisualParams.h>
#include <sofa/helper/visual/DrawTool.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/Simulation.h>
#include <emscripten/emscripten.h>
#include <array>
#include <algorithm>
#include <cmath>
#include <vector>

extern "C" sofa::simulation::Node* simRoot(); // sim.cpp

namespace
{
using sofa::type::RGBAColor;
using Vec3 = sofa::type::Vec3;

class RecordingDrawTool : public sofa::helper::visual::DrawTool
{
public:
    // What was drawn in the current frame. Floats per item:
    std::vector<float> points;    // x y z  r g b a            (7 per point)
    std::vector<float> lines;     // x y z  r g b a            (7 per end point, 2 end points per segment)
    std::vector<float> triangles; // x y z  nx ny nz  r g b a  (10 per corner, 3 corners per triangle)
    std::vector<float> spheres;   // x y z  radius  r g b a    (8 per sphere)

    void reset() { points.clear(); lines.clear(); triangles.clear(); spheres.clear(); m_matrix = identity(); m_stack.clear(); m_wireframe = false; }

    void init() override {}

    // --- points -------------------------------------------------------------
    void drawPoint(const Vec3& p, const RGBAColor& c) override { point(p, c); }
    void drawPoint(const Vec3& p, const Vec3&, const RGBAColor& c) override { point(p, c); }
    void drawPoints(const std::vector<Vec3>& ps, float, const RGBAColor& c) override { for (const auto& p : ps) point(p, c); }
    void drawPoints(const std::vector<Vec3>& ps, float, const std::vector<RGBAColor>& cs) override
    {
        for (std::size_t i = 0; i < ps.size(); ++i) point(ps[i], colorAt(cs, i));
    }

    // --- lines --------------------------------------------------------------
    void drawLine(const Vec3& a, const Vec3& b, const RGBAColor& c) override { line(a, b, c, c); }
    void drawInfiniteLine(const Vec3& p, const Vec3& d, const RGBAColor& c, const bool&) override { line(p - d * 1e3, p + d * 1e3, c, c); }
    void drawInfiniteLine(const Vec3& p, const Vec3& d, const float&, const RGBAColor& c, const bool&) override { line(p - d * 1e3, p + d * 1e3, c, c); }
    void drawLines(const std::vector<Vec3>& ps, float, const RGBAColor& c) override
    {
        for (std::size_t i = 0; i + 1 < ps.size(); i += 2) line(ps[i], ps[i + 1], c, c);
    }
    void drawLines(const std::vector<Vec3>& ps, float, const std::vector<RGBAColor>& cs) override
    {
        for (std::size_t i = 0; i + 1 < ps.size(); i += 2) line(ps[i], ps[i + 1], colorAt(cs, i / 2), colorAt(cs, i / 2));
    }
    void drawLines(const std::vector<Vec3>& ps, const std::vector<Vec2i>& index, float, const RGBAColor& c) override
    {
        for (const auto& e : index) line(ps[e[0]], ps[e[1]], c, c);
    }
    void drawLineStrip(const std::vector<Vec3>& ps, float, const RGBAColor& c) override
    {
        for (std::size_t i = 0; i + 1 < ps.size(); ++i) line(ps[i], ps[i + 1], c, c);
    }
    void drawLineStrip(const std::vector<Vec3>& ps, float, const std::vector<RGBAColor>& cs) override
    {
        for (std::size_t i = 0; i + 1 < ps.size(); ++i) line(ps[i], ps[i + 1], colorAt(cs, i), colorAt(cs, i + 1));
    }
    void drawLineLoop(const std::vector<Vec3>& ps, float, const RGBAColor& c) override
    {
        for (std::size_t i = 0; i < ps.size(); ++i) line(ps[i], ps[(i + 1) % ps.size()], c, c);
    }
    void drawCross(const Vec3& p, float length, const RGBAColor& c) override
    {
        for (int k = 0; k < 3; ++k) { Vec3 d; d[k] = length; line(p - d, p + d, c, c); }
    }
    void drawBoundingBox(const Vec3& lo, const Vec3& hi, float) override
    {
        const RGBAColor c = RGBAColor::white();
        const auto corner = [&](int i) { return Vec3((i & 1) ? hi[0] : lo[0], (i & 2) ? hi[1] : lo[1], (i & 4) ? hi[2] : lo[2]); };
        static const int edges[12][2] = {{0,1},{2,3},{4,5},{6,7},{0,2},{1,3},{4,6},{5,7},{0,4},{1,5},{2,6},{3,7}};
        for (const auto& e : edges) line(corner(e[0]), corner(e[1]), c, c);
    }
    // A frame is its three axes: x red, y green, z blue.
    void drawFrame(const Vec3& position, const Quaternion& orientation, const Vec3f& size) override
    {
        static const RGBAColor axis[3] = {RGBAColor::red(), RGBAColor::green(), RGBAColor::blue()};
        for (int k = 0; k < 3; ++k) { Vec3 d; d[k] = size[k]; line(position, position + orientation.rotate(d), axis[k], axis[k]); }
    }
    void drawFrame(const Vec3& position, const Quaternion& orientation, const Vec3f& size, const RGBAColor& c) override
    {
        for (int k = 0; k < 3; ++k) { Vec3 d; d[k] = size[k]; line(position, position + orientation.rotate(d), c, c); }
    }
    // Arrows, cylinders, cones and capsules are drawn as their axis.
    void drawCone(const Vec3& a, const Vec3& b, float, float, const RGBAColor& c, int) override { line(a, b, c, c); }
    void drawCylinder(const Vec3& a, const Vec3& b, float, const RGBAColor& c, int) override { line(a, b, c, c); }
    void drawCapsule(const Vec3& a, const Vec3& b, float, const RGBAColor& c, int) override { line(a, b, c, c); }
    void drawArrow(const Vec3& a, const Vec3& b, float, const RGBAColor& c, int) override { arrow(a, b, c); }
    void drawArrow(const Vec3& a, const Vec3& b, float, float, const RGBAColor& c, int) override { arrow(a, b, c); }
    void drawArrow(const Vec3& a, const Vec3& b, float, float, float, const RGBAColor& c, int) override { arrow(a, b, c); }

    // --- triangles ----------------------------------------------------------
    void drawTriangles(const std::vector<Vec3>& ps, const RGBAColor& c) override
    {
        for (std::size_t i = 0; i + 2 < ps.size(); i += 3) triangle(ps[i], ps[i + 1], ps[i + 2], c, c, c);
    }
    void drawTriangles(const std::vector<Vec3>& ps, const Vec3&, const RGBAColor& c) override { drawTriangles(ps, c); }
    void drawTriangles(const std::vector<Vec3>& ps, const std::vector<Vec3i>& index, const std::vector<Vec3>&, const RGBAColor& c) override
    {
        for (const auto& t : index) triangle(ps[t[0]], ps[t[1]], ps[t[2]], c, c, c);
    }
    void drawTriangles(const std::vector<Vec3>& ps, const std::vector<Vec3i>& index, const std::vector<Vec3>&, const std::vector<RGBAColor>& cs) override
    {
        for (const auto& t : index) triangle(ps[t[0]], ps[t[1]], ps[t[2]], colorAt(cs, t[0]), colorAt(cs, t[1]), colorAt(cs, t[2]));
    }
    void drawTriangles(const std::vector<Vec3>& ps, const std::vector<RGBAColor>& cs) override
    {
        // one colour per triangle, or one per corner
        const bool perCorner = cs.size() >= ps.size();
        for (std::size_t i = 0; i + 2 < ps.size(); i += 3)
            triangle(ps[i], ps[i + 1], ps[i + 2], colorAt(cs, perCorner ? i : i / 3), colorAt(cs, perCorner ? i + 1 : i / 3), colorAt(cs, perCorner ? i + 2 : i / 3));
    }
    void drawTriangles(const std::vector<Vec3>& ps, const std::vector<Vec3>&, const std::vector<RGBAColor>& cs) override { drawTriangles(ps, cs); }
    void drawTriangleStrip(const std::vector<Vec3>& ps, const std::vector<Vec3>&, const RGBAColor& c) override
    {
        for (std::size_t i = 0; i + 2 < ps.size(); ++i) triangle(ps[i], ps[i + 1], ps[i + 2], c, c, c);
    }
    void drawTriangleFan(const std::vector<Vec3>& ps, const std::vector<Vec3>&, const RGBAColor& c) override
    {
        for (std::size_t i = 1; i + 1 < ps.size(); ++i) triangle(ps[0], ps[i], ps[i + 1], c, c, c);
    }
    void drawTriangle(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3&) override { triangle(a, b, c, m_material, m_material, m_material); }
    void drawTriangle(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3&, const RGBAColor& col) override { triangle(a, b, c, col, col, col); }
    void drawTriangle(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3&, const RGBAColor& c1, const RGBAColor& c2, const RGBAColor& c3) override { triangle(a, b, c, c1, c2, c3); }
    void drawTriangle(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3&, const Vec3&, const Vec3&, const RGBAColor& c1, const RGBAColor& c2, const RGBAColor& c3) override { triangle(a, b, c, c1, c2, c3); }
    void drawQuad(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, const Vec3&) override { quad(a, b, c, d, m_material); }
    void drawQuad(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, const Vec3&, const RGBAColor& col) override { quad(a, b, c, d, col); }
    void drawQuad(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, const Vec3&, const RGBAColor& c1, const RGBAColor&, const RGBAColor&, const RGBAColor&) override { quad(a, b, c, d, c1); }
    void drawQuad(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, const Vec3&, const Vec3&, const Vec3&, const Vec3&, const RGBAColor& c1, const RGBAColor&, const RGBAColor&, const RGBAColor&) override { quad(a, b, c, d, c1); }
    void drawQuads(const std::vector<Vec3>& ps, const RGBAColor& c) override
    {
        for (std::size_t i = 0; i + 3 < ps.size(); i += 4) quad(ps[i], ps[i + 1], ps[i + 2], ps[i + 3], c);
    }
    void drawQuads(const std::vector<Vec3>& ps, const std::vector<RGBAColor>& cs) override
    {
        for (std::size_t i = 0; i + 3 < ps.size(); i += 4) quad(ps[i], ps[i + 1], ps[i + 2], ps[i + 3], colorAt(cs, i));
    }
    void drawTetrahedron(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, const RGBAColor& col) override
    {
        triangle(a, c, b, col, col, col); triangle(a, b, d, col, col, col); triangle(b, c, d, col, col, col); triangle(a, d, c, col, col, col);
    }
    void drawScaledTetrahedron(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, const RGBAColor& col, const float s) override
    {
        const Vec3 m = (a + b + c + d) / 4;
        drawTetrahedron(m + (a - m) * s, m + (b - m) * s, m + (c - m) * s, m + (d - m) * s, col);
    }
    void drawTetrahedra(const std::vector<Vec3>& ps, const RGBAColor& c) override
    {
        for (std::size_t i = 0; i + 3 < ps.size(); i += 4) drawTetrahedron(ps[i], ps[i + 1], ps[i + 2], ps[i + 3], c);
    }
    void drawScaledTetrahedra(const std::vector<Vec3>& ps, const RGBAColor& c, const float s) override
    {
        for (std::size_t i = 0; i + 3 < ps.size(); i += 4) drawScaledTetrahedron(ps[i], ps[i + 1], ps[i + 2], ps[i + 3], c, s);
    }
    void drawHexahedron(const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3, const Vec3& p4, const Vec3& p5, const Vec3& p6, const Vec3& p7, const RGBAColor& c) override
    {
        quad(p0, p3, p2, p1, c); quad(p4, p5, p6, p7, c); quad(p0, p1, p5, p4, c); quad(p1, p2, p6, p5, c); quad(p2, p3, p7, p6, c); quad(p3, p0, p4, p7, c);
    }
    void drawHexahedra(const std::vector<Vec3>& ps, const RGBAColor& c) override
    {
        for (std::size_t i = 0; i + 7 < ps.size(); i += 8) drawHexahedron(ps[i], ps[i + 1], ps[i + 2], ps[i + 3], ps[i + 4], ps[i + 5], ps[i + 6], ps[i + 7], c);
    }
    void drawScaledHexahedra(const std::vector<Vec3>& ps, const RGBAColor& c, const float s) override
    {
        for (std::size_t i = 0; i + 7 < ps.size(); i += 8)
        {
            Vec3 m; for (int k = 0; k < 8; ++k) m += ps[i + k]; m /= 8;
            Vec3 q[8]; for (int k = 0; k < 8; ++k) q[k] = m + (ps[i + k] - m) * s;
            drawHexahedron(q[0], q[1], q[2], q[3], q[4], q[5], q[6], q[7], c);
        }
    }

    // --- spheres ------------------------------------------------------------
    void drawSpheres(const std::vector<Vec3>& ps, const std::vector<float>& radius, const RGBAColor& c) override
    {
        for (std::size_t i = 0; i < ps.size(); ++i) sphere(ps[i], i < radius.size() ? radius[i] : (radius.empty() ? 1.f : radius.back()), c);
    }
    void drawSpheres(const std::vector<Vec3>& ps, float radius, const RGBAColor& c) override { for (const auto& p : ps) sphere(p, radius, c); }
    void drawFakeSpheres(const std::vector<Vec3>& ps, const std::vector<float>& radius, const RGBAColor& c) override { drawSpheres(ps, radius, c); }
    void drawFakeSpheres(const std::vector<Vec3>& ps, float radius, const RGBAColor& c) override { drawSpheres(ps, radius, c); }
    void drawSphere(const Vec3& p, float radius) override { sphere(p, radius, m_material); }
    void drawSphere(const Vec3& p, float radius, const RGBAColor& c) override { sphere(p, radius, c); }
    void drawEllipsoid(const Vec3& p, const Vec3& radii) override { sphere(p, (float)std::max({radii[0], radii[1], radii[2]}), m_material); }

    // --- not drawn: shapes placed with the transform stack only, and text ----
    void drawDisk(float, double, double, int, const RGBAColor&) override {}
    void drawCircle(float, float, int, const RGBAColor&) override {}
    void drawCube(const float&, const RGBAColor&, const int&) override {}
    void drawPlus(const float&, const RGBAColor&, const int&) override {}
    void draw3DText(const Vec3&, float, const RGBAColor&, const char*) override {}
    void draw3DText_Indices(const std::vector<Vec3>&, float, const RGBAColor&) override {}
    void writeOverlayText(int, int, unsigned, const RGBAColor&, const char*) override {}
    void readPixels(int, int, int, int, float*, float*) override {}

    // --- transform stack ----------------------------------------------------
    void pushMatrix() override { m_stack.push_back(m_matrix); }
    void popMatrix() override { if (!m_stack.empty()) { m_matrix = m_stack.back(); m_stack.pop_back(); } }
    void multMatrix(float* m) override   // column-major, as OpenGL
    {
        Matrix r{};
        for (int col = 0; col < 4; ++col) for (int row = 0; row < 4; ++row)
            for (int k = 0; k < 4; ++k) r[col * 4 + row] += m_matrix[k * 4 + row] * m[col * 4 + k];
        m_matrix = r;
    }
    void scale(float s) override { float m[16] = {s,0,0,0, 0,s,0,0, 0,0,s,0, 0,0,0,1}; multMatrix(m); }
    void translate(float x, float y, float z) override { float m[16] = {1,0,0,0, 0,1,0,0, 0,0,1,0, x,y,z,1}; multMatrix(m); }

    // --- state --------------------------------------------------------------
    void setMaterial(const RGBAColor& c) override { m_material = c; }
    void resetMaterial(const RGBAColor&) override {}
    void resetMaterial() override {}
    void setPolygonMode(int, bool wireframe) override { m_wireframe = wireframe; }
    void setLightingEnabled(bool) override {}
    void enableBlending() override {}
    void disableBlending() override {}
    void enableLighting() override {}
    void disableLighting() override {}
    void enableDepthTest() override {}
    void disableDepthTest() override {}
    void saveLastState() override { m_saved.push_back(m_wireframe); }
    void restoreLastState() override { if (!m_saved.empty()) { m_wireframe = m_saved.back(); m_saved.pop_back(); } }
    void enablePolygonOffset(float, float) override {}
    void disablePolygonOffset() override {}

private:
    using Matrix = std::array<float, 16>;
    static Matrix identity() { return {1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1}; }
    Matrix m_matrix = identity();
    std::vector<Matrix> m_stack;
    std::vector<bool> m_saved;
    RGBAColor m_material = RGBAColor::white();
    bool m_wireframe = false;

    static const RGBAColor& colorAt(const std::vector<RGBAColor>& cs, std::size_t i)
    {
        static const RGBAColor white = RGBAColor::white();
        return cs.empty() ? white : cs[std::min(i, cs.size() - 1)];
    }
    std::array<float, 3> world(const Vec3& p) const
    {
        const float x = (float)p[0], y = (float)p[1], z = (float)p[2];
        return {m_matrix[0] * x + m_matrix[4] * y + m_matrix[8] * z + m_matrix[12],
                m_matrix[1] * x + m_matrix[5] * y + m_matrix[9] * z + m_matrix[13],
                m_matrix[2] * x + m_matrix[6] * y + m_matrix[10] * z + m_matrix[14]};
    }
    static void put(std::vector<float>& out, const std::array<float, 3>& p) { out.insert(out.end(), p.begin(), p.end()); }
    static void put(std::vector<float>& out, const RGBAColor& c) { out.insert(out.end(), {c.r(), c.g(), c.b(), c.a()}); }

    void point(const Vec3& p, const RGBAColor& c) { put(points, world(p)); put(points, c); }
    void line(const Vec3& a, const Vec3& b, const RGBAColor& ca, const RGBAColor& cb)
    {
        put(lines, world(a)); put(lines, ca); put(lines, world(b)); put(lines, cb);
    }
    void arrow(const Vec3& a, const Vec3& b, const RGBAColor& c)
    {
        line(a, b, c, c);
        // a small head: two strokes back from the tip
        const Vec3 d = b - a;
        const double len = d.norm();
        if (len < 1e-12) return;
        Vec3 side = sofa::type::cross(d, std::abs(d[0]) < 0.9 * len ? Vec3(1, 0, 0) : Vec3(0, 1, 0));
        side *= 0.08 * len / side.norm();
        line(b, b - d * 0.2 + side, c, c); line(b, b - d * 0.2 - side, c, c);
    }
    void triangle(const Vec3& a, const Vec3& b, const Vec3& c, const RGBAColor& ca, const RGBAColor& cb, const RGBAColor& cc)
    {
        if (m_wireframe) { line(a, b, ca, cb); line(b, c, cb, cc); line(c, a, cc, ca); return; }
        const auto pa = world(a), pb = world(b), pc = world(c);
        const float ux = pb[0] - pa[0], uy = pb[1] - pa[1], uz = pb[2] - pa[2], vx = pc[0] - pa[0], vy = pc[1] - pa[1], vz = pc[2] - pa[2];
        std::array<float, 3> n = {uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx};
        const float l = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        if (l > 0) { n[0] /= l; n[1] /= l; n[2] /= l; }
        put(triangles, pa); put(triangles, n); put(triangles, ca);
        put(triangles, pb); put(triangles, n); put(triangles, cb);
        put(triangles, pc); put(triangles, n); put(triangles, cc);
    }
    void quad(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d, const RGBAColor& col)
    {
        if (m_wireframe) { line(a, b, col, col); line(b, c, col, col); line(c, d, col, col); line(d, a, col, col); return; }
        triangle(a, b, c, col, col, col); triangle(a, c, d, col, col, col);
    }
    void sphere(const Vec3& p, float radius, const RGBAColor& c)
    {
        put(spheres, world(p)); spheres.push_back(radius); put(spheres, c);
    }
};

RecordingDrawTool g_tool;

// Display flags, as in runSofa's Display Flags window: they are those of the
// VisualStyle in the root node when the scene has one, and otherwise a set of
// flags the draw pass starts with.
using sofa::core::visual::DisplayFlags;
using sofa::core::visual::tristate;
DisplayFlags g_baseFlags;

sofa::component::visual::VisualStyle* rootStyle()
{
    for (const auto& obj : simRoot()->object)
        if (auto* style = dynamic_cast<sofa::component::visual::VisualStyle*>(obj.get())) return style;
    return nullptr;
}

struct Flag { tristate (DisplayFlags::*get)() const; DisplayFlags& (DisplayFlags::*set)(tristate); bool byDefault; };
const Flag g_flagTable[] = {
    {&DisplayFlags::getShowVisualModels, &DisplayFlags::setShowVisualModels, true},
    {&DisplayFlags::getShowBehaviorModels, &DisplayFlags::setShowBehaviorModels, false},
    {&DisplayFlags::getShowForceFields, &DisplayFlags::setShowForceFields, false},
    {&DisplayFlags::getShowInteractionForceFields, &DisplayFlags::setShowInteractionForceFields, false},
    {&DisplayFlags::getShowCollisionModels, &DisplayFlags::setShowCollisionModels, false},
    {&DisplayFlags::getShowBoundingCollisionModels, &DisplayFlags::setShowBoundingCollisionModels, false},
    {&DisplayFlags::getShowDetectionOutputs, &DisplayFlags::setShowDetectionOutputs, false},
    {&DisplayFlags::getShowMappings, &DisplayFlags::setShowMappings, false},
    {&DisplayFlags::getShowMechanicalMappings, &DisplayFlags::setShowMechanicalMappings, false},
    {&DisplayFlags::getShowWireFrame, &DisplayFlags::setShowWireFrame, false},
    {&DisplayFlags::getShowNormals, &DisplayFlags::setShowNormals, false},
};
} // namespace

extern "C" {

// The flags as a bit mask, in the order of g_flagTable (bit 0: visual models).
EMSCRIPTEN_KEEPALIVE int sim_display_flags()
{
    auto* style = rootStyle();
    const DisplayFlags& flags = style ? style->d_displayFlags.getValue() : g_baseFlags;
    int mask = 0, bit = 0;
    for (const auto& f : g_flagTable)
    {
        const tristate state = (flags.*f.get)();
        if (state == tristate::true_value || (state == tristate::neutral_value && f.byDefault)) mask |= 1 << bit;
        ++bit;
    }
    return mask;
}

EMSCRIPTEN_KEEPALIVE void sim_set_display_flag(int index, int on)
{
    if (index < 0 || index >= (int)(sizeof g_flagTable / sizeof g_flagTable[0])) return;
    auto* style = rootStyle();
    DisplayFlags flags = style ? style->d_displayFlags.getValue() : g_baseFlags;
    (flags.*g_flagTable[index].set)(tristate(on != 0));
    if (style) style->d_displayFlags.setValue(flags); else g_baseFlags = flags;
}

// Run SOFA's draw pass over the scene and record what the components draw.
EMSCRIPTEN_KEEPALIVE void sim_draw()
{
    g_tool.reset();
    auto* vparams = sofa::core::visual::visualparams::defaultInstance();
    vparams->drawTool() = &g_tool;
    vparams->displayFlags() = g_baseFlags;
    sofa::simulation::node::draw(vparams, simRoot());
}

EMSCRIPTEN_KEEPALIVE int sim_draw_num_points() { return (int)g_tool.points.size() / 7; }
EMSCRIPTEN_KEEPALIVE float* sim_draw_points() { return g_tool.points.data(); }
EMSCRIPTEN_KEEPALIVE int sim_draw_num_lines() { return (int)g_tool.lines.size() / 14; }
EMSCRIPTEN_KEEPALIVE float* sim_draw_lines() { return g_tool.lines.data(); }
EMSCRIPTEN_KEEPALIVE int sim_draw_num_triangles() { return (int)g_tool.triangles.size() / 30; }
EMSCRIPTEN_KEEPALIVE float* sim_draw_triangles() { return g_tool.triangles.data(); }
EMSCRIPTEN_KEEPALIVE int sim_draw_num_spheres() { return (int)g_tool.spheres.size() / 8; }
EMSCRIPTEN_KEEPALIVE float* sim_draw_spheres() { return g_tool.spheres.data(); }

} // extern "C"
