// SOFA in the browser: a small C API around one scene, called from JavaScript.
//  - sim_load(xml): build the scene, add the mouse spring, init
//  - sim_step(): one time step
//  - sim_positions()/sim_tris(): surface mesh of the deformable body
//  - sim_pull(i,x,y,z)/sim_release(): drag node i towards a point
#include <sofa/core/ObjectFactory.h>
#include <sofa/core/behavior/BaseMechanicalState.h>
#include <sofa/core/topology/BaseMeshTopology.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/Simulation.h>
#include <sofa/simulation/common/SceneLoaderXML.h>
#include <sofa/simulation/common/init.h>
#include <sofa/simulation/graph/init.h>
#include <sofa/component/solidmechanics/spring/RestShapeSpringsForceField.h>
#include <sofa/defaulttype/VecTypes.h>
#include <emscripten/emscripten.h>
#include <algorithm>
#include <array>
#include <functional>
#include <cstdio>
#include <map>
#include <sstream>
#include <string>
#include <vector>

void registerAllComponents(sofa::core::ObjectFactory*); // registry.cpp (generated)

using sofa::core::objectmodel::BaseObjectDescription;
using sofa::core::topology::BaseMeshTopology;
using Spring = sofa::component::solidmechanics::spring::RestShapeSpringsForceField<sofa::defaulttype::Vec3Types>;

namespace
{
// recomputeIndices() is protected in SOFA; reach it through a member pointer.
struct SpringAccess : Spring { using Spring::recomputeIndices; };

sofa::simulation::Node::SPtr g_root;
sofa::core::behavior::BaseMechanicalState* g_state = nullptr;
sofa::core::objectmodel::BaseObject* g_mouse = nullptr;
Spring* g_spring = nullptr;
std::vector<float> g_pos;
std::vector<int> g_tris;
sofa::core::behavior::BaseMechanicalState* g_visualState = nullptr;   // null: no visual model
std::vector<float> g_visualPos;
std::vector<int> g_visualTris;
double g_stiffness = 0;

// Boundary faces of the volume mesh: faces that belong to exactly one element.
void buildSurface(BaseMeshTopology* topo)
{
    std::map<std::vector<int>, std::vector<int>> faces; // sorted key -> ordered face, erased when seen twice
    auto add = [&](std::vector<int> f) {
        auto key = f;
        std::sort(key.begin(), key.end());
        if (auto it = faces.find(key); it != faces.end()) faces.erase(it);
        else faces.emplace(std::move(key), std::move(f));
    };
    for (const auto& t : topo->getTetrahedra())
    {
        add({(int)t[0], (int)t[2], (int)t[1]});
        add({(int)t[0], (int)t[1], (int)t[3]});
        add({(int)t[1], (int)t[2], (int)t[3]});
        add({(int)t[0], (int)t[3], (int)t[2]});
    }
    for (const auto& h : topo->getHexahedra())
    {
        static const int q[6][4] = {{0,3,2,1},{4,5,6,7},{0,1,5,4},{1,2,6,5},{2,3,7,6},{3,0,4,7}};
        for (const auto& f : q) add({(int)h[f[0]], (int)h[f[1]], (int)h[f[2]], (int)h[f[3]]});
    }
    g_tris.clear();
    for (const auto& [key, f] : faces)
    {
        g_tris.insert(g_tris.end(), {f[0], f[1], f[2]});
        if (f.size() == 4) g_tris.insert(g_tris.end(), {f[0], f[2], f[3]});
    }
}
} // namespace

static void initOnce()
{
    static bool once = false;
    if (once) return;
    sofa::simulation::common::init();
    sofa::simulation::graph::init();
    registerAllComponents(sofa::core::ObjectFactory::getInstance());
    once = true;
}

extern "C" {

EMSCRIPTEN_KEEPALIVE int sim_load(const char* xml, double pullStiffness)
{
    initOnce();
    g_root = sofa::simulation::SceneLoaderXML::loadFromMemory("scene.scn", xml);
    if (!g_root) { std::printf("sim_load: scene did not load\n"); return 1; }

    // The deformable body: the first volume mesh in the scene.
    BaseMeshTopology* body = nullptr;
    for (auto* t : g_root->getTreeObjects<BaseMeshTopology>())
        if (t->getNbTetrahedra() + t->getNbHexahedra() > 0) { body = t; break; }
    if (!body) { std::printf("sim_load: no tetrahedra or hexahedra in the scene\n"); return 2; }
    auto* bodyNode = dynamic_cast<sofa::simulation::Node*>(body->getContext());
    g_state = bodyNode->getMechanicalState();
    if (!g_state) { std::printf("sim_load: body has no mechanical state\n"); return 3; }

    // Mouse: one free point, and a spring from one body node to it (stiffness 0 until a drag starts).
    auto* factory = sofa::core::ObjectFactory::getInstance();
    auto mouseNode = g_root->createChild("mouse");
    BaseObjectDescription md("m", "MechanicalObject");
    md.setAttribute("template", "Vec3");
    md.setAttribute("position", "0 0 0");
    g_mouse = factory->createObject(mouseNode.get(), &md).get();

    BaseObjectDescription sd("mousePull", "RestShapeSpringsForceField");
    sd.setAttribute("template", "Vec3");
    sd.setAttribute("points", "0");
    sd.setAttribute("external_points", "0");
    sd.setAttribute("external_rest_shape", "@/mouse/m");
    sd.setAttribute("stiffness", "0");
    g_spring = dynamic_cast<Spring*>(factory->createObject(bodyNode, &sd).get());
    if (!g_mouse || !g_spring) { std::printf("sim_load: could not create the mouse spring\n"); return 4; }
    g_stiffness = pullStiffness;

    sofa::simulation::node::initRoot(g_root.get());
    buildSurface(body);
    g_pos.assign(3 * g_state->getSize(), 0.f);

    // Visual model: the first node below the body that holds a surface mesh
    // (triangles or quads, no volume elements) with its own points and a
    // mapping onto the body. This is the role OglModel plays in desktop SOFA.
    g_visualState = nullptr;
    g_visualTris.clear();
    std::function<sofa::simulation::Node*(sofa::simulation::Node*)> findVisual = [&](sofa::simulation::Node* parent) -> sofa::simulation::Node*
    {
        for (const auto& child : parent->child)
        {
            auto* topo = child->getMeshTopology();
            const bool mapped = child->mechanicalMapping.get() != nullptr || !child->mapping.empty();
            if (topo && mapped && child->getMechanicalState()
                && topo->getNbTriangles() + topo->getNbQuads() > 0 && topo->getNbTetrahedra() + topo->getNbHexahedra() == 0)
                return child.get();
            if (auto* found = findVisual(child.get())) return found;
        }
        return nullptr;
    };
    if (auto* visu = findVisual(bodyNode))
    {
        auto* topo = visu->getMeshTopology();
        g_visualState = visu->getMechanicalState();
        for (const auto& t : topo->getTriangles())
            g_visualTris.insert(g_visualTris.end(), {(int)t[0], (int)t[1], (int)t[2]});
        for (const auto& q : topo->getQuads())
            g_visualTris.insert(g_visualTris.end(), {(int)q[0], (int)q[1], (int)q[2], (int)q[0], (int)q[2], (int)q[3]});
        g_visualPos.assign(3 * g_visualState->getSize(), 0.f);
    }
    return 0;
}

// Whether a component class exists in this build (the page uses it to tell the
// user which components of a scene are not available).
EMSCRIPTEN_KEEPALIVE int sim_has_component(const char* className)
{
    initOnce();
    return sofa::core::ObjectFactory::getInstance()->hasCreator(className) ? 1 : 0;
}

EMSCRIPTEN_KEEPALIVE void sim_step()
{
    sofa::simulation::node::animate(g_root.get(), g_root->getDt());
}

// Back to the initial state, as runSofa's reset does: positions, velocities and time.
// Values edited in data fields are kept.
EMSCRIPTEN_KEEPALIVE void sim_reset()
{
    g_spring->d_stiffness.setValue({(SReal)0});
    sofa::simulation::node::reset(g_root.get());
}

EMSCRIPTEN_KEEPALIVE double sim_time() { return g_root->getTime(); }

EMSCRIPTEN_KEEPALIVE int sim_num_points() { return (int)g_state->getSize(); }
EMSCRIPTEN_KEEPALIVE int sim_num_tris() { return (int)g_tris.size() / 3; }
EMSCRIPTEN_KEEPALIVE int* sim_tris() { return g_tris.data(); }

// Visual model (0 points when the scene has none).
EMSCRIPTEN_KEEPALIVE int sim_visual_num_points() { return g_visualState ? (int)g_visualState->getSize() : 0; }
EMSCRIPTEN_KEEPALIVE int sim_visual_num_tris() { return (int)g_visualTris.size() / 3; }
EMSCRIPTEN_KEEPALIVE int* sim_visual_tris() { return g_visualTris.data(); }
EMSCRIPTEN_KEEPALIVE float* sim_visual_positions()
{
    const auto n = g_visualState ? g_visualState->getSize() : 0;
    for (sofa::Size i = 0; i < n; ++i)
    {
        g_visualPos[3 * i] = (float)g_visualState->getPX(i);
        g_visualPos[3 * i + 1] = (float)g_visualState->getPY(i);
        g_visualPos[3 * i + 2] = (float)g_visualState->getPZ(i);
    }
    return g_visualPos.data();
}

EMSCRIPTEN_KEEPALIVE float* sim_positions()
{
    const auto n = g_state->getSize();
    for (sofa::Size i = 0; i < n; ++i)
    {
        g_pos[3 * i] = (float)g_state->getPX(i);
        g_pos[3 * i + 1] = (float)g_state->getPY(i);
        g_pos[3 * i + 2] = (float)g_state->getPZ(i);
    }
    return g_pos.data();
}

EMSCRIPTEN_KEEPALIVE void sim_pull(int index, double x, double y, double z)
{
    char buf[96];
    std::snprintf(buf, sizeof buf, "%.9g %.9g %.9g", x, y, z);
    g_mouse->findData("position")->read(buf);
    if (g_spring->d_points.getValue().size() != 1 || (int)g_spring->d_points.getValue()[0] != index)
    {
        g_spring->d_points.setValue({(sofa::Index)index});
        (g_spring->*(&SpringAccess::recomputeIndices))();
    }
    g_spring->d_stiffness.setValue({(SReal)g_stiffness});
}

// For inspect.cpp (scene graph panel).
sofa::simulation::Node* simRoot() { return g_root.get(); }

// Cables, for drawing: line segments from each CableConstraint's pull point through its attach points.
// Returns the number of segments; sim_cables() gives 6 floats per segment.
static std::vector<float> g_cables;
EMSCRIPTEN_KEEPALIVE int sim_update_cables()
{
    g_cables.clear();
    for (auto* obj : g_root->getTreeObjects<sofa::core::objectmodel::BaseObject>())
    {
        if (obj->getClassName() != "CableConstraint") continue;
        auto* state = obj->getContext()->getMechanicalState();
        auto* pull = obj->findData("pullPoint");
        auto* indices = obj->findData("indices");
        if (!state || !pull || !indices) continue;
        float prev[3];
        if (std::sscanf(pull->getValueString().c_str(), "%f %f %f", &prev[0], &prev[1], &prev[2]) != 3) continue;
        std::istringstream in(indices->getValueString());
        for (int i; in >> i;)
        {
            if (i < 0 || (sofa::Size)i >= state->getSize()) continue;
            const float p[3] = {(float)state->getPX(i), (float)state->getPY(i), (float)state->getPZ(i)};
            g_cables.insert(g_cables.end(), {prev[0], prev[1], prev[2], p[0], p[1], p[2]});
            std::copy(p, p + 3, prev);
        }
    }
    return (int)g_cables.size() / 6;
}
EMSCRIPTEN_KEEPALIVE float* sim_cables() { return g_cables.data(); }

// Set one data field of one component, e.g. ("finger/cable/aCableActuator", "value", "10").
EMSCRIPTEN_KEEPALIVE int sim_set_data(const char* path, const char* data, const char* value)
{
    sofa::core::objectmodel::BaseObject* obj = nullptr;
    g_root->findLinkDest(obj, std::string("@/") + path, nullptr);
    if (!obj) { std::printf("sim_set_data: no object at %s\n", path); return 1; }
    auto* d = obj->findData(data);
    if (!d) { std::printf("sim_set_data: %s has no data %s\n", path, data); return 2; }
    return d->read(value) ? 0 : 3;
}

// Read one data field as text ("" if it does not exist).
EMSCRIPTEN_KEEPALIVE const char* sim_get_data(const char* path, const char* data)
{
    static std::string out;
    out.clear();
    sofa::core::objectmodel::BaseObject* obj = nullptr;
    g_root->findLinkDest(obj, std::string("@/") + path, nullptr);
    if (auto* d = obj ? obj->findData(data) : nullptr) out = d->getValueString();
    return out.c_str();
}

EMSCRIPTEN_KEEPALIVE void sim_release()
{
    g_spring->d_stiffness.setValue({(SReal)0});
}

} // extern "C"
