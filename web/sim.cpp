// SOFA in the browser: a small C API around one scene, called from JavaScript.
//  - sim_load(xml): build the scene, add the mouse spring, init
//  - sim_step(): one time step
//  - sim_drawable_*(): the surfaces to draw (visual models, body boundaries, obstacles)
//  - sim_body_*(), sim_pull(b,i,x,y,z)/sim_release(): grab node i of body b
#include <sofa/core/ObjectFactory.h>
#include <sofa/core/behavior/BaseMechanicalState.h>
#include <sofa/core/topology/BaseMeshTopology.h>
#include <sofa/helper/ComponentChange.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/Simulation.h>
#include <sofa/simulation/common/SceneLoaderXML.h>
#include <sofa/simulation/common/init.h>
#include <sofa/simulation/task/MainTaskSchedulerFactory.h>
#include <sofa/simulation/task/TaskScheduler.h>
#include <sofa/component/init.h>
#include <sofa/simulation/graph/init.h>
#include <sofa/component/solidmechanics/spring/RestShapeSpringsForceField.h>
#include <sofa/defaulttype/VecTypes.h>
#include <emscripten/emscripten.h>
#include <algorithm>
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

using State = sofa::core::behavior::BaseMechanicalState;

// A deformable body that can be grabbed: a volume mesh with its own Vec3 points.
struct Body
{
    sofa::simulation::Node* node;
    State* state;
    Spring* spring;             // mouse spring, stiffness 0 unless this body is being dragged
    std::vector<float> pos;
};
// A surface the page draws as a solid: a visual model, or the boundary of a
// body that has no visual model. (Collision shapes, springs and the like are
// drawn by the components themselves, see drawtool.cpp.)
struct Drawable
{
    State* state;
    std::vector<int> tris;
    std::vector<float> pos;
    float color[4];
    bool hasColor;
};

sofa::simulation::Node::SPtr g_root;
sofa::core::objectmodel::BaseComponent* g_mouse = nullptr;
std::vector<Body> g_bodies;
std::vector<Drawable> g_drawables;
double g_stiffness = 0;

bool isVec3(State* s) { return s && s->getTemplateName().rfind("Vec3", 0) == 0; }
bool isVolume(BaseMeshTopology* t) { return t && t->getNbTetrahedra() + t->getNbHexahedra() > 0; }
bool isSurface(BaseMeshTopology* t) { return t && !isVolume(t) && t->getNbTriangles() + t->getNbQuads() > 0; }
bool isMapped(sofa::simulation::Node* n) { return n->mechanicalMapping.get() != nullptr || !n->mapping.empty(); }
// The page marks the points of a converted OglModel with this tag.
bool isVisual(State* s) { return s->hasTag(sofa::core::objectmodel::Tag("webVisual")); }

// Boundary faces of a volume mesh: faces that belong to exactly one element.
std::vector<int> boundaryOf(BaseMeshTopology* topo)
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
    std::vector<int> tris;
    for (const auto& [key, f] : faces)
    {
        tris.insert(tris.end(), {f[0], f[1], f[2]});
        if (f.size() == 4) tris.insert(tris.end(), {f[0], f[2], f[3]});
    }
    return tris;
}

std::vector<int> surfaceOf(BaseMeshTopology* topo)
{
    std::vector<int> tris;
    for (const auto& t : topo->getTriangles()) tris.insert(tris.end(), {(int)t[0], (int)t[1], (int)t[2]});
    for (const auto& q : topo->getQuads()) tris.insert(tris.end(), {(int)q[0], (int)q[1], (int)q[2], (int)q[0], (int)q[2], (int)q[3]});
    return tris;
}

void addDrawable(State* state, std::vector<int> tris)
{
    Drawable d{state, std::move(tris), std::vector<float>(3 * state->getSize(), 0.f), {0, 0, 0, 0}, false};
    // colour of the OglModel this came from, which the page stores in showColor
    if (auto* color = state->findData("showColor"); color && color->isSet() && isVisual(state))
        d.hasColor = std::sscanf(color->getValueString().c_str(), "%f %f %f %f", &d.color[0], &d.color[1], &d.color[2], &d.color[3]) == 4;
    g_drawables.push_back(std::move(d));
}

// The mesh of a node: its own, or failing that the nearest one above it.
BaseMeshTopology* meshFor(sofa::simulation::Node* node)
{
    for (sofa::core::objectmodel::BaseNode* n = node; n; n = n->getFirstParent())
        if (auto* t = static_cast<sofa::simulation::Node*>(n)->meshTopology.get()) return t;
    return nullptr;
}

bool hasVisualBelow(sofa::simulation::Node* node)
{
    for (const auto& child : node->child)
    {
        auto* s = child->getMechanicalState();
        auto* t = meshFor(child.get());
        if ((isVec3(s) && s->getContext() == child.get() && isVisual(s) && (isSurface(t) || isVolume(t))) || hasVisualBelow(child.get())) return true;
    }
    return false;
}

// Walk the initialised scene and collect what can be grabbed and what is drawn.
void collect(sofa::simulation::Node* node)
{
    auto* state = node->getMechanicalState();
    auto* topo = meshFor(node);
    // only points that belong to this node (a node without its own points reports its parent's)
    if (isVec3(state) && state->getContext() == node && node->getName() != "mouse")
    {
        if (isVisual(state))
        {
            // a visual model without a mesh of its own shows the mesh it lives in
            if (isSurface(topo)) addDrawable(state, surfaceOf(topo));
            else if (isVolume(topo)) addDrawable(state, boundaryOf(topo));
        }
        else if (isVolume(topo) && topo->getContext() == node && !isMapped(node))
        {
            g_bodies.push_back({node, state, nullptr, std::vector<float>(3 * state->getSize(), 0.f)});
            if (!hasVisualBelow(node)) addDrawable(state, boundaryOf(topo));
        }
    }
    for (const auto& child : node->child) collect(child.get());
}

float* readPositions(State* state, std::vector<float>& out)
{
    const auto n = std::min<sofa::Size>(state->getSize(), out.size() / 3);
    for (sofa::Size i = 0; i < n; ++i)
    {
        out[3 * i] = (float)state->getPX(i);
        out[3 * i + 1] = (float)state->getPY(i);
        out[3 * i + 2] = (float)state->getPZ(i);
    }
    return out.data();
}
} // namespace

static void initOnce()
{
    static bool once = false;
    if (once) return;
    sofa::simulation::common::init();
    sofa::simulation::graph::init();
    registerAllComponents(sofa::core::ObjectFactory::getInstance());
    // The modules' own start-up code does more than register components (the
    // direct solvers register their ordering methods there, for one). It also
    // tries to find each module as a plugin file, which fails harmlessly here.
    sofa::component::init();
    // One thread: this build has no worker threads, but components that use
    // the task scheduler still need it to exist.
    sofa::simulation::MainTaskSchedulerFactory::createInRegistry()->init(1);
    once = true;
}

extern "C" {

// Step rules stand in for the small Python controllers of desktop scenes, which the page cannot
// run. Before each time step:  to = scale * from + add  (scalar data fields).
struct StepRule { sofa::core::objectmodel::BaseData* to; sofa::core::objectmodel::BaseData* from; double scale, add; };
static std::vector<StepRule> g_rules;

// A scalar field at full precision (its text form keeps only 6 digits).
static double scalarOf(sofa::core::objectmodel::BaseData* d)
{
    if (auto* v = dynamic_cast<sofa::Data<double>*>(d)) return v->getValue();
    if (auto* v = dynamic_cast<sofa::Data<float>*>(d)) return v->getValue();
    if (auto* v = dynamic_cast<sofa::Data<sofa::type::vector<double>>*>(d)) return v->getValue().empty() ? 0.0 : v->getValue()[0];
    return std::strtod(d->getValueString().c_str(), nullptr);
}

// The component at a scene path such as "finger/cable/aCableActuator", or null.
static sofa::core::objectmodel::BaseComponent* findObject(const char* path)
{
    sofa::core::objectmodel::BaseComponent* obj = nullptr;
    g_root->findLinkDest(obj, std::string("@/") + path, nullptr);
    return obj;
}
static sofa::core::objectmodel::BaseData* findData(const char* path, const char* data)
{
    auto* obj = findObject(path);
    return obj ? obj->findData(data) : nullptr;
}

// 0 on success; 1: SOFA could not build the scene.
EMSCRIPTEN_KEEPALIVE int sim_load(const char* xml, double pullStiffness)
{
    initOnce();
    g_bodies.clear();
    g_drawables.clear();
    g_rules.clear();
    g_root = sofa::simulation::SceneLoaderXML::loadFromMemory("scene.scn", xml);
    if (!g_root) { std::printf("sim_load: scene did not load\n"); return 1; }

    // Mouse: one free point that the grabbed body is pulled towards.
    auto* factory = sofa::core::ObjectFactory::getInstance();
    auto mouseNode = g_root->createChild("mouse");
    BaseObjectDescription md("m", "MechanicalObject");
    md.setAttribute("template", "Vec3");
    md.setAttribute("position", "0 0 0");
    g_mouse = factory->createObject(mouseNode.get(), &md).get();
    g_stiffness = pullStiffness;

    sofa::simulation::node::initRoot(g_root.get());

    // Meshes are only complete after init (grids, topological mappings), so
    // bodies are found now and each gets its mouse spring afterwards.
    collect(g_root.get());
    for (auto& body : g_bodies)
    {
        BaseObjectDescription sd("mousePull", "RestShapeSpringsForceField");
        sd.setAttribute("template", "Vec3");
        sd.setAttribute("points", "0");
        sd.setAttribute("external_points", "0");
        sd.setAttribute("external_rest_shape", "@/mouse/m");
        sd.setAttribute("stiffness", "0");
        body.spring = dynamic_cast<Spring*>(factory->createObject(body.node, &sd).get());
        if (body.spring) { body.spring->init(); body.spring->bwdInit(); }
    }
    return 0;
}

// SOFA's one-time start-up. The page calls it first and hides what it prints.
EMSCRIPTEN_KEEPALIVE void sim_init() { initOnce(); }

// Whether a component class exists in this build (the page uses it to tell the
// user which components of a scene are not available).
EMSCRIPTEN_KEEPALIVE int sim_has_component(const char* className)
{
    initOnce();
    // SOFA still accepts the old name of a renamed component.
    const auto& renamed = sofa::helper::lifecycle::renamedComponents;
    const auto it = renamed.find(className);
    return sofa::core::ObjectFactory::getInstance()->hasCreator(it != renamed.end() ? it->second.getNewName() : className) ? 1 : 0;
}

// 0 on success; 1: the target field does not exist; 2: the source field does not exist.
EMSCRIPTEN_KEEPALIVE int sim_add_step_rule(const char* toPath, const char* toData,
                                           const char* fromPath, const char* fromData, double scale, double add)
{
    auto* to = findData(toPath, toData);
    auto* from = findData(fromPath, fromData);
    if (!to) { std::printf("sim_add_step_rule: no %s.%s\n", toPath, toData); return 1; }
    if (!from) { std::printf("sim_add_step_rule: no %s.%s\n", fromPath, fromData); return 2; }
    g_rules.push_back({to, from, scale, add});
    return 0;
}

EMSCRIPTEN_KEEPALIVE void sim_step()
{
    for (const auto& r : g_rules)
    {
        char text[40];
        std::snprintf(text, sizeof text, "%.17g", r.scale * scalarOf(r.from) + r.add);
        r.to->read(text);
    }
    sofa::simulation::node::animate(g_root.get(), g_root->getDt());
}

// Let go of whatever the mouse holds.
EMSCRIPTEN_KEEPALIVE void sim_release()
{
    for (auto& body : g_bodies) if (body.spring) body.spring->d_stiffness.setValue({(SReal)0});
}

// Back to the initial state, as runSofa's reset does: positions, velocities and time.
// Values edited in data fields are kept.
EMSCRIPTEN_KEEPALIVE void sim_reset()
{
    sim_release();
    sofa::simulation::node::reset(g_root.get());
}

EMSCRIPTEN_KEEPALIVE double sim_time() { return g_root->getTime(); }

// Bodies: what the mouse can grab.
EMSCRIPTEN_KEEPALIVE int sim_num_bodies() { return (int)g_bodies.size(); }
EMSCRIPTEN_KEEPALIVE int sim_body_num_points(int b) { return (int)g_bodies[b].pos.size() / 3; }
EMSCRIPTEN_KEEPALIVE float* sim_body_positions(int b) { return readPositions(g_bodies[b].state, g_bodies[b].pos); }

// Drawables: what the page draws.
EMSCRIPTEN_KEEPALIVE int sim_num_drawables() { return (int)g_drawables.size(); }
EMSCRIPTEN_KEEPALIVE int sim_drawable_num_points(int d) { return (int)g_drawables[d].pos.size() / 3; }
EMSCRIPTEN_KEEPALIVE float* sim_drawable_positions(int d) { return readPositions(g_drawables[d].state, g_drawables[d].pos); }
EMSCRIPTEN_KEEPALIVE int sim_drawable_num_tris(int d) { return (int)g_drawables[d].tris.size() / 3; }
EMSCRIPTEN_KEEPALIVE int* sim_drawable_tris(int d) { return g_drawables[d].tris.data(); }
// RGBA of the scene's visual model, or null when the scene gives none.
EMSCRIPTEN_KEEPALIVE float* sim_drawable_color(int d) { return g_drawables[d].hasColor ? g_drawables[d].color : nullptr; }

// Pull node `index` of body `b` towards a point; any other body is let go.
EMSCRIPTEN_KEEPALIVE void sim_pull(int b, int index, double x, double y, double z)
{
    char buf[96];
    std::snprintf(buf, sizeof buf, "%.9g %.9g %.9g", x, y, z);
    g_mouse->findData("position")->read(buf);
    for (int i = 0; i < (int)g_bodies.size(); ++i)
    {
        auto* spring = g_bodies[i].spring;
        if (!spring) continue;
        if (i != b) { spring->d_stiffness.setValue({(SReal)0}); continue; }
        if (spring->d_points.getValue().size() != 1 || (int)spring->d_points.getValue()[0] != index)
        {
            spring->d_points.setValue({(sofa::Index)index});
            (spring->*(&SpringAccess::recomputeIndices))();
        }
        spring->d_stiffness.setValue({(SReal)g_stiffness});
    }
}

// For inspect.cpp (scene graph panel).
sofa::simulation::Node* simRoot() { return g_root.get(); }

// Cables, for drawing: line segments from each CableConstraint's pull point through its attach points.
// Returns the number of segments; sim_cables() gives 6 floats per segment.
static std::vector<float> g_cables;
EMSCRIPTEN_KEEPALIVE int sim_update_cables()
{
    g_cables.clear();
    for (auto* obj : g_root->getTreeObjects<sofa::core::objectmodel::BaseComponent>())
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
    auto* obj = findObject(path);
    if (!obj) { std::printf("sim_set_data: no object at %s\n", path); return 1; }
    auto* d = obj->findData(data);
    if (!d) { std::printf("sim_set_data: %s has no data %s\n", path, data); return 2; }
    return d->read(value) ? 0 : 3;
}

// Read one data field as text ("" if it does not exist).
EMSCRIPTEN_KEEPALIVE const char* sim_get_data(const char* path, const char* data)
{
    static std::string out;
    auto* d = findData(path, data);
    out = d ? d->getValueString() : "";
    return out.c_str();
}

} // extern "C"
