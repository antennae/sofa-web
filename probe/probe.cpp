// Probe: does SOFA, compiled to WebAssembly, load a scene and step it?
// A cantilever FEM beam under gravity; prints the tip position as it sags.
#include <sofa/core/ObjectFactory.h>
#include <sofa/simulation/Node.h>
#include <sofa/simulation/Simulation.h>
#include <sofa/simulation/common/SceneLoaderXML.h>
#include <sofa/simulation/common/init.h>
#include <sofa/simulation/graph/init.h>
#include <sofa/core/behavior/BaseMechanicalState.h>
#include <chrono>
#include <cstdio>

// Static build: no plugin loading, so each component is registered by hand.
#define REG(ns, name) namespace ns { extern void register##name(sofa::core::ObjectFactory*); }
REG(sofa::simulation, DefaultAnimationLoop)
REG(sofa::component::odesolver::backward, EulerImplicitSolver)
REG(sofa::component::linearsolver::iterative, CGLinearSolver)
REG(sofa::component::linearsystem, MatrixLinearSystem)
REG(sofa::component::statecontainer, MechanicalObject)
REG(sofa::component::topology::container::grid, RegularGridTopology)
REG(sofa::component::mass, UniformMass)
REG(sofa::component::solidmechanics::fem::elastic, HexahedronFEMForceField)
REG(sofa::component::constraint::projective, FixedProjectiveConstraint)
REG(sofa::component::engine::select, BoxROI)

static const char* scene = R"(<?xml version="1.0"?>
<Node name="root" dt="0.02" gravity="0 -9.81 0">
  <DefaultAnimationLoop/>
  <Node name="beam">
    <EulerImplicitSolver rayleighStiffness="0.1" rayleighMass="0.1"/>
    <CGLinearSolver iterations="50" tolerance="1e-6" threshold="1e-6"/>
    <RegularGridTopology name="grid" nx="21" ny="5" nz="5" xmin="0" xmax="10" ymin="0" ymax="1" zmin="0" zmax="1"/>
    <MechanicalObject name="dofs" template="Vec3"/>
    <UniformMass totalMass="1"/>
    <HexahedronFEMForceField youngModulus="2000" poissonRatio="0.3" method="large"/>
    <BoxROI name="box" box="-0.1 -0.1 -0.1 0.1 1.1 1.1"/>
    <FixedProjectiveConstraint indices="@box.indices"/>
  </Node>
</Node>)";

int main()
{
    sofa::simulation::common::init();
    sofa::simulation::graph::init();

    auto* f = sofa::core::ObjectFactory::getInstance();
    sofa::simulation::registerDefaultAnimationLoop(f);
    sofa::component::odesolver::backward::registerEulerImplicitSolver(f);
    sofa::component::linearsolver::iterative::registerCGLinearSolver(f);
    sofa::component::linearsystem::registerMatrixLinearSystem(f);
    sofa::component::statecontainer::registerMechanicalObject(f);
    sofa::component::topology::container::grid::registerRegularGridTopology(f);
    sofa::component::mass::registerUniformMass(f);
    sofa::component::solidmechanics::fem::elastic::registerHexahedronFEMForceField(f);
    sofa::component::constraint::projective::registerFixedProjectiveConstraint(f);
    sofa::component::engine::select::registerBoxROI(f);

    auto root = sofa::simulation::SceneLoaderXML::loadFromMemory("probe.scn", scene);
    if (!root) { std::printf("FAIL: scene did not load\n"); return 1; }
    sofa::simulation::node::initRoot(root.get());

    auto* state = root->getChild("beam")->getMechanicalState();
    if (!state) {
        std::printf("FAIL: no mechanical state\n");
        sofa::core::objectmodel::BaseObjectDescription d("dbg", "MechanicalObject");
        std::printf("hasCreator=%d\n", (int)f->hasCreator("MechanicalObject"));
        auto o = f->createObject(root.get(), &d);
        std::printf("created=%d\n", (int)(o != nullptr));
        for (auto& e : d.getErrors()) std::printf("  err: %s\n", e.c_str());
        return 1;
    }
    const auto n = state->getSize();
    std::printf("nodes=%zu\n", (size_t)n);

    const int steps = 200;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i <= steps; ++i)
    {
        if (i % 50 == 0)
            std::printf("step %3d  tip=(%.4f, %.4f, %.4f)\n", i,
                        state->getPX(n - 1), state->getPY(n - 1), state->getPZ(n - 1));
        if (i < steps) sofa::simulation::node::animate(root.get(), 0.02);
    }
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::printf("%d steps in %.0f ms (%.2f ms/step)\n", steps, ms, ms / steps);
    return 0;
}
