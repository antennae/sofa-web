// Scene graph inspection for the web page, modelled on runSofa's ImGui scene
// graph (SofaImGui/windows/SceneGraph.cpp): a tree of nodes and components with
// type colours and message status, and for one selected item its data fields
// by group, links, infos and logged messages. Data can be edited and nodes
// activated or deactivated.
#include <sofa/core/BaseMapping.h>
#include <sofa/core/ObjectFactory.h>
#include <sofa/core/behavior/BaseInteractionForceField.h>
#include <sofa/core/objectmodel/BaseComponent.h>
#include <sofa/defaulttype/AbstractTypeInfo.h>
#include <sofa/simulation/Colors.h>
#include <sofa/simulation/DeactivatedNodeVisitor.h>
#include <sofa/simulation/Node.h>
#include <emscripten/emscripten.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <string>
#include <unordered_map>
#include <vector>

extern "C" sofa::simulation::Node* simRoot(); // sim.cpp

using json = nlohmann::json;
using sofa::core::objectmodel::Base;
using sofa::helper::logging::Message;

namespace
{
// Every item ever sent to the page; the page refers to them by index. Ids are
// kept for the life of the scene, because SOFA adds components while running
// (matrix accumulators appear as slaves during the first step).
std::vector<Base*> g_items;
std::unordered_map<Base*, int> g_ids;
std::string g_out;

int idOf(Base* item)
{
    const auto [it, isNew] = g_ids.try_emplace(item, (int)g_items.size());
    if (isNew) g_items.push_back(item);
    return it->second;
}

const char* send(const json& j)
{
    g_out = j.dump(-1, ' ', false, json::error_handler_t::replace);
    return g_out.c_str();
}

// Same classification as SofaImGui/ObjectColor.cpp.
const char* colorOf(Base* object)
{
    namespace C = sofa::simulation::Colors;
    unsigned int type = C::OBJECT;
    if (object->toContextObject()) type = C::CONTEXT;
    else if (object->toBehaviorModel()) type = C::BMODEL;
    else if (object->toCollisionModel()) type = C::CMODEL;
    else if (object->toBaseMechanicalState()) type = C::MMODEL;
    else if (object->toBaseProjectiveConstraintSet()) type = C::PROJECTIVECONSTRAINTSET;
    else if (object->toBaseConstraintSet()) type = C::CONSTRAINTSET;
    else if (object->toBaseInteractionForceField()
             && object->toBaseInteractionForceField()->getMechModel1() != object->toBaseInteractionForceField()->getMechModel2())
        type = C::IFFIELD;
    else if (object->toBaseForceField()) type = C::FFIELD;
    else if (object->toBaseAnimationLoop() || object->toBaseIntegrationScheme()) type = C::SOLVER;
    else if (object->toPipeline() || object->toIntersection() || object->toDetection()
             || object->toContactManager() || object->toCollisionGroupManager())
        type = C::COLLISION;
    else if (object->toBaseMapping()) type = object->toBaseMapping()->isMechanical() ? C::MMAPPING : C::MAPPING;
    else if (object->toBaseMass()) type = C::MASS;
    else if (object->toTopology() || object->toBaseTopologyObject()) type = C::TOPOLOGY;
    else if (object->toBaseLoader()) type = C::LOADER;
    else if (object->toConfigurationSetting()) type = C::CONFIGURATIONSETTING;
    else if (object->toVisualModel()) type = C::VMODEL;
    return C::COLOR[type];
}

// "error", "warning", "info" or "" from the component's logged messages.
const char* statusOf(Base* object)
{
    if (object->countLoggedMessages({Message::Error, Message::Fatal})) return "error";
    if (object->countLoggedMessages({Message::Warning})) return "warning";
    if (object->countLoggedMessages({Message::Info, Message::Deprecated, Message::Advice})) return "info";
    return "";
}

json objectJson(sofa::core::objectmodel::BaseComponent* obj)
{
    json j = {{"id", idOf(obj)}, {"name", obj->getName()}, {"class", obj->getClassName()},
              {"template", obj->getTemplateName()}, {"color", colorOf(obj)}, {"status", statusOf(obj)}};
    json slaves = json::array();
    for (const auto& slave : obj->getSlaves()) slaves.push_back(objectJson(slave.get()));
    j["slaves"] = std::move(slaves);
    return j;
}

json nodeJson(sofa::simulation::Node* node)
{
    json j = {{"id", idOf(node)}, {"name", node->getName()}, {"active", node->isActive()}};
    json objects = json::array(), children = json::array();
    for (const auto& obj : node->object) objects.push_back(objectJson(obj.get()));
    for (const auto& child : node->child) children.push_back(nodeJson(child.get()));
    j["objects"] = std::move(objects);
    j["children"] = std::move(children);
    return j;
}

// A data field's value as text. Long containers are summarised, not printed.
constexpr sofa::Size maxEditableValues = 64;
json dataJson(sofa::core::objectmodel::BaseData* data)
{
    json j = {{"name", data->getName()}, {"help", data->getHelp()}, {"type", data->getValueTypeString()},
              {"readOnly", data->isReadOnly()}};
    if (auto* parent = data->getParent()) j["parent"] = parent->getLinkPath();
    const auto* info = data->getValueTypeInfo();
    const void* ptr = data->getValueVoidPtr();
    const sofa::Size n = (info && ptr && info->ValidInfo()) ? info->size(ptr) : 0;
    if (n > maxEditableValues)
    {
        std::string head;
        for (sofa::Size i = 0; i < 12; ++i) head += info->getTextValue(ptr, i) + " ";
        j["value"] = head + "…";
        j["summary"] = std::to_string(n) + " values";
        j["readOnly"] = true;
    }
    else
    {
        j["value"] = data->getValueString();
    }
    return j;
}

const char* messageType(Message::Type t)
{
    switch (t)
    {
        case Message::Advice: return "SUGGESTION";
        case Message::Deprecated: return "DEPRECATED";
        case Message::Warning: return "WARNING";
        case Message::Info: return "INFO";
        case Message::Error: return "ERROR";
        case Message::Fatal: return "FATAL";
        default: return "";
    }
}
} // namespace

extern "C" {

// The whole graph: nodes {id, name, active, objects, children}, objects {id, name, class, template, color, status, slaves}.
EMSCRIPTEN_KEEPALIVE const char* sim_graph()
{
    // a newly loaded scene starts a new numbering
    static sofa::simulation::Node* lastRoot = nullptr;
    if (simRoot() != lastRoot) { g_items.clear(); g_ids.clear(); lastRoot = simRoot(); }
    return send(nodeJson(simRoot()));
}

// Everything about one item of the last sim_graph().
EMSCRIPTEN_KEEPALIVE const char* sim_inspect(int id)
{
    if (id < 0 || (size_t)id >= g_items.size()) return send(json::object());
    Base* item = g_items[id];
    json j = {{"id", id}, {"name", item->getName()}, {"path", item->getPathName()},
              {"class", item->getClassName()}, {"template", item->getClass()->templateName},
              {"namespace", item->getClass()->namespaceName}, {"status", statusOf(item)}};

    // data fields, grouped as runSofa does ("Property" for the unnamed group)
    json groups = json::array();
    for (auto* data : item->getDataFields())
    {
        const std::string group = data->getGroup().empty() ? "Property" : data->getGroup();
        auto it = std::find_if(groups.begin(), groups.end(), [&](const json& g) { return g["name"] == group; });
        if (it == groups.end()) { groups.push_back({{"name", group}, {"data", json::array()}}); it = groups.end() - 1; }
        (*it)["data"].push_back(dataJson(data));
    }
    j["groups"] = std::move(groups);

    json links = json::array();
    for (const auto* link : item->getLinks())
        links.push_back({{"name", link->getName()}, {"help", link->getHelp()}, {"value", link->getValueString()}});
    j["links"] = std::move(links);

    const auto entry = sofa::core::ObjectFactory::getInstance()->getEntry(item->getClassName());
    if (!entry.creatorMap.empty())
    {
        j["description"] = entry.description;
        if (!entry.documentationURL.empty() && entry.documentationURL != "TODO") j["documentation"] = entry.documentationURL;
    }

    json messages = json::array();
    for (const auto& m : item->getLoggedMessages())
        messages.push_back({{"type", messageType(m.type())}, {"text", m.message().str()}});
    j["messages"] = std::move(messages);
    return send(j);
}

// Set a data field of an item from text, as typed into the page. 0 on success.
EMSCRIPTEN_KEEPALIVE int sim_edit(int id, const char* dataName, const char* value)
{
    if (id < 0 || (size_t)id >= g_items.size()) return 1;
    auto* data = g_items[id]->findData(dataName);
    if (!data) return 2;
    if (!data->read(value)) return 3;
    // Many components only take a changed value into account in reinit()
    // (TetrahedronFEMForceField and youngModulus, for one); runSofa's Qt
    // interface calls it after every edit for the same reason.
    if (auto* object = g_items[id]->toBaseComponent()) object->reinit();
    return 0;
}

// Activate or deactivate a node and everything below it (runSofa's right-click action).
EMSCRIPTEN_KEEPALIVE int sim_set_active(int id, int active)
{
    if (id < 0 || (size_t)id >= g_items.size()) return 1;
    auto* node = dynamic_cast<sofa::simulation::Node*>(g_items[id]);
    if (!node) return 2;
    node->setActive(active != 0);
    sofa::simulation::DeactivationVisitor v(sofa::core::execparams::defaultInstance(), active != 0);
    node->executeVisitor(&v);
    return 0;
}

} // extern "C"
