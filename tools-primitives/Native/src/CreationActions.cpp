#include "CreationActions.h"

#include <clay_ext/clay_ext.hpp>

#include <array>
#include <string>
#include <utility>
#include <vector>

namespace clay::primitives {
namespace {

using clay::ext::Json;

std::string MakePrimitiveCreateArgsJson(const std::string& primitiveType,
                                        const std::string& parentId) {
    Json geometry = Json::Object();
    if (primitiveType == "cube") {
        geometry.Set("dimensions", Json::Array({100, 100, 100}));
    } else if (primitiveType == "sphere") {
        geometry.Set("radius", 50);
    } else if (primitiveType == "plane") {
        geometry.Set("dimensions", Json::Array({100, 100}));
    } else if (primitiveType == "cone" || primitiveType == "cylinder") {
        geometry.Set("height", 100);
        geometry.Set("radius", 50);
    } else if (primitiveType == "torus") {
        geometry.Set("majorRadius", 35);
        geometry.Set("minorRadius", 15);
    }

    Json item = Json::Object({
        {"type", primitiveType},
        {"geometry", std::move(geometry)},
    });
    if (!parentId.empty())
        item.Set("parentId", parentId);

    return Json::Object({
        {"items", Json::Array({std::move(item)})},
    }).Dump();
}

void CollectPrimitiveCreation(const ClayUiCreationContextView& context,
                              std::vector<clay::ext::UiCreationActionSpec>& out) {
    const std::string parentId =
        (context.has_parent_prim && context.parent_prim_path && *context.parent_prim_path)
            ? std::string(context.parent_prim_path)
            : std::string{};

    constexpr std::array<std::pair<const char*, const char*>, 6> kPrimitives{{
        {"plane", "Plane"},
        {"cube", "Cube"},
        {"sphere", "Sphere"},
        {"cone", "Cone"},
        {"cylinder", "Cylinder"},
        {"torus", "Torus"},
    }};

    int32_t order = 10;
    for (const auto& [type, label] : kPrimitives) {
        clay::ext::UiCreationActionSpec entry;
        entry.action.id = std::string("primitive.") + type;
        entry.action.label = label;
        entry.action.category = "Primitives";
        entry.action.order = order;
        entry.action.surfaceMask = CLAY_ACTION_SURFACE_CREATE;
        entry.action.enabled = true;
        entry.action.intentKind = CLAY_ACTION_INTENT_COMMAND;
        entry.action.commandId = "primitive.create";
        entry.action.argsJson = MakePrimitiveCreateArgsJson(type, parentId);
        entry.resultField = "ids";
        out.push_back(std::move(entry));
        order += 10;
    }
}

} // namespace

bool RegisterPrimitiveCreationActions(const clay::ext::HostContext& host,
                                      clay::ext::UiRegistry& uiRegistry,
                                      std::string& outError) {
    clay::ext::UiActionProviderSpec provider;
    provider.providerId = "clay.primitives.creation";
    provider.order = 0;
    provider.collectCreation = &CollectPrimitiveCreation;
    return uiRegistry.RegisterActionProvider(host, std::move(provider), outError);
}

} // namespace clay::primitives
