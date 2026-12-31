#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_set>
#include <vector>

namespace clay {

inline constexpr const char* kVolumeBooleanSchema = "ClayVolumeBooleanAPI";

struct VolumeBooleanInput {
    std::string id;
    std::string meshId;
    std::string operation = "Union";
    bool enabled = true;
};

inline bool IsVolumeBooleanOperation(std::string_view value) {
    return value == "Union" || value == "Difference" || value == "Intersection" || value == "Base";
}

// Matches USD SdfPath::IsValidIdentifier: ASCII [A-Za-z_][A-Za-z0-9_]*.
inline bool IsValidVolumeBooleanIdentifier(std::string_view value) {
    if (value.empty())
        return false;
    const auto isAlpha = [](unsigned char c) noexcept {
        return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '_';
    };
    const auto isAlnum = [&](unsigned char c) noexcept {
        return isAlpha(c) || (c >= '0' && c <= '9');
    };
    if (!isAlpha(static_cast<unsigned char>(value[0])))
        return false;
    for (size_t i = 1; i < value.size(); ++i) {
        if (!isAlnum(static_cast<unsigned char>(value[i])))
            return false;
    }
    return true;
}

// Assemble and validate ordered records from parallel arrays and unique relationship targets.
template <typename SlotIntT, typename BoolIntT>
inline bool AssembleVolumeBooleanInputs(
    const std::vector<std::string>& ids,
    const std::vector<SlotIntT>& slots,
    const std::vector<std::string>& ops,
    const std::vector<BoolIntT>& enabled,
    const std::vector<std::string>& meshTargets,
    std::vector<VolumeBooleanInput>& result,
    std::string* error = nullptr) {
    const auto fail = [&] {
        if (error) {
            *error = "Boolean inputs contain invalid or inconsistent records. "
                     "Repair the input stack before evaluating.";
        }
        return false;
    };
    if (ids.size() > 10000 ||
        slots.size() != ids.size() ||
        ops.size() != ids.size() ||
        enabled.size() != ids.size()) {
        return fail();
    }
    std::unordered_set<std::string_view> unique;
    result.clear();
    result.reserve(ids.size());
    for (size_t i = 0; i < ids.size(); ++i) {
        const auto slot = static_cast<int64_t>(slots[i]);
        if (!IsValidVolumeBooleanIdentifier(ids[i]) ||
            !unique.insert(ids[i]).second ||
            !IsVolumeBooleanOperation(ops[i]) ||
            slot < -1 ||
            (slot >= 0 && static_cast<size_t>(slot) >= meshTargets.size())) {
            return fail();
        }
        result.push_back({
            ids[i],
            slot < 0 ? std::string{} : meshTargets[static_cast<size_t>(slot)],
            ops[i],
            enabled[i] != 0
        });
    }
    return true;
}

// Relationships contain unique USD targets; the slot array preserves nulls,
// repetitions and the exact authored order of independently identified records.
template <typename SnapshotT>
inline bool ReadVolumeBooleanInputs(
    const SnapshotT& snapshot,
    std::vector<VolumeBooleanInput>& result,
    std::string* error = nullptr) {
    const auto* ids = snapshot.FindProperty("inputIds");
    const auto* slots = snapshot.FindProperty("inputSlots");
    const auto* ops = snapshot.FindProperty("operations");
    const auto* enabled = snapshot.FindProperty("inputEnabled");
    const auto* meshes = snapshot.FindRelationship("meshes");
    const auto fail = [&] {
        if (error) {
            *error = "Boolean inputs contain invalid or inconsistent records. "
                     "Repair the input stack before evaluating.";
        }
        return false;
    };
    if (!ids || !slots || !ops || !enabled || !meshes)
        return fail();
    using Kind = std::remove_cvref_t<decltype(ids->kind)>;
    if (ids->kind != Kind::StringArray ||
        slots->kind != Kind::IntArray ||
        ops->kind != Kind::StringArray ||
        enabled->kind != Kind::BoolArray) {
        return fail();
    }
    return AssembleVolumeBooleanInputs(
        ids->stringValues,
        slots->intValues,
        ops->stringValues,
        enabled->intValues,
        meshes->targets,
        result,
        error);
}

} // namespace clay
