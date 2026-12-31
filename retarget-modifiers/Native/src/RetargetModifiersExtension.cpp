/**
 * @file RetargetModifiersExtension.cpp
 * @brief Public Host ABI 1.0 ("clay.retarget") registration for all 6 built-in
 *        plan-stage retargeting modifiers in clay.retarget.modifiers.
 */
#include "RetargetModifiers.hpp"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cstdint>
#include <string>
#include <string_view>

namespace {

namespace rm = clay::ext::retarget_modifiers;

class RetargetModifiersExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        modifiers_ = clay::ext::RetargetRegistry(host);

        if (!rm::RegisterFkRotationModifier(modifiers_, host, error))
            return false;
        if (!rm::RegisterFkChainModifier(modifiers_, host, error))
            return false;
        if (!rm::RegisterIkChainModifier(modifiers_, host, error))
            return false;
        if (!rm::RegisterPelvisModifier(modifiers_, host, error))
            return false;
        if (!rm::RegisterPelvisOffsetIkModifier(modifiers_, host, error))
            return false;
        if (!rm::RegisterPlantIkModifier(modifiers_, host, error))
            return false;

        registeredCount_ = 6u;
        host.LogInfo("Loaded clay.retarget.modifiers (6 plan-stage retarget modifiers).", "retarget.modifiers");
        return true;
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        const std::string payload = clay::ext::Json::Object({
            {"reloadGeneration", reloadGeneration_ + 1u},
            {"registeredCount", registeredCount_},
        }).Dump();
        outBytes.assign(payload.begin(), payload.end());
        return true;
    }

    bool DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (bytes.empty()) {
            return true;
        }
        const std::string_view text(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        clay::ext::Json state;
        if (!clay::ext::Json::Parse(text, state) || !state.IsObject()) {
            return true;
        }
        reloadGeneration_ =
            static_cast<uint64_t>(std::max<int64_t>(0, state.Int("reloadGeneration", 0)));
        return true;
    }

    void Shutdown() override {
        modifiers_.Clear();
    }

private:
    clay::ext::RetargetRegistry modifiers_;
    uint64_t reloadGeneration_ = 0u;
    uint64_t registeredCount_ = 0u;
};

} // namespace

CLAY_REGISTER_EXTENSION(RetargetModifiersExtension)
