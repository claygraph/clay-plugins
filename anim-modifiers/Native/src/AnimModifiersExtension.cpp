/**
 * @file AnimModifiersExtension.cpp
 * @brief Official Animation Mixer Modifiers extension (clay.anim.modifiers)
 *        built cleanly over Host ABI 1.0 ("clay.anim_modifier").
 */
#include "StopMotionModifier.h"

#include <clay_ext/clay_ext.hpp>

#include <algorithm>
#include <cstdint>
#include <string>
#include <string_view>

namespace {

class AnimModifiersExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        modifiers_ = clay::ext::AnimModifierRegistry(host);
        if (!clay::ext::anim_modifiers::RegisterStopMotionModifier(host, modifiers_, error))
            return false;

        registeredCount_ = 1u;
        host.LogInfo("Loaded clay.anim.modifiers (Stop Motion).", "anim.modifiers");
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

    void Shutdown() override { modifiers_.Clear(); }

private:
    clay::ext::AnimModifierRegistry modifiers_;
    uint64_t reloadGeneration_ = 0u;
    uint64_t registeredCount_ = 0u;
};

} // namespace

CLAY_REGISTER_EXTENSION(AnimModifiersExtension)
