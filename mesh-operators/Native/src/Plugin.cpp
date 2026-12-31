#include "MeshOperatorsExtension.h"

#include <clay_ext/clay_ext.hpp>

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace clay::mesh_operators {

class ClayMeshOperatorsExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        const clay::ext::MeshEdit meshEdit(host);
        if (!meshEdit) {
            error = "Host does not provide clay.mesh_edit.";
            return false;
        }
        const clay::ext::MeshKernels kernels(host);
        if (!kernels) {
            error = "Host does not provide clay.mesh_kernels.";
            return false;
        }

        if (!RegisterMirrorOperator(host, kernels, schemas_, meshOps_, error) ||
            !RegisterSmoothOperator(host, kernels, schemas_, meshOps_, error) ||
            !RegisterReduceOperator(host, kernels, schemas_, meshOps_, error) ||
            !RegisterRemeshOperator(host, meshEdit, kernels, schemas_, meshOps_, error) ||
            !RegisterRetopoOperator(host, meshEdit, kernels, schemas_, meshOps_, error)) {
            Shutdown();
            return false;
        }
        return true;
    }

    void Shutdown() override {
        meshOps_.Clear();
        schemas_.Clear();
    }

    bool SerializeHotState(std::vector<uint8_t>& outBytes) override {
        const clay::ext::Json state = clay::ext::Json::Object({
            {"version", 1},
            {"reloadGeneration", static_cast<int64_t>(reloadGeneration_ + 1u)},
        });
        const std::string encoded = state.Dump();
        outBytes.assign(encoded.begin(), encoded.end());
        return true;
    }

    bool DeserializeHotState(std::span<const uint8_t> bytes) override {
        if (bytes.empty())
            return true;
        const std::string_view text(reinterpret_cast<const char*>(bytes.data()), bytes.size());
        clay::ext::Json parsed;
        if (!clay::ext::Json::Parse(text, parsed) || !parsed.IsObject())
            return true;
        if (parsed.Int("version", 0) == 1) {
            const int64_t gen = parsed.Int("reloadGeneration", 0);
            if (gen > 0)
                reloadGeneration_ = static_cast<uint64_t>(gen);
        }
        return true;
    }

private:
    clay::ext::SchemaRegistry schemas_;
    clay::ext::MeshOpRegistry meshOps_;
    uint64_t reloadGeneration_ = 0u;
};

} // namespace clay::mesh_operators

CLAY_REGISTER_EXTENSION(clay::mesh_operators::ClayMeshOperatorsExtension)
