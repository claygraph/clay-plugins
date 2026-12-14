/**
 * @file AovPostExample.cpp
 * @brief Official MIT AOV post-process pass + diagnostic batch & viewport
 *        render delegate example (`clay.render.aov_post_example`) via clay.render.v1.
 *
 * Licensed under the MIT License.
 */
#include <clay_ext/extension.hpp>
#include <clay_ext/render.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace {

float AcesApprox(float x) noexcept {
    x = std::max(0.0f, x);
    return std::clamp((x * (2.51f * x + 0.03f)) / (x * (2.43f * x + 0.59f) + 0.14f), 0.0f, 1.0f);
}

class AovPostExampleExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        // 1. Filmic exposure + radial vignette post-process pass for "beauty" AOV
        clay::ext::RenderPostPassSpec pass;
        pass.passId = "clay.render.aov_post_example.filmic_vignette";
        pass.displayName = "Filmic Vignette (MIT)";
        pass.targetAov = "beauty";
        pass.priority = 100;
        pass.process = [](const ClayRenderPostContext&,
                          ClayRenderAovPlaneView& plane,
                          std::string&) {
            if (!plane.bytes || plane.width == 0 || plane.height == 0)
                return true;
            const float invW = 1.0f / static_cast<float>(plane.width);
            const float invH = 1.0f / static_cast<float>(plane.height);

            if (plane.pixel_format == CLAY_RENDER_FMT_RGBA8) {
                for (uint32_t y = 0; y < plane.height; ++y) {
                    const float ny = (static_cast<float>(y) + 0.5f) * invH * 2.0f - 1.0f;
                    for (uint32_t x = 0; x < plane.width; ++x) {
                        const float nx = (static_cast<float>(x) + 0.5f) * invW * 2.0f - 1.0f;
                        const float vig = std::clamp(1.0f - 0.25f * (nx * nx + ny * ny), 0.45f, 1.0f);
                        const size_t idx = static_cast<size_t>(y) * plane.row_stride_bytes + static_cast<size_t>(x) * 4u;
                        if (idx + 3u < plane.byte_size) {
                            for (size_t c = 0; c < 3u; ++c) {
                                const float lin = (static_cast<float>(plane.bytes[idx + c]) / 255.0f) * vig * 1.1f;
                                plane.bytes[idx + c] = static_cast<uint8_t>(AcesApprox(lin) * 255.0f + 0.5f);
                            }
                        }
                    }
                }
            } else if (plane.pixel_format == CLAY_RENDER_FMT_RGBA32F) {
                for (uint32_t y = 0; y < plane.height; ++y) {
                    const float ny = (static_cast<float>(y) + 0.5f) * invH * 2.0f - 1.0f;
                    for (uint32_t x = 0; x < plane.width; ++x) {
                        const float nx = (static_cast<float>(x) + 0.5f) * invW * 2.0f - 1.0f;
                        const float vig = std::clamp(1.0f - 0.25f * (nx * nx + ny * ny), 0.45f, 1.0f);
                        const size_t idx = static_cast<size_t>(y) * plane.row_stride_bytes + static_cast<size_t>(x) * 16u;
                        if (idx + 15u < plane.byte_size) {
                            float px[4];
                            std::memcpy(px, plane.bytes + idx, 16u);
                            px[0] = AcesApprox(px[0] * vig);
                            px[1] = AcesApprox(px[1] * vig);
                            px[2] = AcesApprox(px[2] * vig);
                            std::memcpy(plane.bytes + idx, px, 16u);
                        }
                    }
                }
            }
            return true;
        };
        if (!render_.RegisterPostPass(host, std::move(pass), error))
            return false;

        // 2. Clean-room custom diagnostic batch render engine emitting "beauty" AOV
        clay::ext::BatchRenderEngineSpec engine;
        engine.engineId = "clay.render.diagnostic";
        engine.label = "Diagnostic Gradient (MIT)";
        engine.order = 900;
        engine.aovIds = {"beauty"};
        engine.renderFrame = [](const ClayBatchRenderFrameRequestView& req,
                                const std::function<bool(const ClayRenderAovPlaneView&)>& emitPlane,
                                std::string&) {
            const uint32_t w = std::max(1u, req.width);
            const uint32_t h = std::max(1u, req.height);
            std::vector<uint8_t> rgba(static_cast<size_t>(w) * h * 4u, 255u);
            for (uint32_t y = 0; y < h; ++y) {
                for (uint32_t x = 0; x < w; ++x) {
                    const size_t idx = (static_cast<size_t>(y) * w + x) * 4u;
                    rgba[idx + 0u] = static_cast<uint8_t>((x * 255u) / std::max(1u, w - 1u));
                    rgba[idx + 1u] = static_cast<uint8_t>((y * 255u) / std::max(1u, h - 1u));
                    rgba[idx + 2u] = 160u;
                    rgba[idx + 3u] = 255u;
                }
            }
            ClayRenderAovPlaneView plane{};
            plane.struct_size = sizeof(ClayRenderAovPlaneView);
            plane.aov_id_utf8 = "beauty";
            plane.pixel_format = CLAY_RENDER_FMT_RGBA8;
            plane.color_space = CLAY_RENDER_CS_SRGB;
            plane.width = w;
            plane.height = h;
            plane.row_stride_bytes = w * 4u;
            plane.bytes = rgba.data();
            plane.byte_size = static_cast<uint64_t>(rgba.size());
            return emitPlane(plane);
        };
        if (!render_.RegisterBatchEngine(host, std::move(engine), error))
            return false;

        // 3. Diagnostic viewport render delegate descriptor
        clay::ext::ViewportRendererSpec vp;
        vp.rendererId = "clay.viewport.diagnostic";
        vp.label = "Diagnostic Delegate (MIT)";
        vp.shortLabel = "Diag";
        vp.order = 900;
        if (!render_.RegisterViewportRenderer(host, std::move(vp), error))
            return false;

        host.LogInfo("Loaded official MIT clay.render.aov_post_example.");
        return true;
    }

    void Shutdown() override { render_.Clear(); }

private:
    clay::ext::RenderRegistryHandle render_;
};

} // namespace

CLAY_REGISTER_EXTENSION(AovPostExampleExtension)
