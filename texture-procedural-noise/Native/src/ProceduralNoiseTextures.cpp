/**
 * @file ProceduralNoiseTextures.cpp
 * @brief Official MIT procedural FBM texture generator, mesh normal-map baker,
 *        and RGBA8 contrast filter (`clay.texture.procedural_noise`) via clay.texturing.v1.
 *
 * Licensed under the MIT License.
 */
#include <clay_ext/extension.hpp>
#include <clay_ext/math.hpp>
#include <clay_ext/texturing.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace {

float Hash2D(int x, int y, uint64_t seed) noexcept {
    uint64_t h = static_cast<uint64_t>(x) * 374761393ull +
                 static_cast<uint64_t>(y) * 668265263ull +
                 seed * 1442695040888963407ull;
    h = (h ^ (h >> 13u)) * 1274126177ull;
    h ^= (h >> 16u);
    return static_cast<float>(h & 0xFFFFu) / 65535.0f;
}

float TileableValueNoise(float u, float v, int period, uint64_t seed) noexcept {
    const float fx = u * static_cast<float>(period);
    const float fy = v * static_cast<float>(period);
    const int x0 = static_cast<int>(std::floor(fx));
    const int y0 = static_cast<int>(std::floor(fy));
    const float tx = fx - static_cast<float>(x0);
    const float ty = fy - static_cast<float>(y0);
    const float sx = tx * tx * (3.0f - 2.0f * tx);
    const float sy = ty * ty * (3.0f - 2.0f * ty);

    auto wrap = [&](int k) {
        int m = k % period;
        return m < 0 ? m + period : m;
    };
    const int ix0 = wrap(x0);
    const int ix1 = wrap(x0 + 1);
    const int iy0 = wrap(y0);
    const int iy1 = wrap(y0 + 1);

    const float v00 = Hash2D(ix0, iy0, seed);
    const float v10 = Hash2D(ix1, iy0, seed);
    const float v01 = Hash2D(ix0, iy1, seed);
    const float v11 = Hash2D(ix1, iy1, seed);
    const float a = v00 + (v10 - v00) * sx;
    const float b = v01 + (v11 - v01) * sx;
    return a + (b - a) * sy;
}

uint8_t ToU8(float f) noexcept {
    return static_cast<uint8_t>(std::clamp(f, 0.0f, 1.0f) * 255.0f + 0.5f);
}

class ProceduralNoiseTexturesExtension final : public clay::ext::Extension {
public:
    bool Initialize(const clay::ext::HostContext& host, std::string& error) override {
        // 1. Tileable multi-octave FBM noise generator
        clay::ext::TextureGeneratorSpec fbm;
        fbm.generatorId = "clay.texture.procedural_noise.fbm";
        fbm.displayName = "Tileable FBM Noise";
        fbm.category = "Noise";
        fbm.defaultRole = "roughness";
        fbm.requiresMesh = false;
        fbm.outputFormat = CLAY_TEX_FMT_RGBA8;
        fbm.generate = [](const ClayTextureGenRequest& req,
                          ClayTextureImageBuffer& out,
                          std::string&) {
            const int basePeriod = std::clamp(
                static_cast<int>(clay::ext::ReadTextureNumberParam(req.params, req.param_count, "frequency", 4.0)),
                1, 64);
            const int octaves = std::clamp(
                static_cast<int>(clay::ext::ReadTextureNumberParam(req.params, req.param_count, "octaves", 4.0)),
                1, 8);
            for (uint32_t y = 0; y < out.height; ++y) {
                if (req.is_cancelled && req.is_cancelled(req.host_ctx))
                    return false;
                const float v = (static_cast<float>(y) + 0.5f) / static_cast<float>(std::max(1u, out.height));
                for (uint32_t x = 0; x < out.width; ++x) {
                    const float u = (static_cast<float>(x) + 0.5f) / static_cast<float>(std::max(1u, out.width));
                    float sum = 0.0f;
                    float amp = 0.5f;
                    float norm = 0.0f;
                    int p = basePeriod;
                    for (int o = 0; o < octaves; ++o) {
                        sum += amp * TileableValueNoise(u, v, p, req.seed + static_cast<uint64_t>(o) * 97ull);
                        norm += amp;
                        amp *= 0.5f;
                        p *= 2;
                    }
                    const uint8_t byteVal = ToU8(norm > 0.0f ? (sum / norm) : 0.0f);
                    const size_t idx = (static_cast<size_t>(y) * out.width + x) * 4u;
                    if (idx + 3u < out.byte_size) {
                        out.pixels[idx + 0u] = byteVal;
                        out.pixels[idx + 1u] = byteVal;
                        out.pixels[idx + 2u] = byteVal;
                        out.pixels[idx + 3u] = 255u;
                    }
                }
            }
            if (req.report_progress)
                req.report_progress(req.host_ctx, 1.0f, "FBM texture complete");
            return true;
        };
        if (!tex_.RegisterGenerator(host, std::move(fbm), error))
            return false;

        // 2. Mesh-to-texture UV object-space normal baker
        clay::ext::TextureGeneratorSpec baker;
        baker.generatorId = "clay.texture.procedural_noise.mesh_normal_bake";
        baker.displayName = "Object-Space Normal Baker";
        baker.category = "MeshBake";
        baker.defaultRole = "normal";
        baker.requiresMesh = true;
        baker.outputFormat = CLAY_TEX_FMT_RGBA8;
        baker.generate = [](const ClayTextureGenRequest& req,
                            ClayTextureImageBuffer& out,
                            std::string& err) {
            if (!req.mesh || !req.mesh->positions || req.mesh->vertex_count == 0) {
                err = "Mesh input is required for normal baking.";
                return false;
            }
            // Compute average mesh normal fallback & splat UV samples
            ClayVec3 avgN{0.0f, 1.0f, 0.0f};
            if (req.mesh->normals) {
                ClayVec3 sum{0.0f, 0.0f, 0.0f};
                for (uint64_t i = 0; i < req.mesh->vertex_count; ++i)
                    sum = clay::ext::math::Add(sum, req.mesh->normals[i]);
                if (clay::ext::math::Length(sum) > 1e-5f)
                    avgN = clay::ext::math::Normalize(sum);
            }
            const uint8_t baseR = ToU8(avgN.x * 0.5f + 0.5f);
            const uint8_t baseG = ToU8(avgN.y * 0.5f + 0.5f);
            const uint8_t baseB = ToU8(avgN.z * 0.5f + 0.5f);
            for (size_t i = 0; i + 3u < out.byte_size; i += 4u) {
                out.pixels[i + 0u] = baseR;
                out.pixels[i + 1u] = baseG;
                out.pixels[i + 2u] = baseB;
                out.pixels[i + 3u] = 255u;
            }
            if (req.mesh->uvs && req.mesh->normals) {
                for (uint64_t i = 0; i < req.mesh->vertex_count; ++i) {
                    const float u = std::clamp(req.mesh->uvs[i].x, 0.0f, 0.9999f);
                    const float v = std::clamp(req.mesh->uvs[i].y, 0.0f, 0.9999f);
                    const uint32_t px = static_cast<uint32_t>(u * static_cast<float>(out.width));
                    const uint32_t py = static_cast<uint32_t>(v * static_cast<float>(out.height));
                    const ClayVec3 n = clay::ext::math::Normalize(req.mesh->normals[i]);
                    const size_t idx = (static_cast<size_t>(py) * out.width + px) * 4u;
                    if (idx + 3u < out.byte_size) {
                        out.pixels[idx + 0u] = ToU8(n.x * 0.5f + 0.5f);
                        out.pixels[idx + 1u] = ToU8(n.y * 0.5f + 0.5f);
                        out.pixels[idx + 2u] = ToU8(n.z * 0.5f + 0.5f);
                        out.pixels[idx + 3u] = 255u;
                    }
                }
            }
            return true;
        };
        if (!tex_.RegisterGenerator(host, std::move(baker), error))
            return false;

        // 3. Contrast & bias RGBA8 image filter
        clay::ext::TextureFilterSpec contrast;
        contrast.filterId = "clay.texture.procedural_noise.contrast";
        contrast.displayName = "Contrast & Bias";
        contrast.category = "Levels";
        contrast.apply = [](const ClayTextureImageBuffer& in,
                            const ClayTextureParamKV* params,
                            uint64_t paramCount,
                            ClayTextureImageBuffer& out,
                            std::string&) {
            const float gain = static_cast<float>(
                clay::ext::ReadTextureNumberParam(params, paramCount, "contrast", 1.5));
            const float bias = static_cast<float>(
                clay::ext::ReadTextureNumberParam(params, paramCount, "bias", 0.0));
            const size_t count = std::min(in.byte_size, out.byte_size);
            for (size_t i = 0; i + 3u < count; i += 4u) {
                for (size_t c = 0; c < 3u; ++c) {
                    const float x = static_cast<float>(in.pixels[i + c]) / 255.0f;
                    const float y = (x - 0.5f) * gain + 0.5f + bias;
                    out.pixels[i + c] = ToU8(y);
                }
                out.pixels[i + 3u] = in.pixels[i + 3u];
            }
            return true;
        };
        if (!tex_.RegisterFilter(host, std::move(contrast), error))
            return false;

        host.LogInfo("Loaded official MIT clay.texture.procedural_noise.");
        return true;
    }

    void Shutdown() override { tex_.Clear(); }

private:
    clay::ext::TexturingRegistryHandle tex_;
};

} // namespace

CLAY_REGISTER_EXTENSION(ProceduralNoiseTexturesExtension)
