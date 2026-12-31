#pragma once

#include "PrimitiveGenerator.h"

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::primitives {

bool ApplyIndexedMeshToPrim(const clay::ext::HostContext& host,
                            ClayCommandContext* ctx,
                            const char* primPath,
                            const PrimitiveGenerator::IndexedPrimitiveMesh& mesh,
                            const char* editName,
                            std::string* outError = nullptr);

bool CaptureIndexedMeshFromPrim(const clay::ext::HostContext& host,
                                ClayCommandContext* ctx,
                                const char* primPath,
                                PrimitiveGenerator::IndexedPrimitiveMesh& outMesh,
                                std::string* outError = nullptr);

} // namespace clay::primitives
