#pragma once

#include <clay_ext/clay_ext.hpp>

#include <string>

namespace clay::mesh_operators {

bool RegisterMirrorOperator(const clay::ext::HostContext& host,
                            const clay::ext::MeshKernels& kernels,
                            clay::ext::SchemaRegistry& schemas,
                            clay::ext::MeshOpRegistry& meshOps,
                            std::string& error);

bool RegisterSmoothOperator(const clay::ext::HostContext& host,
                            const clay::ext::MeshKernels& kernels,
                            clay::ext::SchemaRegistry& schemas,
                            clay::ext::MeshOpRegistry& meshOps,
                            std::string& error);

bool RegisterReduceOperator(const clay::ext::HostContext& host,
                            const clay::ext::MeshKernels& kernels,
                            clay::ext::SchemaRegistry& schemas,
                            clay::ext::MeshOpRegistry& meshOps,
                            std::string& error);

bool RegisterRemeshOperator(const clay::ext::HostContext& host,
                            const clay::ext::MeshEdit& meshEdit,
                            const clay::ext::MeshKernels& kernels,
                            clay::ext::SchemaRegistry& schemas,
                            clay::ext::MeshOpRegistry& meshOps,
                            std::string& error);

bool RegisterRetopoOperator(const clay::ext::HostContext& host,
                            const clay::ext::MeshEdit& meshEdit,
                            const clay::ext::MeshKernels& kernels,
                            clay::ext::SchemaRegistry& schemas,
                            clay::ext::MeshOpRegistry& meshOps,
                            std::string& error);

} // namespace clay::mesh_operators
