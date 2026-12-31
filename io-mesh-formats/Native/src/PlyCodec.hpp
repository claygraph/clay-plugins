/**
 * @file PlyCodec.hpp
 * @brief Clean-room Stanford PLY (ASCII, Binary LE/BE) importer and exporter for clay.io.
 */
#pragma once

#include <clay_ext/clay_ext.hpp>

#include <functional>
#include <string>

namespace clay::ext::mesh_formats {

bool ImportPlyFile(const std::string& path,
                   const std::string& optionsJson,
                   const IoImportBuilder& builder,
                   std::string& error);

bool ExportPlyFile(const std::string& path,
                   const std::string& optionsJson,
                   const ClayIoSceneView& scene,
                   const std::function<void(float, const char*)>& progress,
                   std::string& error);

} // namespace clay::ext::mesh_formats
