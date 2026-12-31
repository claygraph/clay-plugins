/**
 * @file OffCodec.hpp
 * @brief Clean-room Object File Format (OFF/COFF/NOFF/CNOFF/STOFF) importer/exporter for clay.io.
 */
#pragma once

#include <clay_ext/clay_ext.hpp>

#include <functional>
#include <string>

namespace clay::ext::mesh_formats {

bool ImportOffFile(const std::string& path,
                   const std::string& optionsJson,
                   const IoImportBuilder& builder,
                   std::string& error);

bool ExportOffFile(const std::string& path,
                   const std::string& optionsJson,
                   const ClayIoSceneView& scene,
                   const std::function<void(float, const char*)>& progress,
                   std::string& error);

} // namespace clay::ext::mesh_formats
