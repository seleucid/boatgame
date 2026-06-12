#include "BoatPhysics/WaveWorksInterop.h"

#include <filesystem>
#include <iostream>
#include <string>

#ifndef BOATPHYSICS_WAVEWORKS_ROOT
#define BOATPHYSICS_WAVEWORKS_ROOT ""
#endif

#ifndef BOATPHYSICS_WAVEWORKS_BIN_DIR
#define BOATPHYSICS_WAVEWORKS_BIN_DIR ""
#endif

#ifndef BOATPHYSICS_WAVEWORKS_MEDIA_DIR
#define BOATPHYSICS_WAVEWORKS_MEDIA_DIR ""
#endif

#ifndef BOATPHYSICS_WAVEWORKS_SHADER_DIR
#define BOATPHYSICS_WAVEWORKS_SHADER_DIR ""
#endif

using namespace BoatPhysics;

namespace {

bool ReportExists(const char* label, const std::filesystem::path& path) {
    const bool exists = std::filesystem::exists(path);
    std::cout << label << ": " << path.string() << " [" << (exists ? "ok" : "missing") << "]\n";
    return exists;
}

void PrintConfig(const char* label, const WaveWorksInteropConfig& config) {
    std::cout << "\n" << label << "\n";
    std::cout << "  base wind dir: "
              << config.windWaves.baseWindDirection.x << ", "
              << config.windWaves.baseWindDirection.z << "\n";
    std::cout << "  base wind speed: " << config.windWaves.baseWindSpeed
              << (config.simulation.useBeaufortScale ? " Beaufort" : " m/s") << "\n";
    std::cout << "  base fetch km: " << config.windWaves.baseFetchKm << "\n";
    std::cout << "  swell fetch km: " << config.windWaves.swellFetchKm << "\n";
    std::cout << "  foam whitecaps/generation: "
              << config.windWaves.foamWhitecapsThreshold << " / "
              << config.windWaves.foamGenerationThreshold << "\n";
    std::cout << "  readback FIFO: " << config.simulation.readbackFifoEntries << "\n";
    std::cout << "  local domain/grid: " << config.localWaves.domainSizeMeters
              << " m / " << config.localWaves.gridSize << "\n";
    std::cout << "  quadtree cell/min/maxLOD: " << config.quadtree.cellCount
              << " / " << config.quadtree.minPatchLength
              << " / " << config.quadtree.maxLodNumber << "\n";
}

} // namespace

int main() {
    std::cout << "WaveWorks compile support: " << BOATPHYSICS_HAS_WAVEWORKS << "\n";
    std::cout << "WaveWorks root: " << BOATPHYSICS_WAVEWORKS_ROOT << "\n";

    const WaveWorksInteropConfig demoConfig = MakeWaveWorksDemoLikeInteropConfig();
    PrintConfig("NVIDIA sample-like ocean config", demoConfig);

    const WindSeaPreset projectSea =
        MakeOpenWaterSeaPreset(OpenWaterSeaStatePreset::Rough, Vec3(0.35f, 0.0f, 1.0f), 42);
    const WaveWorksInteropConfig projectConfig = MakeWaveWorksInteropConfig(projectSea);
    PrintConfig("Project rough-water ocean config", projectConfig);

    int missingRequiredResources = 0;
    const std::filesystem::path root(BOATPHYSICS_WAVEWORKS_ROOT);
    const std::filesystem::path binDir(BOATPHYSICS_WAVEWORKS_BIN_DIR);
    const std::filesystem::path mediaDir(BOATPHYSICS_WAVEWORKS_MEDIA_DIR);
    const std::filesystem::path shaderDir(BOATPHYSICS_WAVEWORKS_SHADER_DIR);

    missingRequiredResources += ReportExists("SDK root", root) ? 0 : 1;
    missingRequiredResources += ReportExists("D3D12 shared DLL", binDir / "NVWaveWorks_shared.d3d12.dll") ? 0 : 1;
    missingRequiredResources += ReportExists("foam intensity", mediaDir / "foam_intensity.dds") ? 0 : 1;
    missingRequiredResources += ReportExists("foam bubbles", mediaDir / "foam_bubbles.dds") ? 0 : 1;
    missingRequiredResources += ReportExists("wind gusts", mediaDir / "wind_gusts.dds") ? 0 : 1;
    missingRequiredResources += ReportExists("ocean pixel shader", shaderDir / "OceanSurfacePS.hlsl") ? 0 : 1;
    missingRequiredResources += ReportExists("ocean domain shader", shaderDir / "OceanSurfaceDS.hlsl") ? 0 : 1;

#if BOATPHYSICS_HAS_WAVEWORKS
    const GFSDK_WaveWorks_Wind_Waves_Simulation_Parameters windParams =
        MakeGFSDKWindWaveParameters(demoConfig.windWaves);
    const GFSDK_WaveWorks_Wind_Waves_Simulation_Settings windSettings =
        MakeGFSDKWindWaveSettings(demoConfig.simulation);
    const GFSDK_WaveWorks_Local_Waves_Simulation_Parameters localParams =
        MakeGFSDKLocalWaveParameters(demoConfig.localWaves);
    const GFSDK_WaveWorks_Local_Waves_Simulation_Settings localSettings =
        MakeGFSDKLocalWaveSettings(demoConfig.simulation, demoConfig.localWaves);
    const GFSDK_WaveWorks_Quadtree_Params quadtreeParams =
        MakeGFSDKQuadtreeParams(demoConfig.quadtree);

    std::cout << "\nGFSDK structs created\n";
    std::cout << "  wind speed: " << windParams.base_wind_speed << "\n";
    std::cout << "  simulation period: " << windSettings.simulation_period << "\n";
    std::cout << "  local foam: " << localParams.foam_generation_amount << "\n";
    std::cout << "  local grid: " << localSettings.simulation_domain_grid_size << "\n";
    std::cout << "  quadtree cell count: " << quadtreeParams.cell_count << "\n";
#endif

    if (missingRequiredResources != 0) {
        std::cerr << "\nMissing WaveWorks resources: " << missingRequiredResources << "\n";
        return 2;
    }

    std::cout << "\nWaveWorks integration probe passed\n";
    return 0;
}
