cmake_minimum_required(VERSION 3.20)

project(ColaCowboy2BoatPhysics LANGUAGES CXX)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

set(BOATPHYSICS_WAVEWORKS_ROOT "" CACHE PATH "Path to NVIDIA WaveWorks SDK root")
option(BOATPHYSICS_ENABLE_WAVEWORKS "Enable optional NVIDIA WaveWorks interop helpers" OFF)

add_library(BoatPhysics STATIC
    src/BowImpactVisual.cpp
    src/BoatHydroController.cpp
    src/BoatHullFactory.cpp
    src/BoatPresets.cpp
    src/BoatVisualContact.cpp
    src/BoatWaterVfx.cpp
    src/CustomOcean.cpp
    src/NearShoreWaveModel.cpp
    src/OpenWaterWaveSurface.cpp
    src/PropWashVisual.cpp
    src/SimpleBoatSimulator.cpp
    src/WakeVisual.cpp
    src/WaterVisualShading.cpp
    src/WaveWorksInterop.cpp
)

target_include_directories(BoatPhysics
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_features(BoatPhysics PUBLIC cxx_std_20)

if(BOATPHYSICS_ENABLE_WAVEWORKS)
    find_package(WaveWorksSDK REQUIRED)
    list(APPEND CMAKE_MODULE_PATH "${WaveWorksSDK_ROOT_DIR}/cmake")
    target_link_libraries(BoatPhysics PUBLIC WaveWorksSDK::Headers)
    target_compile_definitions(BoatPhysics PUBLIC BOATPHYSICS_HAS_WAVEWORKS=1)
else()
    target_compile_definitions(BoatPhysics PUBLIC BOATPHYSICS_HAS_WAVEWORKS=0)
endif()

if(MSVC)
    target_compile_options(BoatPhysics PRIVATE /W4 /permissive-)
else()
    target_compile_options(BoatPhysics PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(BoatHydroControllerTests
    tests/BoatHydroControllerTests.cpp
)

target_link_libraries(BoatHydroControllerTests PRIVATE BoatPhysics)
target_compile_definitions(BoatHydroControllerTests
    PRIVATE
        BOATPHYSICS_ASSET_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/assets"
)

add_executable(BoatWaterVfxTests
    tests/BoatWaterVfxTests.cpp
)

target_link_libraries(BoatWaterVfxTests PRIVATE BoatPhysics)

add_executable(BoatVisualContactTests
    tests/BoatVisualContactTests.cpp
)

target_link_libraries(BoatVisualContactTests PRIVATE BoatPhysics)

add_executable(CustomOceanTests
    tests/CustomOceanTests.cpp
)

target_link_libraries(CustomOceanTests PRIVATE BoatPhysics)
target_compile_definitions(CustomOceanTests
    PRIVATE
        BOATPHYSICS_SOURCE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}"
)

add_executable(SpeedboatTuningSandbox
    samples/SpeedboatTuningSandbox.cpp
)

target_link_libraries(SpeedboatTuningSandbox PRIVATE BoatPhysics)

add_executable(WaveRideSandbox
    samples/WaveRideSandbox.cpp
)

target_link_libraries(WaveRideSandbox PRIVATE BoatPhysics)

add_executable(TurnHandlingSandbox
    samples/TurnHandlingSandbox.cpp
)

target_link_libraries(TurnHandlingSandbox PRIVATE BoatPhysics)

add_executable(BoatHandlingBenchmark
    samples/BoatHandlingBenchmark.cpp
)

target_link_libraries(BoatHandlingBenchmark PRIVATE BoatPhysics)

add_executable(BoatVisualReplayExporter
    samples/BoatVisualReplayExporter.cpp
)

target_link_libraries(BoatVisualReplayExporter PRIVATE BoatPhysics)
target_compile_definitions(BoatVisualReplayExporter
    PRIVATE
        BOATPHYSICS_ASSET_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/assets"
)

add_executable(WaterVisualProbe
    samples/WaterVisualProbe.cpp
)

target_link_libraries(WaterVisualProbe PRIVATE BoatPhysics)

if(BOATPHYSICS_ENABLE_WAVEWORKS)
    add_executable(WaveWorksIntegrationProbe
        samples/WaveWorksIntegrationProbe.cpp
    )

    target_link_libraries(WaveWorksIntegrationProbe PRIVATE BoatPhysics)
    target_compile_definitions(WaveWorksIntegrationProbe
        PRIVATE
            BOATPHYSICS_WAVEWORKS_ROOT="${WaveWorksSDK_ROOT_DIR}"
            BOATPHYSICS_WAVEWORKS_BIN_DIR="${WaveWorksSDK_BIN_DIR}"
            BOATPHYSICS_WAVEWORKS_MEDIA_DIR="${WaveWorksSDK_MEDIA_DIR}"
            BOATPHYSICS_WAVEWORKS_SHADER_DIR="${WaveWorksSDK_SHADER_DIR}"
    )

    if(WIN32)
        find_package(FXC REQUIRED)

        set(WAVEWORKS_DX_SHADER_NAMES
            FullscreenVS
            MarkerPS
            MarkerVS
            MipmapGenerationPS
            OceanSurfaceDS
            OceanSurfaceHS
            OceanSurfacePS
            OceanSurfaceVS
            SkyRenderingPS
            SkyRenderingVS
            SkyUpdatePS
        )
        set(WAVEWORKS_GENERATED_SHADER_ROOT "${CMAKE_CURRENT_BINARY_DIR}/waveworks_generated")
        set(WAVEWORKS_GENERATED_SHADER_DIR "${WAVEWORKS_GENERATED_SHADER_ROOT}/shaders/bytecode")
        file(MAKE_DIRECTORY "${WAVEWORKS_GENERATED_SHADER_DIR}")

        set(WAVEWORKS_GENERATED_SHADER_HEADERS)
        foreach(shader ${WAVEWORKS_DX_SHADER_NAMES})
            set(shader_source "${WaveWorksSDK_SHADER_DIR}/${shader}.hlsl")
            set(shader_header "${WAVEWORKS_GENERATED_SHADER_DIR}/${shader}_dx.h")
            if(shader MATCHES "VS$")
                set(shader_model "vs_5_0")
            elseif(shader MATCHES "HS$")
                set(shader_model "hs_5_0")
            elseif(shader MATCHES "DS$")
                set(shader_model "ds_5_0")
            elseif(shader MATCHES "PS$")
                set(shader_model "ps_5_0")
            else()
                message(FATAL_ERROR "Unknown WaveWorks shader stage for ${shader}")
            endif()
            add_custom_command(
                OUTPUT "${shader_header}"
                COMMAND "${FXC_EXECUTABLE}" "${shader_source}"
                    -E "main"
                    -Vn "${shader}_bytecode_dx"
                    -T "${shader_model}"
                    -Fh "${shader_header}"
                    -nologo
                DEPENDS "${shader_source}"
                VERBATIM
            )
            list(APPEND WAVEWORKS_GENERATED_SHADER_HEADERS "${shader_header}")
        endforeach()

        set(BOAT_SHADER_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/samples/shaders")
        set(BOAT_GENERATED_SHADER_DIR "${CMAKE_CURRENT_BINARY_DIR}/waveworks_boat_shaders")
        file(MAKE_DIRECTORY "${BOAT_GENERATED_SHADER_DIR}")
        set(BOAT_GENERATED_SHADER_HEADERS)
        foreach(shader WaveWorksBoatVS WaveWorksBoatPS)
            set(shader_source "${BOAT_SHADER_SOURCE_DIR}/${shader}.hlsl")
            set(shader_header "${BOAT_GENERATED_SHADER_DIR}/${shader}_dx.h")
            string(SUBSTRING "${shader}" 13 2 shader_stage_prefix)
            string(TOLOWER "${shader_stage_prefix}" shader_stage_lower)
            set(shader_model "${shader_stage_lower}_5_0")
            add_custom_command(
                OUTPUT "${shader_header}"
                COMMAND "${FXC_EXECUTABLE}" "${shader_source}"
                    -E "main"
                    -Vn "${shader}_bytecode_dx"
                    -T "${shader_model}"
                    -Fh "${shader_header}"
                    -nologo
                DEPENDS "${shader_source}"
                VERBATIM
            )
            list(APPEND BOAT_GENERATED_SHADER_HEADERS "${shader_header}")
        endforeach()

        add_custom_target(WaveWorksDrivingViewShaders
            DEPENDS
                ${WAVEWORKS_GENERATED_SHADER_HEADERS}
                ${BOAT_GENERATED_SHADER_HEADERS}
        )

        add_executable(WaveWorksDrivingViewD3D11
            samples/WaveWorksDrivingViewD3D11.cpp
            "${WaveWorksSDK_SOURCE_DIR}/Camera.cpp"
            "${WaveWorksSDK_SOURCE_DIR}/ocean_renderer.cpp"
            "${WaveWorksSDK_SOURCE_DIR}/sky_renderer.cpp"
            "${WaveWorksSDK_SOURCE_DIR}/test_util.cpp"
        )

        add_dependencies(WaveWorksDrivingViewD3D11 WaveWorksDrivingViewShaders)
        target_include_directories(WaveWorksDrivingViewD3D11
            PRIVATE
                "${WaveWorksSDK_SOURCE_DIR}"
                "${WAVEWORKS_GENERATED_SHADER_ROOT}"
                "${BOAT_GENERATED_SHADER_DIR}"
        )
        target_compile_definitions(WaveWorksDrivingViewD3D11
            PRIVATE
                WIN32_LEAN_AND_MEAN
                NOMINMAX
                USE_DX=1
                USE_DX11=1
                USE_DX12=0
                USE_VK=0
                WAVEWORKS_DYNAMIC_BUILD=1
                BOATPHYSICS_ASSET_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/assets"
        )
        target_link_libraries(WaveWorksDrivingViewD3D11
            PRIVATE
                BoatPhysics
                "${WaveWorksSDK_BIN_DIR}/NVWaveWorks_shared.lib"
                "${WaveWorksSDK_LIB_DIR}/nvrhi_d3d11.lib"
                "${WaveWorksSDK_LIB_DIR}/applib_d3d11.lib"
                "${WaveWorksSDK_LIB_DIR}/glfw3.lib"
                d3d11
                dxgi
                dxguid
                d3dcompiler
                shcore
                user32
                gdi32
                shell32
        )
        set_target_properties(WaveWorksDrivingViewD3D11 PROPERTIES
            VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:WaveWorksDrivingViewD3D11>"
        )
        add_custom_command(TARGET WaveWorksDrivingViewD3D11 POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${WaveWorksSDK_BIN_DIR}/NVWaveWorks_shared.dll"
                "$<TARGET_FILE_DIR:WaveWorksDrivingViewD3D11>/NVWaveWorks_shared.dll"
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${WaveWorksSDK_BIN_DIR}/NVWaveWorks_shared.d3d11.dll"
                "$<TARGET_FILE_DIR:WaveWorksDrivingViewD3D11>/NVWaveWorks_shared.d3d11.dll"
            COMMAND ${CMAKE_COMMAND} -E copy_directory
                "${WaveWorksSDK_MEDIA_DIR}"
                "$<TARGET_FILE_DIR:WaveWorksDrivingViewD3D11>/media"
            VERBATIM
        )
    endif()
endif()

if(WIN32)
    add_executable(CustomOceanDrivingViewD3D11 WIN32
        samples/CustomOceanDrivingViewD3D11.cpp
    )

    target_link_libraries(CustomOceanDrivingViewD3D11
        PRIVATE
            BoatPhysics
            d3d11
            dxgi
            dxguid
            d3dcompiler
            user32
            gdi32
            shell32
    )
    target_compile_definitions(CustomOceanDrivingViewD3D11
        PRIVATE
            WIN32_LEAN_AND_MEAN
            NOMINMAX
            BOATPHYSICS_ASSET_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/assets"
    )

    add_executable(PlayableBoatPrototypeWin32
        samples/PlayableBoatPrototypeWin32.cpp
    )

    target_link_libraries(PlayableBoatPrototypeWin32 PRIVATE BoatPhysics user32 gdi32)
    target_compile_definitions(PlayableBoatPrototypeWin32
        PRIVATE
            BOATPHYSICS_ASSET_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/assets"
    )
endif()

enable_testing()
add_test(NAME BoatHydroControllerTests COMMAND BoatHydroControllerTests)
add_test(NAME BoatWaterVfxTests COMMAND BoatWaterVfxTests)
add_test(NAME BoatVisualContactTests COMMAND BoatVisualContactTests)
add_test(NAME CustomOceanTests COMMAND CustomOceanTests)
add_test(NAME BoatHandlingBenchmark COMMAND BoatHandlingBenchmark)
add_test(NAME WaterVisualProbe COMMAND WaterVisualProbe "${CMAKE_CURRENT_BINARY_DIR}/water_visual_probe.bmp")
