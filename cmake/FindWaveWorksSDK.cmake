set(_WAVEWORKS_SDK_CANDIDATES)

if(BOATPHYSICS_WAVEWORKS_ROOT)
    list(APPEND _WAVEWORKS_SDK_CANDIDATES "${BOATPHYSICS_WAVEWORKS_ROOT}")
endif()

if(DEFINED ENV{WAVEWORKS_SDK_DIR})
    list(APPEND _WAVEWORKS_SDK_CANDIDATES "$ENV{WAVEWORKS_SDK_DIR}")
endif()

list(APPEND _WAVEWORKS_SDK_CANDIDATES
    "C:/Users/telius/Downloads/WaveWorks_example-2.0.0-win64/WaveWorks_example-2.0.0-win64"
)

find_path(WaveWorksSDK_ROOT_DIR
    NAMES include/waveworks/GFSDK_WaveWorks.h
    PATHS ${_WAVEWORKS_SDK_CANDIDATES}
    NO_DEFAULT_PATH
)

if(NOT WaveWorksSDK_ROOT_DIR)
    find_path(WaveWorksSDK_ROOT_DIR
        NAMES include/waveworks/GFSDK_WaveWorks.h
    )
endif()

set(WaveWorksSDK_INCLUDE_DIR "${WaveWorksSDK_ROOT_DIR}/include")
set(WaveWorksSDK_SOURCE_DIR "${WaveWorksSDK_ROOT_DIR}/src")
set(WaveWorksSDK_LIB_DIR "${WaveWorksSDK_ROOT_DIR}/lib")
set(WaveWorksSDK_BIN_DIR "${WaveWorksSDK_ROOT_DIR}/bin")
set(WaveWorksSDK_MEDIA_DIR "${WaveWorksSDK_ROOT_DIR}/media")
set(WaveWorksSDK_SHADER_DIR "${WaveWorksSDK_ROOT_DIR}/src/shaders")

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(WaveWorksSDK
    REQUIRED_VARS
        WaveWorksSDK_ROOT_DIR
        WaveWorksSDK_INCLUDE_DIR
        WaveWorksSDK_SOURCE_DIR
        WaveWorksSDK_LIB_DIR
        WaveWorksSDK_BIN_DIR
        WaveWorksSDK_MEDIA_DIR
        WaveWorksSDK_SHADER_DIR
)

if(WaveWorksSDK_FOUND AND NOT TARGET WaveWorksSDK::Headers)
    add_library(WaveWorksSDK::Headers INTERFACE IMPORTED)
    set_target_properties(WaveWorksSDK::Headers PROPERTIES
        INTERFACE_INCLUDE_DIRECTORIES "${WaveWorksSDK_INCLUDE_DIR}"
    )
endif()
