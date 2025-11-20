
# Defines the minimum version of CMake required
cmake_minimum_required(VERSION 3.18.0)

# Set general build settings
set(BUILD_SHARED_LIBS OFF)
set(CMAKE_MODULE_PATH "${CMAKE_SOURCE_DIR}/CMake")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/bin")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/bin")
set(CMAKE_FIND_LIBRARY_SUFFIXES ".a" ".lib")

# If using a specific version of the MSVC compiler
if (MSVC_VERSION GREATER_EQUAL "1900")
    include(CheckCXXCompilerFlag)
    CHECK_CXX_COMPILER_FLAG("/std:c++latest" _cpp_latest_flag_supported)
    if (_cpp_latest_flag_supported)
        add_compile_options("/std:c++latest")
    endif()
endif()

# Set the default build to release mode
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release")
endif()

# Set the compiler flags based on the operating system and build type
if(UNIX)
    if(${CMAKE_BUILD_TYPE} STREQUAL "Release")
        set(CMAKE_CXX_FLAGS "-O3")
    elseif(${CMAKE_BUILD_TYPE} STREQUAL "Debug")
        set(CMAKE_CXX_FLAGS "-g")
    else()
        message(FATAL_ERROR "Build type unsupported - Stopping build")
    endif()
    set(CMAKE_EXE_LINKER_FLAGS "-pthread")
elseif(WIN32 OR MSVC)
    if(${CMAKE_BUILD_TYPE} STREQUAL "Release")
        set(CMAKE_CXX_FLAGS "/DWIN32 /D_WINDOWS /W3 /GR /EHsc /MD /O2 /Ob2")
    elseif(${CMAKE_BUILD_TYPE} STREQUAL "Debug")
        set(CMAKE_CXX_FLAGS "/DWIN32 /D_WINDOWS /W3 /GR /EHsc /MDd /Zi /Ob0 /Od /RTC1")
    else()
        message(FATAL_ERROR "Build type unsupported - Stopping build")
    endif()
else()
    message(FATAL_ERROR "Operating system unsupported - Stopping build")
endif()

# Set compiler settings
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)
set(MACOSX_DEPLOYMENT_TARGET 10.12)

# Defines the program and its version
set(VERSION_MAJOR 0)
set(VERSION_MINOR 2)
set(VERSION_PATCH 0)
project(ArcaWave VERSION ${VERSION_MAJOR}.${VERSION_MINOR}.${VERSION_PATCH})
add_definitions(-DVERSION_MAJOR=${VERSION_MAJOR})
add_definitions(-DVERSION_MINOR=${VERSION_MINOR})
add_definitions(-DVERSION_PATCH=${VERSION_PATCH})

# Set CMake to use the new version of several policies
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()
if(POLICY CMP0077)
    cmake_policy(SET CMP0077 NEW)
endif()
if(POLICY CMP0079)
  cmake_policy(SET CMP0079 NEW)
endif()
if(POLICY CMP0104)
  cmake_policy(SET CMP0104 NEW)
endif()

# Enable CUDA if installed
include(CheckLanguage)
check_language(CUDA)

# If CUDA is enabled, set compiler settings accordingly
if(CMAKE_CUDA_COMPILER)
    enable_language(CUDA)
    ADD_DEFINITIONS(-DUSE_CUDA)
    set(CMAKE_CUDA_STANDARD 17)
    set(CMAKE_CUDA_STANDARD_REQUIRED TRUE)
    set(CMAKE_CUDA_SEPARABLE_COMPILATION ON)
    find_package(CUDAToolkit)
    include_directories(${CMAKE_CUDA_TOOLKIT_INCLUDE_DIRECTORIES})
    include_directories(${CMAKE_SOURCE_DIR}/lib/cuda-api-wrappers/src)

    # Build and include optix and supporting UTILS
    set(OptiX_INCLUDE ${CMAKE_SOURCE_DIR}/lib/nvidia/include)
    add_subdirectory(${CMAKE_SOURCE_DIR}/lib/nvidia EXCLUDE_FROM_ALL)
    include_directories(${CMAKE_SOURCE_DIR}/lib/nvidia)
    include_directories(${OptiX_INCLUDE})
endif()

# Include internal headers and library headers
include_directories(${CMAKE_SOURCE_DIR}/base/include)
include_directories(${CMAKE_SOURCE_DIR}/lib/eigen)
include_directories(${CMAKE_SOURCE_DIR}/lib/Catch2/single_include)
include_directories(${CMAKE_SOURCE_DIR}/lib/json/single_include)
include_directories(${CMAKE_SOURCE_DIR}/lib/log/include)

# Build and include Assimp
set(BUILD_ASSIMP_TOOLS ON)
set(BUILD_SHARED_LIBS OFF)
set(ASSIMP_BUILD_ZLIB ON)
add_subdirectory(${CMAKE_SOURCE_DIR}/lib/assimp ${CMAKE_CURRENT_BINARY_DIR}/assimp-build EXCLUDE_FROM_ALL)
include_directories(${CMAKE_SOURCE_DIR}/lib/assimp/include)

# Adds directories for the target builds
add_subdirectory(baking)
add_subdirectory(simulator)
add_subdirectory(tests)
