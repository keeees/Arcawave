
#TODO MOVE this to another fie?
macro(cuda_ptx_to_c c_var_name cu_file sources_list)
    add_library(${c_var_name}_compile OBJECT ${cu_file})
    set_property(TARGET ${c_var_name}_compile PROPERTY CUDA_PTX_COMPILATION ON)
    set_property(TARGET ${c_var_name}_compile PROPERTY CUDA_ARCHITECTURES 70)
    target_compile_options(${c_var_name}_compile PRIVATE $<$<COMPILE_LANGUAGE:CUDA>: -std=c++17 -ccbin=${CMAKE_CXX_COMPILER} -ptx -m64 --expt-relaxed-constexpr --use_fast_math -rdc=true  -lineinfo>)
    find_program(BIN2C bin2c)
    set(embedded_file ${c_var_name}.c)
    add_custom_command(
            OUTPUT ${embedded_file}
            COMMAND ${BIN2C} -c --padd 0 --type char --name ${c_var_name} $<TARGET_OBJECTS:${c_var_name}_compile> > ${embedded_file}
            DEPENDS ${c_var_name}_compile ${cu_file}
            COMMENT "compiling (and embedding ptx from) ${c_var_name}_compile"
    )
    list(APPEND ${sources_list} ${embedded_file})
endmacro()

if (CMAKE_CUDA_COMPILER)
    ##COMPILE AND EMBED PTX
    ##Files placed in /OptixDeviceSource will be compiled to ptx, and binary dump made available
    ##in a c var of the same name as file, without extensions
    file(GLOB_RECURSE ptx_sources ../base/src/Geometry/RayTracing/OptixDeviceSource/*.cu)
    foreach(ptx_source ${ptx_sources})
        get_filename_component(name ${ptx_source} NAME_WE )
        cuda_ptx_to_c(${name} ${ptx_source} EMBEDDED_PTX_FILES)
    endforeach()

    ##FIND OTHER CUDA SOURCES, EXCLUDING OPTIX PTX FILES
    set (EXCLUDE_DIR Geometry/RayTracing/OptixDeviceSource/)
    file (GLOB_RECURSE CUDA_SOURCES ../base/src/*.cu ../base/include/*.cuh)
    foreach (TMP_PATH ${CUDA_SOURCES})
        string (FIND ${TMP_PATH} ${EXCLUDE_DIR} EXCLUDE_DIR_FOUND)
        if (NOT ${EXCLUDE_DIR_FOUND} EQUAL -1)
            list (REMOVE_ITEM CUDA_SOURCES ${TMP_PATH})
        endif ()
    endforeach(TMP_PATH)

    #MANUALLY MARKS FILES TO BE PASSED TO NVCC
    set_source_files_properties(../base/src/Radar/Radiation/PlaneWave.cpp PROPERTIES LANGUAGE CUDA)
endif()

# Compiles the simulator
file(GLOB_RECURSE SOURCE_FILES ../base/src/*.cpp ../base/include/*.h main.cpp)

set(TARGET_NAME awsim)
set(${target_name_var} ${TARGET_NAME} PARENT_SCOPE)

add_executable(${TARGET_NAME} ${SOURCE_FILES} ${EMBEDDED_PTX_FILES} ${CUDA_SOURCES}  ${cmake_options})
target_link_libraries(${TARGET_NAME} assimp IrrXML)

if(CMAKE_CUDA_COMPILER)
    # SET CUDA FLAGS
    set_property(TARGET ${TARGET_NAME} PROPERTY CUDA_ARCHITECTURES 70)
    target_compile_options(${TARGET_NAME} PRIVATE $<$<COMPILE_LANGUAGE:CUDA>: -ccbin=${CMAKE_CXX_COMPILER} --expt-relaxed-constexpr -lineinfo>)

    # Link to CUDA libs
    target_link_libraries(${TARGET_NAME} ${GLFW_LIB_NAME} imgui sutil_7_sdk -ldl CUDA::cudart CUDA::cuda_driver CUDA::cufft)
endif()

# Links to pthread if on unix systems
if(UNIX)
    target_link_libraries(${TARGET_NAME} pthread)
endif()

if(UNIX AND NOT APPLE)
    target_link_libraries(${TARGET_NAME} "-Wl,--disable-new-dtags")
endif()

if(USING_GNU_CXX)
    target_link_libraries(${TARGET_NAME} m) # Explicitly link against math library (C samples don't do that by default)
endif()
