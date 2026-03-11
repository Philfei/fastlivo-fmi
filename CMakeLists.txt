cmake_minimum_required(VERSION 3.16)
project(fastlivo_fmi LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_BUILD_TYPE "Release")

option(BUILD_TESTS "Build test executables" OFF)
option(USE_MIMALLOC "Use mimalloc to override default allocator" ON)
option(USE_NATIVE_ARCH "Use -mcpu/-mtune or -march/-mtune native when not cross-compiling" ON)
set(ARM_CPU "cortex-a76.cortex-a55" CACHE STRING "ARM cpu for -mcpu (e.g., cortex-a76.cortex-a55 for RK3588).")
set(ARM_TUNE "cortex-a76" CACHE STRING "ARM tune for -mtune (e.g., cortex-a76).")
set(X86_ARCH "" CACHE STRING "x86 arch for -march (e.g., x86-64-v3).")
set(X86_TUNE "" CACHE STRING "x86 tune for -mtune (e.g., generic).")

if(USE_MIMALLOC)
  set(MIMALLOC_ROOT "${PROJECT_SOURCE_DIR}/thirdparty/mimalloc-2.1.6")
  set(MI_BUILD_SHARED OFF CACHE BOOL "" FORCE)
  set(MI_BUILD_STATIC ON CACHE BOOL "" FORCE)
  set(MI_BUILD_OBJECT OFF CACHE BOOL "" FORCE)
  set(MI_BUILD_TESTS OFF CACHE BOOL "" FORCE)
  set(MI_OVERRIDE ON CACHE BOOL "" FORCE)
  add_subdirectory("${MIMALLOC_ROOT}" EXCLUDE_FROM_ALL)

  function(enable_mimalloc target_name)
    target_link_libraries(${target_name} PRIVATE mimalloc-static)
  endfunction()
endif()


if(CMAKE_CROSSCOMPILING)
  include(${CMAKE_SOURCE_DIR}/cmake/cross-compile.cmake)
else()
  include(${CMAKE_SOURCE_DIR}/cmake/native-build.cmake)
endif()


find_package(Protobuf REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig)

set(ZMQ_LIBS "")
set(ZMQ_INCLUDES "")
find_library(ZMQ_LIB NAMES zmq)
if(NOT ZMQ_LIB)
    message(FATAL_ERROR "ZeroMQ library not found. Please install libzmq-dev.")
endif()
list(APPEND ZMQ_LIBS ${ZMQ_LIB})


# fmt and fmtlog (vendored to avoid building extra tests)
add_library(fmt_ext STATIC
    thirdparty/fmtlog/fmt/src/format.cc
    thirdparty/fmtlog/fmt/src/os.cc
)
target_include_directories(fmt_ext PUBLIC thirdparty/fmtlog/fmt/include)

add_library(fmtlog_ext STATIC thirdparty/fmtlog/fmtlog.cc)
target_include_directories(fmtlog_ext PUBLIC thirdparty/fmtlog thirdparty/fmtlog/fmt/include)
target_link_libraries(fmtlog_ext PUBLIC fmt_ext Threads::Threads)

# Proto files
set(PROTO_FILES
    ${CMAKE_SOURCE_DIR}/protobuf/Common.proto
    ${CMAKE_SOURCE_DIR}/protobuf/GnssMsg.proto
    ${CMAKE_SOURCE_DIR}/protobuf/ImuMsg.proto
    ${CMAKE_SOURCE_DIR}/protobuf/LivoxMsg.proto
    ${CMAKE_SOURCE_DIR}/protobuf/RawImageMsg.proto
    ${CMAKE_SOURCE_DIR}/protobuf/CompressedImageMsg.proto
)

# Generate proto files in build directory
set(PROTO_GEN_DIR ${CMAKE_BINARY_DIR}/progen)
file(MAKE_DIRECTORY ${PROTO_GEN_DIR})

# Configure protobuf generation
set(PROTOBUF_GENERATE_CPP_APPEND_PATH OFF)
foreach(PROTO_FILE ${PROTO_FILES})
    get_filename_component(PROTO_NAME ${PROTO_FILE} NAME_WE)
    list(APPEND PROTO_SRCS "${PROTO_GEN_DIR}/${PROTO_NAME}.pb.cc")
    list(APPEND PROTO_HDRS "${PROTO_GEN_DIR}/${PROTO_NAME}.pb.h")
endforeach()

# Custom command to generate proto files
add_custom_command(
    OUTPUT ${PROTO_SRCS} ${PROTO_HDRS}
    COMMAND ${Protobuf_PROTOC_EXECUTABLE}
    ARGS --cpp_out ${PROTO_GEN_DIR} -I ${CMAKE_SOURCE_DIR}/protobuf ${PROTO_FILES}
    DEPENDS ${PROTO_FILES}
    COMMENT "Generating protobuf files"
    VERBATIM
)


add_library(proto_objs STATIC ${PROTO_SRCS})
target_include_directories(proto_objs PUBLIC ${PROTO_GEN_DIR} ${Protobuf_INCLUDE_DIRS})
target_link_libraries(proto_objs PUBLIC protobuf::libprotobuf)

# Copy config files to build directory
add_custom_target(copy_config ALL
    COMMAND ${CMAKE_COMMAND} -E copy_directory
    ${CMAKE_SOURCE_DIR}/config
    ${CMAKE_BINARY_DIR}/config
)

# Copy web files to build directory
add_custom_target(copy_web ALL
    COMMAND ${CMAKE_COMMAND} -E copy_directory
    ${CMAKE_SOURCE_DIR}/web
    ${CMAKE_BINARY_DIR}/web
)

set(SRC_FILES
    src/app/main.cpp
    src/core/imu.cpp
    src/core/lio.cpp
    src/core/voxel_octotree.cpp
    src/core/voxel_map.cpp
    src/data/a13_zmq_data.cpp
    src/data/read_data.cpp
    src/data/base_data.cpp
    src/tools/read_config.cpp
    src/tools/logger.cpp
    src/tools/pulish_result.cpp
    src/tools/pcd_tool.cpp
    web/web_server.cpp
)

add_executable(fastlivo-fmi ${SRC_FILES})
if(USE_MIMALLOC)
  enable_mimalloc(fastlivo-fmi)
endif()
target_include_directories(fastlivo-fmi PRIVATE
    thirdparty
    ${CMAKE_SOURCE_DIR}
    src
    src/core
    src/core/common
    src/data
    src/tools
    ${PROTO_GEN_DIR}
    thirdparty/fmtlog
    thirdparty/fmtlog/fmt/include
    ${ZMQ_INCLUDES}
    ${PROJECT_SOURCE_DIR}/thirdparty
    ${PROJECT_SOURCE_DIR}/thirdparty/Eigen
)
target_link_libraries(fastlivo-fmi PRIVATE
    proto_objs
    fmtlog_ext
    ${ZMQ_LIBS}
    Threads::Threads
)


if(BUILD_TESTS)
    find_package(PCL REQUIRED)
    add_executable(test_pointcloud src/test/test_pointcloud.cpp)
    if(USE_MIMALLOC)
        enable_mimalloc(test_pointcloud)
    endif()
    target_include_directories(test_pointcloud PRIVATE
        thirdparty
        ${CMAKE_SOURCE_DIR}
        src
        src/core
        src/core/common
    )
    target_link_libraries(test_pointcloud PRIVATE
        fmtlog_ext
        Threads::Threads
        ${PCL_LIBRARIES}
    )

    add_executable(test_downsample
        src/test/test_downsample.cpp
        src/core/imu.cpp
        src/core/lio.cpp
        src/core/voxel_octotree.cpp
        src/core/voxel_map.cpp
        src/data/read_data.cpp
        src/data/base_data.cpp
        src/tools/pcd_tool.cpp
        src/tools/read_config.cpp
        src/tools/logger.cpp
    )
    if(USE_MIMALLOC)
        enable_mimalloc(test_downsample)
    endif()
    target_include_directories(test_downsample PRIVATE
        thirdparty
        ${CMAKE_SOURCE_DIR}
        src
        src/core
        src/core/common
        src/data
        src/tools
        ${PROTO_GEN_DIR}
        thirdparty/fmtlog
        thirdparty/fmtlog/fmt/include
        ${PROJECT_SOURCE_DIR}/thirdparty
        ${PROJECT_SOURCE_DIR}/thirdparty/Eigen
        ${PCL_INCLUDE_DIRS}
    )
    target_link_libraries(test_downsample PRIVATE
        proto_objs
        fmtlog_ext
        Threads::Threads
        ${PCL_LIBRARIES}
    )
    target_compile_definitions(test_downsample PRIVATE
        EIGEN_MAX_ALIGN_BYTES=16
        EIGEN_MAX_STATIC_ALIGN_BYTES=16
        PCL_NO_PRECOMPILE
    )

    add_executable(test_downsample2
        src/test/test_downsample2.cpp
        src/data/read_data.cpp
        src/data/base_data.cpp
        src/tools/read_config.cpp
        src/tools/logger.cpp
    )
    if(USE_MIMALLOC)
        enable_mimalloc(test_downsample2)
    endif()
    target_include_directories(test_downsample2 PRIVATE
        thirdparty
        ${CMAKE_SOURCE_DIR}
        src
        src/core
        src/core/common
        src/data
        src/tools
        ${PROTO_GEN_DIR}
        thirdparty/fmtlog
        thirdparty/fmtlog/fmt/include
        ${PROJECT_SOURCE_DIR}/thirdparty
        ${PROJECT_SOURCE_DIR}/thirdparty/Eigen
        ${PCL_INCLUDE_DIRS}
    )
    target_link_libraries(test_downsample2 PRIVATE
        proto_objs
        fmtlog_ext
        Threads::Threads
        ${PCL_LIBRARIES}
    )
    target_compile_definitions(test_downsample2 PRIVATE
        EIGEN_MAX_ALIGN_BYTES=16
        EIGEN_MAX_STATIC_ALIGN_BYTES=16
        PCL_NO_PRECOMPILE
    )

    # add_executable(test_imu
    #     src/test/test_imu.cpp
    #     src/core/imu.cpp
    # )
    # target_include_directories(test_imu PRIVATE
    #     thirdparty
    #     ${CMAKE_SOURCE_DIR}
    #     src
    #     src/core
    #     src/core/common
    #     src/data
    #     src/tools
    #     ${PROTO_GEN_DIR}
    #     thirdparty/fmtlog
    #     thirdparty/fmtlog/fmt/include
    #     ${PROJECT_SOURCE_DIR}/thirdparty
    #     ${PROJECT_SOURCE_DIR}/thirdparty/Eigen
    # )
    # target_link_libraries(test_imu PRIVATE
    #     fmtlog_ext
    #     Threads::Threads
    # )

    # add_executable(test_voxel_map
    #     src/test/test_voxel_map.cpp
    #     src/core/voxel_octotree.cpp
    #     src/core/voxel_map.cpp
    #     src/tools/logger.cpp
    # )
    # target_include_directories(test_voxel_map PRIVATE
    #     thirdparty
    #     ${CMAKE_SOURCE_DIR}
    #     src
    #     src/core
    #     src/core/common
    #     src/data
    #     src/tools
    #     ${PROTO_GEN_DIR}
    #     thirdparty/fmtlog
    #     thirdparty/fmtlog/fmt/include
    #     ${PROJECT_SOURCE_DIR}/thirdparty
    #     ${PROJECT_SOURCE_DIR}/thirdparty/Eigen
    # )
    # target_link_libraries(test_voxel_map PRIVATE
    #     fmtlog_ext
    #     Threads::Threads
    # )

    add_executable(test_voxel_incremental_update
        src/test/test_voxel_incremental_update.cpp
        src/core/voxel_octotree.cpp
        src/core/voxel_map.cpp
        src/tools/logger.cpp
    )
    if(USE_MIMALLOC)
        enable_mimalloc(test_voxel_incremental_update)
    endif()
    target_include_directories(test_voxel_incremental_update PRIVATE
        thirdparty
        ${CMAKE_SOURCE_DIR}
        src
        src/core
        src/core/common
        src/tools
        ${PROJECT_SOURCE_DIR}/thirdparty
        ${PROJECT_SOURCE_DIR}/thirdparty/Eigen
    )
    target_link_libraries(test_voxel_incremental_update PRIVATE
        fmtlog_ext
        Threads::Threads
    )

    # add_executable(test_state_estimation
    #     src/test/test_state_estimation.cpp
    #     src/core/voxel_octotree.cpp
    #     src/core/voxel_map.cpp
    #     src/tools/logger.cpp
    # )
    # target_include_directories(test_state_estimation PRIVATE
    #     thirdparty
    #     ${CMAKE_SOURCE_DIR}
    #     src
    #     src/core
    #     src/core/common
    #     src/data
    #     src/tools
    #     ${PROTO_GEN_DIR}
    #     thirdparty/fmtlog
    #     thirdparty/fmtlog/fmt/include
    #     ${PROJECT_SOURCE_DIR}/thirdparty
    #     ${PROJECT_SOURCE_DIR}/thirdparty/Eigen
    # )
    # target_link_libraries(test_state_estimation PRIVATE
    #     fmtlog_ext
    #     Threads::Threads
    # )

    # add_executable(test_imu_state
    #     src/test/test_imu_state.cpp
    #     src/core/imu.cpp
    #     src/core/lio.cpp
    #     src/core/voxel_octotree.cpp
    #     src/core/voxel_map.cpp
    #     src/tools/logger.cpp
    # )
    # target_include_directories(test_imu_state PRIVATE
    #     thirdparty
    #     ${CMAKE_SOURCE_DIR}
    #     src
    #     src/core
    #     src/core/common
    #     src/data
    #     src/tools
    #     ${PROTO_GEN_DIR}
    #     thirdparty/fmtlog
    #     thirdparty/fmtlog/fmt/include
    #     ${PROJECT_SOURCE_DIR}/thirdparty
    #     ${PROJECT_SOURCE_DIR}/thirdparty/Eigen
    # )
    # target_link_libraries(test_imu_state PRIVATE
    #     fmtlog_ext
    #     Threads::Threads
    # )
endif()
