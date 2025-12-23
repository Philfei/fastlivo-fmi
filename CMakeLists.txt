cmake_minimum_required(VERSION 3.16)
project(fastlivo_fmi LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_BUILD_TYPE "Release")

option(BUILD_TESTS "Build test executables" OFF)

# set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Specific settings for Release build
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(arm|aarch64|ARM|AARCH64)")
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
    # 64-bit ARM optimizations (e.g., RK3588 and Jetson Orin NX)
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3 -mcpu=native -mtune=native -ffast-math")
    message(STATUS "Using 64-bit ARM optimizations: -O3 -mcpu=native -mtune=native -ffast-math")
  else()
    # 32-bit ARM optimizations with NEON support
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3 -mcpu=native -mtune=native -mfpu=neon -ffast-math")
    message(STATUS "Using 32-bit ARM optimizations: -O3 -mcpu=native -mtune=native -mfpu=neon -ffast-math")
  endif()
  add_definitions(-DARM_ARCH)
else()
  # x86-64 (Intel/AMD) optimizations
  set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3 -march=native -mtune=native -funroll-loops")
  message(STATUS "Using general x86 optimizations: -O3 -march=native -mtune=native -funroll-loops") 
  add_definitions(-DX86_ARCH)
endif()


find_package(Protobuf REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig)
find_package(mimalloc QUIET)
if(mimalloc_FOUND)
    message(STATUS "mimalloc found")
else()
    message(STATUS "mimalloc not found, proceeding without it")
endif()

set(ZMQ_LIBS "")
set(ZMQ_INCLUDES "")
if(PkgConfig_FOUND)
    pkg_check_modules(ZMQ libzmq)
    if(ZMQ_FOUND)
        list(APPEND ZMQ_LIBS ${ZMQ_LIBRARIES})
        list(APPEND ZMQ_INCLUDES ${ZMQ_INCLUDE_DIRS})
    endif()
endif()
if(ZMQ_LIBS STREQUAL "")
    find_library(ZMQ_LIB NAMES zmq)
    if(NOT ZMQ_LIB)
        message(FATAL_ERROR "ZeroMQ library not found. Please install libzmq-dev.")
    endif()
    list(APPEND ZMQ_LIBS ${ZMQ_LIB})
endif()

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
set(PROTO_GEN_DIR ${CMAKE_BINARY_DIR}/generated)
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

# Set generated files properties
set_source_files_properties(${PROTO_SRCS} ${PROTO_HDRS} PROPERTIES GENERATED TRUE)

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
    src/core/voxel_map.cpp
    src/data/a13_zmq_data.cpp
    src/data/read_data.cpp
    src/data/base_data.cpp
    src/tools/read_config.cpp
    src/tools/logger.cpp
    src/tools/pulish_result.cpp
    web/web_server.cpp
)

add_executable(fastlivo-fmi ${SRC_FILES})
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

# Link mimalloc if found
if(mimalloc_FOUND)
  target_link_libraries(fastlivo-fmi mimalloc)
endif()

if(BUILD_TESTS)
    find_package(PCL REQUIRED)
    add_executable(test_pointcloud src/test/test_pointcloud.cpp)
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
        src/core/voxel_map.cpp
        src/data/read_data.cpp
        src/data/base_data.cpp
        src/tools/read_config.cpp
        src/tools/logger.cpp
    )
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

    # add_executable(test_state_estimation
    #     src/test/test_state_estimation.cpp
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
