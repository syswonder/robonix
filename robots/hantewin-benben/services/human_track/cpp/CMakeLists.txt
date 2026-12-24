cmake_minimum_required(VERSION 3.16)
project(human_track_node LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2 -Wall -Wextra")

find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs dnn)

# ── CUDA runtime headers + libcudart (auto-detect) ─────────────────────────
# Override with -DCUDA_HOME=... or the CUDA_HOME environment variable.
set(_cuda_hints "")
if(DEFINED ENV{CUDA_HOME} AND NOT "$ENV{CUDA_HOME}" STREQUAL "")
    list(APPEND _cuda_hints "$ENV{CUDA_HOME}")
endif()
if(DEFINED CUDA_HOME AND NOT "${CUDA_HOME}" STREQUAL "")
    list(APPEND _cuda_hints "${CUDA_HOME}")
endif()
list(APPEND _cuda_hints /usr/local/cuda /usr)

find_path(CUDA_INCLUDE_DIR cuda_runtime.h
    HINTS ${_cuda_hints}
    PATH_SUFFIXES include)
find_path(CUDA_FP16_INCLUDE_DIR cuda_fp16.h
    HINTS ${_cuda_hints}
    PATH_SUFFIXES include)
find_library(CUDART_LIB NAMES cudart
    HINTS ${_cuda_hints}
    PATH_SUFFIXES lib64 lib
                  targets/sbsa-linux/lib
                  targets/aarch64-linux/lib
                  targets/x86_64-linux/lib)

# ── TensorRT C++ SDK (auto-detect) ─────────────────────────────────────────
# Override with -DTENSORRT_ROOT=... or the TENSORRT_ROOT environment variable.
set(_trt_hints "")
if(DEFINED ENV{TENSORRT_ROOT} AND NOT "$ENV{TENSORRT_ROOT}" STREQUAL "")
    list(APPEND _trt_hints "$ENV{TENSORRT_ROOT}")
endif()
if(DEFINED TENSORRT_ROOT AND NOT "${TENSORRT_ROOT}" STREQUAL "")
    list(APPEND _trt_hints "${TENSORRT_ROOT}")
endif()
list(APPEND _trt_hints /usr /usr/local)

find_path(NVINFER_INCLUDE_DIR NvInfer.h
    HINTS ${_trt_hints}
    PATH_SUFFIXES include aarch64-linux-gnu x86_64-linux-gnu)
find_library(NVINFER_LIB NAMES nvinfer
    HINTS ${_trt_hints}
    PATH_SUFFIXES lib lib64 aarch64-linux-gnu x86_64-linux-gnu)

if(NOT CUDA_INCLUDE_DIR OR NOT CUDA_FP16_INCLUDE_DIR OR NOT CUDART_LIB)
    message(FATAL_ERROR
        "CUDA runtime development files not found (need cuda_runtime.h, "
        "cuda_fp16.h, libcudart). Install the CUDA toolkit or pass "
        "-DCUDA_HOME=<cuda root>.")
endif()
if(NOT NVINFER_INCLUDE_DIR OR NOT NVINFER_LIB)
    message(FATAL_ERROR
        "TensorRT C++ SDK not found (need NvInfer.h and libnvinfer). "
        "Install TensorRT / libnvinfer-dev or pass -DTENSORRT_ROOT=<trt root>.")
endif()

message(STATUS "CUDA include:    ${CUDA_INCLUDE_DIR}")
message(STATUS "CUDA fp16:       ${CUDA_FP16_INCLUDE_DIR}")
message(STATUS "CUDART lib:      ${CUDART_LIB}")
message(STATUS "TensorRT include: ${NVINFER_INCLUDE_DIR}")
message(STATUS "TensorRT lib:    ${NVINFER_LIB}")
message(STATUS "OpenCV libs:     ${OpenCV_LIBS}")

add_executable(human_track_node
    src/main.cpp
    src/detector.cpp
    src/tracker.cpp
    src/controller.cpp
)

target_include_directories(human_track_node PRIVATE
    ${OpenCV_INCLUDE_DIRS}
    ${CUDA_INCLUDE_DIR}
    ${CUDA_FP16_INCLUDE_DIR}
    ${NVINFER_INCLUDE_DIR}
)

target_link_libraries(human_track_node PRIVATE
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${OpenCV_LIBS}
    ${CUDART_LIB}
    ${NVINFER_LIB}
)

install(TARGETS human_track_node RUNTIME DESTINATION bin)
