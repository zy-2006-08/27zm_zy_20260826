cmake_minimum_required(VERSION 3.16)

# OpenVINO 是必需的推理后端，Jetson 还可以选用下面的 TensorRT。

# OpenVINO 路径: 允许用户通过 -DOpenVINO_DIR=... 或 export OpenVINO_DIR=... 覆盖,
# 只有两者都没设置时才回退到默认安装路径 (与根 CMakeLists 的守卫写法一致)。
# Overridable OpenVINO location: fall back to the default install path only when
# neither a cache variable nor an environment variable is provided.
if(NOT DEFINED OpenVINO_DIR AND NOT DEFINED ENV{OpenVINO_DIR})
    set(OpenVINO_DIR "/opt/intel/openvino_2024.6.0/runtime/cmake")
endif()
find_package(OpenVINO REQUIRED COMPONENTS Runtime)

# YoloSelector.cpp 只在定义了 OPENVINO_MAKE 时才会加载各模型。
add_definitions(-DOPENVINO_MAKE)

add_library(auto_aim OBJECT
    detection/ArmorData.cpp
    detection/NumberClassifier.cpp
    detection/TraditionalDetector.cpp
    detection/YoloSelector.cpp
    detection/models/YoloV5.cpp
    detection/models/YoloV8.cpp
    detection/models/YoloV8Variant.cpp
    detection/models/Yolo11.cpp
    tracking/PoseSolver.cpp
    tracking/TargetMotion.cpp
    tracking/ArmorTracker.cpp
    planning/AimPlanner.cpp
    planning/PlannerConfig.cpp
    planning/TranslationPrediction.cpp
    planning/AimPoint.cpp
    planning/GimbalMpc.cpp
    planning/GimbalFollow.cpp
    planning/FireDecision.cpp
)

# AimPlanner 使用随项目携带的第三方 MPC 求解器，保留其原始源码和构建文件。
add_subdirectory(planning/tinympc)

target_link_libraries(auto_aim io openvino::runtime tinympcstatic)

# ------------------------------------------------------------------------------
# TensorRT 后端 (只有 Jetson 有): 自动检测, 找到就编进去, 找不到静默跳过。
# x86 小电脑 OpenVINO 跑 yolov8 约 5ms; Jetson Orin NX 的 ARM CPU 跑要约 150ms,
# 必须走 GPU。YoloSelector.cpp 运行时按配置和 engine 文件是否存在决定用哪个后端。
# 不想编 TRT 可以 cmake -B build -DUSE_TENSORRT=OFF。
# ------------------------------------------------------------------------------
option(USE_TENSORRT "Build TensorRT yolov8 backend when TensorRT is found" ON)
if(USE_TENSORRT)
    find_path(TENSORRT_INCLUDE_DIR NvInfer.h PATHS /usr/include/aarch64-linux-gnu /usr/local/tensorrt/include)
    find_library(TENSORRT_INFER_LIBRARY nvinfer PATHS /usr/lib/aarch64-linux-gnu /usr/local/tensorrt/lib)
    find_package(CUDAToolkit QUIET)
endif()

if(USE_TENSORRT AND TENSORRT_INCLUDE_DIR AND TENSORRT_INFER_LIBRARY AND CUDAToolkit_FOUND)
    target_sources(auto_aim PRIVATE detection/models/YoloV8Trt.cpp)
    target_compile_definitions(auto_aim PRIVATE TENSOR_RT_MAKE)
    target_include_directories(auto_aim PRIVATE ${TENSORRT_INCLUDE_DIR})
    target_link_libraries(auto_aim ${TENSORRT_INFER_LIBRARY} CUDA::cudart)
    message(STATUS "-------------------- auto_aim: TensorRT 后端 ON (${TENSORRT_INFER_LIBRARY}) --------------------")
else()
    message(STATUS "-------------------- auto_aim: TensorRT 后端 OFF (未找到 TensorRT, 只用 OpenVINO) --------------------")
endif()
