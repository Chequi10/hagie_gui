cmake_minimum_required(VERSION 3.16)

project(hagie_gui LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)


# ============================================================
# OPCIONES
# ============================================================

option(
    HAGIE_ENABLE_ZED_SDK
    "Enable ZED SDK support"
    OFF
)

option(
    HAGIE_ENABLE_TENSORRT
    "Enable TensorRT support"
    OFF
)


find_package(Qt6 REQUIRED COMPONENTS Widgets)

# Acquisition and CPU backend helpers, beside the executable.
foreach(helper video_rgb_source onnx_inference)
    configure_file(${CMAKE_CURRENT_SOURCE_DIR}/scripts/${helper}.py
                   ${CMAKE_CURRENT_BINARY_DIR}/${helper}.py COPYONLY)
endforeach()
# Remove the obsolete video+detector helper from previous builds.
file(REMOVE ${CMAKE_CURRENT_BINARY_DIR}/rgb_video_inference.py)



# ============================================================
# EJECUTABLE PRINCIPAL
# ============================================================

add_executable(
    hagie_gui

    main.cpp

    gui/mainwindow.cpp
    gui/mainwindow.h
    gui/video_rgb_controls.cpp
    gui/video_rgb_controls.h

    gui/height_trend_widget.cpp
    gui/height_trend_widget.h

    gui/machine_reference_widget.cpp
    gui/machine_reference_widget.h

    core/hagie_state.cpp
    core/hagie_state.h
    core/height_target_controller.cpp
    core/travel_distance_tracker.cpp
    core/height_anticipation_controller.cpp

    stm32/protocol.cpp
    stm32/protocol.h

    stm32/stm32canbusif.cpp
    stm32/stm32canbusif.h

    stm32/stm32_worker.cpp
    stm32/stm32_worker.h

    vision/vision_height_source.cpp
    vision/vision_3d_processor.cpp
    vision/vision_3d_worker.cpp
    vision/simulated_point_cloud_source.cpp

    vision/zed_gmsl_point_cloud_source.cpp
    vision/zed_gmsl_point_cloud_source.h

    vision/rgb_camera_worker.cpp
    vision/rgb_camera_worker.h
    vision/rgb_frame_source.h
    vision/video_rgb_frame_source.h
    vision/simulated_rgb_frame_source.cpp
    vision/simulated_rgb_frame_source.h

    vision/zed_gmsl_rgb_frame_source.cpp
    vision/zed_gmsl_rgb_frame_source.h

    vision/zed_gmsl_rgb_only_frame_source.cpp
    vision/zed_gmsl_rgb_only_frame_source.h

    ai/tassel_detector.cpp
    ai/tassel_detector.h
    ai/tassel_counter.cpp
    ai/tassel_counter.h
    ai/tassel_verifier.cpp
    ai/tassel_verifier.h

    ai/tensorrt_tassel_detector.cpp
    ai/tensorrt_tassel_detector.h
    ai/tensorrt_compat.h

    ai/onnx_tassel_detector.cpp
    ai/onnx_tassel_detector.h

    ai/yolo_inference_worker.cpp
    ai/yolo_inference_worker.h

)


target_include_directories(
    hagie_gui
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)


target_link_libraries(
    hagie_gui
    PRIVATE
    Qt6::Widgets
)


# ============================================================
# CUDA
# ============================================================
#
# CUDA puede ser necesaria por:
#
# - ZED SDK
# - TensorRT
#
# Por eso se busca una sola vez si cualquiera
# de las dos funciones está habilitada.
#

if(HAGIE_ENABLE_ZED_SDK OR
   HAGIE_ENABLE_TENSORRT)

    message(
        STATUS
        "CUDA support REQUIRED"
    )

    find_package(
        CUDA REQUIRED
    )

endif()


# ============================================================
# ZED SDK
# ============================================================

if(HAGIE_ENABLE_ZED_SDK)

    message(
        STATUS
        "ZED SDK support ENABLED"
    )

    find_package(
        ZED REQUIRED
    )

    target_compile_definitions(
        hagie_gui
        PRIVATE
        HAGIE_ENABLE_ZED_SDK
    )

    target_include_directories(
        hagie_gui
        PRIVATE
        ${ZED_INCLUDE_DIRS}
        ${CUDA_INCLUDE_DIRS}
    )

    target_link_libraries(
        hagie_gui
        PRIVATE
        ${ZED_LIBRARIES}
        ${CUDA_LIBRARIES}
    )

else()

    message(
        STATUS
        "ZED SDK support DISABLED"
    )

endif()


# ============================================================
# TENSORRT
# ============================================================

if(HAGIE_ENABLE_TENSORRT)

    message(
        STATUS
        "TensorRT support ENABLED"
    )

    find_path(
        TENSORRT_INCLUDE_DIR
        NvInfer.h
        PATHS
        /usr/include
        /usr/include/aarch64-linux-gnu
        /usr/local/include
    )

    find_library(
        TENSORRT_LIBRARY
        nvinfer
        PATHS
        /usr/lib
        /usr/lib/aarch64-linux-gnu
        /usr/local/lib
    )

    if(NOT TENSORRT_INCLUDE_DIR OR
       NOT TENSORRT_LIBRARY)

        message(
            FATAL_ERROR
            "TensorRT not found"
        )

    endif()

    target_compile_definitions(
        hagie_gui
        PRIVATE
        HAGIE_ENABLE_TENSORRT
    )

    target_include_directories(
        hagie_gui
        PRIVATE
        ${TENSORRT_INCLUDE_DIR}
        ${CUDA_INCLUDE_DIRS}
    )

    target_link_libraries(
        hagie_gui
        PRIVATE
        ${TENSORRT_LIBRARY}
        ${CUDA_LIBRARIES}
    )

else()

    message(
        STATUS
        "TensorRT support DISABLED"
    )

endif()


# ============================================================
# TEST VISION 3D PROCESSOR
# ============================================================

add_executable(
    vision_3d_processor_test

    tests/vision_3d_processor_test.cpp

    vision/vision_3d_processor.cpp
)


target_include_directories(
    vision_3d_processor_test
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)


# ============================================================
# TEST VISION 3D WORKER
# ============================================================

add_executable(
    vision_3d_worker_test

    tests/vision_3d_worker_test.cpp
    tests/synthetic_point_cloud_source_test.cpp

    core/hagie_state.cpp

    vision/vision_height_source.cpp
    vision/vision_3d_processor.cpp
    vision/vision_3d_worker.cpp
)


target_include_directories(
    vision_3d_worker_test
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)


# ============================================================
# TEST RGB CAMERA WORKER
# ============================================================

add_executable(
    rgb_camera_worker_test

    tests/rgb_camera_worker_test.cpp

    vision/rgb_camera_worker.cpp
    vision/simulated_rgb_frame_source.cpp
)


target_include_directories(
    rgb_camera_worker_test
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)


# ============================================================
# TEST TASSEL DETECTOR
# ============================================================

add_executable(
    tassel_detector_test

    tests/tassel_detector_test.cpp

    ai/tassel_detector.cpp

    vision/simulated_rgb_frame_source.cpp
)


target_include_directories(
    tassel_detector_test
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)


# ============================================================
# TEST TASSEL COUNTER
# ============================================================

add_executable(
    tassel_counter_test

    tests/tassel_counter_test.cpp

    ai/tassel_counter.cpp
)


target_include_directories(
    tassel_counter_test
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)


# ============================================================
# TEST TASSEL VERIFIER
# ============================================================

add_executable(
    tassel_verifier_test

    tests/tassel_verifier_test.cpp

    ai/tassel_verifier.cpp
)


target_include_directories(
    tassel_verifier_test
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# ============================================================
# TEST HEIGHT TREND
# ============================================================

add_executable(
    height_trend_test

    tests/height_trend_test.cpp

    gui/height_trend_widget.cpp
    gui/height_trend_widget.h
)


target_include_directories(
    height_trend_test
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)


target_link_libraries(
    height_trend_test
    PRIVATE
    Qt6::Widgets
)
# RGB video source replacement and restoration.
add_executable(video_rgb_frame_source_test
    tests/video_rgb_frame_source_test.cpp
    vision/rgb_camera_worker.cpp
    vision/simulated_rgb_frame_source.cpp)
target_include_directories(video_rgb_frame_source_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

# Common inference worker: RGB-only input, frame interval and lifecycle.
find_package(Threads REQUIRED)
add_executable(yolo_rgb_pipeline_test
    tests/yolo_rgb_pipeline_test.cpp tests/onnx_detector_stub.cpp
    ai/yolo_inference_worker.cpp ai/tensorrt_tassel_detector.cpp ai/tassel_detector.cpp
    vision/rgb_camera_worker.cpp vision/vision_3d_worker.cpp
    vision/vision_3d_processor.cpp vision/vision_height_source.cpp core/hagie_state.cpp)
target_include_directories(yolo_rgb_pipeline_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(yolo_rgb_pipeline_test PRIVATE Threads::Threads)

# Exercise the real QProcess transport with a tiny deterministic detector.
add_executable(onnx_transport_test tests/onnx_transport_test.cpp
    ai/onnx_tassel_detector.cpp ai/tassel_detector.cpp)
target_include_directories(onnx_transport_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(onnx_transport_test PRIVATE Qt6::Core)


# Prueba de grabaciones TUM RGB-D: Qt existente, sin SDK ZED ni OpenCV C++.
target_sources(hagie_gui PRIVATE
    vision/tum_rgbd_point_cloud_source.cpp
    vision/tum_rgbd_point_cloud_source.h
    gui/rgbd_playback_dialog.cpp
    gui/rgbd_playback_dialog.h)

add_executable(tum_rgbd_playback_test
    tests/tum_rgbd_playback_test.cpp
    vision/tum_rgbd_point_cloud_source.cpp
    vision/vision_3d_processor.cpp)
target_include_directories(tum_rgbd_playback_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(tum_rgbd_playback_test PRIVATE Qt6::Widgets)


# Referencia de mesa para la prueba RGB-D; no modifica el procesador original.
target_sources(hagie_gui PRIVATE vision/rgbd_reference_plane.h)
add_executable(rgbd_reference_plane_test
    tests/rgbd_reference_plane_test.cpp
    vision/vision_3d_processor.cpp)
target_include_directories(rgbd_reference_plane_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
set_target_properties(rgbd_reference_plane_test PROPERTIES
    AUTOMOC OFF AUTOUIC OFF AUTORCC OFF)

# Reproduccion de grabaciones ZED SVO/SVO2.
target_sources(hagie_gui PRIVATE
    vision/zed_svo_point_cloud_source.cpp
    vision/zed_svo_point_cloud_source.h
)

# Qt Core requerido por la proyeccion de regiones 3D.
target_link_libraries(vision_3d_worker_test PRIVATE Qt6::Core)
target_link_libraries(yolo_rgb_pipeline_test PRIVATE Qt6::Core)
