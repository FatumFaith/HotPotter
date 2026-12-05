cmake_minimum_required(VERSION 3.16)
project(hotpotter_camera LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 14)
set(ORBBEC_SDK_DIR "/opt/orbbec-sdk" CACHE PATH "Orbbec SDK root")
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_library(ORBBEC_LIBRARY OrbbecSDK PATHS "${ORBBEC_SDK_DIR}/lib" REQUIRED NO_DEFAULT_PATH)

add_executable(camera_capture native/camera_capture.cpp)
target_include_directories(camera_capture PRIVATE "${ORBBEC_SDK_DIR}/include" ${OpenCV_INCLUDE_DIRS})
target_link_libraries(camera_capture PRIVATE ${ORBBEC_LIBRARY} ${OpenCV_LIBS})
set_target_properties(camera_capture PROPERTIES BUILD_RPATH "${ORBBEC_SDK_DIR}/lib")

# 深度-彩色对齐测试：量化「按索引直接查深度」的误差
add_executable(align_test native/align_test.cpp)
target_include_directories(align_test PRIVATE "${ORBBEC_SDK_DIR}/include" ${OpenCV_INCLUDE_DIRS})
target_link_libraries(align_test PRIVATE ${ORBBEC_LIBRARY} ${OpenCV_LIBS})
set_target_properties(align_test PROPERTIES BUILD_RPATH "${ORBBEC_SDK_DIR}/lib")
