cmake_minimum_required(VERSION 3.22)
project(rmcs_auto_aim_v2_tests)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(RMCS_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/..")
set(RMCS_SRC_DIR "${RMCS_SOURCE_DIR}/src")

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
find_package(rclcpp REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rmcs_msgs REQUIRED)

find_package(yaml-cpp REQUIRED)
find_package(OpenVINO REQUIRED)
find_package(OpenCV 4.5 REQUIRED)

include_directories(
    ${RMCS_SRC_DIR}
    ${hikcamera_INCLUDE_DIRS}
    ${rclcpp_INCLUDE_DIRS}
    ${visualization_msgs_INCLUDE_DIRS}
    ${geometry_msgs_INCLUDE_DIRS}
    ${rmcs_msgs_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
)

set(TEST_DIR ${CMAKE_CURRENT_SOURCE_DIR})

# Duck
ament_add_gtest(
    test_duck_type
    ${TEST_DIR}/duck_type.cpp
)

# Serializable
ament_add_gtest(
    test_serializable
    ${TEST_DIR}/serializable.cpp
)
target_link_libraries(
    test_serializable
    rclcpp::rclcpp
    yaml-cpp::yaml-cpp
)

# Interprocess
ament_add_gtest(
    test_interprocess
    ${TEST_DIR}/interprocess.cpp
)

# Model Infer
ament_add_gtest(
    test_model_infer
    ${TEST_DIR}/model_infer.cpp
    ${RMCS_SRC_DIR}/module/detector/armor_detection.cpp
)
target_link_libraries(
    test_model_infer
    yaml-cpp::yaml-cpp
    openvino::runtime
    ${OpenCV_LIBRARIES}
)

# Device Id
ament_add_gtest(
    test_device_id
    ${TEST_DIR}/device_id.cpp
)

# Solve pnp
ament_add_gtest(
    test_solve_pnp
    ${TEST_DIR}/solve_pnp.cpp
    ${RMCS_SRC_DIR}/utility/math/solve_pnp/pnp_solution.cpp
    ${RMCS_SRC_DIR}/utility/math/solve_pnp/yaw_optimizer.cpp
    ${RMCS_SRC_DIR}/utility/math/reprojection.cpp
    ${RMCS_SRC_DIR}/utility/math/camera.cpp
    ${RMCS_SRC_DIR}/module/detector/armor_detection.cpp
)
ament_target_dependencies(
    test_solve_pnp
    rclcpp
    visualization_msgs
    geometry_msgs
)
target_link_libraries(
    test_solve_pnp
    ${OpenCV_LIBRARIES}
    openvino::runtime
    yaml-cpp::yaml-cpp
)

# Static TF
ament_add_gtest(
    test_static_tf
    ${TEST_DIR}/static_tf.cpp
    ${RMCS_SRC_DIR}/utility/panic.cpp
)
target_link_libraries(
    test_static_tf
    yaml-cpp::yaml-cpp
)

# Transform Communication
ament_add_gtest(
    test_transform_communication
    ${TEST_DIR}/transform_communication.cpp
)

# Repeat
ament_add_gtest(
    test_repeat
    ${TEST_DIR}/repeat.cpp
)

# Outpost Layout
ament_add_gtest(
    test_outpost_layout
    ${TEST_DIR}/outpost_layout.cpp
    ${RMCS_SRC_DIR}/utility/math/outpost_layout.cpp
    ${RMCS_SRC_DIR}/utility/math/pinhole.cpp
    ${RMCS_SRC_DIR}/utility/math/camera.cpp
)
target_link_libraries(
    test_outpost_layout
    ${OpenCV_LIBRARIES}
)

# Pinhole & Gated Update
ament_add_gtest(
    test_pinhole
    ${TEST_DIR}/pinhole.cpp
    ${RMCS_SRC_DIR}/utility/math/outpost_layout.cpp
    ${RMCS_SRC_DIR}/utility/math/pinhole.cpp
    ${RMCS_SRC_DIR}/utility/math/camera.cpp
    ${RMCS_SRC_DIR}/utility/math/reprojection.cpp
)
target_link_libraries(
    test_pinhole
    ${OpenCV_LIBRARIES}
)

# Outpost2d 7-Hypothesis Tracker
ament_add_gtest(
    test_outpost2d
    ${TEST_DIR}/outpost2d.cpp
    ${RMCS_SRC_DIR}/module/tracker/model/outpost2d.cpp
    ${RMCS_SRC_DIR}/module/tracker/model/outpost2d_branch.cpp
    ${RMCS_SRC_DIR}/module/tracker/model/outpost2d_seed.cpp
    ${RMCS_SRC_DIR}/utility/math/outpost_layout.cpp
    ${RMCS_SRC_DIR}/utility/math/pinhole.cpp
    ${RMCS_SRC_DIR}/utility/math/camera.cpp
    ${RMCS_SRC_DIR}/utility/math/reprojection.cpp
    ${RMCS_SRC_DIR}/utility/math/solve_pnp/pnp_solution.cpp
    ${RMCS_SRC_DIR}/utility/math/solve_pnp/yaw_optimizer.cpp
)
target_link_libraries(
    test_outpost2d
    ${OpenCV_LIBRARIES}
)

# Rune
# ament_add_gtest(
#     test_rune
#     ${TEST_DIR}/rune.cpp
#     ${RMCS_SRC_DIR}/module/detector/rune.cpp
# )
# target_link_libraries(
#     test_rune
#     ${OpenCV_LIBRARIES}
# )
