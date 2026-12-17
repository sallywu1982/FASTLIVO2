cmake_minimum_required(VERSION 3.24)
project(FAST_LIVO2_Modular VERSION 2.0 LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(MSVC)
  set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
  add_compile_options(/utf-8 /bigobj /wd4251 /wd4275 /FIcassert /MP2)
  add_compile_definitions(_CRT_SECURE_NO_WARNINGS _USE_MATH_DEFINES)
endif()
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
endif()
find_package(Eigen3 CONFIG REQUIRED)
find_package(yaml-cpp CONFIG REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree)
find_package(OpenCV REQUIRED)
find_package(OpenMP REQUIRED)

set(LIVO_OUTPUT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Output" CACHE PATH "Output root for this build")
file(TO_CMAKE_PATH "${LIVO_OUTPUT_DIR}" output_path)
add_compile_definitions(ROOT_DIR="${output_path}/")

# Common navigation state and estimator have no ROS, PCL or image types.
add_library(Common INTERFACE Common/State.h Common/utils/linear_algebra.h Common/utils/so3_math.h)
target_include_directories(Common INTERFACE Common)
target_link_libraries(Common INTERFACE Eigen3::Eigen)
add_library(Filter STATIC Filter/IFilter.h Filter/Prediction.h
  Filter/OriginalESIKF/OriginalESIKF.h Filter/OriginalESIKF/Prediction.cpp
  Filter/OriginalESIKF/LidarUpdate.cpp Filter/OriginalESIKF/VisualUpdate.cpp)
target_include_directories(Filter PUBLIC Filter Filter/OriginalESIKF)
target_link_libraries(Filter PUBLIC Common)

set(shim ThirdParty/shim)
add_library(ThirdParty STATIC
  ThirdParty/vikit/vision.cpp ThirdParty/vikit/math_utils.cpp ThirdParty/vikit/robust_cost.cpp
  ThirdParty/vikit/atan_camera.cpp ThirdParty/vikit/equidistant_camera.cpp
  ThirdParty/vikit/pinhole_camera.cpp ThirdParty/vikit/omni_camera.cpp ThirdParty/vikit/polynomial_camera.cpp
  ${shim}/sophus/so2.cpp ${shim}/sophus/so3.cpp ${shim}/sophus/se2.cpp
  ${shim}/sophus/se3.cpp ${shim}/sophus/scso3.cpp ${shim}/sophus/sim3.cpp)
target_include_directories(ThirdParty PUBLIC ${shim} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(ThirdParty PUBLIC Eigen3::Eigen ${OpenCV_LIBS})

add_library(SensorTypes INTERFACE Common/common_lib.h Common/utils/color.h
  Common/utils/types.h Common/livox_ros_driver/CustomMsg.h)
target_include_directories(SensorTypes INTERFACE ${PCL_INCLUDE_DIRS})
target_link_libraries(SensorTypes INTERFACE Common ThirdParty ${PCL_LIBRARIES} OpenMP::OpenMP_CXX)

function(livo_module name)
  add_library(${name} STATIC ${ARGN})
  target_include_directories(${name} PUBLIC ${name})
  target_link_libraries(${name} PUBLIC SensorTypes)
endfunction()

livo_module(SensorIO SensorIO/calib.cpp SensorIO/param_loader.cpp SensorIO/livo/calib.hpp
  SensorIO/livo/param_loader.hpp SensorIO/data_loaders.h SensorIO/calib_stream_loader.h
  SensorIO/calib_stream_loader.cpp SensorIO/rt_source.h
  SensorIO/file_replay_source.cpp SensorIO/file_replay_source.h SensorIO/device_source_stub.h)
target_link_libraries(SensorIO PUBLIC yaml-cpp::yaml-cpp)
# Decoder DLLs shipped in ThirdParty/calib_decoder: handed to the runtime loader as its fallback search location
target_compile_definitions(SensorIO PUBLIC LIVO_BUNDLED_DECODER_DIR="${CMAKE_CURRENT_SOURCE_DIR}/ThirdParty/calib_decoder")
livo_module(DataSync DataSync/MeasurementQueue.cpp DataSync/MeasurementQueue.h)
livo_module(INS INS/IMU_Processing.cpp INS/IMU_Processing.h INS/imu_integrator.cpp INS/livo/imu_integrator.hpp)
livo_module(Map Map/voxel_map.cpp Map/voxel_map.h)
livo_module(Lidar Lidar/preprocess.cpp Lidar/preprocess.h Lidar/LidarFrontend.h Lidar/LidarFrontend.cpp)
livo_module(Vision Vision/frame.cpp Vision/frame.h Vision/feature.h Vision/visual_point.cpp
  Vision/visual_point.h Vision/vio.cpp Vision/vio.h Vision/VisualObservation.cpp)
# Front ends depend on the estimator contract only. Fusion selects its implementation.
add_library(FilterAPI INTERFACE)
target_include_directories(FilterAPI INTERFACE Filter)
target_link_libraries(FilterAPI INTERFACE Common)
target_link_libraries(INS PUBLIC FilterAPI)
target_link_libraries(Lidar PUBLIC FilterAPI Map)
target_link_libraries(Vision PUBLIC FilterAPI Map)
livo_module(Fusion Fusion/LIVMapper.h Fusion/LIVMapper.cpp Fusion/SensorCallbacks.cpp Fusion/SceneAdapter.h)
target_link_libraries(Fusion PUBLIC DataSync INS Lidar Vision PRIVATE Filter)

set(sample_args "--ds \"${CMAKE_CURRENT_SOURCE_DIR}/Tests/synthetic\" --params \"${CMAKE_CURRENT_SOURCE_DIR}/Tests/synthetic/synthetic.yaml\" --camera \"${CMAKE_CURRENT_SOURCE_DIR}/Config/203G_26076410/camera_pinhole.yaml\"")
foreach(runner IN ITEMS replay_runner realtime_runner)
  add_executable(${runner} Main/${runner}.cpp)
  target_link_libraries(${runner} PRIVATE Fusion SensorIO)
  set_target_properties(${runner} PROPERTIES
    VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    VS_DEBUGGER_COMMAND_ARGUMENTS "${sample_args}")
endforeach()
set_property(DIRECTORY PROPERTY VS_STARTUP_PROJECT replay_runner)
add_executable(calib_test Tests/calib_test.cpp)
target_link_libraries(calib_test PRIVATE SensorIO)
# Result viewer: browses a finished run (trajectory + pcd map) in an OpenCV window; no new dependencies.
add_executable(result_viewer Main/result_viewer.cpp)
target_link_libraries(result_viewer PRIVATE SensorIO)
set_target_properties(result_viewer PROPERTIES
  VS_DEBUGGER_WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  VS_DEBUGGER_COMMAND_ARGUMENTS "--traj \"${CMAKE_CURRENT_SOURCE_DIR}/Output/Log/result/nei3_right_biaoding.txt\"")
enable_testing()
add_executable(filter_tests Tests/FilterTests.cpp)
target_link_libraries(filter_tests PRIVATE Filter)
add_test(NAME filter_equations COMMAND filter_tests)
add_executable(raw_reader_tests Tests/RawReaderTests.cpp)
target_link_libraries(raw_reader_tests PRIVATE SensorIO)
add_test(NAME raw_reader_tests COMMAND raw_reader_tests)
add_executable(config_adapt_tests Tests/ConfigAdaptTests.cpp)
target_include_directories(config_adapt_tests PRIVATE Fusion)
target_link_libraries(config_adapt_tests PRIVATE SensorIO)
add_test(NAME config_adapt_tests COMMAND config_adapt_tests)
