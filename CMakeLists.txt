cmake_minimum_required(VERSION 3.10)
project(aruco_basler)


set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)


find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)


# OpenCV with ArUco (contrib) module is required
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d highgui aruco)


include_directories(
include
${OpenCV_INCLUDE_DIRS}
)


add_executable(aruco_detector_node src/aruco_detector_node.cpp)
ament_target_dependencies(aruco_detector_node
rclcpp sensor_msgs std_msgs geometry_msgs visualization_msgs
image_transport cv_bridge tf2 tf2_ros tf2_geometry_msgs)


target_link_libraries(aruco_detector_node ${OpenCV_LIBS})


install(TARGETS aruco_detector_node
DESTINATION lib/${PROJECT_NAME})


install(DIRECTORY include/
DESTINATION include)


install(DIRECTORY launch config rviz
DESTINATION share/${PROJECT_NAME})


## Optional Basler Pylon camera node
set(PYLON_ROOT $ENV{PYLON_ROOT})
if(NOT PYLON_ROOT)
  set(PYLON_ROOT "/opt/pylon")
endif()

if(EXISTS "${PYLON_ROOT}/include/pylon/PylonIncludes.h")
  message(STATUS "Found Basler Pylon SDK at ${PYLON_ROOT}")
  include_directories(${PYLON_ROOT}/include)

  # Locate likely library directories
  set(PYLON_LIB_DIRS ${PYLON_ROOT}/lib ${PYLON_ROOT}/lib64)
  foreach(dir ${PYLON_LIB_DIRS})
    if(EXISTS "${dir}")
      link_directories(${dir})
    endif()
  endforeach()

  # Collect Pylon/GenICam libraries (try both versioned and unversioned names)
  set(_pylon_candidates
    pylonbase
    pylonutility
    pylon_TL_usb
    pylon_TL_gige
    pylon_TL_camemu
    GCBase_gcc_v3_1_Basler_pylon_v3
    GCBase_gcc_v3_1_Basler_pylon
    GenApi_gcc_v3_1_Basler_pylon_v3
    GenApi_gcc_v3_1_Basler_pylon
  )
  set(PYLON_LIBS)
  foreach(name ${_pylon_candidates})
    find_library(${name}_LIB ${name} HINTS ${PYLON_LIB_DIRS})
    if(${name}_LIB)
      list(APPEND PYLON_LIBS ${${name}_LIB})
    endif()
  endforeach()

  add_executable(basler_camera_node src/basler_camera_node.cpp)
  ament_target_dependencies(basler_camera_node rclcpp sensor_msgs image_transport camera_info_manager)
  if(PYLON_LIBS)
    target_link_libraries(basler_camera_node ${PYLON_LIBS} pthread dl)
    # Ensure runtime can find Pylon libs without setting LD_LIBRARY_PATH
    set_target_properties(basler_camera_node PROPERTIES
      BUILD_RPATH "${PYLON_LIB_DIRS}"
      INSTALL_RPATH "${PYLON_LIB_DIRS}"
    )
  else()
    message(WARNING "Pylon libraries not found under ${PYLON_ROOT}. basler_camera_node may fail to link. Set PYLON_ROOT to your Pylon install.")
  endif()
  install(TARGETS basler_camera_node DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "Pylon SDK not found (looked in ${PYLON_ROOT}). Skipping basler_camera_node build.")
endif()

ament_package()