# generated from catkin/cmake/template/pkgConfig.cmake.in

# append elements to a list and remove existing duplicates from the list
# copied from catkin/cmake/list_append_deduplicate.cmake to keep pkgConfig
# self contained
macro(_list_append_deduplicate listname)
  if(NOT "${ARGN}" STREQUAL "")
    if(${listname})
      list(REMOVE_ITEM ${listname} ${ARGN})
    endif()
    list(APPEND ${listname} ${ARGN})
  endif()
endmacro()

# append elements to a list if they are not already in the list
# copied from catkin/cmake/list_append_unique.cmake to keep pkgConfig
# self contained
macro(_list_append_unique listname)
  foreach(_item ${ARGN})
    list(FIND ${listname} ${_item} _index)
    if(_index EQUAL -1)
      list(APPEND ${listname} ${_item})
    endif()
  endforeach()
endmacro()

# pack a list of libraries with optional build configuration keywords
# copied from catkin/cmake/catkin_libraries.cmake to keep pkgConfig
# self contained
macro(_pack_libraries_with_build_configuration VAR)
  set(${VAR} "")
  set(_argn ${ARGN})
  list(LENGTH _argn _count)
  set(_index 0)
  while(${_index} LESS ${_count})
    list(GET _argn ${_index} lib)
    if("${lib}" MATCHES "^(debug|optimized|general)$")
      math(EXPR _index "${_index} + 1")
      if(${_index} EQUAL ${_count})
        message(FATAL_ERROR "_pack_libraries_with_build_configuration() the list of libraries '${ARGN}' ends with '${lib}' which is a build configuration keyword and must be followed by a library")
      endif()
      list(GET _argn ${_index} library)
      list(APPEND ${VAR} "${lib}${CATKIN_BUILD_CONFIGURATION_KEYWORD_SEPARATOR}${library}")
    else()
      list(APPEND ${VAR} "${lib}")
    endif()
    math(EXPR _index "${_index} + 1")
  endwhile()
endmacro()

# unpack a list of libraries with optional build configuration keyword prefixes
# copied from catkin/cmake/catkin_libraries.cmake to keep pkgConfig
# self contained
macro(_unpack_libraries_with_build_configuration VAR)
  set(${VAR} "")
  foreach(lib ${ARGN})
    string(REGEX REPLACE "^(debug|optimized|general)${CATKIN_BUILD_CONFIGURATION_KEYWORD_SEPARATOR}(.+)$" "\\1;\\2" lib "${lib}")
    list(APPEND ${VAR} "${lib}")
  endforeach()
endmacro()


if(yaw_align_bringup_CONFIG_INCLUDED)
  return()
endif()
set(yaw_align_bringup_CONFIG_INCLUDED TRUE)

# set variables for source/devel/install prefixes
if("TRUE" STREQUAL "TRUE")
  set(yaw_align_bringup_SOURCE_PREFIX /home/cwkj/cwkj_ws/src/yaw_align_ws/src/yaw_align_bringup)
  set(yaw_align_bringup_DEVEL_PREFIX /home/cwkj/cwkj_ws/src/yaw_align_ws/devel)
  set(yaw_align_bringup_INSTALL_PREFIX "")
  set(yaw_align_bringup_PREFIX ${yaw_align_bringup_DEVEL_PREFIX})
else()
  set(yaw_align_bringup_SOURCE_PREFIX "")
  set(yaw_align_bringup_DEVEL_PREFIX "")
  set(yaw_align_bringup_INSTALL_PREFIX /home/cwkj/cwkj_ws/src/yaw_align_ws/install)
  set(yaw_align_bringup_PREFIX ${yaw_align_bringup_INSTALL_PREFIX})
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "WARNING: package 'yaw_align_bringup' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  message("${_msg}")
endif()

# flag project as catkin-based to distinguish if a find_package()-ed project is a catkin project
set(yaw_align_bringup_FOUND_CATKIN_PROJECT TRUE)

if(NOT " " STREQUAL " ")
  set(yaw_align_bringup_INCLUDE_DIRS "")
  set(_include_dirs "")
  if(NOT " " STREQUAL " ")
    set(_report "Check the issue tracker '' and consider creating a ticket if the problem has not been reported yet.")
  elseif(NOT " " STREQUAL " ")
    set(_report "Check the website '' for information and consider reporting the problem.")
  else()
    set(_report "Report the problem to the maintainer 'cwkj <cwkj@todo.todo>' and request to fix the problem.")
  endif()
  foreach(idir ${_include_dirs})
    if(IS_ABSOLUTE ${idir} AND IS_DIRECTORY ${idir})
      set(include ${idir})
    elseif("${idir} " STREQUAL "include ")
      get_filename_component(include "${yaw_align_bringup_DIR}/../../../include" ABSOLUTE)
      if(NOT IS_DIRECTORY ${include})
        message(FATAL_ERROR "Project 'yaw_align_bringup' specifies '${idir}' as an include dir, which is not found.  It does not exist in '${include}'.  ${_report}")
      endif()
    else()
      message(FATAL_ERROR "Project 'yaw_align_bringup' specifies '${idir}' as an include dir, which is not found.  It does neither exist as an absolute directory nor in '/home/cwkj/cwkj_ws/src/yaw_align_ws/src/yaw_align_bringup/${idir}'.  ${_report}")
    endif()
    _list_append_unique(yaw_align_bringup_INCLUDE_DIRS ${include})
  endforeach()
endif()

set(libraries "")
foreach(library ${libraries})
  # keep build configuration keywords, generator expressions, target names, and absolute libraries as-is
  if("${library}" MATCHES "^(debug|optimized|general)$")
    list(APPEND yaw_align_bringup_LIBRARIES ${library})
  elseif(${library} MATCHES "^-l")
    list(APPEND yaw_align_bringup_LIBRARIES ${library})
  elseif(${library} MATCHES "^-")
    # This is a linker flag/option (like -pthread)
    # There's no standard variable for these, so create an interface library to hold it
    if(NOT yaw_align_bringup_NUM_DUMMY_TARGETS)
      set(yaw_align_bringup_NUM_DUMMY_TARGETS 0)
    endif()
    # Make sure the target name is unique
    set(interface_target_name "catkin::yaw_align_bringup::wrapped-linker-option${yaw_align_bringup_NUM_DUMMY_TARGETS}")
    while(TARGET "${interface_target_name}")
      math(EXPR yaw_align_bringup_NUM_DUMMY_TARGETS "${yaw_align_bringup_NUM_DUMMY_TARGETS}+1")
      set(interface_target_name "catkin::yaw_align_bringup::wrapped-linker-option${yaw_align_bringup_NUM_DUMMY_TARGETS}")
    endwhile()
    add_library("${interface_target_name}" INTERFACE IMPORTED)
    if("${CMAKE_VERSION}" VERSION_LESS "3.13.0")
      set_property(
        TARGET
        "${interface_target_name}"
        APPEND PROPERTY
        INTERFACE_LINK_LIBRARIES "${library}")
    else()
      target_link_options("${interface_target_name}" INTERFACE "${library}")
    endif()
    list(APPEND yaw_align_bringup_LIBRARIES "${interface_target_name}")
  elseif(${library} MATCHES "^\\$<")
    list(APPEND yaw_align_bringup_LIBRARIES ${library})
  elseif(TARGET ${library})
    list(APPEND yaw_align_bringup_LIBRARIES ${library})
  elseif(IS_ABSOLUTE ${library})
    list(APPEND yaw_align_bringup_LIBRARIES ${library})
  else()
    set(lib_path "")
    set(lib "${library}-NOTFOUND")
    # since the path where the library is found is returned we have to iterate over the paths manually
    foreach(path /home/cwkj/cwkj_ws/src/yaw_align_ws/devel/lib;/home/cwkj/mid_ws/devel/lib;/home/cwkj/cwkj_ws/devel/lib;/home/cwkj/.autoware/install/ymc/lib;/home/cwkj/.autoware/install/xsens_driver/lib;/home/cwkj/.autoware/install/wf_simulator/lib;/home/cwkj/.autoware/install/lattice_planner/lib;/home/cwkj/.autoware/install/waypoint_planner/lib;/home/cwkj/.autoware/install/waypoint_maker/lib;/home/cwkj/.autoware/install/way_planner/lib;/home/cwkj/.autoware/install/vlg22c_cam/lib;/home/cwkj/.autoware/install/vision_ssd_detect/lib;/home/cwkj/.autoware/install/vision_segment_enet_detect/lib;/home/cwkj/.autoware/install/vel_pose_diff_checker/lib;/home/cwkj/.autoware/install/vehicle_socket/lib;/home/cwkj/.autoware/install/vehicle_sim_model/lib;/home/cwkj/.autoware/install/vehicle_model/lib;/home/cwkj/.autoware/install/vehicle_gazebo_simulation_launcher/lib;/home/cwkj/.autoware/install/vehicle_gazebo_simulation_interface/lib;/home/cwkj/.autoware/install/vehicle_engage_panel/lib;/home/cwkj/.autoware/install/vehicle_description/lib;/home/cwkj/.autoware/install/op_utilities/lib;/home/cwkj/.autoware/install/op_simulation_package/lib;/home/cwkj/.autoware/install/op_local_planner/lib;/home/cwkj/.autoware/install/op_global_planner/lib;/home/cwkj/.autoware/install/lidar_kf_contour_track/lib;/home/cwkj/.autoware/install/op_ros_helpers/lib;/home/cwkj/.autoware/install/ff_waypoint_follower/lib;/home/cwkj/.autoware/install/dp_planner/lib;/home/cwkj/.autoware/install/op_simu/lib;/home/cwkj/.autoware/install/op_planner/lib;/home/cwkj/.autoware/install/op_utility/lib;/home/cwkj/.autoware/install/vector_map_server/lib;/home/cwkj/.autoware/install/naive_motion_predict/lib;/home/cwkj/.autoware/install/map_file/lib;/home/cwkj/.autoware/install/libvectormap/lib;/home/cwkj/.autoware/install/lane_planner/lib;/home/cwkj/.autoware/install/imm_ukf_pda_track/lib;/home/cwkj/.autoware/install/decision_maker/lib;/home/cwkj/.autoware/install/vector_map/lib;/home/cwkj/.autoware/install/vector_map_msgs/lib;/home/cwkj/.autoware/install/vectacam/lib;/home/cwkj/.autoware/install/udon_socket/lib;/home/cwkj/.autoware/install/twist_generator/lib;/home/cwkj/.autoware/install/twist_gate/lib;/home/cwkj/.autoware/install/twist_filter/lib;/home/cwkj/.autoware/install/twist2odom/lib;/home/cwkj/.autoware/install/tablet_socket/lib;/home/cwkj/.autoware/install/runtime_manager/lib;/home/cwkj/.autoware/install/mqtt_socket/lib;/home/cwkj/.autoware/install/tablet_socket_msgs/lib;/home/cwkj/.autoware/install/state_machine_lib/lib;/home/cwkj/.autoware/install/sound_player/lib;/home/cwkj/.autoware/install/sick_lms5xx/lib;/home/cwkj/.autoware/install/sick_ldmrs_tools/lib;/home/cwkj/.autoware/install/sick_ldmrs_driver/lib;/home/cwkj/.autoware/install/sick_ldmrs_msgs/lib;/home/cwkj/.autoware/install/sick_ldmrs_description/lib;/home/cwkj/.autoware/install/rosinterface/lib;/home/cwkj/.autoware/install/rosbag_controller/lib;/home/cwkj/.autoware/install/pure_pursuit/lib;/home/cwkj/.autoware/install/mpc_follower/lib;/home/cwkj/.autoware/install/emergency_handler/lib;/home/cwkj/.autoware/install/autoware_health_checker/lib;/home/cwkj/.autoware/install/as/lib;/home/cwkj/.autoware/install/ros_observer/lib;/home/cwkj/.autoware/install/roi_object_filter/lib;/home/cwkj/.autoware/install/range_vision_fusion/lib;/home/cwkj/.autoware/install/pos_db/lib;/home/cwkj/.autoware/install/pixel_cloud_fusion/lib;/home/cwkj/.autoware/install/pc2_downsampler/lib;/home/cwkj/.autoware/install/oculus_socket/lib;/home/cwkj/.autoware/install/obj_db/lib;/home/cwkj/.autoware/install/nmea_navsat/lib;/home/cwkj/.autoware/install/ndt_tku/lib;/home/cwkj/.autoware/install/ndt_cpu/lib;/home/cwkj/.autoware/install/multi_lidar_calibrator/lib;/home/cwkj/.autoware/install/microstrain_driver/lib;/home/cwkj/.autoware/install/memsic_imu/lib;/home/cwkj/.autoware/install/marker_downsampler/lib;/home/cwkj/.autoware/install/map_tools/lib;/home/cwkj/.autoware/install/map_tf_generator/lib;/home/cwkj/.autoware/install/log_tools/lib;/home/cwkj/.autoware/install/lidar_shape_estimation/lib;/home/cwkj/.autoware/install/lidar_point_pillars/lib;/home/cwkj/.autoware/install/lidar_naive_l_shape_detect/lib;/home/cwkj/.autoware/install/lidar_fake_perception/lib;/home/cwkj/.autoware/install/lidar_apollo_cnn_seg_detect/lib;/home/cwkj/.autoware/install/libwaypoint_follower/lib;/home/cwkj/.autoware/install/lgsvl_simulator_bridge/lib;/home/cwkj/.autoware/install/lanelet2_extension/lib;/home/cwkj/.autoware/install/kvaser/lib;/home/cwkj/.autoware/install/kitti_box_publisher/lib;/home/cwkj/.autoware/install/javad_navsat_driver/lib;/home/cwkj/.autoware/install/image_processor/lib;/home/cwkj/.autoware/install/graph_tools/lib;/home/cwkj/.autoware/install/gnss_localizer/lib;/home/cwkj/.autoware/install/gnss/lib;/home/cwkj/.autoware/install/glviewer/lib;/home/cwkj/.autoware/install/gazebo_world_description/lib;/home/cwkj/.autoware/install/gazebo_imu_description/lib;/home/cwkj/.autoware/install/gazebo_camera_description/lib;/home/cwkj/.autoware/install/garmin/lib;/home/cwkj/.autoware/install/freespace_planner/lib;/home/cwkj/.autoware/install/fastvirtualscan/lib;/home/cwkj/.autoware/install/ekf_localizer/lib;/home/cwkj/.autoware/install/ds4_msgs/lib;/home/cwkj/.autoware/install/ds4_driver/lib;/home/cwkj/.autoware/install/decision_maker_panel/lib;/home/cwkj/.autoware/install/data_preprocessor/lib;/home/cwkj/.autoware/install/custom_msgs/lib;/home/cwkj/.autoware/install/carla_autoware_bridge/lib;/home/cwkj/.autoware/install/calibration_publisher/lib;/home/cwkj/.autoware/install/autoware_system_msgs/lib;/home/cwkj/.autoware/install/autoware_rviz_plugins/lib;/home/cwkj/.autoware/install/autoware_quickstart_examples/lib;/home/cwkj/.autoware/install/autoware_pointgrey_drivers/lib;/home/cwkj/.autoware/install/autoware_driveworks_interface/lib;/home/cwkj/.autoware/install/autoware_connector/lib;/home/cwkj/.autoware/install/astar_search/lib;/home/cwkj/.autoware/install/amathutils_lib/lib;/home/cwkj/.autoware/install/autoware_msgs/lib;/home/cwkj/.autoware/install/autoware_map_msgs/lib;/home/cwkj/.autoware/install/autoware_launcher_rviz/lib;/home/cwkj/.autoware/install/autoware_launcher/lib;/home/cwkj/.autoware/install/autoware_lanelet2_msgs/lib;/home/cwkj/.autoware/install/autoware_external_msgs/lib;/home/cwkj/.autoware/install/autoware_driveworks_gmsl_interface/lib;/home/cwkj/.autoware/install/autoware_config_msgs/lib;/home/cwkj/.autoware/install/autoware_can_msgs/lib;/home/cwkj/.autoware/install/autoware_build_flags/lib;/home/cwkj/.autoware/install/autoware_bag_tools/lib;/home/cwkj/.autoware/install/adi_driver/lib;/opt/ros/noetic/lib)
      find_library(lib ${library}
        PATHS ${path}
        NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH)
      if(lib)
        set(lib_path ${path})
        break()
      endif()
    endforeach()
    if(lib)
      _list_append_unique(yaw_align_bringup_LIBRARY_DIRS ${lib_path})
      list(APPEND yaw_align_bringup_LIBRARIES ${lib})
    else()
      # as a fall back for non-catkin libraries try to search globally
      find_library(lib ${library})
      if(NOT lib)
        message(FATAL_ERROR "Project '${PROJECT_NAME}' tried to find library '${library}'.  The library is neither a target nor built/installed properly.  Did you compile project 'yaw_align_bringup'?  Did you find_package() it before the subdirectory containing its code is included?")
      endif()
      list(APPEND yaw_align_bringup_LIBRARIES ${lib})
    endif()
  endif()
endforeach()

set(yaw_align_bringup_EXPORTED_TARGETS "")
# create dummy targets for exported code generation targets to make life of users easier
foreach(t ${yaw_align_bringup_EXPORTED_TARGETS})
  if(NOT TARGET ${t})
    add_custom_target(${t})
  endif()
endforeach()

set(depends "")
foreach(depend ${depends})
  string(REPLACE " " ";" depend_list ${depend})
  # the package name of the dependency must be kept in a unique variable so that it is not overwritten in recursive calls
  list(GET depend_list 0 yaw_align_bringup_dep)
  list(LENGTH depend_list count)
  if(${count} EQUAL 1)
    # simple dependencies must only be find_package()-ed once
    if(NOT ${yaw_align_bringup_dep}_FOUND)
      find_package(${yaw_align_bringup_dep} REQUIRED NO_MODULE)
    endif()
  else()
    # dependencies with components must be find_package()-ed again
    list(REMOVE_AT depend_list 0)
    find_package(${yaw_align_bringup_dep} REQUIRED NO_MODULE ${depend_list})
  endif()
  _list_append_unique(yaw_align_bringup_INCLUDE_DIRS ${${yaw_align_bringup_dep}_INCLUDE_DIRS})

  # merge build configuration keywords with library names to correctly deduplicate
  _pack_libraries_with_build_configuration(yaw_align_bringup_LIBRARIES ${yaw_align_bringup_LIBRARIES})
  _pack_libraries_with_build_configuration(_libraries ${${yaw_align_bringup_dep}_LIBRARIES})
  _list_append_deduplicate(yaw_align_bringup_LIBRARIES ${_libraries})
  # undo build configuration keyword merging after deduplication
  _unpack_libraries_with_build_configuration(yaw_align_bringup_LIBRARIES ${yaw_align_bringup_LIBRARIES})

  _list_append_unique(yaw_align_bringup_LIBRARY_DIRS ${${yaw_align_bringup_dep}_LIBRARY_DIRS})
  _list_append_deduplicate(yaw_align_bringup_EXPORTED_TARGETS ${${yaw_align_bringup_dep}_EXPORTED_TARGETS})
endforeach()

set(pkg_cfg_extras "")
foreach(extra ${pkg_cfg_extras})
  if(NOT IS_ABSOLUTE ${extra})
    set(extra ${yaw_align_bringup_DIR}/${extra})
  endif()
  include(${extra})
endforeach()
