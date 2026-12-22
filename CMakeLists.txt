cmake_minimum_required(VERSION 3.19)
# Keep VERSION equal to <version> in package.xml.
project(kiapi_carla_bridge VERSION 1.4.1 LANGUAGES NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Installs kiapi_carla_bridge with its subpackages carla_<version>.<role> (version 916 or 010, role
# bridge, gui, teleoperation, autoware or tool).
ament_python_install_package(${PROJECT_NAME})

# Executables in lib/kiapi_carla_bridge: <name>=<module providing main()>
set(KIAPI_CARLA_EXECUTABLES
  carla_simple_bridge_node=kiapi_carla_bridge.carla_916.bridge.bridge_node
  carla_simple_tracking_camera=kiapi_carla_bridge.carla_916.bridge.tracking_camera
  carla_simple_teleop=kiapi_carla_bridge.carla_916.tool.teleop_node
  carla_net_check=kiapi_carla_bridge.carla_916.tool.net_check
  carla_simple_bridge_node_010=kiapi_carla_bridge.carla_010.bridge.bridge_node
  carla_simple_tracking_camera_010=kiapi_carla_bridge.carla_010.bridge.tracking_camera
  carla_rtsp_stream_010=kiapi_carla_bridge.carla_010.bridge.rtsp_stream_node
  carla_gui=kiapi_carla_bridge.carla_010.gui.spawn_pose_gui
  carla_net_check_010=kiapi_carla_bridge.carla_010.tool.net_check
  carla_vehicle_info_010=kiapi_carla_bridge.carla_010.tool.vehicle_info
  carla_accel_map_010=kiapi_carla_bridge.carla_010.tool.accel_map
  carla_steer_map_010=kiapi_carla_bridge.carla_010.tool.steer_map
  carla_lidar_calibrate_010=kiapi_carla_bridge.carla_010.tool.lidar_calibrate
  carla_teleop_display_010=kiapi_carla_bridge.carla_010.teleoperation.display_node
  carla_autoware_display_010=kiapi_carla_bridge.carla_010.autoware.display_node
)
foreach(entry IN LISTS KIAPI_CARLA_EXECUTABLES)
  string(REPLACE "=" ";" entry "${entry}")
  list(GET entry 0 exec_name)
  list(GET entry 1 module)
  set(script "${CMAKE_CURRENT_BINARY_DIR}/executables/${exec_name}")
  file(WRITE "${script}"
    "#!/usr/bin/env python3\n"
    "import sys\n"
    "\n"
    "from ${module} import main\n"
    "\n"
    "if __name__ == '__main__':\n"
    "    sys.exit(main())\n")
  # --symlink-install links to this file, so it needs the execute bit itself.
  file(CHMOD "${script}" PERMISSIONS
    OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE)
  install(PROGRAMS "${script}" DESTINATION lib/${PROJECT_NAME})
endforeach()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config/916 config/010 config/teleoperation config/autoware DESTINATION share/${PROJECT_NAME}/config)
# Projector yaml only (lanelet OSM / PCD stay on Autoware map_path).
install(FILES config/osm/kiapi_260107/map_projector_info.yaml
  DESTINATION share/${PROJECT_NAME}/config/osm/kiapi_260107)
install(FILES config/osm/kiapi_260107_carla/map_projector_info.yaml
  DESTINATION share/${PROJECT_NAME}/config/osm/kiapi_260107_carla)
# HD map shapefiles for carla_gui (about 230 MB, mostly *.shp).
install(DIRECTORY maps DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.shp" PATTERN "*.shx" PATTERN "*.dbf" PATTERN "*.prj" PATTERN "*.cpg")
install(PROGRAMS scripts/install_carla_client.sh DESTINATION share/${PROJECT_NAME}/scripts)

ament_package()
