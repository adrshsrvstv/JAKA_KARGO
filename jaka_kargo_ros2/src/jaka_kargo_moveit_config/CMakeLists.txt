cmake_minimum_required(VERSION 3.22)
project(jaka_kargo_moveit_config)

find_package(ament_cmake REQUIRED)

ament_package()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
    PATTERN "setup_assistant.launch" EXCLUDE)
endif()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/kargo50_reachability.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/kargo50_reach_viewer_template.html DESTINATION lib/${PROJECT_NAME})
