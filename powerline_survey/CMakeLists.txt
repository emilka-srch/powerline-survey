cmake_minimum_required(VERSION 3.0.2)
project(powerline_survey)

find_package(catkin REQUIRED)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/survey_node.py
  scripts/vpe_bridge.py
  scripts/ekf_setup.py
  scripts/range_filter.py
  scripts/web_server.py
  scripts/vision.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY launch urdf web
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
