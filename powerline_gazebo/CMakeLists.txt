cmake_minimum_required(VERSION 3.0.2)
project(powerline_gazebo)

find_package(catkin REQUIRED)

catkin_package()

install(DIRECTORY models worlds maps
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

install(PROGRAMS tools/generate.py tools/selftest.py
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY tools/powerline_sim
        DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
        PATTERN "__pycache__" EXCLUDE
        PATTERN "*.pyc" EXCLUDE)
