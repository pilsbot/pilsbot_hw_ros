cmake_minimum_required(VERSION 3.5.0)
project(pilsbot_control)

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_acker_diff_config test/test_acker_diff_config.py)
endif()

ament_package()

install(FILES 
			config/diff_drive_controller.yaml
			config/acker_diff_controller.yaml
        DESTINATION share/${PROJECT_NAME}/config
)