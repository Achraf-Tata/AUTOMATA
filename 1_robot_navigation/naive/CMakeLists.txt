add_library(robot_naive_core STATIC src/naive_robot.cpp)
target_include_directories(robot_naive_core PUBLIC include)
add_executable(robot_naive src/main.cpp)
target_link_libraries(robot_naive PRIVATE robot_naive_core)
