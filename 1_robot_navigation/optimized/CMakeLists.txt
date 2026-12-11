add_library(robot_optimized_core STATIC
    src/grid_quantizer.cpp src/product_automaton.cpp src/backward_reachability.cpp)
target_include_directories(robot_optimized_core PUBLIC include)
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
    target_link_libraries(robot_optimized_core PUBLIC OpenMP::OpenMP_CXX)
endif()
add_library(robot_runtime STATIC src/app_state.cpp src/simulation_engine.cpp)
target_link_libraries(robot_runtime PUBLIC robot_optimized_core)
add_executable(robot_optimized src/main.cpp)
target_link_libraries(robot_optimized PRIVATE robot_runtime)
if(ROBOT_BUILD_GUI)
    find_package(OpenGL REQUIRED)
    include(FetchContent)
    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(glfw GIT_REPOSITORY https://github.com/glfw/glfw.git
        GIT_TAG 3.4 GIT_SHALLOW TRUE)
    FetchContent_Declare(imgui GIT_REPOSITORY https://github.com/ocornut/imgui.git
        GIT_TAG v1.91.5 GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(glfw imgui)
    add_library(robot_imgui STATIC
        ${imgui_SOURCE_DIR}/imgui.cpp ${imgui_SOURCE_DIR}/imgui_draw.cpp
        ${imgui_SOURCE_DIR}/imgui_tables.cpp ${imgui_SOURCE_DIR}/imgui_widgets.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
        ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp)
    target_include_directories(robot_imgui PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends)
    target_link_libraries(robot_imgui PUBLIC glfw OpenGL::GL)
    add_executable(robot_gui WIN32 src/main_gui.cpp src/ui_theme.cpp
        src/arena_view.cpp src/control_panel.cpp src/popup_dialogs.cpp)
    target_link_libraries(robot_gui PRIVATE robot_runtime robot_imgui)
    if(WIN32 AND MSVC)
        target_link_options(robot_gui PRIVATE /SUBSYSTEM:WINDOWS /ENTRY:mainCRTStartup)
    endif()
endif()
