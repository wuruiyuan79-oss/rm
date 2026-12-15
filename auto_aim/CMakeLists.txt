cmake_minimum_required(VERSION 3.16)

project(rm2027_auto_aim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(OpenCV REQUIRED)
message(STATUS "OpenCV 版本: ${OpenCV_VERSION}")

add_executable(auto_aim
    src/main.cpp
    src/armor_detector.cpp
    src/armor_solver.cpp
)

target_include_directories(auto_aim PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(auto_aim PRIVATE ${OpenCV_LIBS})
target_compile_definitions(auto_aim PRIVATE
    AUTO_AIM_TEMPLATE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/assets/template3.png"
)
