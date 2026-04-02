cmake_minimum_required(VERSION 3.10)
project(zadanie_1 VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED True)

find_package(OpenCV REQUIRED)

add_subdirectory(src)

add_executable(zadanie_1 main.cpp)
target_link_libraries(zadanie_1 PRIVATE src_lib ${OpenCV_LIBS})
target_include_directories(zadanie_1 PRIVATE ${CMAKE_SOURCE_DIR}/include/header-files)

add_executable(zadanie_1_robot main_robot.cpp)
target_link_libraries(zadanie_1_robot PRIVATE src_lib ${OpenCV_LIBS})
target_include_directories(zadanie_1_robot PRIVATE ${CMAKE_SOURCE_DIR}/include/header-files)

enable_testing()
add_subdirectory(testiky)