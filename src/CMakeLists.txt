
add_library(src_lib STATIC
Canvas.cpp
Environment.cpp
Lidar.cpp
Robot.cpp
)

target_include_directories(src_lib PUBLIC
    "${CMAKE_SOURCE_DIR}/include/header-files"
    "${OpenCV_INCLUDE_DIRS}"
)

target_link_libraries(src_lib PUBLIC ${OpenCV_LIBS})