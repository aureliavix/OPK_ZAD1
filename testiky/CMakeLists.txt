find_package(GTest REQUIRED)

add_executable(unit_tests
    LidarTestik.cpp
    EnviromentTestik.cpp
    RobotTestik.cpp
)

target_link_libraries(unit_tests PRIVATE
    src_lib
    GTest::GTest
    GTest::Main
)

add_test(NAME UnitTests COMMAND unit_tests)

target_compile_options(unit_tests PRIVATE -Wall -Wextra)