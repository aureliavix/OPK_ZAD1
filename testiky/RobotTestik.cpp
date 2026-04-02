#include <gtest/gtest.h>
#include <thread>
#include <chrono>

#include "Robot.h"

class TestRobot : public robot::Robot {
public:
    using robot::Robot::Robot;
    using robot::Robot::update;
};

TEST(RobotPhysicsTest, UpdateForwardMotion) //overenie fyziky dopredu
{
    robot::Config cfg;
    cfg.accelerations = {1.0, 1.0};
    cfg.emergency_decelerations = {2.0, 2.0};
    cfg.command_duration = 1.0;
    cfg.simulation_period_ms = 50;

    TestRobot robot(cfg);

    geometry::RobotState state;
    state.x = 0.0;
    state.y = 0.0;
    state.theta = 0.0;
    state.velocity = {0.0, 0.0};

    robot.setState(state);

    robot.update({1.0, 0.0}, 1.0);

    auto result = robot.getState();
    EXPECT_NEAR(result.x, 1.0, 1e-6);
    EXPECT_NEAR(result.y, 0.0, 1e-6);
    EXPECT_NEAR(result.theta, 0.0, 1e-6);
}

TEST(RobotPhysicsTest, UpdateRotation) //test zmeny orientacie pri uhlovej rychlosti
{
    robot::Config cfg;
    cfg.accelerations = {1.0, 1.0};
    cfg.emergency_decelerations = {2.0, 2.0};
    cfg.command_duration = 1.0;
    cfg.simulation_period_ms = 50;

    TestRobot robot(cfg);

    geometry::RobotState state;
    state.x = 0.0;
    state.y = 0.0;
    state.theta = 0.0;
    state.velocity = {0.0, 0.0};

    robot.setState(state);

    robot.update({0.0, 1.0}, 1.0);

    auto result = robot.getState();
    EXPECT_NEAR(result.theta, 1.0, 1e-6);
}

TEST(RobotThreadTest, RobotStopsWithoutCommand) //overenie ci sa robot bez dalsich prikazov zastavi
{
    robot::Config cfg;
    cfg.accelerations = {2.0, 2.0};
    cfg.emergency_decelerations = {5.0, 5.0};
    cfg.command_duration = 0.2;
    cfg.simulation_period_ms = 50;

    robot::Robot robot(cfg);
    robot.setVelocity({1.0, 0.0});

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    auto moving_state = robot.getState();
    EXPECT_GT(moving_state.velocity.linear, 0.0);

    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    auto stopped_state = robot.getState();
    EXPECT_NEAR(stopped_state.velocity.linear, 0.0, 0.15);
}