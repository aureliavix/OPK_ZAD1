#include "Robot.h"

#include <cmath>
#include <thread>

namespace robot {

Robot::Robot(const Config& config, const CollisionCb& collision_cb) //konstruktor robota
    : config_(config), collision_cb_(collision_cb)
{   //pociatocny stav robota
    state_.x = 0.0;
    state_.y = 0.0;
    state_.theta = 0.0;
    state_.velocity = {0.0, 0.0};

    last_command_time_ = std::chrono::steady_clock::now();

    running_ = true;
    simulation_thread_ = std::thread(&Robot::simulationLoop, this);
}

Robot::~Robot()
{
    running_ = false;
    if (simulation_thread_.joinable()) {
        simulation_thread_.join();
    }
}

void Robot::setLidar(std::shared_ptr<lidar::Lidar> lidar) //funkcia pre prepojenie lidar k robotovi
{
    std::lock_guard<std::mutex> lock(mutex_);
    lidar_ = lidar;
}

void Robot::setState(const geometry::RobotState& new_state)
{
    std::lock_guard<std::mutex> lock(mutex_);
    state_ = new_state;
}

void Robot::setVelocity(const geometry::Twist& velocity)
{
    std::lock_guard<std::mutex> lock(mutex_);
    target_velocity_ = velocity;
    last_command_time_ = std::chrono::steady_clock::now();
}

geometry::RobotState Robot::getState() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
}

bool Robot::isInCollision() const
{
    if (!collision_cb_) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    return collision_cb_(state_);
}

std::vector<geometry::Point2d> Robot::scan() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!lidar_) {
        return {};
    }

    return lidar_->scan(state_);
}

double Robot::approach(double current, double target, double acceleration, double dt) const
{
    const double max_change = acceleration * dt;
    const double diff = target - current;

    if (std::abs(diff) <= max_change) {
        return target;
    }

    return current + (diff > 0.0 ? max_change : -max_change);
}

void Robot::update(const geometry::Twist& velocity, double dt)
{
    state_.velocity = velocity;
    state_.theta += state_.velocity.angular * dt;
    state_.x += state_.velocity.linear * dt * std::cos(state_.theta);
    state_.y += state_.velocity.linear * dt * std::sin(state_.theta);
}

void Robot::simulationLoop()
{
    const double dt = static_cast<double>(config_.simulation_period_ms) / 1000.0;

    while (running_) {
        {
            std::lock_guard<std::mutex> lock(mutex_);

            auto now = std::chrono::steady_clock::now();
            double elapsed = std::chrono::duration<double>(now - last_command_time_).count();

            geometry::Twist desired_velocity = target_velocity_;

            if (elapsed > config_.command_duration) {
                desired_velocity = {0.0, 0.0};
            }

            const bool stopping =
                (desired_velocity.linear == 0.0 && desired_velocity.angular == 0.0);

            const double linear_acc =
                stopping ? config_.emergency_decelerations.linear : config_.accelerations.linear;
            const double angular_acc =
                stopping ? config_.emergency_decelerations.angular : config_.accelerations.angular;

            geometry::Twist new_velocity;
            new_velocity.linear =
                approach(state_.velocity.linear, desired_velocity.linear, linear_acc, dt);
            new_velocity.angular =
                approach(state_.velocity.angular, desired_velocity.angular, angular_acc, dt);

            update(new_velocity, dt);
        }

        std::this_thread::sleep_for(
            std::chrono::milliseconds(config_.simulation_period_ms));
    }
}

} // namespace robot