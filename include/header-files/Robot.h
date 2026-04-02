#pragma once

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "Geometry.h"
#include "Lidar.h"

namespace robot {

struct Config {
    geometry::Twist accelerations;
    geometry::Twist emergency_decelerations;
    double command_duration;
    int simulation_period_ms;
};

class Robot {
public:
    using CollisionCb = std::function<bool(geometry::RobotState)>;

    Robot(const Config& config, const CollisionCb& collision_cb = nullptr);
    ~Robot();

    void setLidar(std::shared_ptr<lidar::Lidar> lidar);
    void setState(const geometry::RobotState& new_state);
    void setVelocity(const geometry::Twist& velocity);

    geometry::RobotState getState() const;
    bool isInCollision() const;
    std::vector<geometry::Point2d> scan() const;

protected:
    void update(const geometry::Twist& velocity, double dt);

private:
    void simulationLoop();
    double approach(double current, double target, double acceleration, double dt) const;

    Config config_;
    geometry::RobotState state_{};
    geometry::Twist target_velocity_{0.0, 0.0};

    std::shared_ptr<lidar::Lidar> lidar_;
    CollisionCb collision_cb_;

    mutable std::mutex mutex_;
    std::thread simulation_thread_;
    std::atomic<bool> running_{false};

    std::chrono::steady_clock::time_point last_command_time_;
};

} // namespace robot