
#include <vector>
#include <memory>
#include "Geometry.h"
#include "Environment.h"
#include "Lidar.h"
#include <cmath>

namespace lidar {

    Lidar::Lidar(const Config& config, std::shared_ptr<environment::Environment> env) //konstruktor lidaru
        : config_(config), env_(env)
    {
    
    }
    std::vector<geometry::Point2d> Lidar::scan(const geometry::RobotState& state) const{  //simulacia vysielania lucov z akt pozicie robota
        std::vector<geometry::Point2d> hits;
        
        double angle_increment = (config_.last_ray_angle - config_.first_ray_angle) / (config_.beam_count - 1);

    for (int i = 0; i < config_.beam_count; ++i) {
        double ray_angle = state.theta + config_.first_ray_angle + (i * angle_increment);
        double distance = 0.0;
        double step = 0.05;  //krok o ktory sa bude luc posuvat

        while (distance <= config_.max_range) {
            double x = state.x + distance * std::cos(ray_angle);
            double y = state.y + distance * std::sin(ray_angle);

            if (env_->isOccupied(x, y)) {
                hits.push_back({x, y}); 
                break; 
            }

            distance += step;
        }
    }

    return hits;
    }
}

 // namespace lidar