#include <gtest/gtest.h>
#include "Lidar.h"
#include "Environment.h"


namespace lidar 
{
    //overenie ci po inicializacii lidaru scan nieco vrati
    TEST(LidarTestik, ConfigInicialization)
    {
        environment::Config env_cfg;
        env_cfg.map_filename = "../../mapa/opk-map.png";
        env_cfg.resolution = 0.05;
        auto env = std::make_shared<environment::Environment>(env_cfg);

        Config l_cfg;
        l_cfg.max_range = 10.0;
        l_cfg.beam_count = 5;
        l_cfg.first_ray_angle = -0.1;
        l_cfg.last_ray_angle = 0.1;

        geometry::RobotState state;
        state.x = 1.0;     
        state.y = 1.0;     
        state.theta = 0.0;
        
        Lidar my_lidar(l_cfg, env);
        auto scan_result = my_lidar.scan(state);
        EXPECT_FALSE(scan_result.empty()); //vysledok by nemal byt prazdny

        for(const auto& point : scan_result)
        {
            double dist = std::sqrt(
                std::pow(point.x - state.x, 2) + 
                std::pow(point.y - state.y, 2)
            );
            EXPECT_LE(dist, l_cfg.max_range + 0.1); //overenie ci neprekracuje vzdialenost max_range 
        }
    }
} // namespace lidar 




