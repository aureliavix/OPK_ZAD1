#include <gtest/gtest.h>
#include "Environment.h"

namespace environment {

// pri neexistujúcej mape sa vyhodí výnimka.
TEST(EnvironmentTestik, ThrowsWhenMapDoesNotExist)
{
    Config cfg;
    cfg.map_filename = "neexistujuca_mapa.png";
    cfg.resolution = 0.05;

    EXPECT_THROW(Environment env(cfg), std::runtime_error); //ak mapa nexistuje konstruktor vyhodi error
}

// test ci mimo maby berieme ako obsadeny
TEST(EnvironmentTestik, PointOutsideMapIsOccupied)
{
    Config cfg;
    cfg.map_filename = "../../mapa/opk-map.png";
    cfg.resolution = 0.05;

    Environment env(cfg);

    EXPECT_TRUE(env.isOccupied(-1.0, 0.0));
    EXPECT_TRUE(env.isOccupied(0.0, -1.0));
    EXPECT_TRUE(env.isOccupied(env.getWidth() + 1.0, 0.0));
    EXPECT_TRUE(env.isOccupied(0.0, env.getHeight() + 1.0));
}

TEST(EnvironmentTestik, MapHasPositiveDimensions)
{
    Config cfg;
    cfg.map_filename = "../../mapa/opk-map.png";
    cfg.resolution = 0.05;

    Environment env(cfg);

    EXPECT_GT(env.getWidth(), 0.0);
    EXPECT_GT(env.getHeight(), 0.0);
}

} // namespace environment