#include <iostream>
#include <memory>
#include <opencv2/opencv.hpp>

#include "Canvas.h"
#include "Environment.h"
#include "Lidar.h"
#include "Robot.h"

int main()  //loop na nacitanie mapy 
{
    std::string path_to_map = "../mapa/opk-map.png";
    cv::Mat map_image = cv::imread(path_to_map, cv::IMREAD_COLOR);

    if (map_image.empty()) {
        path_to_map = "mapa/opk-map.png";
        map_image = cv::imread(path_to_map, cv::IMREAD_COLOR);
    }

    if (map_image.empty()) {
        std::cerr << "Chyba: Mapu sa nepodarilo nacitat." << std::endl;
        return -1;
    }

    const double map_resolution = 0.05;

    environment::Config env_cfg;
    env_cfg.map_filename = path_to_map;
    env_cfg.resolution = map_resolution;
    auto env = std::make_shared<environment::Environment>(env_cfg);

    lidar::Config lidar_cfg;
    lidar_cfg.max_range = 5.0;
    lidar_cfg.beam_count = 180;
    lidar_cfg.first_ray_angle = -M_PI / 2.0;  //luc smeruje o 90stupnov do ľava
    lidar_cfg.last_ray_angle = M_PI / 2.0;      //luc smeruje o 90stupnov do prava
    auto lidar_ptr = std::make_shared<lidar::Lidar>(lidar_cfg, env); //vytvorenie lidaru ako shared_ptr aby sa dal pripojit k robotovi

    robot::Config robot_cfg;
    robot_cfg.accelerations = {1.0, 2.0}; //ulove zrychlenie
    robot_cfg.emergency_decelerations = {3.0, 4.0}; //nudzove spomalenie
    robot_cfg.command_duration = 0.3; //cas do kedy je prikaz aktivny
    robot_cfg.simulation_period_ms = 50;  

    robot::Robot robot(robot_cfg); 
    robot.setLidar(lidar_ptr);

    geometry::RobotState init_state; //vytvorenie pociatocneho stavu robota
    init_state.x = 2.0;
    init_state.y = 2.0;
    init_state.theta = 0.0;
    init_state.velocity = {0.0, 0.0};
    robot.setState(init_state);

    const double canvas_scale = 1.0 / map_resolution;
    canvas::Canvas canvas(map_image, canvas_scale);

    cv::namedWindow("Simulator", cv::WINDOW_NORMAL);
    cv::resizeWindow("Simulator", 1280, 720);

    std::cout << "Ovladanie: W/S/A/D, ESC pre koniec." << std::endl;

    while (true) { //hlavna slucka
        geometry::Twist cmd{0.0, 0.0};

        int key = cv::waitKey(30); //klavesove Ovladanie

        if (key == 27) {
            break;
        } else if (key == 'w' || key == 'W') {
            cmd.linear = 1.0;
        } else if (key == 's' || key == 'S') {
            cmd.linear = -1.0;
        } else if (key == 'a' || key == 'A') {
            cmd.angular = -1.0;
        } else if (key == 'd' || key == 'D') {
            cmd.angular = 1.0;
        }

        if (cmd.linear != 0.0 || cmd.angular != 0.0) {
            robot.setVelocity(cmd);
        }

        auto state = robot.getState(); //ziadanie aktualneho stavu robota
        auto scan = robot.scan(); // aktualny scan lidaru

        canvas.clear(); 
        canvas.drawLidar(scan);
        canvas.drawRobot(state);
        canvas.show();
    }

    return 0;
}