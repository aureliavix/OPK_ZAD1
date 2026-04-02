#include <iostream>
#include <memory>
#include <vector>
#include <opencv2/opencv.hpp>

#include "Environment.h"
#include "Canvas.h"
#include "Lidar.h"

struct AppContext {  //struktura pre udaje potrebne pre aplikaciu a volanie mysi
    std::vector<geometry::RobotState> robot_states;
    bool needs_update = true;
    double scale = 1.0;
};

void onMouse(int event, int x, int y, int /*flags*/, void* userdata)
{
    if (event == cv::EVENT_LBUTTONDOWN) {    //reakcia len na lave tlacidlo mysi
        AppContext* ctx = static_cast<AppContext*>(userdata);

        geometry::RobotState new_state;
        new_state.x = x / ctx->scale; // prevod z px na metre
        new_state.y = y / ctx->scale;
        new_state.theta = 0.0;          //pociatocny uhol
        new_state.velocity = {0.0, 0.0};  //pociatocna rychlost

        ctx->robot_states.push_back(new_state);  // novy stav robota pridavame do zoznamu so vsetkymi ostatnych
        ctx->needs_update = true;
    }
}

int main()
{
    std::string path_to_map = "../mapa/opk-map.png";
    cv::Mat map_image = cv::imread(path_to_map, cv::IMREAD_COLOR);

    if (map_image.empty()) {
        path_to_map = "mapa/opk-map.png";
        map_image = cv::imread(path_to_map, cv::IMREAD_COLOR);  //nacitanie farebneho obr do OpenCV matice
    }

    if (map_image.empty()) {  //osetrenie nenacitaneho obrazka
        std::cerr << "Chyba: mapu sa nepodarilo nacitat." << std::endl;
        return -1;
    }

    const double map_resolution = 0.05;  //rozlisenie mapy

    environment::Config env_config;  /konfig strukt pre enviroment
    env_config.map_filename = path_to_map;
    env_config.resolution = map_resolution;

    auto env = std::make_shared<environment::Environment>(env_config);

    lidar::Config lidar_config; //konfig strukt pre lidar
    lidar_config.max_range = 5.0;
    lidar_config.beam_count = 360;
    lidar_config.first_ray_angle = 0.0;
    lidar_config.last_ray_angle = 2.0 * M_PI;

    lidar::Lidar robot_lidar(lidar_config, env);

    const double canvas_scale = 1.0 / map_resolution;

    AppContext ctx;
    ctx.scale = canvas_scale;
    ctx.robot_states.push_back({2.0, 2.0, 0.0, {0.0, 0.0}});  //pociatocny stav robota

    canvas::Canvas visualizer(map_image, canvas_scale);

    cv::namedWindow("Simulator", cv::WINDOW_NORMAL);
    cv::resizeWindow("Simulator", 1280, 720);
    cv::setMouseCallback("Simulator", onMouse, &ctx);

    std::cout << "Simulacia spustena. Klikni do mapy pre pridanie novej pozicie." << std::endl;
    std::cout << "Stlac q pre ukoncenie." << std::endl;

    while (true) {  //hlavna slucka aplikacie
        if (ctx.needs_update) {
            visualizer.clear();

            for (const auto& state : ctx.robot_states) {
                auto scan_results = robot_lidar.scan(state);
                visualizer.drawLidar(scan_results);
                visualizer.drawRobot(state);
            }

            visualizer.show();
            ctx.needs_update = false;
        }

        const char key = static_cast<char>(cv::waitKey(10));
        if (key == 'q') {
            break;
        }
    }

    return 0;
}

  
