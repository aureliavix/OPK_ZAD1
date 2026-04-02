#include "Environment.h"
#include <stdexcept>

namespace environment {

Environment::Environment(const Config& config)  //konstruktor prostredia
    : resolution_(config.resolution)
{ map_ = cv::imread(config.map_filename, cv::IMREAD_GRAYSCALE);  //nacitavanie mapy ako grayscale obr

    if (map_.empty()) {
        throw std::runtime_error("Nepodarilo sa nacitat mapu: " + config.map_filename);
    }

    if (resolution_ <= 0.0) {
        throw std::runtime_error("Rozlisenie musi byt kladne cislo.");
    }
}

bool Environment::isOccupied(double x, double y) const  //zistujeme ci je bod v prostredi obsadeny
{
    const int px = static_cast<int>(x / resolution_);  // zmen az metrov na px
    const int py = static_cast<int>(y / resolution_);

    if (px < 0 || py < 0 || px >= map_.cols || py >= map_.rows) {  //ak je bod mimo mapy tak je obsadeny
        return true;
    }

    return map_.at<uchar>(py, px) == 0;
}

double Environment::getWidth() const
{
    return map_.cols * resolution_;
}

double Environment::getHeight() const
{
    return map_.rows * resolution_;
}

} // namespace environment