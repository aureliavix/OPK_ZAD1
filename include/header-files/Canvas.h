#include <opencv2/opencv.hpp>
#include "Geometry.h"
#include <vector>

namespace canvas {

    class Canvas
    {
        public:
            Canvas(const cv::Mat& background, double scale);
            void clear();
            void show() const;
            void drawLidar(const std::vector<geometry::Point2d>& scan);
            void drawRobot(const geometry::RobotState& state);
        
        private: 
            cv::Mat background_;
            cv::Mat frame_; 
            double scale_;
            int height_;
            int width_;
            int toPixelX(double metric_x)const;
            int toPixelY(double metric_y)const;
    };
}