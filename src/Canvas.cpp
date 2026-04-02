#include "Canvas.h"

namespace canvas {

Canvas::Canvas(const cv::Mat& background, double scale) //konstruktor
    : scale_(scale) {
    background_ = background.clone();
    frame_ = background_.clone();   
}

int Canvas::toPixelX(double metric_x) const { //prevod px na metre
    return static_cast<int>(metric_x * scale_);
}

int Canvas::toPixelY(double metric_y) const {
    return static_cast<int>(metric_y * scale_);
}

void Canvas::show() const { //zobrazuje aktualny frame
    if (!frame_.empty()) {  //osetrenie ak by bol prazdny
        cv::imshow("Simulator", frame_); 
    }
}

void Canvas::clear() {  
    frame_ = background_.clone();
}

void Canvas::drawLidar(const std::vector<geometry::Point2d>& scan) { //vykreslenie vsetkych bodov lidaru
    for (const auto& point : scan) {  //prechadzanie bodov zo scanu 
        int px = toPixelX(point.x);
        int py = toPixelY(point.y);

        // Vykreslenie bodu lidaru (maly cerveny kruh)
        if (px >= 0 && px < frame_.cols && py >= 0 && py < frame_.rows) {
            cv::circle(frame_, cv::Point(px, py), 2, cv::Scalar(0, 0, 255), -1);
        }
    }
}

void Canvas::drawRobot(const geometry::RobotState& state) {
    int rx = toPixelX(state.x);
    int ry = toPixelY(state.y);

    // Vykreslenie robota (zelený kruh) 
    if (rx >= 0 && rx < frame_.cols && ry >= 0 && ry < frame_.rows) {
        cv::circle(frame_, cv::Point(rx, ry), 5, cv::Scalar(0, 255, 0), -1);
        
        // čiara naznačujúca smer (theta)
        int line_end_x = rx + static_cast<int>(15 * cos(state.theta));
        int line_end_y = ry + static_cast<int>(15 * sin(state.theta));
        cv::line(frame_, cv::Point(rx, ry), cv::Point(line_end_x, line_end_y), cv::Scalar(255, 0, 0), 2);
    }
}

} // namespace canvas