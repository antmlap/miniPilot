#include "LaneDetector.h"
#include <cmath>
#include <algorithm>
#include <numeric>
#include <sstream>
#include <iomanip>

LaneDetector::LaneDetector(int image_width, int image_height, const LaneDetectorConfig& config)
    : image_width_(image_width)
    , image_height_(image_height)
    , config_(config)
    , image_center_(image_width / 2.0, image_height / 2.0)
    , filtered_cte_(0.0)
    , first_frame_(true)
{
    // Precompute ROI vertices (trapezoid shape)
    int roi_top_y = static_cast<int>(image_height_ * config_.roi_top_y_fraction);
    int roi_bottom_y = image_height_;
    int top_margin = static_cast<int>(image_width_ * config_.roi_top_margin_fraction);
    int bottom_margin = static_cast<int>(image_width_ * config_.roi_bottom_margin_fraction);
    
    roi_vertices_.push_back(cv::Point(bottom_margin, roi_bottom_y));
    roi_vertices_.push_back(cv::Point(image_width_ - bottom_margin, roi_bottom_y));
    roi_vertices_.push_back(cv::Point(image_width_ - top_margin, roi_top_y));
    roi_vertices_.push_back(cv::Point(top_margin, roi_top_y));
}

double LaneDetector::detectLanes(const cv::Mat& frame) {
    // Reset detected lines
    detected_lines_.clear();
    
    // Convert BGR to grayscale
    cv::Mat gray;
    if (frame.channels() == 3) {
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
    } else {
        gray = frame.clone();
    }
    
    // Step 1: Apply Canny edge detection
    cv::Mat edges = applyCanny(gray);
    
    // Step 2: Extract Region of Interest (lower portion where lanes are visible)
    cv::Mat roi = extractROI(edges);
    
    // Step 3: Detect lines using Probabilistic Hough Transform
    std::vector<cv::Vec4i> all_lines = detectHoughLines(roi);
    
    // Step 4: Filter lines by slope to remove horizontal noise
    detected_lines_ = filterLinesBySlope(all_lines);
    
    // Step 5: Calculate lane center from detected lines
    lane_center_ = calculateLaneCenter(detected_lines_);
    
    // Step 6: Calculate Cross Track Error (CTE)
    // CTE = lane_center_x - image_center_x
    // Positive = vehicle is left of lane center (need to steer right)
    // Negative = vehicle is right of lane center (need to steer left)
    double raw_cte = lane_center_.x - image_center_.x;
    
    // Step 7: Apply temporal filtering for stability
    if (config_.enable_temporal_filter) {
        if (first_frame_) {
            filtered_cte_ = raw_cte;
            first_frame_ = false;
        } else {
            // Exponential moving average
            filtered_cte_ = config_.temporal_alpha * raw_cte + 
                           (1.0 - config_.temporal_alpha) * filtered_cte_;
        }
        return filtered_cte_;
    }
    
    return raw_cte;
}

cv::Mat LaneDetector::applyCanny(const cv::Mat& gray) const {
    cv::Mat edges;
    
    // Apply Gaussian blur to reduce noise
    cv::Mat blurred;
    cv::GaussianBlur(gray, blurred, 
                     cv::Size(config_.gaussian_kernel_size, config_.gaussian_kernel_size), 
                     config_.gaussian_sigma);
    
    // Canny edge detection with configurable thresholds
    cv::Canny(blurred, edges, config_.canny_low_threshold, config_.canny_high_threshold);
    
    return edges;
}

cv::Mat LaneDetector::extractROI(const cv::Mat& edges) const {
    // Create a mask for the region of interest
    cv::Mat mask = cv::Mat::zeros(edges.size(), CV_8UC1);
    
    // Fill the precomputed polygon
    cv::fillPoly(mask, std::vector<std::vector<cv::Point>>{roi_vertices_}, cv::Scalar(255));
    
    // Apply mask
    cv::Mat roi;
    cv::bitwise_and(edges, mask, roi);
    
    return roi;
}

std::vector<cv::Vec4i> LaneDetector::detectHoughLines(const cv::Mat& roi) const {
    std::vector<cv::Vec4i> lines;
    
    // Probabilistic Hough Line Transform with configurable parameters
    cv::HoughLinesP(roi, lines, 
                    config_.hough_rho, 
                    config_.hough_theta_deg * CV_PI / 180.0,
                    config_.hough_threshold, 
                    config_.hough_min_line_length, 
                    config_.hough_max_line_gap);
    
    return lines;
}

std::vector<cv::Vec4i> LaneDetector::filterLinesBySlope(const std::vector<cv::Vec4i>& lines) const {
    std::vector<cv::Vec4i> filtered_lines;
    
    for (const auto& line : lines) {
        int x1 = line[0], y1 = line[1], x2 = line[2], y2 = line[3];
        
        // Calculate slope
        double dx = static_cast<double>(x2 - x1);
        double dy = static_cast<double>(y2 - y1);
        
        // Avoid division by zero (vertical lines)
        if (std::abs(dx) < 1e-6) {
            continue;
        }
        
        double slope = std::abs(dy / dx);
        
        // Keep lines with reasonable slope (not horizontal, not too vertical)
        if (slope >= config_.min_slope && slope <= config_.max_slope) {
            filtered_lines.push_back(line);
        }
    }
    
    return filtered_lines;
}

cv::Point2d LaneDetector::calculateLaneCenter(const std::vector<cv::Vec4i>& lines) const {
    if (lines.empty()) {
        // No lines detected - return image center (assume we're centered)
        return image_center_;
    }
    
    // Separate lines into left and right lanes based on their position and slope
    std::vector<cv::Point2d> left_lane_points;
    std::vector<cv::Point2d> right_lane_points;
    
    for (const auto& line : lines) {
        int x1 = line[0], y1 = line[1], x2 = line[2], y2 = line[3];
        
        double dx = static_cast<double>(x2 - x1);
        double dy = static_cast<double>(y2 - y1);
        
        if (std::abs(dx) < 1e-6) {
            continue;
        }
        
        double slope = dy / dx;
        
        // Use the bottom point of the line (closer to vehicle)
        int bottom_x = (y1 > y2) ? x1 : x2;
        
        // Classify as left or right lane based on slope and position
        // In image coordinates: y increases downward
        // Left lane: negative slope (top-left to bottom-right)
        // Right lane: positive slope (top-right to bottom-left)
        if (slope < 0 && bottom_x < image_center_.x) {
            left_lane_points.push_back(cv::Point2d(bottom_x, 0));
        } else if (slope > 0 && bottom_x > image_center_.x) {
            right_lane_points.push_back(cv::Point2d(bottom_x, 0));
        }
    }
    
    // Calculate average x-position for each lane
    double left_lane_x = 0.0;
    double right_lane_x = 0.0;
    
    if (!left_lane_points.empty()) {
        double sum_x = 0.0;
        for (const auto& pt : left_lane_points) {
            sum_x += pt.x;
        }
        left_lane_x = sum_x / left_lane_points.size();
    } else {
        // No left lane detected - assume default position
        left_lane_x = image_width_ * 0.25;
    }
    
    if (!right_lane_points.empty()) {
        double sum_x = 0.0;
        for (const auto& pt : right_lane_points) {
            sum_x += pt.x;
        }
        right_lane_x = sum_x / right_lane_points.size();
    } else {
        // No right lane detected - assume default position
        right_lane_x = image_width_ * 0.75;
    }
    
    // Lane center is the midpoint between left and right lanes
    double lane_center_x = (left_lane_x + right_lane_x) / 2.0;
    double lane_center_y = image_height_ * 0.9;
    
    return cv::Point2d(lane_center_x, lane_center_y);
}

void LaneDetector::drawVisualization(cv::Mat& frame, double steering_angle_rad, double cte) const {
    // Colors (BGR format)
    const cv::Scalar COLOR_LEFT_LANE(255, 100, 100);    // Blue-ish
    const cv::Scalar COLOR_RIGHT_LANE(100, 100, 255);   // Red-ish
    const cv::Scalar COLOR_LANE_CENTER(0, 255, 0);      // Green
    const cv::Scalar COLOR_IMAGE_CENTER(0, 255, 255);   // Yellow
    const cv::Scalar COLOR_ROI(255, 255, 0);            // Cyan
    const cv::Scalar COLOR_TEXT(255, 255, 255);         // White
    const cv::Scalar COLOR_HUD_BG(0, 0, 0);             // Black
    
    // Draw ROI polygon (semi-transparent)
    cv::Mat overlay = frame.clone();
    cv::polylines(overlay, std::vector<std::vector<cv::Point>>{roi_vertices_}, 
                  true, COLOR_ROI, 2);
    cv::addWeighted(overlay, 0.3, frame, 0.7, 0, frame);
    
    // Draw detected lines (subtle, just for debugging)
    for (const auto& line : detected_lines_) {
        int x1 = line[0], y1 = line[1], x2 = line[2], y2 = line[3];
        double dx = static_cast<double>(x2 - x1);
        double dy = static_cast<double>(y2 - y1);
        cv::Scalar color = (dx != 0 && (dy / dx) < 0) ? COLOR_LEFT_LANE : COLOR_RIGHT_LANE;
        cv::line(frame, cv::Point(x1, y1), cv::Point(x2, y2), color, 2);
    }
    
    // ========== TESLA YOKE STEERING WHEEL ==========
    double steering_deg = steering_angle_rad * 180.0 / CV_PI * 10.0;  // x10 for realistic display
    int cx = image_width_ / 2;
    int cy = image_height_ - 85;  // Position at bottom of screen
    
    // Rotation (amplified for dramatic visibility)
    double rot = steering_angle_rad * 12.0;
    
    // Helper to rotate point around center
    auto rotPt = [&](double px, double py) -> cv::Point {
        double dx = px - cx, dy = py - cy;
        return cv::Point(
            cx + static_cast<int>(dx * std::cos(rot) - dy * std::sin(rot)),
            cy + static_cast<int>(dx * std::sin(rot) + dy * std::cos(rot))
        );
    };
    
    // Tesla Yoke dimensions (larger, more prominent)
    int outer_w = 95;   // Half width of outer edge
    int inner_w = 70;   // Half width of inner opening
    int grip_h = 55;    // Height of grips
    int grip_w = 22;    // Width of grips
    int bottom_h = 15;  // Height of bottom bar
    
    // Draw subtle shadow first
    cv::ellipse(frame, cv::Point(cx + 4, cy + 4), cv::Size(outer_w, grip_h), 
                0, 150, 390, cv::Scalar(0, 0, 0), 20);
    
    // LEFT GRIP - main body
    std::vector<cv::Point> left_grip;
    left_grip.push_back(rotPt(cx - outer_w, cy - grip_h + 15));    // Top outer
    left_grip.push_back(rotPt(cx - outer_w + grip_w, cy - grip_h + 8));  // Top inner
    left_grip.push_back(rotPt(cx - outer_w + grip_w, cy + 20));    // Bottom inner
    left_grip.push_back(rotPt(cx - outer_w + grip_w - 8, cy + 25)); // Bottom curve
    left_grip.push_back(rotPt(cx - outer_w, cy + 20));             // Bottom outer
    cv::fillPoly(frame, std::vector<std::vector<cv::Point>>{left_grip}, cv::Scalar(45, 45, 50));
    cv::polylines(frame, std::vector<std::vector<cv::Point>>{left_grip}, true, cv::Scalar(70, 70, 80), 2);
    
    // RIGHT GRIP - main body
    std::vector<cv::Point> right_grip;
    right_grip.push_back(rotPt(cx + outer_w, cy - grip_h + 15));    // Top outer
    right_grip.push_back(rotPt(cx + outer_w - grip_w, cy - grip_h + 8));  // Top inner
    right_grip.push_back(rotPt(cx + outer_w - grip_w, cy + 20));    // Bottom inner
    right_grip.push_back(rotPt(cx + outer_w - grip_w + 8, cy + 25)); // Bottom curve
    right_grip.push_back(rotPt(cx + outer_w, cy + 20));             // Bottom outer
    cv::fillPoly(frame, std::vector<std::vector<cv::Point>>{right_grip}, cv::Scalar(45, 45, 50));
    cv::polylines(frame, std::vector<std::vector<cv::Point>>{right_grip}, true, cv::Scalar(70, 70, 80), 2);
    
    // BOTTOM BAR connecting the grips
    std::vector<cv::Point> bottom_bar;
    bottom_bar.push_back(rotPt(cx - inner_w + 10, cy + 25));
    bottom_bar.push_back(rotPt(cx + inner_w - 10, cy + 25));
    bottom_bar.push_back(rotPt(cx + inner_w - 5, cy + 25 + bottom_h));
    bottom_bar.push_back(rotPt(cx - inner_w + 5, cy + 25 + bottom_h));
    cv::fillPoly(frame, std::vector<std::vector<cv::Point>>{bottom_bar}, cv::Scalar(40, 40, 45));
    cv::polylines(frame, std::vector<std::vector<cv::Point>>{bottom_bar}, true, cv::Scalar(65, 65, 75), 2);
    
    // CENTER HUB (Tesla logo area)
    cv::ellipse(frame, rotPt(cx, cy - 5), cv::Size(35, 28), rot * 180 / CV_PI, 
                0, 360, cv::Scalar(30, 30, 35), -1);
    cv::ellipse(frame, rotPt(cx, cy - 5), cv::Size(35, 28), rot * 180 / CV_PI, 
                0, 360, cv::Scalar(60, 60, 70), 2);
    
    // Stylized "T" for Tesla on hub
    cv::line(frame, rotPt(cx - 12, cy - 18), rotPt(cx + 12, cy - 18), cv::Scalar(120, 120, 130), 2);
    cv::line(frame, rotPt(cx, cy - 18), rotPt(cx, cy + 5), cv::Scalar(120, 120, 130), 2);
    
    // SCROLL WHEELS on grips (left)
    cv::Point left_wheel = rotPt(cx - outer_w + grip_w/2, cy - 15);
    cv::ellipse(frame, left_wheel, cv::Size(8, 12), rot * 180 / CV_PI, 
                0, 360, cv::Scalar(25, 25, 30), -1);
    cv::ellipse(frame, left_wheel, cv::Size(8, 12), rot * 180 / CV_PI, 
                0, 360, cv::Scalar(80, 80, 90), 1);
    // Texture lines on scroll wheel
    for (int i = -8; i <= 8; i += 4) {
        cv::Point p1 = rotPt(cx - outer_w + grip_w/2 - 6, cy - 15 + i);
        cv::Point p2 = rotPt(cx - outer_w + grip_w/2 + 6, cy - 15 + i);
        cv::line(frame, p1, p2, cv::Scalar(55, 55, 60), 1);
    }
    
    // SCROLL WHEELS on grips (right)
    cv::Point right_wheel = rotPt(cx + outer_w - grip_w/2, cy - 15);
    cv::ellipse(frame, right_wheel, cv::Size(8, 12), rot * 180 / CV_PI, 
                0, 360, cv::Scalar(25, 25, 30), -1);
    cv::ellipse(frame, right_wheel, cv::Size(8, 12), rot * 180 / CV_PI, 
                0, 360, cv::Scalar(80, 80, 90), 1);
    for (int i = -8; i <= 8; i += 4) {
        cv::Point p1 = rotPt(cx + outer_w - grip_w/2 - 6, cy - 15 + i);
        cv::Point p2 = rotPt(cx + outer_w - grip_w/2 + 6, cy - 15 + i);
        cv::line(frame, p1, p2, cv::Scalar(55, 55, 60), 1);
    }
    
    // ORIENTATION MARKER - red stripe at top of left grip
    std::vector<cv::Point> marker;
    marker.push_back(rotPt(cx - outer_w + 3, cy - grip_h + 17));
    marker.push_back(rotPt(cx - outer_w + grip_w - 3, cy - grip_h + 10));
    marker.push_back(rotPt(cx - outer_w + grip_w - 3, cy - grip_h + 14));
    marker.push_back(rotPt(cx - outer_w + 3, cy - grip_h + 21));
    cv::fillPoly(frame, std::vector<std::vector<cv::Point>>{marker}, cv::Scalar(60, 60, 200));
    
    // STEERING ANGLE DISPLAY - positioned above the yoke
    int display_y = cy - grip_h - 30;
    cv::rectangle(frame, cv::Point(cx - 45, display_y - 18), 
                  cv::Point(cx + 45, display_y + 8), cv::Scalar(15, 15, 20), -1);
    cv::rectangle(frame, cv::Point(cx - 45, display_y - 18), 
                  cv::Point(cx + 45, display_y + 8), cv::Scalar(50, 50, 60), 1);
    
    std::stringstream ss_angle;
    ss_angle << std::fixed << std::setprecision(1) << steering_deg;
    
    // Color based on steering intensity
    cv::Scalar angle_color;
    if (std::abs(steering_deg) < 5.0) {
        angle_color = cv::Scalar(0, 220, 120);  // Green - centered
    } else if (std::abs(steering_deg) < 15.0) {
        angle_color = cv::Scalar(0, 200, 255);  // Orange - moderate
    } else {
        angle_color = cv::Scalar(100, 100, 255); // Red - aggressive
    }
    
    // Draw the angle value centered
    cv::putText(frame, ss_angle.str(), cv::Point(cx - 25, display_y + 2),
                cv::FONT_HERSHEY_SIMPLEX, 0.65, angle_color, 2);
    // Draw degree symbol as small circle
    cv::circle(frame, cv::Point(cx + 22, display_y - 10), 3, angle_color, 1);
    
    // TURN INDICATORS - arrows on sides
    if (steering_deg < -3.0) {
        // Left turn - green arrow
        int arrow_x = cx - outer_w - 25;
        cv::arrowedLine(frame, cv::Point(arrow_x + 20, cy - 10), 
                        cv::Point(arrow_x, cy - 10),
                        cv::Scalar(0, 200, 100), 3, cv::LINE_AA, 0, 0.4);
    }
    if (steering_deg > 3.0) {
        // Right turn - green arrow
        int arrow_x = cx + outer_w + 25;
        cv::arrowedLine(frame, cv::Point(arrow_x - 20, cy - 10), 
                        cv::Point(arrow_x, cy - 10),
                        cv::Scalar(0, 200, 100), 3, cv::LINE_AA, 0, 0.4);
    }
    
    // Draw HUD text background
    cv::rectangle(frame, cv::Point(10, 10), cv::Point(280, 120), COLOR_HUD_BG, -1);
    cv::rectangle(frame, cv::Point(10, 10), cv::Point(280, 120), cv::Scalar(100, 100, 100), 1);
    
    // Format HUD text
    std::stringstream ss;
    ss << std::fixed << std::setprecision(1);
    
    // CTE display
    ss.str("");
    ss << "CTE: " << cte << " px";
    cv::putText(frame, ss.str(), cv::Point(20, 35), 
                cv::FONT_HERSHEY_SIMPLEX, 0.6, COLOR_TEXT, 2);
    
    // Steering angle display
    ss.str("");
    ss << "Steering: " << steering_deg << " deg";
    cv::putText(frame, ss.str(), cv::Point(20, 60), 
                cv::FONT_HERSHEY_SIMPLEX, 0.6, COLOR_TEXT, 2);
    
    // Lines detected
    ss.str("");
    ss << "Lines: " << detected_lines_.size();
    cv::putText(frame, ss.str(), cv::Point(20, 85), 
                cv::FONT_HERSHEY_SIMPLEX, 0.6, COLOR_TEXT, 2);
    
    // Filtered CTE
    ss.str("");
    ss << "Filtered CTE: " << filtered_cte_ << " px";
    cv::putText(frame, ss.str(), cv::Point(20, 110), 
                cv::FONT_HERSHEY_SIMPLEX, 0.6, COLOR_TEXT, 2);
}

void LaneDetector::reset() {
    detected_lines_.clear();
    lane_center_ = image_center_;
    filtered_cte_ = 0.0;
    first_frame_ = true;
}
