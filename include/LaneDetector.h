#ifndef LANE_DETECTOR_H
#define LANE_DETECTOR_H

#include <opencv2/opencv.hpp>
#include <vector>
#include "Config.h"

/**
 * @brief LaneDetector - Classical computer vision lane detection using Canny and Hough Transform
 * 
 * This class processes raw video frames to detect lane lines and calculate
 * the Cross Track Error (CTE) - the distance from the vehicle's center to
 * the lane center.
 */
class LaneDetector {
public:
    /**
     * @brief Constructor with configuration
     * @param image_width Width of input images (for ROI calculation)
     * @param image_height Height of input images (for ROI calculation)
     * @param config Configuration parameters (optional, uses defaults if not provided)
     */
    LaneDetector(int image_width, int image_height, const LaneDetectorConfig& config = LaneDetectorConfig());

    /**
     * @brief Destructor
     */
    ~LaneDetector() = default;

    /**
     * @brief Process a single frame and detect lane lines
     * @param frame Input BGR image frame (passed by const reference for performance)
     * @return Cross Track Error (CTE) in pixels. Positive = right of center, Negative = left of center
     */
    double detectLanes(const cv::Mat& frame);

    /**
     * @brief Draw visualization overlay on a frame
     * @param frame Frame to draw on (will be modified)
     * @param steering_angle_rad Current steering angle for HUD display
     * @param cte Current cross track error for HUD display
     */
    void drawVisualization(cv::Mat& frame, double steering_angle_rad, double cte) const;

    /**
     * @brief Get the detected lane lines for visualization
     * @return Vector of detected lane line endpoints
     */
    const std::vector<cv::Vec4i>& getDetectedLines() const { return detected_lines_; }

    /**
     * @brief Get the lane center point for visualization
     * @return Lane center point (x, y) in image coordinates
     */
    cv::Point2d getLaneCenter() const { return lane_center_; }

    /**
     * @brief Get the filtered CTE (after temporal smoothing)
     * @return Filtered CTE value
     */
    double getFilteredCTE() const { return filtered_cte_; }

    /**
     * @brief Reset detector state (useful for reinitialization)
     */
    void reset();

    /**
     * @brief Update configuration at runtime
     * @param config New configuration
     */
    void setConfig(const LaneDetectorConfig& config) { config_ = config; }

private:
    int image_width_;
    int image_height_;
    LaneDetectorConfig config_;
    
    // Detected lane lines (x1, y1, x2, y2)
    std::vector<cv::Vec4i> detected_lines_;
    
    // Calculated lane center point
    cv::Point2d lane_center_;
    
    // Image center (vehicle position reference)
    cv::Point2d image_center_;
    
    // Temporal filtering state
    double filtered_cte_ = 0.0;
    bool first_frame_ = true;
    
    // Cached ROI vertices (computed once)
    std::vector<cv::Point> roi_vertices_;

    /**
     * @brief Apply Canny edge detection
     * @param gray Input grayscale image
     * @return Edge-detected binary image
     */
    cv::Mat applyCanny(const cv::Mat& gray) const;

    /**
     * @brief Extract region of interest (lower portion of image where lanes are visible)
     * @param edges Edge-detected image
     * @return Masked ROI image
     */
    cv::Mat extractROI(const cv::Mat& edges) const;

    /**
     * @brief Detect lines using Hough Transform
     * @param roi Region of interest image
     * @return Vector of detected line segments
     */
    std::vector<cv::Vec4i> detectHoughLines(const cv::Mat& roi) const;

    /**
     * @brief Filter lines by slope to remove horizontal noise (shadows, etc.)
     * @param lines Input lines
     * @return Filtered lines (only left and right lane candidates)
     */
    std::vector<cv::Vec4i> filterLinesBySlope(const std::vector<cv::Vec4i>& lines) const;

    /**
     * @brief Calculate lane center from detected lines
     * @param lines Filtered lane lines
     * @return Lane center point
     */
    cv::Point2d calculateLaneCenter(const std::vector<cv::Vec4i>& lines) const;
};

#endif // LANE_DETECTOR_H

