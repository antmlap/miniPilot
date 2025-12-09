#ifndef CONFIG_H
#define CONFIG_H

#include <string>

/**
 * @brief Configuration for the Lane Detector vision pipeline
 */
struct LaneDetectorConfig {
    // Canny edge detection parameters
    int canny_low_threshold = 30;        // Lower threshold for synthetic images
    int canny_high_threshold = 100;
    int gaussian_kernel_size = 5;
    double gaussian_sigma = 1.0;
    
    // Hough transform parameters
    double hough_rho = 1.0;              // Distance resolution (pixels)
    double hough_theta_deg = 1.0;        // Angular resolution (degrees)
    int hough_threshold = 30;            // Lower threshold for synthetic
    int hough_min_line_length = 40;      // Minimum line length (pixels)
    int hough_max_line_gap = 20;         // Larger gap tolerance
    
    // Slope filtering
    double min_slope = 0.2;              // Minimum |slope| to keep (lower for wider lanes)
    double max_slope = 5.0;              // Maximum |slope| to keep (higher tolerance)
    
    // ROI (Region of Interest) - fractions of image dimensions
    double roi_top_y_fraction = 0.5;     // ROI starts at this fraction from top
    double roi_top_margin_fraction = 0.05;     // Smaller margin to capture more
    double roi_bottom_margin_fraction = 0.02;  // Smaller margin at bottom
    
    // Temporal filtering (exponential moving average)
    double temporal_alpha = 0.4;         // Higher = more responsive
    bool enable_temporal_filter = true;
};

/**
 * @brief Configuration for the PID Controller
 */
struct PIDConfig {
    double kp = 0.002;    // Proportional gain (tuned for pixel error -> radians)
    double ki = 0.0001;   // Integral gain
    double kd = 0.001;    // Derivative gain
    
    // Output limits (steering angle in radians)
    double min_output = -0.5;   // ~-28 degrees
    double max_output = 0.5;    // ~+28 degrees
    
    // Integral windup limits
    double min_integral = -100.0;
    double max_integral = 100.0;
};

/**
 * @brief Configuration for the Vehicle Model
 */
struct VehicleConfig {
    double wheelbase = 2.5;           // Distance between front and rear axles (meters)
    double initial_velocity = 10.0;   // Initial velocity (m/s) = 36 km/h
    
    // Steering constraints
    double max_steering_angle = 0.5;  // Maximum steering angle (radians) ~28 degrees
    double max_steering_rate = 1.5;   // Maximum steering rate (rad/s) - fast like real driving
};

/**
 * @brief Configuration for the Simulation
 */
struct SimulationConfig {
    double dt = 0.033;              // Time step (seconds) - ~30 FPS
    int max_iterations = 1000;      // Maximum simulation steps
    bool enable_visualization = true;
    bool save_output_video = false;
    std::string input_video_path = "";
    std::string output_video_path = "output.avi";
    
    // Display settings
    int display_width = 960;
    int display_height = 540;
};

/**
 * @brief Master configuration containing all sub-configurations
 */
struct MiniPilotConfig {
    LaneDetectorConfig lane_detector;
    PIDConfig pid;
    VehicleConfig vehicle;
    SimulationConfig simulation;
};

#endif // CONFIG_H

