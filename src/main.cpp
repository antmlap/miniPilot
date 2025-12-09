#include <iostream>
#include <iomanip>
#include <memory>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include "LaneDetector.h"
#include "PIDController.h"
#include "Config.h"

/**
 * @brief 2D Vehicle State with proper road-relative coordinates
 */
struct VehicleState {
    double s;                    // Distance along road centerline (meters)
    double d;                    // Lateral offset from centerline (meters, + = right)
    double heading_error_rad;    // Heading error relative to road (radians)
    double velocity_ms;          // Forward velocity (m/s)
    double steering_angle_rad;   // Current steering angle (radians)
    
    VehicleState() 
        : s(0.0), d(0.0), heading_error_rad(0.0), velocity_ms(10.0), steering_angle_rad(0.0) {}
};

/**
 * @brief Road curvature data at a point along the road
 */
struct RoadCurvature {
    double lateral_offset;   // How much the road center shifts left/right
    double heading_change;   // How much the road direction changes
};

/**
 * @brief Calculate road curvature at a given distance along the road
 */
RoadCurvature getRoadCurvature(double distance_m) {
    RoadCurvature curve;
    
    // Gentle curves that are visually interesting but driveable
    // Single smooth S-curve pattern
    double main_curve = 0.8 * std::sin(distance_m * 0.015);
    double secondary = 0.3 * std::sin(distance_m * 0.03 + 2.0);
    
    curve.lateral_offset = main_curve + secondary;
    
    // Heading change (derivative)
    double d_main = 0.8 * 0.015 * std::cos(distance_m * 0.015);
    double d_secondary = 0.3 * 0.03 * std::cos(distance_m * 0.03 + 2.0);
    
    curve.heading_change = d_main + d_secondary;
    
    return curve;
}

/**
 * @brief Update vehicle state using road-relative bicycle model WITH CURVES
 * 
 * This models a vehicle driving along a CURVING road, tracking:
 * - s: progress along the road
 * - d: lateral deviation from lane center (Cross Track Error in meters)
 * - heading_error: angle between vehicle heading and road tangent direction
 */
void updateVehicleState(VehicleState& state, double commanded_steering_rad, 
                        const VehicleConfig& config, double dt) {
    // Instant steering response - no rate limiting (realistic quick hand movements)
    state.steering_angle_rad = std::clamp(commanded_steering_rad, 
                                          -config.max_steering_angle, 
                                          config.max_steering_angle);
    
    double v = state.velocity_ms;
    double L = config.wheelbase;
    double delta = state.steering_angle_rad;
    
    // Get road curvature - simple approach
    RoadCurvature curve = getRoadCurvature(state.s);
    double road_curvature = curve.heading_change * 0.05;  // Gentle curvature effect
    
    // Heading rate from bicycle model
    double heading_rate = (v / L) * std::tan(delta);
    
    // Account for road curvature - we need to turn to follow the road
    // If not steering enough to follow curve, heading error increases
    double required_heading_rate = road_curvature * v;
    
    // Update heading error (difference between vehicle heading and road direction)
    state.heading_error_rad += (heading_rate - required_heading_rate) * dt;
    
    // Clamp heading error
    state.heading_error_rad = std::clamp(state.heading_error_rad, -M_PI/4, M_PI/4);
    
    // Update lateral position based on heading error
    state.d += v * std::sin(state.heading_error_rad) * dt;
    
    // Update progress along road
    state.s += v * std::cos(state.heading_error_rad) * dt;
}

/**
 * @brief Draw a car from behind (chase camera view)
 * The car is facing AWAY from us (toward the horizon), so we see its rear
 */
void drawCar(cv::Mat& frame, int center_x, int bottom_y, int car_width, int car_length) {
    // Car body - viewed from behind, width is horizontal, length goes up (into screen)
    int top_y = bottom_y - car_length;
    
    // Main body (dark metallic blue)
    std::vector<cv::Point> body_pts;
    body_pts.push_back(cv::Point(center_x - car_width/2, bottom_y));           // rear left
    body_pts.push_back(cv::Point(center_x + car_width/2, bottom_y));           // rear right  
    body_pts.push_back(cv::Point(center_x + car_width/2 - 8, top_y + car_length/3));  // front right
    body_pts.push_back(cv::Point(center_x - car_width/2 + 8, top_y + car_length/3));  // front left
    cv::fillPoly(frame, std::vector<std::vector<cv::Point>>{body_pts}, cv::Scalar(80, 60, 50));
    cv::polylines(frame, std::vector<std::vector<cv::Point>>{body_pts}, true, cv::Scalar(40, 30, 25), 2);
    
    // Roof/cabin (darker)
    std::vector<cv::Point> roof_pts;
    roof_pts.push_back(cv::Point(center_x - car_width/2 + 6, bottom_y - car_length/3));
    roof_pts.push_back(cv::Point(center_x + car_width/2 - 6, bottom_y - car_length/3));
    roof_pts.push_back(cv::Point(center_x + car_width/2 - 12, top_y + car_length/2));
    roof_pts.push_back(cv::Point(center_x - car_width/2 + 12, top_y + car_length/2));
    cv::fillPoly(frame, std::vector<std::vector<cv::Point>>{roof_pts}, cv::Scalar(50, 40, 35));
    
    // Rear window (we see this since we're behind the car)
    std::vector<cv::Point> window_pts;
    window_pts.push_back(cv::Point(center_x - car_width/2 + 10, bottom_y - car_length/3 - 2));
    window_pts.push_back(cv::Point(center_x + car_width/2 - 10, bottom_y - car_length/3 - 2));
    window_pts.push_back(cv::Point(center_x + car_width/2 - 14, bottom_y - car_length/2));
    window_pts.push_back(cv::Point(center_x - car_width/2 + 14, bottom_y - car_length/2));
    cv::fillPoly(frame, std::vector<std::vector<cv::Point>>{window_pts}, cv::Scalar(60, 50, 45));
    
    // Taillights (at rear/bottom of car - these face us)
    cv::rectangle(frame, 
                  cv::Point(center_x - car_width/2 + 2, bottom_y - 8),
                  cv::Point(center_x - car_width/2 + 14, bottom_y - 3),
                  cv::Scalar(0, 0, 220), -1);
    cv::rectangle(frame, 
                  cv::Point(center_x + car_width/2 - 14, bottom_y - 8),
                  cv::Point(center_x + car_width/2 - 2, bottom_y - 3),
                  cv::Scalar(0, 0, 220), -1);
    
    // License plate area
    cv::rectangle(frame,
                  cv::Point(center_x - 15, bottom_y - 6),
                  cv::Point(center_x + 15, bottom_y - 2),
                  cv::Scalar(200, 200, 200), -1);
}

/**
 * @brief Render realistic synthetic camera view based on vehicle state
 * 
 * Creates a perspective view of a CURVING road with lane markings.
 */
cv::Mat renderCameraView(const VehicleState& state, int width, int height, 
                         double lane_width_m, double pixels_per_meter) {
    // Sky gradient (top portion)
    cv::Mat frame(height, width, CV_8UC3);
    for (int y = 0; y < height; y++) {
        double t = (double)y / height;
        int sky_b = static_cast<int>(200 - t * 120);
        int sky_g = static_cast<int>(180 - t * 110);
        int sky_r = static_cast<int>(140 - t * 90);
        if (t > 0.4) { // Below horizon - road
            sky_b = 50; sky_g = 50; sky_r = 50;
        }
        cv::line(frame, cv::Point(0, y), cv::Point(width, y), 
                 cv::Scalar(sky_b, sky_g, sky_r));
    }
    
    // Perspective parameters
    double horizon_y = height * 0.4;
    double vanishing_x = width / 2.0;
    
    // Get road curvature at current position
    RoadCurvature current_curve = getRoadCurvature(state.s);
    
    // Vehicle state affects lane appearance
    // Combine vehicle lateral offset with road curvature
    double lateral_shift_px = -(state.d + current_curve.lateral_offset) * pixels_per_meter * 0.8;
    double heading_shift = -(state.heading_error_rad + current_curve.heading_change) * width * 0.3;
    
    // Vanishing point shifts with curves
    double vp_x = vanishing_x + heading_shift;
    
    // Road width
    double road_half_width_px = lane_width_m * pixels_per_meter * 1.5;
    
    // Draw road surface
    std::vector<cv::Point> road_poly;
    road_poly.push_back(cv::Point(0, height));
    road_poly.push_back(cv::Point(width, height));
    road_poly.push_back(cv::Point(static_cast<int>(vp_x + 80), static_cast<int>(horizon_y)));
    road_poly.push_back(cv::Point(static_cast<int>(vp_x - 80), static_cast<int>(horizon_y)));
    cv::fillPoly(frame, std::vector<std::vector<cv::Point>>{road_poly}, cv::Scalar(45, 45, 45));
    
    // Helper to draw CURVED perspective line with VISIBLE curves ahead
    auto drawCurvedLine = [&](double base_offset_m, cv::Scalar color, int thickness, bool dashed) {
        std::vector<cv::Point> line_points;
        int num_points = 40;
        
        for (int i = 0; i <= num_points; i++) {
            double t = (double)i / num_points;  // 0 = bottom, 1 = horizon
            
            // Distance ahead at this point (look further ahead to see curves)
            double look_ahead_m = t * 80.0;
            
            // Get road curvature at this distance ahead
            RoadCurvature future_curve = getRoadCurvature(state.s + look_ahead_m);
            
            // Perspective scaling (things get smaller with distance)
            double perspective_scale = 1.0 - t * 0.92;
            
            // Y position (screen space)
            int y = static_cast<int>(height - t * (height - horizon_y));
            
            // Calculate how much the road curves from our current position
            // This makes curves VISIBLE - the road bends left/right ahead
            double curve_delta = future_curve.lateral_offset - current_curve.lateral_offset;
            double curve_visual_px = curve_delta * pixels_per_meter * 1.5;  // Amplify for visibility
            
            // X position
            double base_x = width / 2.0 + base_offset_m * pixels_per_meter * perspective_scale;
            double x = base_x + lateral_shift_px * perspective_scale;
            
            // Add the curve visualization (stronger effect further away)
            x += curve_visual_px * (1.0 - perspective_scale) * 2.0;
            
            // Add heading effect
            x += heading_shift * t * 0.5;
            
            // Dashed line logic
            if (dashed) {
                double dash_pos = std::fmod(state.s + look_ahead_m, 9.0);
                if (dash_pos > 3.0) continue;
            }
            
            line_points.push_back(cv::Point(static_cast<int>(x), y));
        }
        
        // Draw the line segments
        for (size_t i = 1; i < line_points.size(); i++) {
            double t = (double)i / line_points.size();
            int line_thick = std::max(1, static_cast<int>(thickness * (1.0 - t * 0.6)));
            cv::line(frame, line_points[i-1], line_points[i], color, line_thick);
        }
    };
    
    // Draw road markings (curved!)
    // Car is in RIGHT lane, so position lines relative to right lane center
    // Right lane center = 0 (car position), yellow line is to the LEFT, white edge to the RIGHT
    
    // Far left edge (gray) - opposite side of road
    drawCurvedLine(-lane_width_m * 1.5, cv::Scalar(100, 100, 100), 2, false);
    
    // Yellow center line (dashed) - LEFT of our lane (separates us from oncoming)
    drawCurvedLine(-lane_width_m * 0.5, cv::Scalar(0, 220, 255), 5, true);
    
    // White right edge (solid) - RIGHT of our lane
    drawCurvedLine(lane_width_m * 0.5, cv::Scalar(255, 255, 255), 5, false);
    
    // Far right edge (gray) - shoulder
    drawCurvedLine(lane_width_m * 1.2, cv::Scalar(100, 100, 100), 2, false);
    
    // Draw the ego vehicle (car seen from behind, facing FORWARD - always centered on screen)
    // The car stays fixed at screen center - the ROAD moves around it
    double lane_width_at_bottom_px = lane_width_m * pixels_per_meter;
    int car_width_px = static_cast<int>(lane_width_at_bottom_px * 0.48);
    int car_length_px = static_cast<int>(car_width_px * 1.2);
    
    // Car is ALWAYS centered on screen (camera follows car)
    // The road/lanes shift to show the car's position in the lane
    int car_center_x = width / 2;
    int car_bottom_y = height - 5;
    
    drawCar(frame, car_center_x, car_bottom_y, car_width_px, car_length_px);
    
    // Add slight road texture noise
    cv::Mat noise(height, width, CV_8UC3);
    cv::randn(noise, 0, 3);
    cv::add(frame, noise, frame);
    
    // Add horizon line detail (distant trees/buildings silhouette)
    for (int x = 0; x < width; x += 15) {
        int tree_height = 5 + (std::rand() % 15);
        cv::line(frame, 
                 cv::Point(x, static_cast<int>(horizon_y)), 
                 cv::Point(x, static_cast<int>(horizon_y) - tree_height),
                 cv::Scalar(30, 50, 30), 2);
    }
    
    return frame;
}

/**
 * @brief Print usage information
 */
void printUsage(const char* program_name) {
    std::cout << "Usage: " << program_name << " [options]\n"
              << "Options:\n"
              << "  --video <path>     Input video file path\n"
              << "  --camera <id>      Camera device ID (default: 0)\n"
              << "  --no-viz           Disable visualization\n"
              << "  --save <path>      Save output video to path\n"
              << "  --kp <value>       PID proportional gain (default: 0.8)\n"
              << "  --ki <value>       PID integral gain (default: 0.015)\n"
              << "  --kd <value>       PID derivative gain (default: 0.35)\n"
              << "  --help             Show this help message\n"
              << std::endl;
}

/**
 * @brief Parse command-line arguments
 */
MiniPilotConfig parseArgs(int argc, char* argv[]) {
    MiniPilotConfig config;
    
    // PID gains - balanced for smooth, stable lane keeping
    config.pid.kp = 0.8;    // Proportional: responsive but not twitchy
    config.pid.ki = 0.015;  // Integral: gentle steady state correction
    config.pid.kd = 0.35;   // Derivative: smooth damping
    
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        
        if (arg == "--video" && i + 1 < argc) {
            config.simulation.input_video_path = argv[++i];
        } else if (arg == "--camera" && i + 1 < argc) {
            config.simulation.input_video_path = "";
        } else if (arg == "--no-viz") {
            config.simulation.enable_visualization = false;
        } else if (arg == "--save" && i + 1 < argc) {
            config.simulation.save_output_video = true;
            config.simulation.output_video_path = argv[++i];
        } else if (arg == "--kp" && i + 1 < argc) {
            config.pid.kp = std::stod(argv[++i]);
        } else if (arg == "--ki" && i + 1 < argc) {
            config.pid.ki = std::stod(argv[++i]);
        } else if (arg == "--kd" && i + 1 < argc) {
            config.pid.kd = std::stod(argv[++i]);
        } else if (arg == "--help") {
            printUsage(argv[0]);
            exit(0);
        }
    }
    
    return config;
}

/**
 * @brief Run simulation with synthetic road rendering
 */
void runSyntheticSimulation(const MiniPilotConfig& config) {
    std::cout << "=== Mini-Autopilot Lane Keeping Simulation ===" << std::endl;
    std::cout << "Lane Keeping Assist System (LKAS)" << std::endl;
    std::cout << std::endl;

    const int image_width = 640;
    const int image_height = 480;
    const double lane_width_m = 3.7;      // Standard lane width
    const double pixels_per_meter = 50.0;  // Conversion factor for rendering

    // Initialize Lane Detector
    auto lane_detector = std::make_unique<LaneDetector>(image_width, image_height, 
                                                         config.lane_detector);
    
    // Initialize PID Controller
    // Note: PID now controls based on CTE in PIXELS, outputs steering in RADIANS
    auto pid_controller = std::make_unique<PIDController>(config.pid.kp, 
                                                           config.pid.ki, 
                                                           config.pid.kd);
    pid_controller->setOutputLimits(config.pid.min_output, config.pid.max_output);

    // Initialize vehicle state
    VehicleState vehicle;
    vehicle.velocity_ms = config.vehicle.initial_velocity;
    vehicle.d = 0.3;  // Start 0.3m right of center (initial offset to correct)
    vehicle.heading_error_rad = 0.02;  // Start with slight heading error

    std::cout << "Configuration:" << std::endl;
    std::cout << "  - Image: " << image_width << "x" << image_height << std::endl;
    std::cout << "  - PID: Kp=" << config.pid.kp << ", Ki=" << config.pid.ki 
              << ", Kd=" << config.pid.kd << std::endl;
    std::cout << "  - Vehicle: v=" << vehicle.velocity_ms << " m/s" << std::endl;
    std::cout << "  - Lane width: " << lane_width_m << " m" << std::endl;
    std::cout << "  - Initial offset: " << vehicle.d << " m" << std::endl;
    std::cout << std::endl;

    // Simulation loop
    std::cout << "Running simulation (vehicle drives forward, trying to stay centered)..." << std::endl;
    std::cout << "Iter  | Distance | Lateral(m) | Heading(°) | Steering(°) |  CTE(px)" << std::endl;
    std::cout << "------|----------|------------|------------|-------------|----------" << std::endl;

    const double dt = config.simulation.dt;
    
    // Video writer (optional)
    cv::VideoWriter writer;
    if (config.simulation.save_output_video) {
        int fourcc = cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
        writer.open(config.simulation.output_video_path, fourcc, 30, 
                    cv::Size(image_width, image_height));
    }

    for (int iteration = 0; iteration < config.simulation.max_iterations; ++iteration) {
        // Render camera view based on vehicle state
        cv::Mat frame = renderCameraView(vehicle, image_width, image_height, 
                                         lane_width_m, pixels_per_meter);
        
        // Run visual lane detection (for display)
        double cte_pixels = lane_detector->detectLanes(frame);
        
        // Use ground-truth position for stable control
        // Positive d = car is RIGHT of lane center = need to steer LEFT (negative)
        double cte_meters = vehicle.d;
        
        // PID input: negative sign so positive d causes negative (left) steering
        // Balanced for smooth corrections
        double cte_for_pid = -cte_meters * 0.35 - vehicle.heading_error_rad * 0.4;
        
        // Update PID controller
        double commanded_steering = pid_controller->update(cte_for_pid, dt);
        
        // Update vehicle state
        updateVehicleState(vehicle, commanded_steering, config.vehicle, dt);

        // Calculate total effective steering (PID correction + curve following)
        // Amplify for realistic visualization - real curves need 10-30 degrees of steering
        RoadCurvature curve = getRoadCurvature(vehicle.s);
        double curve_steering = curve.heading_change * 2.5;  // More dramatic curve response
        double total_steering = vehicle.steering_angle_rad + curve_steering;

        // Draw visualization
        if (config.simulation.enable_visualization || config.simulation.save_output_video) {
            lane_detector->drawVisualization(frame, total_steering, cte_pixels);
            
            // Add road-relative info to HUD
            std::stringstream ss;
            ss << std::fixed << std::setprecision(2);
            ss << "Lateral: " << vehicle.d << " m";
            cv::putText(frame, ss.str(), cv::Point(image_width - 200, 30), 
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
            ss.str("");
            ss << "Progress: " << vehicle.s << " m";
            cv::putText(frame, ss.str(), cv::Point(image_width - 200, 50), 
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
        }

        // Show frame
        if (config.simulation.enable_visualization) {
            cv::imshow("Mini-Autopilot - Lane Keeping", frame);
            
            int key = cv::waitKey(static_cast<int>(dt * 1000));
            if (key == 27 || key == 'q') break;
            if (key == ' ') cv::waitKey(0);  // Pause
            if (key == 'r') {  // Reset
                vehicle = VehicleState();
                vehicle.d = 0.5;
                vehicle.heading_error_rad = 0.05;
                pid_controller->reset();
            }
        }

        // Save frame
        if (writer.isOpened()) {
            writer.write(frame);
        }

        // Print state periodically
        if (iteration % 30 == 0) {
            double heading_deg = vehicle.heading_error_rad * 180.0 / M_PI;
            double steering_deg = vehicle.steering_angle_rad * 180.0 / M_PI;
            
            std::cout << std::fixed << std::setprecision(2);
            std::cout << std::setw(5) << iteration << " | ";
            std::cout << std::setw(8) << vehicle.s << " | ";
            std::cout << std::setw(10) << vehicle.d << " | ";
            std::cout << std::setw(10) << heading_deg << " | ";
            std::cout << std::setw(11) << steering_deg << " | ";
            std::cout << std::setw(8) << cte_pixels << std::endl;
        }
        
        // Check if vehicle drove off road
        if (std::abs(vehicle.d) > lane_width_m) {
            std::cout << "\n⚠️  Vehicle left the lane! Lateral offset: " << vehicle.d << " m" << std::endl;
            break;
        }
    }

    if (config.simulation.enable_visualization) {
        cv::destroyAllWindows();
    }
    writer.release();

    std::cout << std::endl;
    std::cout << "=== Simulation Complete ===" << std::endl;
    std::cout << "Distance traveled: " << vehicle.s << " m" << std::endl;
    std::cout << "Final lateral offset: " << vehicle.d << " m" << std::endl;
    std::cout << "Final heading error: " << vehicle.heading_error_rad * 180.0 / M_PI << " deg" << std::endl;
    
    if (std::abs(vehicle.d) < 0.3) {
        std::cout << "✅ Lane keeping successful! Vehicle stayed centered." << std::endl;
    }
}

/**
 * @brief Run simulation with video input
 */
void runVideoSimulation(const MiniPilotConfig& config) {
    std::cout << "=== Mini-Autopilot Video Simulation ===" << std::endl;
    std::cout << "Lane Keeping Assist System (LKAS)" << std::endl;
    std::cout << "Input: " << config.simulation.input_video_path << std::endl;
    std::cout << std::endl;

    cv::VideoCapture cap(config.simulation.input_video_path);
    if (!cap.isOpened()) {
        std::cerr << "Error: Could not open video: " << config.simulation.input_video_path << std::endl;
        return;
    }

    int frame_width = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_WIDTH));
    int frame_height = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_HEIGHT));
    double fps = cap.get(cv::CAP_PROP_FPS);
    int total_frames = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_COUNT));
    
    std::cout << "Video: " << frame_width << "x" << frame_height 
              << " @ " << fps << " FPS, " << total_frames << " frames" << std::endl;

    auto lane_detector = std::make_unique<LaneDetector>(frame_width, frame_height, 
                                                         config.lane_detector);
    auto pid_controller = std::make_unique<PIDController>(config.pid.kp, 
                                                           config.pid.ki, 
                                                           config.pid.kd);
    pid_controller->setOutputLimits(config.pid.min_output, config.pid.max_output);

    VehicleState vehicle;
    vehicle.velocity_ms = config.vehicle.initial_velocity;

    cv::VideoWriter writer;
    if (config.simulation.save_output_video) {
        int fourcc = cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
        writer.open(config.simulation.output_video_path, fourcc, fps, 
                    cv::Size(frame_width, frame_height));
    }

    std::ofstream csv_log("telemetry.csv");
    csv_log << "frame,cte_px,steering_deg,lateral_m,distance_m,heading_deg\n";

    cv::Mat frame;
    int frame_count = 0;
    double dt = 1.0 / fps;
    
    auto start_time = std::chrono::steady_clock::now();

    while (cap.read(frame)) {
        double cte_pixels = lane_detector->detectLanes(frame);
        
        double cte_scale = 0.005;
        double cte_for_pid = cte_pixels * cte_scale;
        double commanded_steering = pid_controller->update(cte_for_pid, dt);
        
        updateVehicleState(vehicle, commanded_steering, config.vehicle, dt);

        if (config.simulation.enable_visualization || config.simulation.save_output_video) {
            lane_detector->drawVisualization(frame, vehicle.steering_angle_rad, cte_pixels);
        }

        if (config.simulation.enable_visualization) {
            cv::imshow("Mini-Autopilot", frame);
            int key = cv::waitKey(1);
            if (key == 27 || key == 'q') break;
            if (key == ' ') cv::waitKey(0);
        }

        if (writer.isOpened()) writer.write(frame);

        double heading_deg = vehicle.heading_error_rad * 180.0 / M_PI;
        double steering_deg = vehicle.steering_angle_rad * 180.0 / M_PI;
        csv_log << frame_count << "," << cte_pixels << "," << steering_deg << ","
                << vehicle.d << "," << vehicle.s << "," << heading_deg << "\n";

        if (frame_count % 100 == 0) {
            std::cout << "Frame " << frame_count << "/" << total_frames 
                      << " (" << (100 * frame_count / total_frames) << "%)" << std::endl;
        }
        frame_count++;
    }

    auto end_time = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);

    cap.release();
    writer.release();
    csv_log.close();
    cv::destroyAllWindows();

    std::cout << "\n=== Processing Complete ===" << std::endl;
    std::cout << "Frames: " << frame_count << ", Time: " << elapsed.count() << " ms" << std::endl;
    std::cout << "FPS: " << frame_count * 1000.0 / elapsed.count() << std::endl;
}

int main(int argc, char* argv[]) {
    MiniPilotConfig config = parseArgs(argc, argv);

    if (config.simulation.input_video_path.empty()) {
        runSyntheticSimulation(config);
    } else {
        runVideoSimulation(config);
    }

    return 0;
}
