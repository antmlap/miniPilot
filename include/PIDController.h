#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

/**
 * @brief PIDController - Proportional-Integral-Derivative controller for steering control
 * 
 * This class implements a PID controller that takes the Cross Track Error (CTE)
 * from the LaneDetector and outputs a steering angle command.
 */
class PIDController {
public:
    /**
     * @brief Constructor
     * @param kp Proportional gain
     * @param ki Integral gain
     * @param kd Derivative gain
     */
    PIDController(double kp, double ki, double kd);

    /**
     * @brief Destructor
     */
    ~PIDController() = default;

    /**
     * @brief Update the controller with new error measurement
     * @param error Current error (Cross Track Error from LaneDetector)
     * @param dt Time step since last update (seconds)
     * @return Control output (steering angle in radians)
     */
    double update(double error, double dt);

    /**
     * @brief Reset the controller state (clears integral term and previous error)
     */
    void reset();

    /**
     * @brief Set PID gains
     * @param kp Proportional gain
     * @param ki Integral gain
     * @param kd Derivative gain
     */
    void setGains(double kp, double ki, double kd);

    /**
     * @brief Get current integral term (useful for debugging)
     * @return Current integral accumulator value
     */
    double getIntegral() const { return integral_; }

    /**
     * @brief Get current derivative term (useful for debugging)
     * @return Current derivative value
     */
    double getDerivative() const { return derivative_; }

    /**
     * @brief Set output limits for steering saturation
     * @param min_output Minimum output value (e.g., -0.5 rad)
     * @param max_output Maximum output value (e.g., +0.5 rad)
     */
    void setOutputLimits(double min_output, double max_output);

private:
    double kp_;  // Proportional gain
    double ki_;  // Integral gain
    double kd_;  // Derivative gain

    double integral_;       // Integral accumulator
    double derivative_;     // Current derivative value (for debugging)
    double previous_error_; // Previous error for derivative calculation
    bool is_first_update_;  // Flag to handle first update (no derivative)
    
    // Output saturation limits
    double min_output_ = -0.5;  // Default: -0.5 rad (~-28 degrees)
    double max_output_ = 0.5;   // Default: +0.5 rad (~+28 degrees)
};

#endif // PID_CONTROLLER_H

