#include "PIDController.h"
#include <algorithm>
#include <cmath>

PIDController::PIDController(double kp, double ki, double kd)
    : kp_(kp)
    , ki_(ki)
    , kd_(kd)
    , integral_(0.0)
    , derivative_(0.0)
    , previous_error_(0.0)
    , is_first_update_(true)
    , min_output_(-0.5)
    , max_output_(0.5)
{
}

double PIDController::update(double error, double dt) {
    // Validate time step
    if (dt <= 0.0) {
        return 0.0; // Invalid time step, return zero output
    }
    
    // Proportional term
    double proportional_term = kp_ * error;
    
    // Integral term with windup protection
    // Only accumulate integral if we're not saturated
    // For steering control, limit integral accumulation to prevent windup
    const double max_integral = 100.0; // Maximum integral accumulation
    const double min_integral = -100.0;
    
    integral_ += error * dt;
    
    // Clamp integral to prevent windup
    integral_ = std::clamp(integral_, min_integral, max_integral);
    
    double integral_term = ki_ * integral_;
    
    // Derivative term
    double derivative_term = 0.0;
    if (!is_first_update_) {
        // Calculate derivative: rate of change of error
        double error_derivative = (error - previous_error_) / dt;
        derivative_term = kd_ * error_derivative;
        derivative_ = error_derivative; // Store for debugging
    } else {
        // First update: no derivative (no previous error)
        is_first_update_ = false;
        derivative_ = 0.0;
    }
    
    // Update previous error for next iteration
    previous_error_ = error;
    
    // Compute PID output
    double output = proportional_term + integral_term + derivative_term;
    
    // Apply output saturation (steering limits)
    output = std::clamp(output, min_output_, max_output_);
    
    return output;
}

void PIDController::reset() {
    integral_ = 0.0;
    previous_error_ = 0.0;
    is_first_update_ = true;
    derivative_ = 0.0;
}

void PIDController::setGains(double kp, double ki, double kd) {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
}

void PIDController::setOutputLimits(double min_output, double max_output) {
    min_output_ = min_output;
    max_output_ = max_output;
}

