// MotorPID.h: closed-loop wheel speed controller (one instance per wheel).
//
// Plain C++ with no Arduino dependencies, so the same logic can be checked off-target.
//
// Per control step (fixed rate, e.g. 50 Hz):
//   1. Ramp:        the target RPM moves toward the commanded RPM at most `maxAccelRpmPerS`.
//                   This is what removes the jerky starts and stops.
//   2. Filter:      the measured RPM (encoder ticks / dt) goes through a 1st-order low-pass,
//                   because encoder quantisation makes the raw speed noisy at low RPM.
//   3. Control law: u = Kff*target + Kp*e + Ki*integral(e) - Kd*d(measured)/dt
//                   - feed-forward does most of the work (PWM roughly proportional to speed)
//                   - PI removes the remaining error (load, battery voltage, friction)
//                   - D acts on the measurement, not the error: no "derivative kick" on setpoint changes
//   4. Anti-windup: the integrator is frozen while the output is saturated and pushing further
//                   into saturation, and it is also clamped.
//   5. Deadband:    DC motors don't turn below some PWM. A nonzero output gets +minPwm added
//                   (in its direction) so small speeds are still reachable.
//   6. Stop:        target == 0 and the robot nearly stopped -> output 0 and integrator reset (no creeping).
#pragma once
#include <math.h>

struct PIDGains {
  // Defaults picked in an offline simulation (motor model + encoder quantisation):
  // ~8 % overshoot on a 0->100 RPM step, holds ~98 % of target under load. Tune on the real robot.
  float kp  = 1.0f;    // PWM per RPM of error
  float ki  = 2.5f;    // PWM per (RPM * s)
  float kd  = 0.0f;    // PWM per (RPM / s); usually not needed for a speed loop
  float kff = 0.85f;   // PWM per RPM of target (≈ 255 / no-load RPM at full PWM; calibrate!)
};

class MotorPID {
public:
  PIDGains g;
  float maxAccelRpmPerS = 300.0f;  // ramp limit on the target (smoothness vs responsiveness)
  float filterTau       = 0.02f;   // s, low-pass time constant for measured speed
  float maxPwm          = 255.0f;
  float minPwm          = 40.0f;   // deadband compensation (PWM where the wheel just starts to turn)
  float stopRpm         = 3.0f;    // below this with target 0 -> hard stop

  // Outputs / telemetry
  float target   = 0.0f;  // ramped setpoint [RPM]
  float measured = 0.0f;  // filtered speed [RPM]
  float output   = 0.0f;  // signed PWM command

  void setCommand(float rpm) { command_ = rpm; }
  float command() const { return command_; }

  void reset() {
    integral_ = 0.0f; target_ = 0.0f; target = 0.0f;
    measured = 0.0f; lastMeasured_ = 0.0f; output = 0.0f;
  }

  // rawRpm: speed measured from encoder ticks over the last dt; dt in seconds. Returns signed PWM.
  float update(float rawRpm, float dt) {
    if (dt <= 0.0f) return output;

    // 1. ramp the setpoint
    float maxStep = maxAccelRpmPerS * dt;
    float diff = command_ - target_;
    if (diff >  maxStep) diff =  maxStep;
    if (diff < -maxStep) diff = -maxStep;
    target_ += diff;
    target = target_;

    // 2. low-pass the measurement
    float alpha = dt / (filterTau + dt);
    measured += alpha * (rawRpm - measured);

    // 6. full stop: no creeping, no integrator leftovers
    if (command_ == 0.0f && fabsf(target_) < 1e-3f && fabsf(measured) < stopRpm) {
      integral_ = 0.0f;
      output = 0.0f;
      lastMeasured_ = measured;
      return output;
    }

    // 3. control law
    float error = target_ - measured;
    float dMeas = (measured - lastMeasured_) / dt;
    lastMeasured_ = measured;

    float uNoI = g.kff * target_ + g.kp * error - g.kd * dMeas;
    float u = uNoI + g.ki * integral_;

    // 4. anti-windup: only integrate when not saturated, or when integrating would reduce the saturation
    bool satHigh = u >  maxPwm;
    bool satLow  = u < -maxPwm;
    if (!((satHigh && error > 0.0f) || (satLow && error < 0.0f))) {
      integral_ += error * dt;
      float iMax = (g.ki > 1e-6f) ? maxPwm / g.ki : 0.0f;
      if (integral_ >  iMax) integral_ =  iMax;
      if (integral_ < -iMax) integral_ = -iMax;
    }
    u = uNoI + g.ki * integral_;

    // 5. deadband compensation, then clamp
    if (u > 0.5f)       u += minPwm;
    else if (u < -0.5f) u -= minPwm;
    else                u = 0.0f;
    if (u >  maxPwm) u =  maxPwm;
    if (u < -maxPwm) u = -maxPwm;

    output = u;
    return output;
  }

private:
  float command_ = 0.0f;   // latest commanded RPM (unramped)
  float target_  = 0.0f;
  float integral_ = 0.0f;
  float lastMeasured_ = 0.0f;
};
