#include "fsim/autopilot_design.hpp"

#include "fsim/constants.hpp"

#include <algorithm>
#include <cmath>

using namespace std;

namespace fsim
{
    namespace
    {
        constexpr double perturbation = 1e-4;

        double speed_rate(const State &state, const State &derivative)
        {
            return dot(state.velocity_body, derivative.velocity_body) / norm(state.velocity_body);
        }

        State with_alpha_offset(const State &state, double offset)
        {
            const Vec3 &v = state.velocity_body;
            const double in_plane = hypot(v.x, v.z);
            const double alpha = atan2(v.z, v.x) + offset;
            State shifted = state;
            shifted.velocity_body = {in_plane * cos(alpha), v.y, in_plane * sin(alpha)};
            return shifted;
        }

        template <typename Function>
        double central_difference(Function function)
        {
            return (function(perturbation) - function(-perturbation)) / (2.0 * perturbation);
        }

        PidGains limits(double kp, double ki, double kd, double low, double high)
        {
            return {static_cast<float>(kp), static_cast<float>(ki), static_cast<float>(kd), static_cast<float>(low), static_cast<float>(high)};
        }
    }

    LoopModel linearize(const Airplane &airplane, const TrimPoint &trim_point)
    {
        const State &trim_state = trim_point.state;
        const Controls &trim_controls = trim_point.controls;
        auto rates = [&](const State &state, const Controls &controls) { return airplane.derivative(state, controls); };

        auto roll_rate_offset = [&](double delta) {
            State state = trim_state;
            state.angular_velocity_body.x += delta;
            return rates(state, trim_controls).angular_velocity_body.x;
        };
        auto aileron_offset = [&](double delta) {
            Controls controls = trim_controls;
            controls.aileron += delta;
            return rates(trim_state, controls).angular_velocity_body.x;
        };
        auto pitch_rate_offset = [&](double delta) {
            State state = trim_state;
            state.angular_velocity_body.y += delta;
            return rates(state, trim_controls).angular_velocity_body.y;
        };
        auto alpha_offset = [&](double delta) {
            return rates(with_alpha_offset(trim_state, delta), trim_controls).angular_velocity_body.y;
        };
        auto elevator_offset = [&](double delta) {
            Controls controls = trim_controls;
            controls.elevator += delta;
            return rates(trim_state, controls).angular_velocity_body.y;
        };
        auto airspeed_offset = [&](double delta) {
            State state = trim_state;
            state.velocity_body = state.velocity_body * (1.0 + delta / norm(trim_state.velocity_body));
            return speed_rate(state, rates(state, trim_controls));
        };
        auto throttle_offset = [&](double delta) {
            Controls controls = trim_controls;
            controls.throttle += delta;
            return speed_rate(trim_state, rates(trim_state, controls));
        };

        return {
            .roll_damping = -central_difference(roll_rate_offset),
            .roll_aileron = central_difference(aileron_offset),
            .pitch_damping = -central_difference(pitch_rate_offset),
            .pitch_stiffness = -central_difference(alpha_offset),
            .pitch_elevator = central_difference(elevator_offset),
            .speed_drag = -central_difference(airspeed_offset),
            .speed_throttle = central_difference(throttle_offset),
        };
    }

    AutopilotGains design_autopilot(const LoopModel &model, const TrimPoint &trim_point, const DesignChoices &choices)
    {
        const double airspeed = norm(trim_point.state.velocity_body);

        const double roll_kp = choices.max_aileron / choices.roll_error_at_max_aileron * copysign(1.0, model.roll_aileron);
        const double roll_frequency = sqrt(abs(model.roll_aileron) * choices.max_aileron / choices.roll_error_at_max_aileron);
        const double roll_kd = max(0.0, (2.0 * choices.roll_damping_ratio * roll_frequency - model.roll_damping) / model.roll_aileron);

        const double course_frequency = roll_frequency / choices.course_bandwidth_separation;
        const double course_kp = 2.0 * choices.course_damping_ratio * course_frequency * airspeed / standard_gravity;
        const double course_ki = course_frequency * course_frequency * airspeed / standard_gravity;

        const double pitch_kp = choices.max_elevator / choices.pitch_error_at_max_elevator * copysign(1.0, model.pitch_elevator);
        const double pitch_frequency = sqrt(model.pitch_stiffness + abs(pitch_kp * model.pitch_elevator));
        const double pitch_kd = (2.0 * choices.pitch_damping_ratio * pitch_frequency - model.pitch_damping) / model.pitch_elevator;
        const double pitch_dc_gain = pitch_kp * model.pitch_elevator / (model.pitch_stiffness + pitch_kp * model.pitch_elevator);

        const double altitude_frequency = pitch_frequency / choices.altitude_bandwidth_separation;
        const double altitude_kp = 2.0 * choices.altitude_damping_ratio * altitude_frequency / (pitch_dc_gain * airspeed);
        const double altitude_ki = altitude_frequency * altitude_frequency / (pitch_dc_gain * airspeed);

        const double speed_frequency = choices.speed_natural_frequency;
        const double speed_kp = (2.0 * choices.speed_damping_ratio * speed_frequency - model.speed_drag) / model.speed_throttle;
        const double speed_ki = speed_frequency * speed_frequency / model.speed_throttle;

        const Controls &trim = trim_point.controls;
        return {
            .roll = limits(roll_kp, 0.0, roll_kd, -choices.max_aileron, choices.max_aileron),
            .course = limits(course_kp, course_ki, 0.0, -choices.max_bank, choices.max_bank),
            .pitch = limits(pitch_kp, 0.0, pitch_kd, -choices.max_elevator, choices.max_elevator),
            .altitude = limits(altitude_kp, altitude_ki, 0.0, -choices.max_pitch_offset, choices.max_pitch_offset),
            .airspeed = limits(speed_kp, speed_ki, 0.0, -trim.throttle, 1.0 - trim.throttle),
            .trim = {static_cast<float>(trim.elevator), static_cast<float>(trim.aileron), static_cast<float>(trim.rudder), static_cast<float>(trim.throttle)},
            .trim_pitch = static_cast<float>(euler_angles(trim_point.state.attitude).pitch),
        };
    }

}
