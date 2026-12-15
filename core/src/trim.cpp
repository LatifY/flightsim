#include "fsim/trim.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <utility>

using namespace std;

namespace fsim
{
    namespace
    {
        constexpr size_t unknown_count = 6;
        constexpr int max_iterations = 50;
        constexpr double residual_tolerance = 1e-10;
        constexpr double jacobian_step = 1e-6;

        using Vector = array<double, unknown_count>;
        using Matrix = array<Vector, unknown_count>;

        struct Unknowns
        {
            double alpha;
            double beta;
            Controls controls;
        };

        Unknowns unpack(const Vector &x)
        {
            return {x[0], x[1], {.elevator = x[2], .aileron = x[3], .rudder = x[4], .throttle = x[5]}};
        }

        State level_flight_state(const TrimTarget &target, double alpha, double beta)
        {
            const double va = target.airspeed;
            return {
                .position_ned = {0.0, 0.0, -target.altitude},
                .velocity_body = {va * cos(alpha) * cos(beta), va * sin(beta), va * sin(alpha) * cos(beta)},
                .attitude = Quat::from_axis_angle({0.0, 1.0, 0.0}, alpha),
                .angular_velocity_body = {},
            };
        }

        Vector residual(const Airplane &airplane, const TrimTarget &target, const Vector &x)
        {
            const Unknowns u = unpack(x);
            const State rate = airplane.derivative(level_flight_state(target, u.alpha, u.beta), u.controls);
            const Vec3 &linear = rate.velocity_body;
            const Vec3 &angular = rate.angular_velocity_body;
            return {linear.x, linear.y, linear.z, angular.x, angular.y, angular.z};
        }

        Matrix jacobian(const Airplane &airplane, const TrimTarget &target, const Vector &x)
        {
            Matrix j{};
            for (size_t col = 0; col < unknown_count; ++col)
            {
                Vector forward = x;
                Vector backward = x;
                forward[col] += jacobian_step;
                backward[col] -= jacobian_step;
                const Vector f = residual(airplane, target, forward);
                const Vector b = residual(airplane, target, backward);
                for (size_t row = 0; row < unknown_count; ++row)
                {
                    j[row][col] = (f[row] - b[row]) / (2.0 * jacobian_step);
                }
            }
            return j;
        }

        size_t pivot_row(const Matrix &a, size_t col)
        {
            size_t best = col;
            for (size_t row = col + 1; row < unknown_count; ++row)
            {
                if (abs(a[row][col]) > abs(a[best][col]))
                {
                    best = row;
                }
            }
            return best;
        }

        optional<Vector> solve(Matrix a, Vector b)
        {
            for (size_t col = 0; col < unknown_count; ++col)
            {
                const size_t pivot = pivot_row(a, col);
                if (a[pivot][col] == 0.0)
                {
                    return nullopt;
                }
                swap(a[col], a[pivot]);
                swap(b[col], b[pivot]);
                for (size_t row = col + 1; row < unknown_count; ++row)
                {
                    const double factor = a[row][col] / a[col][col];
                    for (size_t k = col; k < unknown_count; ++k)
                    {
                        a[row][k] -= factor * a[col][k];
                    }
                    b[row] -= factor * b[col];
                }
            }
            Vector x{};
            for (size_t i = unknown_count; i-- > 0;)
            {
                double sum = b[i];
                for (size_t k = i + 1; k < unknown_count; ++k)
                {
                    sum -= a[i][k] * x[k];
                }
                x[i] = sum / a[i][i];
            }
            return x;
        }

        double max_abs(const Vector &v)
        {
            double largest = 0.0;
            for (const double value : v)
            {
                largest = max(largest, abs(value));
            }
            return largest;
        }

        TrimPoint make_trim_point(const TrimTarget &target, const Vector &x, double residual_norm, int iterations)
        {
            const Unknowns u = unpack(x);
            return {level_flight_state(target, u.alpha, u.beta), u.controls, u.alpha, u.beta, residual_norm, iterations};
        }
    }

    optional<TrimPoint> trim(const Airplane &airplane, const TrimTarget &target)
    {
        Vector x{0.05, 0.0, -0.1, 0.0, 0.0, 0.5};
        for (int iteration = 0; iteration <= max_iterations; ++iteration)
        {
            const Vector r = residual(airplane, target, x);
            const double residual_norm = max_abs(r);
            if (!isfinite(residual_norm))
            {
                return nullopt;
            }
            if (residual_norm < residual_tolerance)
            {
                return make_trim_point(target, x, residual_norm, iteration);
            }
            const optional<Vector> delta = solve(jacobian(airplane, target, x), r);
            if (!delta)
            {
                return nullopt;
            }
            for (size_t i = 0; i < unknown_count; ++i)
            {
                x[i] -= (*delta)[i];
            }
        }
        return nullopt;
    }

}
