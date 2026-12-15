#pragma once

#include "fsim/math/mat3.hpp"
#include "fsim/rk4.hpp"
#include "fsim/state.hpp"

#include <concepts>

namespace fsim
{

    struct Wrench
    {
        Vec3 force_body{};
        Vec3 moment_body{};
    };

    constexpr Wrench operator+(const Wrench &a, const Wrench &b) noexcept
    {
        return {a.force_body + b.force_body, a.moment_body + b.moment_body};
    }

    class RigidBody
    {
    public:
        RigidBody(double mass, const Mat3 &inertia);

        double mass() const noexcept
        {
            return mass_;
        }

        const Mat3 &inertia() const noexcept
        {
            return inertia_;
        }

        State derivative(const State &state, const Wrench &wrench) const noexcept;
        Vec3 gravity_force_body(const Quat &attitude) const noexcept;

    private:
        double mass_;
        Mat3 inertia_;
        Mat3 inverse_inertia_;
    };

    template <typename WrenchFn>
        requires std::invocable<WrenchFn, const State &>
    State step(const RigidBody &body, const State &state, double dt, WrenchFn &&wrench_at)
    {
        State next = rk4_step(state, dt, [&](const State &s) { return body.derivative(s, wrench_at(s)); });
        next.attitude = normalized(next.attitude);
        return next;
    }

}
