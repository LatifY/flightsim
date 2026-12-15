#pragma once

#include <concepts>

namespace fsim
{

    template <typename T>
    concept Integrable = requires(const T &a, const T &b, double scalar) {
        { a + b } -> std::convertible_to<T>;
        { a * scalar } -> std::convertible_to<T>;
    };

    template <Integrable StateT, std::invocable<const StateT &> DerivativeFn>
    StateT rk4_step(const StateT &state, double dt, DerivativeFn &&derivative)
    {
        const StateT k1 = derivative(state);
        const StateT k2 = derivative(state + k1 * (0.5 * dt));
        const StateT k3 = derivative(state + k2 * (0.5 * dt));
        const StateT k4 = derivative(state + k3 * dt);
        return state + (k1 + k2 * 2.0 + k3 * 2.0 + k4) * (dt / 6.0);
    }

}
