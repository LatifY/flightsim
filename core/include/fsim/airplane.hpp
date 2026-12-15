#pragma once

#include "fsim/aircraft.hpp"
#include "fsim/controls.hpp"
#include "fsim/rigid_body.hpp"
#include "fsim/state.hpp"

namespace fsim
{

    class Airplane
    {
    public:
        explicit Airplane(const Aircraft &aircraft);

        const Aircraft &aircraft() const noexcept
        {
            return aircraft_;
        }

        const RigidBody &body() const noexcept
        {
            return body_;
        }

        Wrench wrench(const State &state, const Controls &controls) const noexcept;
        State derivative(const State &state, const Controls &controls) const noexcept;

    private:
        Aircraft aircraft_;
        RigidBody body_;
    };

    State step(const Airplane &airplane, const State &state, const Controls &controls, double dt);

    double altitude(const State &state) noexcept;

}
