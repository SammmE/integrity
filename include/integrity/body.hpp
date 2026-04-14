#pragma once

#include <integrity/vector3d.hpp>

namespace integrity::physics
{
    struct Body
    {
        double mass{1.0};
        double radius{1.0};

        math::Vector3 position;
        math::Vector3 velocity;
        math::Vector3 force;

        constexpr Body(double m, double r, const math::Vector3 &pos, const math::Vector3 &vel) noexcept
            : mass(m), radius(r), position(pos), velocity(vel) {}
        
        math::Vector3 acceleration() const noexcept
        {
            return force / mass;
        }
    };
} // namespace integrity::physics