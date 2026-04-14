#pragma once

#include <vector>
#include <integrity/body.hpp>

namespace integrity::physics
{

    class Simulation
    {
    private:
        std::vector<Body> bodies;

        static constexpr double G = 6.67430e-11;

        void computeForces() noexcept;
        void updateBodies(double dt) noexcept;

    public:
        void addBody(const Body &body) noexcept;

        void tick(double dt) noexcept;

        [[nodiscard]] const std::vector<Body> &getBodies() const noexcept;
        [[nodiscard]] Body *getBody(size_t index) noexcept;
        [[nodiscard]] const Body *getBody(size_t index) const noexcept;

        void clearBodies() noexcept;

        void applyForce(size_t index, const math::Vector3 &force) noexcept;
    };

} // namespace integrity::physics
