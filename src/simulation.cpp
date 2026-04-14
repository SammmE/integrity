#include <integrity/simulation.hpp>
#include <integrity/vector3d.hpp>

namespace integrity::physics
{
    void Simulation::addBody(const Body &body) noexcept
    {
        bodies.push_back(body);
    }

    const std::vector<Body> &Simulation::getBodies() const noexcept
    {
        return bodies;
    }

    Body *Simulation::getBody(size_t index) noexcept
    {
        if (index >= bodies.size())
        {
            return nullptr;
        }

        return &bodies[index];
    }

    const Body *Simulation::getBody(size_t index) const noexcept
    {
        if (index >= bodies.size())
        {
            return nullptr;
        }

        return &bodies[index];
    }

    void Simulation::computeForces() noexcept
    {
        // Gravity
        for (size_t i = 0; i < bodies.size(); ++i)
        {
            for (size_t j = i + 1; j < bodies.size(); ++j)
            {
                math::Vector3 r = bodies[j].position - bodies[i].position;
                double distSq = r.magnitudeSq();
                double dist = std::sqrt(distSq);
                double forceMag = G * bodies[i].mass * bodies[j].mass / distSq * (1.0 - (bodies[i].radius + bodies[j].radius) / dist);
                math::Vector3 F = r * (forceMag / dist);

                bodies[i].force = bodies[i].force + F;
                bodies[j].force = bodies[j].force - F;
            }
        }
    }

    void Simulation::updateBodies(double dt) noexcept
    {
        for (Body &body : bodies)
        {
            math::Vector3 acc = body.acceleration();
            body.position = body.position + body.velocity * dt + acc * (0.5 * dt * dt);
            body.velocity = body.velocity + acc * dt;
            body.force = {0.0, 0.0, 0.0};
        }
    }

    void Simulation::clearBodies() noexcept
    {
        bodies.clear();
    }

    void Simulation::applyForce(size_t index, const math::Vector3 &force) noexcept
    {
        if (index < bodies.size())
        {
            bodies[index].force = bodies[index].force + force;
        }
    }

    void Simulation::tick(double dt) noexcept
    {
        computeForces();
        updateBodies(dt);
    }
}
