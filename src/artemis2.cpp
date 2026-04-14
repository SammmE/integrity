#include <integrity/artemis2.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

#include <integrity/body.hpp>
#include <integrity/simulation.hpp>

using integrity::math::Vector3;
using integrity::physics::Body;
using integrity::physics::Simulation;

namespace
{
    constexpr double earthMass = 5.972e24;
    constexpr double earthRadiusMeters = 6'371'000.0;
    constexpr double moonMass = 0.0;
    constexpr double moonRadiusMeters = 1'737'400.0;
    constexpr double moonOrbitalRadiusMeters = 384'400'000.0;
    constexpr double moonOrbitalSpeedMetersPerSecond = 1'022.0;
    constexpr double orionMassKg = 27'000.0;
    constexpr double orionReturnMassKg = 10'400.0;
    constexpr double vehicleRadiusMeters = 3.96;
    constexpr double dtSeconds = 60.0;
    constexpr int checkpointSpacingSeconds = 3'600;
    constexpr std::size_t earthIndex = 0;
    constexpr std::size_t moonIndex = 1;
    constexpr std::size_t vehicleIndex = 2;
    constexpr int serviceModuleSeparationSeconds = 759'600; // 9/00:58 after launch, relative to Horizons start

    [[nodiscard]] Vector3 normalize(const Vector3 &value) noexcept
    {
        const double magnitude = value.magnitude();
        if (magnitude <= 1e-9)
        {
            return {0.0, 0.0, 0.0};
        }

        return value / magnitude;
    }

    [[nodiscard]] const std::vector<integrity::missions::MissionCheckpoint> &horizonsCheckpoints()
    {
        static const std::vector<integrity::missions::MissionCheckpoint> checkpoints =
            integrity::missions::Mission::loadHorizonsCheckpoints(
                "horizons_results.txt",
                "Orion",
                vehicleRadiusMeters,
                orionMassKg,
                checkpointSpacingSeconds);

        return checkpoints;
    }

    [[nodiscard]] double vehicleMassKgAtTime(int timeSeconds) noexcept
    {
        if (timeSeconds >= serviceModuleSeparationSeconds)
        {
            return orionReturnMassKg;
        }

        return orionMassKg;
    }

    [[nodiscard]] int closestApproachCheckpointIndex()
    {
        return 117; // launch + 5/00:26 approximated to the nearest hourly Horizons checkpoint
    }

    [[nodiscard]] double moonPhaseAtMissionStartRadians()
    {
        const auto &checkpoints = horizonsCheckpoints();
        const int closestIndex = std::clamp(closestApproachCheckpointIndex(), 0, static_cast<int>(checkpoints.size()) - 1);
        const Vector3 closestPosition = checkpoints[closestIndex].expectedState.position;
        const double closestAngle = std::atan2(closestPosition.y, closestPosition.x);
        const double moonAngularRate = moonOrbitalSpeedMetersPerSecond / moonOrbitalRadiusMeters;
        const double closestTimeSeconds = checkpoints[closestIndex].timeSeconds;
        return closestAngle - moonAngularRate * closestTimeSeconds;
    }

    [[nodiscard]] Vector3 moonPositionAtTime(int timeSeconds) noexcept
    {
        static const double initialPhase = moonPhaseAtMissionStartRadians();
        const double angle = initialPhase + (moonOrbitalSpeedMetersPerSecond / moonOrbitalRadiusMeters) * static_cast<double>(timeSeconds);
        return {
            std::cos(angle) * moonOrbitalRadiusMeters,
            std::sin(angle) * moonOrbitalRadiusMeters,
            0.0,
        };
    }

    [[nodiscard]] Vector3 moonVelocityAtTime(int timeSeconds) noexcept
    {
        static const double initialPhase = moonPhaseAtMissionStartRadians();
        const double angle = initialPhase + (moonOrbitalSpeedMetersPerSecond / moonOrbitalRadiusMeters) * static_cast<double>(timeSeconds);
        return {
            -std::sin(angle) * moonOrbitalSpeedMetersPerSecond,
            std::cos(angle) * moonOrbitalSpeedMetersPerSecond,
            0.0,
        };
    }

    [[nodiscard]] std::vector<Body> createMissionBodies()
    {
        const auto &firstCheckpoint = horizonsCheckpoints().front();

        return {
            Body(earthMass, earthRadiusMeters, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}),
            Body(moonMass, moonRadiusMeters, moonPositionAtTime(0), moonVelocityAtTime(0)),
            Body(firstCheckpoint.expectedState.massKg, firstCheckpoint.expectedState.radiusMeters, firstCheckpoint.expectedState.position, firstCheckpoint.expectedState.velocity),
        };
    }

    [[nodiscard]] std::vector<std::string> bodyNames()
    {
        return {"Earth", "Moon", "Orion"};
    }

    void applyBodyUpdates(Simulation &simulation, int timeSeconds)
    {
        if (Body *earth = simulation.getBody(earthIndex))
        {
            earth->position = {0.0, 0.0, 0.0};
            earth->velocity = {0.0, 0.0, 0.0};
            earth->force = {0.0, 0.0, 0.0};
        }

        if (Body *moon = simulation.getBody(moonIndex))
        {
            moon->position = moonPositionAtTime(timeSeconds);
            moon->velocity = moonVelocityAtTime(timeSeconds);
            moon->force = {0.0, 0.0, 0.0};
        }

        if (Body *vehicle = simulation.getBody(vehicleIndex))
        {
            vehicle->mass = vehicleMassKgAtTime(timeSeconds);
        }
    }

    [[nodiscard]] integrity::missions::MissionBodyState captureState(
        const Body &body,
        std::string name)
    {
        return {
            std::move(name),
            body.radius,
            body.mass,
            body.position,
            body.velocity,
        };
    }

    [[nodiscard]] integrity::missions::Artemis2Frame captureFrame(const Simulation &simulation, int timeSeconds)
    {
        integrity::missions::Artemis2Frame frame{
            timeSeconds,
            {},
            {},
        };

        const auto names = bodyNames();
        const auto &bodies = simulation.getBodies();
        frame.bodies.reserve(bodies.size());

        for (std::size_t index = 0; index < bodies.size(); ++index)
        {
            frame.bodies.push_back(captureState(bodies[index], names[index]));
        }

        if (const Body *vehicle = simulation.getBody(vehicleIndex))
        {
            frame.vehicleState = captureState(*vehicle, "Orion");
        }

        return frame;
    }

    void resetVehicleToCheckpoint(Simulation &simulation, const integrity::missions::MissionCheckpoint &checkpoint)
    {
        if (Body *vehicle = simulation.getBody(vehicleIndex))
        {
            vehicle->position = checkpoint.expectedState.position;
            vehicle->velocity = checkpoint.expectedState.velocity;
            vehicle->mass = checkpoint.expectedState.massKg;
            vehicle->force = {0.0, 0.0, 0.0};
        }
    }
} // namespace

namespace integrity::missions
{
    std::vector<Artemis2ReportRow> Artemis2::run() const
    {
        const auto &checkpoints = horizonsCheckpoints();

        Simulation simulation;
        for (const Body &body : createMissionBodies())
        {
            simulation.addBody(body);
        }

        std::vector<Artemis2ReportRow> results;
        results.reserve(checkpoints.size());

        if (const Body *vehicle = simulation.getBody(vehicleIndex))
        {
            const MissionBodyState simulatedState = captureState(*vehicle, "Orion");
            results.push_back({
                checkpoints.front(),
                simulatedState,
                Mission::computeVectorError(simulatedState, checkpoints.front().expectedState),
            });
        }

        for (std::size_t checkpointIndex = 1; checkpointIndex < checkpoints.size(); ++checkpointIndex)
        {
            const auto &checkpoint = checkpoints[checkpointIndex];
            const int previousTime = checkpoints[checkpointIndex - 1].timeSeconds;

            for (int timeSeconds = previousTime; timeSeconds < checkpoint.timeSeconds; timeSeconds += static_cast<int>(dtSeconds))
            {
                applyBodyUpdates(simulation, timeSeconds);
                simulation.tick(dtSeconds);
            }

            applyBodyUpdates(simulation, checkpoint.timeSeconds);

            const Body *vehicle = simulation.getBody(vehicleIndex);
            if (vehicle == nullptr)
            {
                throw std::runtime_error("Vehicle body missing from Artemis II simulation.");
            }

            const MissionBodyState simulatedState = captureState(*vehicle, "Orion");
            results.push_back({
                checkpoint,
                simulatedState,
                Mission::computeVectorError(simulatedState, checkpoint.expectedState),
            });

            resetVehicleToCheckpoint(simulation, checkpoint);
        }

        return results;
    }

    std::vector<Artemis2Frame> Artemis2::sampleFrames(int stepSeconds) const
    {
        const auto &checkpoints = horizonsCheckpoints();

        Simulation simulation;
        for (const Body &body : createMissionBodies())
        {
            simulation.addBody(body);
        }

        std::vector<Artemis2Frame> frames;
        frames.reserve(checkpoints.size());

        int nextSampleTime = 0;
        for (std::size_t checkpointIndex = 0; checkpointIndex < checkpoints.size(); ++checkpointIndex)
        {
            const auto &checkpoint = checkpoints[checkpointIndex];
            const int startTime = (checkpointIndex == 0) ? checkpoint.timeSeconds : checkpoints[checkpointIndex - 1].timeSeconds;

            if (checkpointIndex == 0)
            {
                applyBodyUpdates(simulation, startTime);
                frames.push_back(captureFrame(simulation, startTime));
                nextSampleTime = std::max(stepSeconds, 1);
                continue;
            }

            for (int timeSeconds = startTime; timeSeconds < checkpoint.timeSeconds; timeSeconds += static_cast<int>(dtSeconds))
            {
                applyBodyUpdates(simulation, timeSeconds);
                simulation.tick(dtSeconds);

                const int currentTime = timeSeconds + static_cast<int>(dtSeconds);
                if (currentTime >= nextSampleTime && currentTime < checkpoint.timeSeconds)
                {
                    applyBodyUpdates(simulation, currentTime);
                    frames.push_back(captureFrame(simulation, currentTime));
                    nextSampleTime += std::max(stepSeconds, 1);
                }
            }

            applyBodyUpdates(simulation, checkpoint.timeSeconds);
            resetVehicleToCheckpoint(simulation, checkpoint);
            frames.push_back(captureFrame(simulation, checkpoint.timeSeconds));
        }

        return frames;
    }

    void Artemis2::printReport(std::ostream &output) const
    {
        Mission::printCheckpointResults(output, run());
    }
} // namespace integrity::missions
