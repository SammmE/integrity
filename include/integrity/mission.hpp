#pragma once

#include <iosfwd>
#include <string>
#include <vector>

#include <integrity/vector3d.hpp>

namespace integrity::missions
{
    struct MissionBodyState
    {
        std::string name;
        double radiusMeters;
        double massKg;
        math::Vector3 position;
        math::Vector3 velocity;
    };

    struct MissionCheckpoint
    {
        std::string name;
        int timeSeconds;
        MissionBodyState expectedState;
    };

    struct MissionVectorError
    {
        math::Vector3 positionMeters;
        math::Vector3 velocityMetersPerSecond;
        double positionMagnitudeMeters;
        double velocityMagnitudeMetersPerSecond;
    };

    struct MissionCheckpointResult
    {
        MissionCheckpoint checkpoint;
        MissionBodyState simulatedState;
        MissionVectorError error;
    };

    class Mission
    {
    public:
        [[nodiscard]] static std::vector<MissionCheckpoint> loadHorizonsCheckpoints(
            const std::string &path,
            const std::string &bodyName,
            double radiusMeters,
            double massKg,
            int stepSeconds = 3'600);

        [[nodiscard]] static MissionVectorError computeVectorError(
            const MissionBodyState &simulatedState,
            const MissionBodyState &expectedState) noexcept;

        static void printCheckpointResults(
            std::ostream &output,
            const std::vector<MissionCheckpointResult> &results);
    };
} // namespace integrity::missions
