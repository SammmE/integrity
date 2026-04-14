#pragma once

#include <iosfwd>
#include <vector>

#include <integrity/mission.hpp>

namespace integrity::missions
{
    using Artemis2BodyState = MissionBodyState;
    using Artemis2Checkpoint = MissionCheckpoint;
    using Artemis2VectorError = MissionVectorError;
    using Artemis2ReportRow = MissionCheckpointResult;

    struct Artemis2Frame
    {
        int timeSeconds;
        std::vector<Artemis2BodyState> bodies;
        Artemis2BodyState vehicleState;
    };

    class Artemis2
    {
    public:
        [[nodiscard]] std::vector<Artemis2ReportRow> run() const;
        [[nodiscard]] std::vector<Artemis2Frame> sampleFrames(int stepSeconds = 3'600) const;
        void printReport(std::ostream &output) const;
    };
} // namespace integrity::missions
