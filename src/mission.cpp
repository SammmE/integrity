#include <integrity/mission.hpp>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <regex>
#include <sstream>
#include <stdexcept>

namespace
{
    [[nodiscard]] std::string trim(const std::string &value)
    {
        const auto first = value.find_first_not_of(" \t\r\n");
        if (first == std::string::npos)
        {
            return {};
        }

        const auto last = value.find_last_not_of(" \t\r\n");
        return value.substr(first, last - first + 1);
    }
} // namespace

namespace integrity::missions
{
    std::vector<MissionCheckpoint> Mission::loadHorizonsCheckpoints(
        const std::string &path,
        const std::string &bodyName,
        double radiusMeters,
        double massKg,
        int stepSeconds)
    {
        std::ifstream input(path);
        if (!input)
        {
            throw std::runtime_error("Failed to open Horizons checkpoint file: " + path);
        }

        const std::regex datePattern(R"(^\s*[\d.]+\s*=\s*(A\.D\..+?)\s*TDB\s*$)");
        const std::regex positionPattern(R"(^\s*X\s*=\s*([^\s]+)\s+Y\s*=\s*([^\s]+)\s+Z\s*=\s*([^\s]+)\s*$)");
        const std::regex velocityPattern(R"(^\s*VX\s*=\s*([^\s]+)\s+VY\s*=\s*([^\s]+)\s+VZ\s*=\s*([^\s]+)\s*$)");

        std::vector<MissionCheckpoint> checkpoints;
        std::string line;
        std::string currentDate;
        int checkpointIndex = 0;

        while (std::getline(input, line))
        {
            std::smatch match;
            if (!std::regex_match(line, match, datePattern))
            {
                continue;
            }

            currentDate = trim(match[1].str());

            std::string positionLine;
            std::string velocityLine;
            if (!std::getline(input, positionLine) || !std::getline(input, velocityLine))
            {
                break;
            }

            std::smatch positionMatch;
            std::smatch velocityMatch;
            if (!std::regex_match(positionLine, positionMatch, positionPattern) ||
                !std::regex_match(velocityLine, velocityMatch, velocityPattern))
            {
                continue;
            }

            const math::Vector3 positionKm{
                std::stod(positionMatch[1].str()),
                std::stod(positionMatch[2].str()),
                std::stod(positionMatch[3].str()),
            };
            const math::Vector3 velocityKmPerSecond{
                std::stod(velocityMatch[1].str()),
                std::stod(velocityMatch[2].str()),
                std::stod(velocityMatch[3].str()),
            };

            checkpoints.push_back(MissionCheckpoint{
                currentDate,
                checkpointIndex * stepSeconds,
                MissionBodyState{
                    bodyName,
                    radiusMeters,
                    massKg,
                    positionKm * 1'000.0,
                    velocityKmPerSecond * 1'000.0,
                },
            });
            ++checkpointIndex;
        }

        if (checkpoints.empty())
        {
            throw std::runtime_error("No Horizons checkpoints were parsed from: " + path);
        }

        return checkpoints;
    }

    MissionVectorError Mission::computeVectorError(
        const MissionBodyState &simulatedState,
        const MissionBodyState &expectedState) noexcept
    {
        const math::Vector3 positionError = simulatedState.position - expectedState.position;
        const math::Vector3 velocityError = simulatedState.velocity - expectedState.velocity;

        return {
            positionError,
            velocityError,
            positionError.magnitude(),
            velocityError.magnitude(),
        };
    }

    void Mission::printCheckpointResults(
        std::ostream &output,
        const std::vector<MissionCheckpointResult> &results)
    {
        output << "Integrity Physics Engine: Artemis II checkpoint propagation\n\n";
        output << "Checkpoint corrections are sourced from Horizons state vectors.\n";
        output << "At each checkpoint, the simulation reports Orion's position/velocity error,\n";
        output << "then resets Orion back to the checkpoint state before continuing.\n\n";

        for (const auto &result : results)
        {
            const auto &checkpoint = result.checkpoint;
            const auto &error = result.error;

            output << checkpoint.name
                   << " | T+" << checkpoint.timeSeconds << "s"
                   << " | |dP|=" << std::fixed << std::setprecision(3) << (error.positionMagnitudeMeters / 1'000.0) << " km"
                   << " | |dV|=" << std::setprecision(3) << error.velocityMagnitudeMetersPerSecond << " m/s"
                   << '\n';
            output << "  dP = (" << std::setprecision(3)
                   << error.positionMeters.x << ", "
                   << error.positionMeters.y << ", "
                   << error.positionMeters.z << ") m\n";
            output << "  dV = (" << std::setprecision(3)
                   << error.velocityMetersPerSecond.x << ", "
                   << error.velocityMetersPerSecond.y << ", "
                   << error.velocityMetersPerSecond.z << ") m/s\n";
        }
    }
} // namespace integrity::missions
