#include <integrity/gui.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

#include <raylib.h>

#include <integrity/artemis2.hpp>

namespace
{
    constexpr int screenWidth = 1440;
    constexpr int screenHeight = 900;
    constexpr float worldExtent = 180.0F;
    constexpr float minRenderRadius = 2.5F;
    constexpr float maxRenderRadius = 18.0F;
    constexpr double timeScale = 18'000.0;

    struct DrawBody
    {
        std::string name;
        ::Vector3 position;
        float radius;
        ::Color color;
    };

    [[nodiscard]] ::Vector3 toRaylib(const integrity::math::Vector3 &value, double distanceScale) noexcept
    {
        return {
            static_cast<float>(value.x * distanceScale),
            static_cast<float>(value.y * distanceScale),
            static_cast<float>(value.z * distanceScale),
        };
    }

    [[nodiscard]] float scaledRadius(double radiusMeters, double maxRadiusMeters) noexcept
    {
        const double normalized = std::clamp(radiusMeters / maxRadiusMeters, 0.0, 1.0);
        return static_cast<float>(minRenderRadius + normalized * (maxRenderRadius - minRenderRadius));
    }

    [[nodiscard]] ::Color colorForIndex(std::size_t index) noexcept
    {
        static constexpr std::array<::Color, 3> colors{BLUE, LIGHTGRAY, ORANGE};
        return colors[index % colors.size()];
    }

    [[nodiscard]] std::vector<DrawBody> buildDrawBodies(const integrity::missions::Artemis2Frame &frame)
    {
        std::vector<DrawBody> bodies;
        bodies.reserve(frame.bodies.size());

        double maxDistanceMeters = 1.0;
        double maxRadiusMeters = 1.0;
        for (const auto &body : frame.bodies)
        {
            maxRadiusMeters = std::max(maxRadiusMeters, body.radiusMeters);
            const double distance = std::sqrt(body.position.x * body.position.x +
                                              body.position.y * body.position.y +
                                              body.position.z * body.position.z);
            maxDistanceMeters = std::max(maxDistanceMeters, distance);
        }

        const double distanceScale = worldExtent / maxDistanceMeters;
        for (std::size_t index = 0; index < frame.bodies.size(); ++index)
        {
            const auto &body = frame.bodies[index];
            bodies.push_back(DrawBody{
                body.name,
                toRaylib(body.position, distanceScale),
                scaledRadius(body.radiusMeters, maxRadiusMeters),
                colorForIndex(index),
            });
        }

        return bodies;
    }

    [[nodiscard]] ::Vector3 computeFullViewTarget(const std::vector<DrawBody> &bodies) noexcept
    {
        if (bodies.empty())
        {
            return {0.0F, 0.0F, 0.0F};
        }

        ::Vector3 sum{0.0F, 0.0F, 0.0F};
        for (const auto &body : bodies)
        {
            sum.x += body.position.x;
            sum.y += body.position.y;
            sum.z += body.position.z;
        }

        const float count = static_cast<float>(bodies.size());
        return {sum.x / count, sum.y / count, sum.z / count};
    }

    [[nodiscard]] float computeFullViewDistance(const std::vector<DrawBody> &bodies, const ::Vector3 &target) noexcept
    {
        float furthest = 50.0F;
        for (const auto &body : bodies)
        {
            const float dx = body.position.x - target.x;
            const float dy = body.position.y - target.y;
            const float dz = body.position.z - target.z;
            const float distance = std::sqrt(dx * dx + dy * dy + dz * dz) + body.radius * 4.0F;
            furthest = std::max(furthest, distance);
        }

        return furthest * 2.0F;
    }

    [[nodiscard]] ::Vector3 cameraPositionForFocus(const ::Vector3 &target, float distance) noexcept
    {
        return {
            target.x + distance,
            target.y + distance * 0.55F,
            target.z + distance,
        };
    }

    void drawScene(const std::vector<DrawBody> &bodies)
    {
        DrawGrid(20, 10.0F);

        for (const auto &body : bodies)
        {
            DrawSphere(body.position, body.radius, body.color);
            DrawSphereWires(body.position, body.radius, 12, 12, Fade(WHITE, 0.45F));
        }
    }

    void drawOverlay(
        const integrity::missions::Artemis2Frame &frame,
        const std::vector<DrawBody> &bodies,
        bool paused,
        int focusIndex)
    {
        DrawRectangle(16, 16, 430, 172, Fade(BLACK, 0.55F));
        DrawText("Artemis II Mission Viewer", 28, 28, 28, RAYWHITE);
        DrawText(TextFormat("Mission time: T+%ds", frame.timeSeconds), 28, 66, 20, SKYBLUE);
        DrawText(TextFormat("Range from Earth: %.1f km", frame.vehicleState.position.magnitude() / 1000.0), 28, 94, 20, RAYWHITE);
        DrawText(TextFormat("Speed: %.2f km/s", frame.vehicleState.velocity.magnitude() / 1000.0), 28, 120, 20, RAYWHITE);
        DrawText(paused ? "Space: play" : "Space: pause", 28, 148, 18, LIGHTGRAY);

        int lineY = 192;
        DrawRectangle(16, lineY, 430, 110, Fade(BLACK, 0.45F));
        DrawText("Views: 0 full, 1 Earth, 2 Moon, 3 Artemis II", 28, lineY + 14, 18, RAYWHITE);

        for (std::size_t index = 0; index < bodies.size(); ++index)
        {
            const ::Color textColor = (focusIndex == static_cast<int>(index)) ? YELLOW : colorForIndex(index);
            DrawText(TextFormat("%d: %s", static_cast<int>(index) + 1, bodies[index].name.c_str()),
                     28, lineY + 42 + static_cast<int>(index) * 20, 18, textColor);
        }

        if (focusIndex < 0)
        {
            DrawText("Current focus: Full mission view", 28, lineY + 42 + static_cast<int>(bodies.size()) * 20, 18, YELLOW);
        }
    }
} // namespace

namespace integrity::gui
{
    int GuiApp::run() const
    {
        const integrity::missions::Artemis2 mission;
        const std::vector<integrity::missions::Artemis2Frame> frames = mission.sampleFrames(3'600);
        if (frames.empty())
        {
            return 1;
        }

        InitWindow(screenWidth, screenHeight, "Integrity - Artemis II");
        SetTargetFPS(60);

        Camera3D camera{};
        camera.position = {210.0F, 120.0F, 210.0F};
        camera.target = {0.0F, 0.0F, 0.0F};
        camera.up = {0.0F, 1.0F, 0.0F};
        camera.fovy = 45.0F;
        camera.projection = CAMERA_PERSPECTIVE;

        bool paused = false;
        int frameIndex = 0;
        int focusIndex = -1;
        double frameAccumulator = 0.0;

        while (!WindowShouldClose())
        {
            if (IsKeyPressed(KEY_SPACE))
            {
                paused = !paused;
            }

            if (IsKeyPressed(KEY_ZERO) || IsKeyPressed(KEY_F))
            {
                focusIndex = -1;
            }

            if (IsKeyPressed(KEY_ONE))
            {
                focusIndex = 0;
            }

            if (IsKeyPressed(KEY_TWO))
            {
                focusIndex = 1;
            }

            if (IsKeyPressed(KEY_THREE))
            {
                focusIndex = 2;
            }

            if (!paused)
            {
                frameAccumulator += GetFrameTime() * timeScale;
                while (frameAccumulator >= 3600.0)
                {
                    frameAccumulator -= 3600.0;
                    frameIndex = (frameIndex + 1) % static_cast<int>(frames.size());
                }
            }

            const auto &frame = frames[frameIndex];
            const auto drawBodies = buildDrawBodies(frame);

            ::Vector3 desiredTarget = computeFullViewTarget(drawBodies);
            float desiredDistance = computeFullViewDistance(drawBodies, desiredTarget);

            if (focusIndex >= 0 && focusIndex < static_cast<int>(drawBodies.size()))
            {
                const auto &focusBody = drawBodies[focusIndex];
                desiredTarget = focusBody.position;
                desiredDistance = std::max(22.0F, focusBody.radius * 10.0F);
            }

            const ::Vector3 desiredPosition = cameraPositionForFocus(desiredTarget, desiredDistance);
            const float smoothing = std::clamp(GetFrameTime() * 3.5F, 0.0F, 1.0F);

            camera.target.x += (desiredTarget.x - camera.target.x) * smoothing;
            camera.target.y += (desiredTarget.y - camera.target.y) * smoothing;
            camera.target.z += (desiredTarget.z - camera.target.z) * smoothing;
            camera.position.x += (desiredPosition.x - camera.position.x) * smoothing;
            camera.position.y += (desiredPosition.y - camera.position.y) * smoothing;
            camera.position.z += (desiredPosition.z - camera.position.z) * smoothing;

            BeginDrawing();
            ClearBackground(Color{10, 14, 22, 255});

            BeginMode3D(camera);
            drawScene(drawBodies);
            EndMode3D();

            drawOverlay(frame, drawBodies, paused, focusIndex);
            EndDrawing();
        }

        CloseWindow();
        return 0;
    }
} // namespace integrity::gui
