#pragma once
#include <cmath>

namespace integrity::math
{

    struct Vector3
    {
        double x{0.0};
        double y{0.0};
        double z{0.0};

        [[nodiscard]] constexpr Vector3 operator+(const Vector3 &other) const noexcept
        {
            return {x + other.x, y + other.y, z + other.z};
        }

        [[nodiscard]] constexpr Vector3 operator-(const Vector3 &other) const noexcept
        {
            return {x - other.x, y - other.y, z - other.z};
        }

        [[nodiscard]] constexpr Vector3 operator*(double scalar) const noexcept
        {
            return {x * scalar, y * scalar, z * scalar};
        }

        [[nodiscard]] constexpr Vector3 operator/(double scalar) const noexcept
        {
            return {x / scalar, y / scalar, z / scalar};
        }

        [[nodiscard]] double magnitudeSq() const noexcept
        {
            return x * x + y * y + z * z;
        }

        [[nodiscard]] double magnitude() const noexcept
        {
            return std::sqrt(magnitudeSq());
        }
    };

} // namespace integrity::math