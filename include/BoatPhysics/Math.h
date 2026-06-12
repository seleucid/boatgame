#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace BoatPhysics {

constexpr float Pi = 3.14159265358979323846f;

inline float Clamp(float value, float lo, float hi) {
    return std::max(lo, std::min(value, hi));
}

inline float Saturate(float value) {
    return Clamp(value, 0.0f, 1.0f);
}

inline float Degrees(float radians) {
    return radians * (180.0f / Pi);
}

inline float Radians(float degrees) {
    return degrees * (Pi / 180.0f);
}

inline float SmoothStep(float edge0, float edge1, float value) {
    if (edge0 == edge1) {
        return value < edge0 ? 0.0f : 1.0f;
    }

    const float t = Saturate((value - edge0) / (edge1 - edge0));
    return t * t * (3.0f - 2.0f * t);
}

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    constexpr Vec3() = default;
    constexpr Vec3(float xValue, float yValue, float zValue)
        : x(xValue), y(yValue), z(zValue) {}

    static constexpr Vec3 Zero() { return Vec3(0.0f, 0.0f, 0.0f); }
    static constexpr Vec3 Up() { return Vec3(0.0f, 1.0f, 0.0f); }
    static constexpr Vec3 Right() { return Vec3(1.0f, 0.0f, 0.0f); }
    static constexpr Vec3 Forward() { return Vec3(0.0f, 0.0f, 1.0f); }

    Vec3 operator+() const { return *this; }
    Vec3 operator-() const { return Vec3(-x, -y, -z); }

    Vec3& operator+=(const Vec3& rhs) {
        x += rhs.x;
        y += rhs.y;
        z += rhs.z;
        return *this;
    }

    Vec3& operator-=(const Vec3& rhs) {
        x -= rhs.x;
        y -= rhs.y;
        z -= rhs.z;
        return *this;
    }

    Vec3& operator*=(float rhs) {
        x *= rhs;
        y *= rhs;
        z *= rhs;
        return *this;
    }

    Vec3& operator/=(float rhs) {
        x /= rhs;
        y /= rhs;
        z /= rhs;
        return *this;
    }
};

inline Vec3 operator+(Vec3 lhs, const Vec3& rhs) {
    lhs += rhs;
    return lhs;
}

inline Vec3 operator-(Vec3 lhs, const Vec3& rhs) {
    lhs -= rhs;
    return lhs;
}

inline Vec3 operator*(Vec3 lhs, float rhs) {
    lhs *= rhs;
    return lhs;
}

inline Vec3 operator*(float lhs, Vec3 rhs) {
    rhs *= lhs;
    return rhs;
}

inline Vec3 operator/(Vec3 lhs, float rhs) {
    lhs /= rhs;
    return lhs;
}

inline float Dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3 Cross(const Vec3& a, const Vec3& b) {
    return Vec3(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x);
}

inline float LengthSquared(const Vec3& value) {
    return Dot(value, value);
}

inline float Length(const Vec3& value) {
    return std::sqrt(LengthSquared(value));
}

inline bool IsFinite(const Vec3& value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

inline Vec3 NormalizeOr(const Vec3& value, const Vec3& fallback) {
    const float lenSq = LengthSquared(value);
    if (lenSq <= 1.0e-12f || !std::isfinite(lenSq)) {
        return fallback;
    }

    return value / std::sqrt(lenSq);
}

inline Vec3 ProjectOnPlane(const Vec3& value, const Vec3& planeNormal) {
    return value - planeNormal * Dot(value, planeNormal);
}

struct Quat {
    float w = 1.0f;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    constexpr Quat() = default;
    constexpr Quat(float wValue, float xValue, float yValue, float zValue)
        : w(wValue), x(xValue), y(yValue), z(zValue) {}

    static constexpr Quat Identity() { return Quat(); }

    static Quat FromAxisAngle(const Vec3& axis, float radians) {
        const Vec3 unitAxis = NormalizeOr(axis, Vec3::Up());
        const float halfAngle = radians * 0.5f;
        const float s = std::sin(halfAngle);
        return Quat(std::cos(halfAngle), unitAxis.x * s, unitAxis.y * s, unitAxis.z * s);
    }

    Quat Conjugate() const {
        return Quat(w, -x, -y, -z);
    }

    Quat Normalized() const {
        const float lenSq = w * w + x * x + y * y + z * z;
        if (lenSq <= 1.0e-12f || !std::isfinite(lenSq)) {
            return Quat::Identity();
        }

        const float invLen = 1.0f / std::sqrt(lenSq);
        return Quat(w * invLen, x * invLen, y * invLen, z * invLen);
    }

    Vec3 Rotate(const Vec3& value) const {
        // Quaternion-vector rotation using the equivalent optimized form:
        // v' = v + 2w(q.xyz x v) + 2(q.xyz x (q.xyz x v)).
        const Quat q = Normalized();
        const Vec3 u(q.x, q.y, q.z);
        const Vec3 uv = Cross(u, value);
        const Vec3 uuv = Cross(u, uv);
        return value + (uv * q.w + uuv) * 2.0f;
    }
};

inline Quat operator*(const Quat& a, const Quat& b) {
    return Quat(
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w);
}

inline Quat operator+(const Quat& a, const Quat& b) {
    return Quat(a.w + b.w, a.x + b.x, a.y + b.y, a.z + b.z);
}

inline Quat operator*(const Quat& q, float scalar) {
    return Quat(q.w * scalar, q.x * scalar, q.y * scalar, q.z * scalar);
}

inline Quat operator*(float scalar, const Quat& q) {
    return q * scalar;
}

} // namespace BoatPhysics
