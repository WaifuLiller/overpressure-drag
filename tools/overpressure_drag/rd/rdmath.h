// rdmath.h (not math.h: that name would shadow the CRT header on the include path).
// Small math kit for the ragdoll library. No game headers. Mat34 matches the game's Matrix3x4 memory layout
// (3 rows of 4 floats; column-vector affine: rotation/scale in m[r][0..2], translation in m[r][3]; FINDINGS §1),
// so the adapter can copy it bitwise. Y is up.
#pragma once
#include <cmath>

namespace rd {

struct Vec3 {
    float x = 0, y = 0, z = 0;
};
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float Dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 Cross(Vec3 a, Vec3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline float Length(Vec3 a) { return std::sqrt(Dot(a, a)); }

struct Mat34 {
    float m[3][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}};

    Vec3 Col(int c) const { return {m[0][c], m[1][c], m[2][c]}; }
    void SetCol(int c, Vec3 v) { m[0][c] = v.x; m[1][c] = v.y; m[2][c] = v.z; }
    Vec3 Translation() const { return Col(3); }
};
static_assert(sizeof(Mat34) == 48, "must match the game's Matrix3x4");

// a·b, same as the game's Matrix3x4::Multiply(a, b, out)
inline Mat34 Mul(const Mat34& a, const Mat34& b)
{
    Mat34 o;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 4; ++c) {
            float v = 0;
            for (int k = 0; k < 3; ++k) {
                v += a.m[r][k] * b.m[k][c];
            }
            o.m[r][c] = v + (c == 3 ? a.m[r][3] : 0.0f);
        }
    }
    return o;
}

inline Vec3 TransformPoint(const Mat34& a, Vec3 p)
{
    return {a.m[0][0] * p.x + a.m[0][1] * p.y + a.m[0][2] * p.z + a.m[0][3],
            a.m[1][0] * p.x + a.m[1][1] * p.y + a.m[1][2] * p.z + a.m[1][3],
            a.m[2][0] * p.x + a.m[2][1] * p.y + a.m[2][2] * p.z + a.m[2][3]};
}

// General affine inverse (the entity matrix carries scale). ok=false if singular.
inline Mat34 Inverse(const Mat34& a, bool* ok = nullptr)
{
    const float(*m)[4] = a.m;
    float c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    float c01 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
    float c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    float det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    if (ok) {
        *ok = std::fabs(det) > 1e-12f;
    }
    if (std::fabs(det) <= 1e-12f) {
        return Mat34{};
    }
    float inv = 1.0f / det;
    Mat34 o;
    o.m[0][0] = c00 * inv;
    o.m[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv;
    o.m[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv;
    o.m[1][0] = c01 * inv;
    o.m[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv;
    o.m[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv;
    o.m[2][0] = c02 * inv;
    o.m[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv;
    o.m[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv;
    for (int r = 0; r < 3; ++r) {
        o.m[r][3] = -(o.m[r][0] * m[0][3] + o.m[r][1] * m[1][3] + o.m[r][2] * m[2][3]);
    }
    return o;
}

// Rotation about a unit axis (right-handed), no translation.
inline Mat34 RotationAxisAngle(Vec3 u, float angle)
{
    float c = std::cos(angle), s = std::sin(angle), t = 1 - c;
    Mat34 o;
    o.m[0][0] = t * u.x * u.x + c;       o.m[0][1] = t * u.x * u.y - s * u.z; o.m[0][2] = t * u.x * u.z + s * u.y;
    o.m[1][0] = t * u.x * u.y + s * u.z; o.m[1][1] = t * u.y * u.y + c;       o.m[1][2] = t * u.y * u.z - s * u.x;
    o.m[2][0] = t * u.x * u.z - s * u.y; o.m[2][1] = t * u.y * u.z + s * u.x; o.m[2][2] = t * u.z * u.z + c;
    return o;
}

inline Mat34 Scale(float s)
{
    Mat34 o;
    o.m[0][0] = o.m[1][1] = o.m[2][2] = s;
    return o;
}

// Entity world matrix as the game's UpdateRenderData builds it: columns left*s, up*s, forward*s; translation origin.
inline Mat34 EntityMatrix(Vec3 left, Vec3 up, Vec3 forward, float scale, Vec3 origin)
{
    Mat34 o;
    o.SetCol(0, left * scale);
    o.SetCol(1, up * scale);
    o.SetCol(2, forward * scale);
    o.SetCol(3, origin);
    return o;
}

} // namespace rd
