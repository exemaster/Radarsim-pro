#pragma once
// Общие типы. Мировые координаты: X - восток, Y - вверх, Z - север, 1 единица = 1 км.
// Азимут отсчитывается от севера (+Z) по часовой стрелке к востоку (+X).
#include <cmath>
#include <algorithm>
#include <vector>
#include <string>

constexpr float kPi = 3.14159265358979f;
inline float Rad(float d) { return d * kPi / 180.f; }
inline float Deg(float r) { return r * 180.f / kPi; }
inline float WrapPi(float a) {
    while (a > kPi) a -= 2 * kPi;
    while (a < -kPi) a += 2 * kPi;
    return a;
}

struct V3 { float x = 0, y = 0, z = 0; };
inline V3 operator+(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(V3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float Dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 Cross(V3 a, V3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float Len(V3 a) { return std::sqrt(Dot(a, a)); }
inline V3 Norm(V3 a) { float l = Len(a); return l > 1e-9f ? a * (1.f / l) : V3{0, 0, 1}; }

// Направление по азимуту и углу места
inline V3 DirAzEl(float az, float el) {
    return {std::sin(az) * std::cos(el), std::sin(el), std::cos(az) * std::cos(el)};
}

struct Col { float r, g, b, a; };
inline Col WithA(Col c, float a) { c.a = a; return c; }
inline Col Lerp(Col a, Col b, float t) {
    return {a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t, a.a + (b.a - a.a) * t};
}
