#pragma once
#include "Renderer.h"

enum class Airframe { Quad, FixedWing, Airliner };
enum class Motion { Orbit, Line };

// Воздушная цель (только БПЛА и гражданские/исследовательские ВС).
struct Target {
    int id = 0;
    std::string name;
    Airframe frame = Airframe::Quad;
    int profile = 0;            // индекс в kProfiles (см. Radar.h)
    Motion motion = Motion::Orbit;

    V3 pos{};                   // км, y = высота
    V3 velMs{};                 // м/с
    float yaw = 0;              // курс, рад (от севера к востоку)
    float speedMs = 20;
    V3 center{};                // центр орбиты (км)
    float orbitKm = 5;
    float phase = 0;
    float altKm = 0.5f;
    int dir = 1;                // направление облёта: +1 / -1

    void Update(float dt);      // dt - модельное время, с
    V3 Forward() const { return {std::sin(yaw), 0, std::cos(yaw)}; }
};

std::vector<Target> MakeDemoTargets();

// Локальная система координат модели
struct Frame {
    V3 o{0, 0, 0}, r{1, 0, 0}, u{0, 1, 0}, f{0, 0, 1};
    float s = 1;
    V3 P(float x, float y, float z) const { return o + (r * x + u * y + f * z) * s; }
};

void DrawBox(Renderer& R, const Frame& F, V3 c, V3 h, Col fill, Col edge);
void DrawTube(Renderer& R, const Frame& F, float ox, float oy, float z0, float z1,
              float r0, float r1, int n, Col fill, Col edge);
void DrawRing(Renderer& R, const Frame& F, V3 c, float rad, int n, Col col);

// scale - км на единицу модели (модели сильно увеличены относительно реальных размеров)
void DrawTargetModel(Renderer& R, const Target& t, float scale, Col tint);
void DrawGrid(Renderer& R, float halfKm, float stepKm, float ringStepKm);
