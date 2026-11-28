#include "Scene.h"

// ---------------- Движение целей ----------------
void Target::Update(float dt) {
    float vKms = speedMs / 1000.f;
    if (motion == Motion::Orbit) {
        phase += dir * vKms / orbitKm * dt;
        pos = {center.x + orbitKm * std::sin(phase), altKm, center.z + orbitKm * std::cos(phase)};
        V3 v{dir * std::cos(phase), 0, -dir * std::sin(phase)};
        yaw = std::atan2(v.x, v.z);
        velMs = v * speedMs;
    } else {
        V3 f = Forward();
        pos = pos + f * (vKms * dt);
        pos.y = altKm;
        if (std::fabs(pos.x) > 38.f || std::fabs(pos.z) > 38.f) {   // разворот на границе
            pos.x = std::clamp(pos.x, -37.9f, 37.9f);
            pos.z = std::clamp(pos.z, -37.9f, 37.9f);
            yaw += kPi;
        }
        velMs = Forward() * speedMs;
    }
}

std::vector<Target> MakeDemoTargets() {
    std::vector<Target> v;
    auto mk = [&](int id, const char* name, Airframe fr, int prof, Motion m, V3 c, float R,
                  float alt, float spd, float yaw, int dir, float phase) {
        Target t;
        t.id = id; t.name = name; t.frame = fr; t.profile = prof; t.motion = m;
        t.center = c; t.orbitKm = R; t.altKm = alt; t.speedMs = spd;
        t.yaw = yaw; t.dir = dir; t.phase = phase;
        t.pos = {c.x, alt, c.z};
        t.Update(0.f);
        v.push_back(t);
    };
    // индексы профилей: 0 стелс, 1 малый БПЛА, 2 исслед. БПЛА, 3 лёгкий самолёт, 4 лайнер
    mk(1, "БПЛА-1 (квадрокоптер)",   Airframe::Quad,      1, Motion::Orbit, {10, 0, 10}, 7.f,  0.45f, 18.f,  0, 1, 0.f);
    mk(2, "БПЛА-2 (исслед. крыло)",  Airframe::FixedWing, 2, Motion::Line,  {-35, 0, 12}, 0, 1.5f, 40.f, Rad(90), 1, 0.f);
    mk(3, "Лайнер",                  Airframe::Airliner,  4, Motion::Orbit, {0, 0, 0}, 28.f, 10.5f, 230.f, 0, -1, 1.f);
    mk(4, "БПЛА-3 (малозаметный)",   Airframe::FixedWing, 0, Motion::Orbit, {-8, 0, 6}, 9.f,  2.5f, 55.f,  0, 1, 2.f);
    mk(5, "Лёгкий самолёт",          Airframe::FixedWing, 3, Motion::Line,  {20, 0, -35}, 0, 3.0f, 60.f, 0.f, 1, 0.f);
    return v;
}

// ---------------- Примитивы ----------------
void DrawBox(Renderer& R, const Frame& F, V3 c, V3 h, Col fill, Col edge) {
    V3 p[8];
    for (int i = 0; i < 8; ++i)
        p[i] = F.P(c.x + ((i & 1) ? h.x : -h.x), c.y + ((i & 2) ? h.y : -h.y), c.z + ((i & 4) ? h.z : -h.z));
    static const int q[6][4] = {{0, 1, 3, 2}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 3, 7, 6}, {0, 2, 6, 4}, {1, 3, 7, 5}};
    for (auto& f : q) R.Quad(p[f[0]], p[f[1]], p[f[2]], p[f[3]], fill);
    static const int e[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (auto& ed : e) R.Line(p[ed[0]], p[ed[1]], edge);
}

// Низкополигональная труба вдоль локальной оси Z (фюзеляж, обтекатель, нос)
void DrawTube(Renderer& R, const Frame& F, float ox, float oy, float z0, float z1,
              float r0, float r1, int n, Col fill, Col edge) {
    for (int i = 0; i < n; ++i) {
        float a0 = 2 * kPi * i / n, a1 = 2 * kPi * (i + 1) / n;
        V3 a = F.P(ox + r0 * std::cos(a0), oy + r0 * std::sin(a0), z0);
        V3 b = F.P(ox + r0 * std::cos(a1), oy + r0 * std::sin(a1), z0);
        V3 c = F.P(ox + r1 * std::cos(a1), oy + r1 * std::sin(a1), z1);
        V3 d = F.P(ox + r1 * std::cos(a0), oy + r1 * std::sin(a0), z1);
        R.Quad(a, b, c, d, fill);
        R.Line(a, d, edge);
        R.Line(a, b, edge);
        R.Line(d, c, edge);
    }
}

// Кольцо в плоскости XZ (винты квадрокоптера)
void DrawRing(Renderer& R, const Frame& F, V3 c, float rad, int n, Col col) {
    for (int i = 0; i < n; ++i) {
        float a0 = 2 * kPi * i / n, a1 = 2 * kPi * (i + 1) / n;
        R.Line(F.P(c.x + rad * std::cos(a0), c.y, c.z + rad * std::sin(a0)),
               F.P(c.x + rad * std::cos(a1), c.y, c.z + rad * std::sin(a1)), col);
    }
}

// ---------------- Модели ВС ----------------
void DrawTargetModel(Renderer& R, const Target& t, float scale, Col tint) {
    Frame F;
    F.o = t.pos;
    F.f = t.Forward();
    F.u = {0, 1, 0};
    F.r = Cross(F.u, F.f);
    F.s = scale;
    Col fill{tint.r * 0.35f, tint.g * 0.35f, tint.b * 0.35f, 1.f};
    Col orange{1.f, 0.55f, 0.1f, 1.f}, ofill{0.5f, 0.25f, 0.05f, 1.f};   // маркер носа

    switch (t.frame) {
    case Airframe::Quad: {
        DrawBox(R, F, {0, 0, 0}, {0.12f, 0.04f, 0.12f}, fill, tint);
        for (int sx = -1; sx <= 1; sx += 2)
            for (int sz = -1; sz <= 1; sz += 2) {
                V3 tip{sx * 0.3f, 0.04f, sz * 0.3f};
                R.Line(F.P(0, 0.02f, 0), F.P(tip.x, tip.y, tip.z), tint);
                DrawRing(R, F, tip, 0.17f, 10, tint);
            }
        DrawTube(R, F, 0, 0, 0.12f, 0.4f, 0.05f, 0.f, 4, ofill, orange);
        break;
    }
    case Airframe::FixedWing: {
        DrawTube(R, F, 0, 0, -0.5f, 0.3f, 0.05f, 0.05f, 6, fill, tint);
        DrawTube(R, F, 0, 0, 0.3f, 0.55f, 0.05f, 0.f, 6, ofill, orange);
        DrawBox(R, F, {0, 0, 0.02f}, {0.6f, 0.008f, 0.09f}, fill, tint);        // крыло
        DrawBox(R, F, {0, 0.01f, -0.45f}, {0.22f, 0.006f, 0.05f}, fill, tint);  // стабилизатор
        DrawBox(R, F, {0, 0.08f, -0.46f}, {0.006f, 0.08f, 0.06f}, fill, tint);  // киль
        break;
    }
    case Airframe::Airliner: {
        DrawTube(R, F, 0, 0, -0.8f, 0.6f, 0.09f, 0.09f, 8, fill, tint);
        DrawTube(R, F, 0, 0, 0.6f, 0.9f, 0.09f, 0.f, 8, ofill, orange);
        for (int s = -1; s <= 1; s += 2) {
            V3 a = F.P(0, 0, 0.15f), b = F.P(0, 0, -0.1f);
            V3 c = F.P(s * 0.6f, 0, -0.45f), d = F.P(s * 0.6f, 0, -0.33f);   // стреловидное крыло
            R.Quad(a, b, c, d, fill);
            R.Line(a, d, tint); R.Line(d, c, tint); R.Line(c, b, tint); R.Line(b, a, tint);
            DrawTube(R, F, s * 0.25f, -0.06f, -0.2f, 0.05f, 0.04f, 0.04f, 6, fill, tint);   // двигатель
            V3 e = F.P(0, 0.02f, -0.65f), f2 = F.P(0, 0.02f, -0.8f);
            V3 g = F.P(s * 0.25f, 0.02f, -0.85f), h = F.P(s * 0.25f, 0.02f, -0.78f);       // стабилизатор
            R.Quad(e, f2, g, h, fill);
            R.Line(e, h, tint); R.Line(h, g, tint); R.Line(g, f2, tint);
        }
        V3 k0 = F.P(0, 0.08f, -0.55f), k1 = F.P(0, 0.08f, -0.8f), k2 = F.P(0, 0.4f, -0.85f), k3 = F.P(0, 0.4f, -0.72f);
        R.Quad(k0, k1, k2, k3, fill);
        R.Line(k0, k3, tint); R.Line(k3, k2, tint); R.Line(k2, k1, tint);
        break;
    }
    }
}

// ---------------- Сетка координат ----------------
void DrawGrid(Renderer& R, float half, float step, float ringStep) {
    Col g{0.10f, 0.28f, 0.36f, 1.f}, ax{0.20f, 0.55f, 0.70f, 1.f};
    for (float k = -half; k <= half + 0.01f; k += step) {
        Col c = (std::fabs(k) < 0.01f) ? ax : g;
        R.Line({k, 0, -half}, {k, 0, half}, c);
        R.Line({-half, 0, k}, {half, 0, k}, c);
    }
    Col rc{0.15f, 0.60f, 0.45f, 1.f};
    for (float r = ringStep; r <= half + 0.01f; r += ringStep)
        for (int i = 0; i < 48; ++i) {
            float a0 = 2 * kPi * i / 48, a1 = 2 * kPi * (i + 1) / 48;
            R.Line({r * std::sin(a0), 0, r * std::cos(a0)}, {r * std::sin(a1), 0, r * std::cos(a1)}, rc);
        }
    for (int d = 0; d < 360; d += 30) {
        float a = Rad((float)d);
        R.Line({0, 0, 0}, {half * std::sin(a), 0, half * std::cos(a)}, Col{0.12f, 0.40f, 0.32f, 1.f});
    }
}
