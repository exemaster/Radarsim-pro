#include "Radar.h"
#include <cstdlib>

// ---------------- Профили ЭПР ----------------
const RcsProfile kProfiles[] = {
    {"Стелс-профиль (малозаметный БПЛА)", 0.001f, 0.01f, 0.003f},
    {"Малый БПЛА (квадрокоптер)",          0.01f,  0.03f, 0.015f},
    {"Исследовательский БПЛА (крыло)",     0.05f,  0.30f, 0.10f},
    {"Лёгкий гражданский самолёт",         1.f,    5.f,   2.f},
    {"Крупный лайнер",                     15.f,   150.f, 30.f},
};
const int kProfileCount = (int)(sizeof(kProfiles) / sizeof(kProfiles[0]));

float RcsAtAspect(const RcsProfile& p, float a) {
    a = std::fabs(WrapPi(a));
    float dn = 10 * std::log10(p.nose), db = 10 * std::log10(p.beam), dt = 10 * std::log10(p.tail);
    float t, d0, d1;
    if (a < kPi / 2) { t = a / (kPi / 2); d0 = dn; d1 = db; }
    else             { t = (a - kPi / 2) / (kPi / 2); d0 = db; d1 = dt; }
    float s = 0.5f - 0.5f * std::cos(kPi * t);           // сглаживание
    return std::pow(10.f, (d0 + (d1 - d0) * s) / 10.f);
}

// ---------------- Уравнение радиолокации ----------------
double RadarSnrLin(const RadarParams& p, double gainLin, double rcs, double rangeM) {
    const double c = 299792458.0, kB = 1.380649e-23, T0 = 290.0;
    double lam = c / (p.freqGHz * 1e9);
    double noise = kB * T0 * (p.bandwidthMHz * 1e6) * std::pow(10.0, p.noiseFigDb / 10.0);
    double loss = std::pow(10.0, p.lossDb / 10.0);
    double num = p.peakPowerW * gainLin * gainLin * lam * lam * rcs;
    double den = std::pow(4.0 * kPi, 3.0) * std::pow(rangeM, 4.0) * noise * loss;
    return num / den;
}

double DetectionRangeKm(const RadarParams& p, double gainLin, double rcs) {
    double snr1m = RadarSnrLin(p, gainLin, rcs, 1.0);
    double thr = std::pow(10.0, p.thresholdDb / 10.0);
    return std::pow(snr1m / thr, 0.25) / 1000.0;
}

// ---------------- Диаграмма направленности ----------------
static float Sinc(float x) { return std::fabs(x) < 1e-4f ? 1.f : std::sin(x) / x; }
// Модель ДН: sinc^2 по каждой оси, x = 1.392 * dTheta / полуширина (-3 дБ при x = 1.392)
static float BeamPowerGain(float da, float de, float ah, float eh) {
    float xa = 1.392f * da / ah, xe = 1.392f * de / eh;
    float g = Sinc(xa) * Sinc(xa) * Sinc(xe) * Sinc(xe);
    return std::max(g, 1e-3f);                           // пол боковых лепестков -30 дБ
}

// ---------------- Наблюдение цели одним лучом ----------------
void Radar::Observe(int i, const Target& t, float bAz, float bEl, float ah, float eh, double g0) {
    V3 d = t.pos - pos;
    float R = Len(d);
    if (R < 0.05f) return;
    float az = std::atan2(d.x, d.z), el = std::asin(std::clamp(d.y / R, -1.f, 1.f));
    float da = WrapPi(az - bAz) * std::cos(bEl), de = el - bEl;
    double g = BeamPowerGain(da, de, ah, eh);

    V3 toRadar = d * (-1.f / R);
    float aspect = std::acos(std::clamp(Dot(t.Forward(), toRadar), -1.f, 1.f));
    float rcs = RcsAtAspect(kProfiles[t.profile], aspect);
    double rcsInst = rcs;
    if (P.fluctuation) rcsInst *= -std::log(std::max(1e-3, (double)std::rand() / RAND_MAX));

    double snr = RadarSnrLin(P, g0 * g, rcsInst, R * 1000.0);
    float snrDb = (float)(10.0 * std::log10(std::max(snr, 1e-20)));
    if (snrDb < P.thresholdDb) return;

    Track& tr = tracks[i];
    tr.valid = true;
    tr.lastSeen = time_;
    tr.snrDb = snrDb; tr.rcs = rcs; tr.rangeKm = R; tr.azDeg = Deg(az < 0 ? az + 2 * kPi : az);
    tr.altM = t.pos.y * 1000.f; tr.speedMs = Len(t.velMs); tr.aspectDeg = Deg(aspect);
    if (tr.hist.empty() || Len(t.pos - tr.hist.back()) > 0.4f) {
        tr.hist.push_back(t.pos);
        if (tr.hist.size() > 80) tr.hist.erase(tr.hist.begin());
    }
}

// ФАР: потери на сканирование ~ cos(theta) по усилению, расширение луча ~ 1/cos(theta)
void Radar::ObservePar(int i, const Target& t, float bAz, float bEl) {
    V3 b = DirAzEl(bAz, bEl), n = DirAzEl(Rad(P.parArrayAzDeg), 0);
    float c = Dot(b, n);
    if (c < 0.17f) return;                               // за пределами +-80 град
    float h = Rad(P.parBeamHalfDeg) / c;
    Observe(i, t, bAz, bEl, h, h, PeakGain() * c);
}

void Radar::Update(float dt, const std::vector<Target>& T) {
    time_ += dt;
    if (tracks.size() != T.size()) tracks.assign(T.size(), Track{});
    double G0 = PeakGain();

    if (P.mode == RadarMode::Rotating) {
        float step = P.rpm * 2 * kPi / 60.f * dt;
        int n = std::max(1, (int)std::ceil(step / Rad(0.25f)));   // подшаги, чтобы не пропустить цель
        for (int k = 1; k <= n; ++k) {
            float az = scanAz + step * k / n;
            for (size_t i = 0; i < T.size(); ++i)
                Observe((int)i, T[i], az, Rad(P.rotElCenterDeg), Rad(P.rotAzHalfDeg), Rad(P.rotElHalfDeg), G0);
        }
        scanAz = std::fmod(scanAz + step, 2 * kPi);
    } else {
        float bw = 2 * Rad(P.parBeamHalfDeg) * 0.9f;
        int azN = std::max(1, (int)std::ceil(2 * Rad(P.parSectorHalfDeg) / bw));
        int elN = std::max(1, (int)std::ceil(Rad(P.parElMaxDeg) / bw));
        dwellAcc_ += P.dwellRate * dt;
        int nd = std::min(5000, (int)dwellAcc_);
        dwellAcc_ -= nd;
        for (int k = 0; k < nd; ++k) {
            int ia = dwellIdx_ % azN, ie = dwellIdx_ / azN;
            searchAz_ = Rad(P.parArrayAzDeg - P.parSectorHalfDeg) + (ia + 0.5f) * (2 * Rad(P.parSectorHalfDeg) / azN);
            searchEl_ = (ie + 0.5f) * (Rad(P.parElMaxDeg) / elN);
            for (size_t i = 0; i < T.size(); ++i) ObservePar((int)i, T[i], searchAz_, searchEl_);
            dwellIdx_ = (dwellIdx_ + 1) % (azN * elN);
        }
        // Посылки сопровождения: луч наводится на каждую захваченную цель
        for (size_t i = 0; i < T.size(); ++i) {
            if (!tracks[i].valid) continue;
            V3 d = T[i].pos - pos;
            float R = Len(d);
            float az = std::atan2(d.x, d.z), el = std::asin(std::clamp(d.y / R, -1.f, 1.f));
            if (std::fabs(WrapPi(az - Rad(P.parArrayAzDeg))) <= Rad(P.parSectorHalfDeg) && el >= 0 && el <= Rad(P.parElMaxDeg))
                ObservePar((int)i, T[i], az, el);
        }
    }

    float drop = (P.mode == RadarMode::Rotating) ? std::max(P.dropTimeS, 2.5f * 60.f / std::max(1.f, P.rpm)) : P.dropTimeS;
    for (auto& tr : tracks)
        if (tr.valid && time_ - tr.lastSeen > drop) { tr.valid = false; tr.hist.clear(); }
}

// ---------------- Отрисовка ----------------
// Лепесток ДН: поверхность r(a,e) = Rk * |sinc(xa)| * |sinc(xe)| (контур равного отношения сигнал/шум
// для цели с заданной ЭПР: двусторонний ход G^2 ~ R^4 => R ~ sqrt(g)).
static void DrawLobe(Renderer& R, V3 o, float az, float el, float ah, float eh, float Rk, Col fill) {
    const int N = 14;
    const float A = kPi / 1.392f;
    V3 f = DirAzEl(az, el), r = DirAzEl(az + kPi / 2, 0), u = Norm(Cross(f, r));
    V3 g[N + 1][N + 1];
    for (int i = 0; i <= N; ++i)
        for (int j = 0; j <= N; ++j) {
            float xa = kPi * (2.f * i / N - 1.f), xe = kPi * (2.f * j / N - 1.f);
            float a = (2.f * i / N - 1.f) * A * ah, e = (2.f * j / N - 1.f) * A * eh;
            float s = std::fabs(Sinc(xa)) * std::fabs(Sinc(xe));
            V3 d = f * (std::cos(e) * std::cos(a)) + r * (std::cos(e) * std::sin(a)) + u * std::sin(e);
            g[i][j] = o + d * (Rk * s);
        }
    Col edge = WithA(fill, 0.45f);
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j) {
            R.Quad(g[i][j], g[i + 1][j], g[i + 1][j + 1], g[i][j + 1], fill);
            R.Line(g[i][j], g[i + 1][j], edge);
            R.Line(g[i][j], g[i][j + 1], edge);
        }
}

void Radar::Draw(Renderer& R, const std::vector<Target>& T) {
    Col steel{0.60f, 0.66f, 0.72f, 1.f}, steelFill{0.20f, 0.23f, 0.27f, 1.f};

    // --- Антенный пост: основание, мачта, полотно ---
    Frame W; W.o = {0, 0, 0};
    DrawBox(R, W, {0, 0.15f, 0}, {0.3f, 0.15f, 0.3f}, steelFill, steel);
    Frame M; M.o = {0, 0.3f, 0}; M.r = {1, 0, 0}; M.u = {0, 0, 1}; M.f = {0, 1, 0};
    DrawTube(R, M, 0, 0, 0, pos.y - 0.3f, 0.07f, 0.07f, 6, steelFill, steel);

    double G0 = PeakGain();
    float Rlobe = (float)std::min(DetectionRangeKm(P, G0, P.refRcs), 80.0);

    if (P.mode == RadarMode::Rotating) {
        Frame A; A.o = pos; A.f = DirAzEl(scanAz, 0); A.r = DirAzEl(scanAz + kPi / 2, 0); A.u = {0, 1, 0};
        DrawBox(R, A, {0, 0, 0}, {0.55f, 0.22f, 0.03f}, steelFill, steel);
        DrawBox(R, A, {0, 0, 0.12f}, {0.02f, 0.02f, 0.1f}, steelFill, steel);
        if (P.showLobes)
            DrawLobe(R, pos, scanAz, Rad(P.rotElCenterDeg), Rad(P.rotAzHalfDeg), Rad(P.rotElHalfDeg), Rlobe, Col{0.2f, 0.8f, 1.f, 0.14f});
        if (P.showSweep) {                                 // след обзора на земле
            V3 g0{pos.x, 0.02f, pos.z};
            for (int k = 0; k < 24; ++k) {
                float a0 = scanAz - Rad(1.5f) * k, a1 = a0 - Rad(1.5f);
                V3 p0{pos.x + P.rangeMaxKm * std::sin(a0), 0.02f, pos.z + P.rangeMaxKm * std::cos(a0)};
                V3 p1{pos.x + P.rangeMaxKm * std::sin(a1), 0.02f, pos.z + P.rangeMaxKm * std::cos(a1)};
                R.Tri(g0, p0, p1, Col{0.1f, 0.9f, 0.5f, 0.22f * (1.f - k / 24.f)});
            }
        }
    } else {
        Frame B; B.o = pos; B.f = DirAzEl(Rad(P.parArrayAzDeg), 0); B.r = DirAzEl(Rad(P.parArrayAzDeg) + kPi / 2, 0); B.u = {0, 1, 0};
        DrawBox(R, B, {0, 0, 0}, {0.45f, 0.45f, 0.04f}, steelFill, steel);
        for (int k = -4; k <= 4; ++k) {                      // решётка излучателей
            float x = k * 0.45f / 4.f;
            R.Line(B.P(x, -0.45f, 0.045f), B.P(x, 0.45f, 0.045f), Col{0.3f, 0.8f, 0.9f, 1.f});
            R.Line(B.P(-0.45f, x, 0.045f), B.P(0.45f, x, 0.045f), Col{0.3f, 0.8f, 0.9f, 1.f});
        }
        if (P.showLobes) {
            V3 b = DirAzEl(searchAz_, searchEl_), n = B.f;
            float c = std::max(Dot(b, n), 0.17f);
            float h = Rad(P.parBeamHalfDeg) / c;
            DrawLobe(R, pos, searchAz_, searchEl_, h, h, Rlobe * std::sqrt(c), Col{0.2f, 0.8f, 1.f, 0.16f});
        }
        if (P.showSweep) {                                   // границы сектора обзора
            Col sc{0.2f, 0.7f, 0.5f, 0.6f};
            float a0 = Rad(P.parArrayAzDeg - P.parSectorHalfDeg), a1 = Rad(P.parArrayAzDeg + P.parSectorHalfDeg);
            V3 g0{pos.x, 0.02f, pos.z};
            R.Line(g0, {pos.x + P.rangeMaxKm * std::sin(a0), 0.02f, pos.z + P.rangeMaxKm * std::cos(a0)}, sc);
            R.Line(g0, {pos.x + P.rangeMaxKm * std::sin(a1), 0.02f, pos.z + P.rangeMaxKm * std::cos(a1)}, sc);
            for (int i = 0; i < 24; ++i) {
                float u0 = a0 + (a1 - a0) * i / 24, u1 = a0 + (a1 - a0) * (i + 1) / 24;
                R.Line({pos.x + P.rangeMaxKm * std::sin(u0), 0.02f, pos.z + P.rangeMaxKm * std::cos(u0)},
                       {pos.x + P.rangeMaxKm * std::sin(u1), 0.02f, pos.z + P.rangeMaxKm * std::cos(u1)}, sc);
            }
        }
    }

    // --- Лучи сопровождения, траектории, строб захвата ---
    for (size_t i = 0; i < T.size() && i < tracks.size(); ++i) {
        const Track& tr = tracks[i];
        if (!tr.valid) continue;
        float q = std::clamp((tr.snrDb - P.thresholdDb) / 20.f, 0.f, 1.f);
        Col bc = Lerp(Col{1.f, 0.6f, 0.1f, 1.f}, Col{0.3f, 1.f, 0.4f, 1.f}, q);
        if (P.showTrackBeams) {
            R.Line(pos, T[i].pos, bc);
            if (P.mode == RadarMode::PhasedArray) {
                float az = std::atan2(T[i].pos.x - pos.x, T[i].pos.z - pos.z);
                float el = std::asin(std::clamp((T[i].pos.y - pos.y) / Len(T[i].pos - pos), -1.f, 1.f));
                float h = Rad(P.parBeamHalfDeg);
                DrawLobe(R, pos, az, el, h, h, Len(T[i].pos - pos) * 1.05f, WithA(bc, 0.2f));
            }
        }
        if (P.showTrails && !tr.hist.empty()) {
            for (size_t k = 1; k < tr.hist.size(); ++k) R.Line(tr.hist[k - 1], tr.hist[k], Col{0.4f, 0.9f, 1.f, 0.9f});
            R.Line(tr.hist.back(), T[i].pos, Col{0.4f, 0.9f, 1.f, 0.9f});
        }
        float h = 0.6f;                                       // строб захвата
        V3 c = T[i].pos;
        V3 p[8];
        for (int k = 0; k < 8; ++k) p[k] = {c.x + ((k & 1) ? h : -h), c.y + ((k & 2) ? h : -h), c.z + ((k & 4) ? h : -h)};
        static const int e[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
        for (auto& ed : e) R.Line(p[ed[0]], p[ed[1]], Col{1.f, 0.9f, 0.2f, 1.f});
    }
}
