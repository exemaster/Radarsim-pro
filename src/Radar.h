#pragma once
#include "Scene.h"

// ---------- Профили ЭПР (иллюстративные значения, не реальные ТТХ) ----------
struct RcsProfile {
    const char* name;
    float nose, beam, tail;   // м^2: нос / борт / корма
};
extern const RcsProfile kProfiles[];
extern const int kProfileCount;

// Азимутально-ракурсная ЭПР: aspect = 0 (нос к РЛС), pi/2 (борт), pi (корма).
// Интерполяция в дБ между тремя опорными значениями.
float RcsAtAspect(const RcsProfile& p, float aspectRad);

enum class RadarMode { Rotating = 0, PhasedArray = 1 };

struct RadarParams {
    RadarMode mode = RadarMode::Rotating;
    // Энергетика
    float peakPowerW = 50e3f;
    float gainDb = 33.f;
    float freqGHz = 3.f;
    float bandwidthMHz = 1.f;
    float noiseFigDb = 3.f;
    float lossDb = 3.f;
    float thresholdDb = 13.f;
    bool fluctuation = false;           // экспоненциальные флуктуации ЭПР (Сверлинг-1)
    // Круговой обзор (веерный луч)
    float rpm = 12.f;
    float rotAzHalfDeg = 1.2f;          // полуширина луча по азимуту (по уровню -3 дБ)
    float rotElHalfDeg = 18.f;
    float rotElCenterDeg = 18.f;
    // ФАР
    float parBeamHalfDeg = 2.5f;
    float parSectorHalfDeg = 60.f;
    float parElMaxDeg = 60.f;
    float parArrayAzDeg = 0.f;          // направление нормали полотна
    float dwellRate = 600.f;            // посылок/с
    // Прочее
    float rangeMaxKm = 40.f;
    float refRcs = 0.1f;                // ЭПР, для которой рисуется размер лепестка, м^2
    float dropTimeS = 4.f;
    bool showLobes = true, showTrackBeams = true, showTrails = true, showSweep = true;
};

struct Track {
    bool valid = false;
    float lastSeen = 0;
    float snrDb = 0, rcs = 0, rangeKm = 0, azDeg = 0, altM = 0, speedMs = 0, aspectDeg = 0;
    std::vector<V3> hist;
};

// Уравнение радиолокации (моностатика): SNR = Pt*G^2*lambda^2*sigma / ((4pi)^3 R^4 k T0 B F L)
double RadarSnrLin(const RadarParams& p, double gainLin, double rcsM2, double rangeM);
double DetectionRangeKm(const RadarParams& p, double gainLin, double rcsM2);

class Radar {
public:
    RadarParams P;
    V3 pos{0, 0.8f, 0};
    std::vector<Track> tracks;
    float scanAz = 0;

    double PeakGain() const { return std::pow(10.0, P.gainDb / 10.0); }
    void Update(float dt, const std::vector<Target>& T);
    void Draw(Renderer& R, const std::vector<Target>& T);

private:
    void Observe(int i, const Target& t, float bAz, float bEl, float ahalf, float ehalf, double g0);
    void ObservePar(int i, const Target& t, float bAz, float bEl);
    float time_ = 0, dwellAcc_ = 0;
    int dwellIdx_ = 0;
    float searchAz_ = 0, searchEl_ = 0;
};
