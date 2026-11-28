#include <windows.h>
#include <cstdio>
#include "imgui.h"
#include "imgui_impl_win32.h"
#include "imgui_impl_dx11.h"
#include "Renderer.h"
#include "Radar.h"

extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND, UINT, WPARAM, LPARAM);

using namespace DirectX;

static int g_rw = 0, g_rh = 0;

static LRESULT CALLBACK WndProc(HWND h, UINT m, WPARAM w, LPARAM l) {
    if (ImGui_ImplWin32_WndProcHandler(h, m, w, l)) return true;
    switch (m) {
    case WM_SIZE:
        if (w != SIZE_MINIMIZED) { g_rw = LOWORD(l); g_rh = HIWORD(l); }
        return 0;
    case WM_SYSCOMMAND:
        if ((w & 0xfff0) == SC_KEYMENU) return 0;
        break;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcA(h, m, w, l);
}

struct Camera {
    float yaw = 0.8f, pitch = 0.55f, dist = 85.f;
    V3 target{0, 0, 0};
};

// Проекция мировой точки в экранные координаты (для подписей через ImGui)
static bool Project(const XMMATRIX& vp, V3 p, float W, float H, ImVec2& out) {
    XMVECTOR c = XMVector4Transform(XMVectorSet(p.x, p.y, p.z, 1.f), vp);
    float w = XMVectorGetW(c);
    if (w <= 0.001f) return false;
    out.x = (XMVectorGetX(c) / w * 0.5f + 0.5f) * W;
    out.y = (1.f - (XMVectorGetY(c) / w * 0.5f + 0.5f)) * H;
    return true;
}

static const char* AspectName(float deg) { return deg < 45 ? "нос" : (deg > 135 ? "корма" : "борт"); }

static void DrawUi(Radar& radar, std::vector<Target>& T, float& timeScale, float& modelScale) {
    RadarParams& P = radar.P;

    ImGui::SetNextWindowPos(ImVec2(10, 10), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(380, 640), ImGuiCond_FirstUseEver);
    ImGui::Begin("Управление РЛС");
    int mode = (int)P.mode;
    ImGui::Combo("Режим", &mode, "Круговой обзор\0ФАР (электронное сканирование)\0");
    P.mode = (RadarMode)mode;

    ImGui::SeparatorText("Энергетика (уравнение радиолокации)");
    ImGui::SliderFloat("Pимп, Вт", &P.peakPowerW, 1e3f, 500e3f, "%.0f", ImGuiSliderFlags_Logarithmic);
    ImGui::SliderFloat("G, дБ", &P.gainDb, 20.f, 45.f);
    ImGui::SliderFloat("f, ГГц", &P.freqGHz, 1.f, 12.f);
    ImGui::SliderFloat("Полоса, МГц", &P.bandwidthMHz, 0.1f, 20.f, "%.2f", ImGuiSliderFlags_Logarithmic);
    ImGui::SliderFloat("Шум-фактор, дБ", &P.noiseFigDb, 1.f, 8.f);
    ImGui::SliderFloat("Потери, дБ", &P.lossDb, 0.f, 10.f);
    ImGui::SliderFloat("Порог ОСШ, дБ", &P.thresholdDb, 6.f, 20.f);
    ImGui::Checkbox("Флуктуации ЭПР (Сверлинг-1)", &P.fluctuation);

    if (P.mode == RadarMode::Rotating) {
        ImGui::SeparatorText("Круговой обзор");
        ImGui::SliderFloat("Скорость, об/мин", &P.rpm, 1.f, 30.f);
        ImGui::SliderFloat("Полуширина по азимуту, °", &P.rotAzHalfDeg, 0.5f, 5.f);
        ImGui::SliderFloat("Полуширина по углу места, °", &P.rotElHalfDeg, 5.f, 30.f);
        ImGui::SliderFloat("Центр по углу места, °", &P.rotElCenterDeg, 0.f, 45.f);
    } else {
        ImGui::SeparatorText("ФАР");
        ImGui::SliderFloat("Полуширина луча, °", &P.parBeamHalfDeg, 1.f, 6.f);
        ImGui::SliderFloat("Сектор по азимуту (±), °", &P.parSectorHalfDeg, 20.f, 80.f);
        ImGui::SliderFloat("Макс. угол места, °", &P.parElMaxDeg, 20.f, 80.f);
        ImGui::SliderFloat("Азимут нормали полотна, °", &P.parArrayAzDeg, -180.f, 180.f);
        ImGui::SliderFloat("Посылок/с", &P.dwellRate, 50.f, 5000.f, "%.0f", ImGuiSliderFlags_Logarithmic);
    }

    ImGui::SeparatorText("Отображение");
    ImGui::Checkbox("Лепестки ДН", &P.showLobes);
    ImGui::Checkbox("Лучи сопровождения", &P.showTrackBeams);
    ImGui::Checkbox("Траектории", &P.showTrails);
    ImGui::Checkbox("Сектор/след обзора", &P.showSweep);
    ImGui::SliderFloat("ЭПР для размера лепестка, м²", &P.refRcs, 0.001f, 100.f, "%.3f", ImGuiSliderFlags_Logarithmic);
    ImGui::SliderFloat("Ускорение движения целей", &timeScale, 1.f, 100.f);
    ImGui::SliderFloat("Масштаб моделей", &modelScale, 0.5f, 4.f);
    double lam = 299792458.0 / (P.freqGHz * 1e9);
    ImGui::Text("λ = %.1f мм, Rобн(%.3f м², ось) = %.1f км", lam * 1000.0, P.refRcs,
                DetectionRangeKm(P, radar.PeakGain(), P.refRcs));
    ImGui::TextDisabled("ЛКМ/ПКМ - вращение, СКМ - сдвиг, колесо - масштаб");
    ImGui::End();

    ImGui::SetNextWindowPos(ImVec2(400, 10), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(760, 220), ImGuiCond_FirstUseEver);
    ImGui::Begin("Обнаруженные воздушные суда");
    int nvalid = 0;
    for (auto& tr : radar.tracks) nvalid += tr.valid;
    ImGui::Text("Целей в сцене: %d, в сопровождении: %d", (int)T.size(), nvalid);
    const ImGuiTableFlags tf = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_Resizable | ImGuiTableFlags_ScrollY;
    if (ImGui::BeginTable("det", 9, tf)) {
        ImGui::TableSetupColumn("ID");
        ImGui::TableSetupColumn("Борт");
        ImGui::TableSetupColumn("Дальность, км");
        ImGui::TableSetupColumn("Азимут, °");
        ImGui::TableSetupColumn("Высота, м");
        ImGui::TableSetupColumn("Скорость, м/с");
        ImGui::TableSetupColumn("ЭПР, м² (дБм²)");
        ImGui::TableSetupColumn("Ракурс");
        ImGui::TableSetupColumn("ОСШ, дБ");
        ImGui::TableHeadersRow();
        for (size_t i = 0; i < T.size() && i < radar.tracks.size(); ++i) {
            const Track& tr = radar.tracks[i];
            if (!tr.valid) continue;
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::Text("%d", T[i].id);
            ImGui::TableNextColumn(); ImGui::TextUnformatted(T[i].name.c_str());
            ImGui::TableNextColumn(); ImGui::Text("%.2f", tr.rangeKm);
            ImGui::TableNextColumn(); ImGui::Text("%.1f", tr.azDeg);
            ImGui::TableNextColumn(); ImGui::Text("%.0f", tr.altM);
            ImGui::TableNextColumn(); ImGui::Text("%.1f", tr.speedMs);
            ImGui::TableNextColumn(); ImGui::Text("%.4f (%.1f)", tr.rcs, 10.f * std::log10(tr.rcs));
            ImGui::TableNextColumn(); ImGui::Text("%s (%.0f°)", AspectName(tr.aspectDeg), tr.aspectDeg);
            ImGui::TableNextColumn(); ImGui::Text("%.1f", tr.snrDb);
        }
        ImGui::EndTable();
    }
    ImGui::End();

    ImGui::SetNextWindowPos(ImVec2(400, 240), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(760, 230), ImGuiCond_FirstUseEver);
    ImGui::Begin("Профили ЭПР фюзеляжей");
    ImGui::TextDisabled("Значения иллюстративные. Rобн - дальность обнаружения при текущих параметрах РЛС, ось луча.");
    if (ImGui::BeginTable("rcs", 8, tf)) {
        ImGui::TableSetupColumn("Профиль");
        ImGui::TableSetupColumn("Нос, м²");
        ImGui::TableSetupColumn("Борт, м²");
        ImGui::TableSetupColumn("Корма, м²");
        ImGui::TableSetupColumn("Нос, дБм²");
        ImGui::TableSetupColumn("Борт, дБм²");
        ImGui::TableSetupColumn("Rобн нос, км");
        ImGui::TableSetupColumn("Rобн борт, км");
        ImGui::TableHeadersRow();
        double G0 = radar.PeakGain();
        for (int i = 0; i < kProfileCount; ++i) {
            const RcsProfile& p = kProfiles[i];
            ImGui::TableNextRow();
            ImGui::TableNextColumn(); ImGui::TextUnformatted(p.name);
            ImGui::TableNextColumn(); ImGui::Text("%.3f", p.nose);
            ImGui::TableNextColumn(); ImGui::Text("%.3f", p.beam);
            ImGui::TableNextColumn(); ImGui::Text("%.3f", p.tail);
            ImGui::TableNextColumn(); ImGui::Text("%.1f", 10.f * std::log10(p.nose));
            ImGui::TableNextColumn(); ImGui::Text("%.1f", 10.f * std::log10(p.beam));
            ImGui::TableNextColumn(); ImGui::Text("%.1f", DetectionRangeKm(P, G0, p.nose));
            ImGui::TableNextColumn(); ImGui::Text("%.1f", DetectionRangeKm(P, G0, p.beam));
        }
        ImGui::EndTable();
    }
    ImGui::End();
}

int WINAPI WinMain(HINSTANCE hInst, HINSTANCE, LPSTR, int) {
    WNDCLASSEXA wc{sizeof(wc), CS_CLASSDC, WndProc, 0, 0, hInst, nullptr, LoadCursor(nullptr, IDC_ARROW), nullptr, nullptr, "RadarVizWnd", nullptr};
    RegisterClassExA(&wc);
    HWND hwnd = CreateWindowA(wc.lpszClassName, "Radar 3D Visualizer (DX11)", WS_OVERLAPPEDWINDOW, 100, 100, 1600, 900,
                              nullptr, nullptr, hInst, nullptr);
    RECT rc; GetClientRect(hwnd, &rc);

    Renderer renderer;
    if (!renderer.Init(hwnd, rc.right - rc.left, rc.bottom - rc.top)) {
        MessageBoxA(hwnd, "Не удалось инициализировать Direct3D 11", "Ошибка", MB_ICONERROR);
        return 1;
    }
    ShowWindow(hwnd, SW_SHOWDEFAULT);
    UpdateWindow(hwnd);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    const char* fontPath = "C:/Windows/Fonts/segoeui.ttf";      // кириллица
    if (GetFileAttributesA(fontPath) != INVALID_FILE_ATTRIBUTES)
        io.Fonts->AddFontFromFileTTF(fontPath, 18.f, nullptr, io.Fonts->GetGlyphRangesCyrillic());
    ImGui::StyleColorsDark();
    ImGui_ImplWin32_Init(hwnd);
    ImGui_ImplDX11_Init(renderer.Device(), renderer.Context());

    Camera cam;
    Radar radar;
    std::vector<Target> targets = MakeDemoTargets();
    float timeScale = 15.f, modelScale = 1.f;

    LARGE_INTEGER freq, last;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&last);

    bool running = true;
    while (running) {
        MSG msg;
        while (PeekMessageA(&msg, nullptr, 0, 0, PM_REMOVE)) {
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
            if (msg.message == WM_QUIT) running = false;
        }
        if (!running) break;
        if (g_rw > 0 && g_rh > 0) { renderer.Resize(g_rw, g_rh); g_rw = g_rh = 0; }

        LARGE_INTEGER now; QueryPerformanceCounter(&now);
        float dt = std::min(0.1f, (float)((double)(now.QuadPart - last.QuadPart) / (double)freq.QuadPart));
        last = now;

        ImGui_ImplDX11_NewFrame();
        ImGui_ImplWin32_NewFrame();
        ImGui::NewFrame();

        // --- Камера (ввод через ImGui IO) ---
        if (!io.WantCaptureMouse) {
            if (io.MouseDown[0] || io.MouseDown[1]) {
                cam.yaw -= io.MouseDelta.x * 0.005f;
                cam.pitch = std::clamp(cam.pitch + io.MouseDelta.y * 0.005f, 0.05f, 1.5f);
            }
            if (io.MouseDown[2]) {
                float k = cam.dist * 0.0016f;
                V3 right{-std::cos(cam.yaw), 0, std::sin(cam.yaw)}, fwd{-std::sin(cam.yaw), 0, -std::cos(cam.yaw)};
                cam.target = cam.target - right * (io.MouseDelta.x * k) + fwd * (io.MouseDelta.y * k);
            }
            cam.dist = std::clamp(cam.dist * (1.f - io.MouseWheel * 0.1f), 5.f, 300.f);
        }
        float cp = std::cos(cam.pitch), sp = std::sin(cam.pitch);
        XMVECTOR eye = XMVectorSet(cam.target.x + cam.dist * cp * std::sin(cam.yaw),
                                   cam.target.y + cam.dist * sp,
                                   cam.target.z + cam.dist * cp * std::cos(cam.yaw), 1.f);
        XMVECTOR at = XMVectorSet(cam.target.x, cam.target.y, cam.target.z, 1.f);
        float W = (float)renderer.Width(), H = (float)renderer.Height();
        XMMATRIX vp = XMMatrixLookAtLH(eye, at, XMVectorSet(0, 1, 0, 0)) *
                      XMMatrixPerspectiveFovLH(XM_PI / 3.f, W / H, 0.05f, 1000.f);

        // --- Симуляция ---
        for (auto& t : targets) t.Update(dt * timeScale);
        radar.Update(dt, targets);

        DrawUi(radar, targets, timeScale, modelScale);

        // --- Сцена ---
        renderer.Begin(Col{0.02f, 0.03f, 0.05f, 1.f});
        DrawGrid(renderer, 40.f, 5.f, 10.f);
        radar.Draw(renderer, targets);
        for (size_t i = 0; i < targets.size(); ++i) {
            const Target& t = targets[i];
            bool det = i < radar.tracks.size() && radar.tracks[i].valid;
            Col tint = det ? Col{0.3f, 1.f, 0.45f, 1.f} : Col{0.55f, 0.62f, 0.75f, 1.f};
            float base = t.frame == Airframe::Quad ? 0.9f : (t.frame == Airframe::FixedWing ? 1.4f : 2.2f);
            DrawTargetModel(renderer, t, base * modelScale, tint);
            // вертикальная линия к земле и маркер на земле
            Col dc{0.3f, 0.4f, 0.5f, 0.6f};
            renderer.Line(t.pos, {t.pos.x, 0, t.pos.z}, dc);
            renderer.Line({t.pos.x - 0.4f, 0, t.pos.z}, {t.pos.x + 0.4f, 0, t.pos.z}, dc);
            renderer.Line({t.pos.x, 0, t.pos.z - 0.4f}, {t.pos.x, 0, t.pos.z + 0.4f}, dc);
        }
        renderer.Flush(vp);

        // --- Подписи (поверх 3D) ---
        ImDrawList* dl = ImGui::GetBackgroundDrawList();
        ImVec2 s;
        for (int r = 10; r <= 40; r += 10) {
            float a = Rad(45.f);
            if (Project(vp, {r * std::sin(a), 0, r * std::cos(a)}, W, H, s))
                dl->AddText(s, IM_COL32(80, 200, 150, 220), (std::to_string(r) + " км").c_str());
        }
        struct { const char* n; V3 p; } cards[] = {{"С", {0, 0, 42}}, {"В", {42, 0, 0}}, {"Ю", {0, 0, -42}}, {"З", {-42, 0, 0}}};
        for (auto& c : cards)
            if (Project(vp, c.p, W, H, s)) dl->AddText(s, IM_COL32(200, 220, 255, 255), c.n);
        for (auto& t : targets)
            if (Project(vp, {t.pos.x, t.pos.y + 0.8f, t.pos.z}, W, H, s))
                dl->AddText(s, IM_COL32(230, 230, 120, 255), ("#" + std::to_string(t.id)).c_str());

        ImGui::Render();
        ImGui_ImplDX11_RenderDrawData(ImGui::GetDrawData());
        renderer.Present();
    }

    ImGui_ImplDX11_Shutdown();
    ImGui_ImplWin32_Shutdown();
    ImGui::DestroyContext();
    DestroyWindow(hwnd);
    UnregisterClassA(wc.lpszClassName, hInst);
    return 0;
}
