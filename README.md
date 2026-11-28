# RadarViz3D — 3D-визуализатор радиолокационной обстановки (C++17, DirectX 11, Dear ImGui)

Сборка (Windows, Visual Studio 2022):

    cmake -S . -B build -A x64
    cmake --build build --config Release
    build/Release/RadarViz3D.exe

GitHub Actions: `.github/workflows/build.yml` (windows-latest, артефакт — exe).
Dear ImGui подтягивается через FetchContent (нужен доступ в интернет при конфигурации).

Управление: ЛКМ/ПКМ — вращение, СКМ — сдвиг, колесо — масштаб.
Все параметры РЛС меняются в окне «Управление РЛС».

Модель: SNR = Pt·G²·λ²·σ / ((4π)³·R⁴·k·T0·B·F·L), σ = σ(ракурс) — интерполяция в дБ
между значениями нос/борт/корма. Профили ЭПР иллюстративные.
