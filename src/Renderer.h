#pragma once
#include <d3d11.h>
#include <dxgi.h>
#include <DirectXMath.h>
#include <wrl/client.h>
#include "Common.h"

using Microsoft::WRL::ComPtr;

struct Vertex { V3 p; Col c; };

// Простой "immediate mode" рендерер: за кадр накапливаем линии и треугольники,
// затем Flush() рисует 4 пакета: непрозрачные треугольники, непрозрачные линии,
// затем полупрозрачные треугольники и линии (без записи глубины).
// Всё, у чего a < 1, автоматически попадает в прозрачные пакеты.
class Renderer {
public:
    bool Init(HWND hwnd, int w, int h);
    void Resize(int w, int h);
    void Begin(Col clear);
    void Flush(const DirectX::XMMATRIX& viewProj);
    void Present() { swap->Present(1, 0); }

    void Line(V3 a, V3 b, Col c);
    void Tri(V3 a, V3 b, V3 c, Col col);
    void Quad(V3 a, V3 b, V3 c, V3 d, Col col) { Tri(a, b, c, col); Tri(a, c, d, col); }

    ID3D11Device* Device() { return dev.Get(); }
    ID3D11DeviceContext* Context() { return ctx.Get(); }
    int Width() const { return w_; }
    int Height() const { return h_; }

private:
    struct Batch {
        std::vector<Vertex> v;
        ComPtr<ID3D11Buffer> buf;
    };
    void CreateTargets();
    void DrawBatch(Batch& b, D3D11_PRIMITIVE_TOPOLOGY topo, ID3D11DepthStencilState* ds, ID3D11BlendState* bs);

    ComPtr<ID3D11Device> dev;
    ComPtr<ID3D11DeviceContext> ctx;
    ComPtr<IDXGISwapChain> swap;
    ComPtr<ID3D11RenderTargetView> rtv;
    ComPtr<ID3D11Texture2D> depth;
    ComPtr<ID3D11DepthStencilView> dsv;
    ComPtr<ID3D11VertexShader> vs;
    ComPtr<ID3D11PixelShader> ps;
    ComPtr<ID3D11InputLayout> layout;
    ComPtr<ID3D11Buffer> cb;
    ComPtr<ID3D11RasterizerState> rs;
    ComPtr<ID3D11DepthStencilState> dsWrite, dsRead;
    ComPtr<ID3D11BlendState> bsOpaque, bsAlpha;
    Batch triO, triA, lineO, lineA;
    int w_ = 0, h_ = 0;
};
