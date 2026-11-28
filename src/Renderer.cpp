#include "Renderer.h"
#include <d3dcompiler.h>
#include <cstring>

namespace {
const char* kHlsl = R"(
cbuffer CB : register(b0) { float4x4 vp; };
struct VIn  { float3 p : POSITION; float4 c : COLOR; };
struct VOut { float4 p : SV_POSITION; float4 c : COLOR; };
VOut VS(VIn i) { VOut o; o.p = mul(float4(i.p, 1.0), vp); o.c = i.c; return o; }
float4 PS(VOut i) : SV_TARGET { return i.c; }
)";
constexpr UINT kMaxVerts = 600000;

ComPtr<ID3DBlob> Compile(const char* entry, const char* profile) {
    ComPtr<ID3DBlob> blob, err;
    HRESULT hr = D3DCompile(kHlsl, std::strlen(kHlsl), "radar.hlsl", nullptr, nullptr, entry, profile,
                            D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, &blob, &err);
    if (FAILED(hr)) {
        if (err) OutputDebugStringA((const char*)err->GetBufferPointer());
        return nullptr;
    }
    return blob;
}
} // namespace

bool Renderer::Init(HWND hwnd, int w, int h) {
    w_ = w; h_ = h;
    DXGI_SWAP_CHAIN_DESC sd{};
    sd.BufferCount = 2;
    sd.BufferDesc.Width = w;
    sd.BufferDesc.Height = h;
    sd.BufferDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    sd.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    sd.OutputWindow = hwnd;
    sd.SampleDesc.Count = 1;
    sd.Windowed = TRUE;
    sd.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;

    const D3D_FEATURE_LEVEL levels[] = {D3D_FEATURE_LEVEL_11_0};
    D3D_FEATURE_LEVEL got;
    const D3D_DRIVER_TYPE drivers[] = {D3D_DRIVER_TYPE_HARDWARE, D3D_DRIVER_TYPE_WARP};
    HRESULT hr = E_FAIL;
    for (auto drv : drivers) {
        hr = D3D11CreateDeviceAndSwapChain(nullptr, drv, nullptr, 0, levels, 1, D3D11_SDK_VERSION,
                                           &sd, &swap, &dev, &got, &ctx);
        if (SUCCEEDED(hr)) break;
    }
    if (FAILED(hr)) return false;

    auto vsb = Compile("VS", "vs_4_0");
    auto psb = Compile("PS", "ps_4_0");
    if (!vsb || !psb) return false;
    dev->CreateVertexShader(vsb->GetBufferPointer(), vsb->GetBufferSize(), nullptr, &vs);
    dev->CreatePixelShader(psb->GetBufferPointer(), psb->GetBufferSize(), nullptr, &ps);

    D3D11_INPUT_ELEMENT_DESC il[] = {
        {"POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0, 0, D3D11_INPUT_PER_VERTEX_DATA, 0},
        {"COLOR", 0, DXGI_FORMAT_R32G32B32A32_FLOAT, 0, 12, D3D11_INPUT_PER_VERTEX_DATA, 0},
    };
    dev->CreateInputLayout(il, 2, vsb->GetBufferPointer(), vsb->GetBufferSize(), &layout);

    D3D11_BUFFER_DESC cbd{};
    cbd.ByteWidth = sizeof(DirectX::XMFLOAT4X4);
    cbd.Usage = D3D11_USAGE_DEFAULT;
    cbd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    dev->CreateBuffer(&cbd, nullptr, &cb);

    for (Batch* b : {&triO, &triA, &lineO, &lineA}) {
        D3D11_BUFFER_DESC bd{};
        bd.ByteWidth = kMaxVerts * sizeof(Vertex);
        bd.Usage = D3D11_USAGE_DYNAMIC;
        bd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
        bd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        dev->CreateBuffer(&bd, nullptr, &b->buf);
        b->v.reserve(65536);
    }

    D3D11_RASTERIZER_DESC rd{};
    rd.FillMode = D3D11_FILL_SOLID;
    rd.CullMode = D3D11_CULL_NONE;
    rd.DepthClipEnable = TRUE;
    dev->CreateRasterizerState(&rd, &rs);

    D3D11_DEPTH_STENCIL_DESC dd{};
    dd.DepthEnable = TRUE;
    dd.DepthFunc = D3D11_COMPARISON_LESS_EQUAL;
    dd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
    dev->CreateDepthStencilState(&dd, &dsWrite);
    dd.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ZERO;
    dev->CreateDepthStencilState(&dd, &dsRead);

    D3D11_BLEND_DESC bd{};
    bd.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    dev->CreateBlendState(&bd, &bsOpaque);
    auto& rt = bd.RenderTarget[0];
    rt.BlendEnable = TRUE;
    rt.SrcBlend = D3D11_BLEND_SRC_ALPHA;
    rt.DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
    rt.BlendOp = D3D11_BLEND_OP_ADD;
    rt.SrcBlendAlpha = D3D11_BLEND_ONE;
    rt.DestBlendAlpha = D3D11_BLEND_INV_SRC_ALPHA;
    rt.BlendOpAlpha = D3D11_BLEND_OP_ADD;
    dev->CreateBlendState(&bd, &bsAlpha);

    CreateTargets();
    return true;
}

void Renderer::CreateTargets() {
    ComPtr<ID3D11Texture2D> bb;
    swap->GetBuffer(0, IID_PPV_ARGS(&bb));
    dev->CreateRenderTargetView(bb.Get(), nullptr, &rtv);

    D3D11_TEXTURE2D_DESC td{};
    td.Width = w_; td.Height = h_;
    td.MipLevels = 1; td.ArraySize = 1;
    td.Format = DXGI_FORMAT_D24_UNORM_S8_UINT;
    td.SampleDesc.Count = 1;
    td.BindFlags = D3D11_BIND_DEPTH_STENCIL;
    dev->CreateTexture2D(&td, nullptr, &depth);
    dev->CreateDepthStencilView(depth.Get(), nullptr, &dsv);
}

void Renderer::Resize(int w, int h) {
    if (!swap || w <= 0 || h <= 0) return;
    w_ = w; h_ = h;
    ctx->OMSetRenderTargets(0, nullptr, nullptr);
    rtv.Reset(); dsv.Reset(); depth.Reset();
    swap->ResizeBuffers(0, w, h, DXGI_FORMAT_UNKNOWN, 0);
    CreateTargets();
}

void Renderer::Begin(Col clear) {
    ctx->OMSetRenderTargets(1, rtv.GetAddressOf(), dsv.Get());
    ctx->ClearRenderTargetView(rtv.Get(), &clear.r);
    ctx->ClearDepthStencilView(dsv.Get(), D3D11_CLEAR_DEPTH, 1.f, 0);
    D3D11_VIEWPORT vp{0, 0, (float)w_, (float)h_, 0.f, 1.f};
    ctx->RSSetViewports(1, &vp);
    triO.v.clear(); triA.v.clear(); lineO.v.clear(); lineA.v.clear();
}

void Renderer::Line(V3 a, V3 b, Col c) {
    auto& v = (c.a < 0.999f) ? lineA.v : lineO.v;
    v.push_back({a, c}); v.push_back({b, c});
}

void Renderer::Tri(V3 a, V3 b, V3 c, Col col) {
    auto& v = (col.a < 0.999f) ? triA.v : triO.v;
    v.push_back({a, col}); v.push_back({b, col}); v.push_back({c, col});
}

void Renderer::DrawBatch(Batch& b, D3D11_PRIMITIVE_TOPOLOGY topo, ID3D11DepthStencilState* ds, ID3D11BlendState* bs) {
    if (b.v.empty()) return;
    UINT step = (topo == D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST) ? 3 : 2;
    UINT n = (UINT)std::min<size_t>(b.v.size(), kMaxVerts);
    n -= n % step;
    D3D11_MAPPED_SUBRESOURCE m;
    if (FAILED(ctx->Map(b.buf.Get(), 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) return;
    std::memcpy(m.pData, b.v.data(), n * sizeof(Vertex));
    ctx->Unmap(b.buf.Get(), 0);
    UINT stride = sizeof(Vertex), off = 0;
    ID3D11Buffer* vb = b.buf.Get();
    ctx->IASetVertexBuffers(0, 1, &vb, &stride, &off);
    ctx->IASetPrimitiveTopology(topo);
    ctx->OMSetDepthStencilState(ds, 0);
    ctx->OMSetBlendState(bs, nullptr, 0xffffffff);
    ctx->Draw(n, 0);
}

void Renderer::Flush(const DirectX::XMMATRIX& viewProj) {
    DirectX::XMFLOAT4X4 m;
    DirectX::XMStoreFloat4x4(&m, DirectX::XMMatrixTranspose(viewProj));
    ctx->UpdateSubresource(cb.Get(), 0, nullptr, &m, 0, 0);

    ctx->IASetInputLayout(layout.Get());
    ctx->VSSetShader(vs.Get(), nullptr, 0);
    ctx->PSSetShader(ps.Get(), nullptr, 0);
    ctx->VSSetConstantBuffers(0, 1, cb.GetAddressOf());
    ctx->RSSetState(rs.Get());

    DrawBatch(triO, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST, dsWrite.Get(), bsOpaque.Get());
    DrawBatch(lineO, D3D11_PRIMITIVE_TOPOLOGY_LINELIST, dsWrite.Get(), bsOpaque.Get());
    // Полупрозрачное: глубину читаем, но не пишем. Сортировки нет (для каркаса достаточно).
    DrawBatch(triA, D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST, dsRead.Get(), bsAlpha.Get());
    DrawBatch(lineA, D3D11_PRIMITIVE_TOPOLOGY_LINELIST, dsRead.Get(), bsAlpha.Get());
}
