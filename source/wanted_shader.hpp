#pragma once
#include "carbonblur.hpp"
#include "wanted.hpp"

namespace whoosh::visuals {
// ps_2_0: four radial taps, luminance blend, RGB tint and SDR pulse gain.
inline void gradeWanted(uintptr_t raster,int w,int h,int bw,int bh,WantedLook look) {
    auto device=read<IDirect3DDevice9*>(0xC97C28);
    int ext=read<int>(0xB4E9E0);
    if(!device || !raster || ext<52 || ext>4096 || w<=0 || h<=0 || bw<w || bh<h)return;
    auto texture=read<IDirect3DBaseTexture9*>(raster+ext);
    if(!texture || texture->GetType()!=D3DRTYPE_TEXTURE)return;
    static constexpr DWORD program[]{
        0xffff0200,
        0x0200001f,0x80000000,0xb0030000, // dcl t0.xy
        0x0200001f,0x80000000,0xb0030001, // dcl t1.xy
        0x0200001f,0x80000000,0xb0030002, // dcl t2.xy
        0x0200001f,0x80000000,0xb0030003, // dcl t3.xy
        0x0200001f,0x90000000,0xa00f0800, // dcl_2d s0
        0x03000042,0x800f0000,0xb0e40000,0xa0e40800, // texld r0,t0,s0
        0x03000042,0x800f0001,0xb0e40001,0xa0e40800, // texld r1,t1,s0
        0x03000042,0x800f0002,0xb0e40002,0xa0e40800, // texld r2,t2,s0
        0x03000042,0x800f0003,0xb0e40003,0xa0e40800, // texld r3,t3,s0
        0x03000002,0x80070000,0x80e40000,0x80e40001, // add r0.rgb,r0,r1
        0x03000002,0x80070000,0x80e40000,0x80e40002,
        0x03000002,0x80070000,0x80e40000,0x80e40003,
        0x03000005,0x80070000,0x80e40000,0xa0ff0001, // mul r0.rgb,r0,c1.w
        0x03000008,0x80010001,0x80e40000,0xa0e40000, // dp3 r1.x,r0,c0
        0x04000012,0x80070001,0xa0ff0000,0x80000001,0x80e40000, // lrp r1.rgb,c0.w,r1.x,r0
        0x03000005,0x80070000,0x80e40001,0xa0e40001, // mul r0.rgb,r1,c1
        0x02000001,0x800f0800,0x80e40000, // mov oC0,r0
        0x0000ffff
    };
    static carbon::LocalRef<IDirect3DPixelShader9> shader;
    static IDirect3DDevice9* owner{};
    static DWORD retryAt{};
    if(device!=owner) {
        if(shader.p){shader.p->Release();shader.p=nullptr;}
        owner=device;
        retryAt=0;
    }
    if(!shader.p) {
        DWORD now=GetTickCount();
        if(retryAt && LONG(now-retryAt)<0)return;
        if(FAILED(device->CreatePixelShader(program,&shader.p))) {
            retryAt=now+1000;
            return;
        }
        retryAt=0;
    }
    carbon::LocalRef<IDirect3DStateBlock9> saved;
    if(FAILED(device->CreateStateBlock(D3DSBT_ALL,&saved.p)))return;
    const float gain=std::max(0.f,1.f+.30f*look.pulse);
    const float constants[8]={.2125f,.7154f,.0721f,.5f*look.palette,
        gain*(1-.43f*look.palette),gain*(1-.20f*look.palette),gain*(1-.07f*look.palette),.25f};
    const bool ready=SUCCEEDED(device->SetVertexShader(nullptr)) &&
        SUCCEEDED(device->SetFVF(D3DFVF_XYZRHW|D3DFVF_TEX4)) &&
        SUCCEEDED(device->SetPixelShader(shader.p)) && SUCCEEDED(device->SetTexture(0,texture)) &&
        SUCCEEDED(device->SetPixelShaderConstantF(0,constants,2));
    if(ready) {
        for(auto state:{D3DRS_ZENABLE,D3DRS_ZWRITEENABLE,D3DRS_ALPHABLENDENABLE,D3DRS_ALPHATESTENABLE,
                        D3DRS_FOGENABLE,D3DRS_STENCILENABLE,D3DRS_SCISSORTESTENABLE,D3DRS_SRGBWRITEENABLE})
            device->SetRenderState(state,FALSE);
        device->SetRenderState(D3DRS_CULLMODE,D3DCULL_NONE);
        device->SetRenderState(D3DRS_FILLMODE,D3DFILL_SOLID);
        device->SetRenderState(D3DRS_COLORWRITEENABLE,7);
        device->SetSamplerState(0,D3DSAMP_SRGBTEXTURE,FALSE);
        device->SetSamplerState(0,D3DSAMP_MINFILTER,D3DTEXF_POINT);
        device->SetSamplerState(0,D3DSAMP_MAGFILTER,D3DTEXF_POINT);
        device->SetSamplerState(0,D3DSAMP_MIPFILTER,D3DTEXF_NONE);
        struct Vertex {float x,y,z,rhw;UV taps[4];};
        Vertex quad[4];
        for(unsigned k=0;k<4;++k) {
            device->SetTextureStageState(k,D3DTSS_TEXCOORDINDEX,k);
            device->SetTextureStageState(k,D3DTSS_TEXTURETRANSFORMFLAGS,D3DTTFF_DISABLE);
            const UV corner{float(k&1),float(k>>1)};
            quad[k]={corner.x*w-.5f,corner.y*h-.5f,0,1,{}};
            for(unsigned tap=0;tap<4;++tap) {
                const float f=look.radial*.018f*tap/3;
                quad[k].taps[tap]={(corner.x+(.5f-corner.x)*f)*w/bw,
                                   (corner.y+(.5f-corner.y)*f)*h/bh};
            }
        }
        device->DrawPrimitiveUP(D3DPT_TRIANGLESTRIP,2,quad,sizeof(Vertex));
    }
    saved.p->Apply();
}
}
