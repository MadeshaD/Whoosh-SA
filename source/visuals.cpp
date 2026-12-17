#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include "hooks.hpp"
#include <cstring>
#include <cstdio>
#include "detector.hpp"
#include "visuals.hpp"
#include "game.hpp"
#include "body_render.hpp"
#include "exhaust.hpp"
#include "motion.hpp"
#include "wanted_shader.hpp"

#include <string>

namespace whoosh::visuals::body {
std::array<std::array<VehicleMotion,4>,64> history;
std::array<ScenePose,256> scenePoses;
std::array<unsigned,scenePoses.size()> activeSlots;
unsigned activeCount;
bool sceneActive;
}

namespace whoosh::visuals {
namespace {
template<class R,class... Args> R call(uintptr_t addr,Args... args) {
    return reinterpret_cast<R(__cdecl*)(Args...)>(addr)(args...);
}
std::wstring texturePath;
Options settings;
bool drivingNow{},replaceNative{};
void (__cdecl* originalRender)(){};
float boostBlend{};
DWORD lastTick{};
float mwReleaseSeconds=5.f;
uintptr_t lastCar{};
void stockSpeed(float v) {if(!replaceNative)call<void>(0x7030A0,v);}

struct ScreenVertex {float x,y,z,rhw;uint32_t color;float u,v;};
static_assert(sizeof(ScreenVertex)==28);
constexpr int cols=20,rows=14;
constexpr auto meshIndices() {
    std::array<uint16_t,cols*rows*6> out{};
    int n=0;
    for(int y=0;y<rows;++y)for(int x=0;x<cols;++x) {
        int k=y*(cols+1)+x;
        for(int i:{k,k+1,k+cols+1,k+1,k+cols+2,k+cols+1})out[n++]=uint16_t(i);
    }
    return out;
}
uintptr_t effectRaster(DWORD now,const char* name);
const char* blurStage="inactive";
HRESULT blurResult{};
unsigned blurFrames{},windFrames{},lampFrames{};
WantedTransition wanted;
bool copyScene(uintptr_t camera,uintptr_t source,uintptr_t buffer) {
    call<void*>(0x7EE180,camera);
    bool copied=false;
    if(call<void*>(0x7FB060,buffer)) {
        copied=call<void*>(0x7FAF50,source,0,0)!=nullptr;
        call<void*>(0x7FB110);
    }
    return call<int>(0x619450,camera) && copied;
}

void wantedFlash() {
    static uintptr_t capture{};
    static int width{},height{};
    static DWORD lastAttempt{};
    if(!settings.wantedFlash && !capture)return;
    const auto player=settings.wantedFlash && gameplay() ? call<uintptr_t>(0x56e210,-1) : 0;
    auto police=player ? call<uintptr_t>(0x56e230,-1) : 0;
    const int stars=police ? read<int>(police+0x2c) : -1;
    const DWORD now=wanted.running || stars>wanted.previous ? GetTickCount() : 0;
    const auto look=wanted.step(player,stars,read<DWORD>(0xb7cb84),now);
    if(!wanted.running) {
        if(capture){call<int>(0x7fb020,capture);capture=0;}
        width=height=0;
        return;
    }
    const auto camera=read<uintptr_t>(0xC1703C);
    const auto source=camera ? read<uintptr_t>(camera+0x60) : 0;
    if(!source)return;
    const int w=read<int>(source+12),h=read<int>(source+16);
    if(w<=0 || h<=0)return;
    // Keep the GTA front buffer available to trails and other post effects.
    if(width!=w || height!=h || (!capture && now-lastAttempt>=250)) {
        lastAttempt=now;
        if(capture)call<int>(0x7fb020,capture);
        capture=call<uintptr_t>(0x7fb230,w,h,32,0x0505);
        width=w;height=h;
    }
    if(capture && copyScene(camera,source,capture))
        gradeWanted(capture,w,h,read<int>(capture+12),read<int>(capture+16),look);
}
void motionBlur(float strength,uintptr_t car,Vec velocity,float speed) {
    blurResult=S_OK;
    blurStage="below speed threshold";
    if(strength<.005f)return;
    blurStage="camera and scene rasters";
    auto camera=read<uintptr_t>(0xC1703C),buffer=read<uintptr_t>(0xC402D8);
    if(!camera || !buffer)return;
    auto source=read<uintptr_t>(camera+0x60);
    if(!source || source==buffer)return;
    int w=read<int>(source+12),h=read<int>(source+16);
    int bw=read<int>(buffer+12),bh=read<int>(buffer+16);
    if(w<=0 || h<=0 || bw<w || bh<h)return;
    auto rw=read<uintptr_t>(0xC97B24);
    if(!rw)return;
    auto set=read<uintptr_t>(rw+0x20),get=read<uintptr_t>(rw+0x24);
    if(!set || !get || !read<uintptr_t>(rw+0x34) || !read<uintptr_t>(rw+0x30))return;
    uintptr_t oldTexture{};
    blurStage="read previous texture";
    if(!call<int>(get,1,&oldTexture))return;
    auto m=read<uintptr_t>(car+0x14);
    if(!m)return;
    const auto view=camera+0x20;
    Projection proj{read<Vec>(view),read<Vec>(view+16),read<Vec>(view+32),read<Vec>(view+48)};
    if(!(speed>=.75f))return;
    Vec motion=proj.vector(velocity*(1.f/speed));
    Vec centre=proj.point(read<Vec>(m+48));
    // Protect the vehicle with a feathered screen mask from its projected collision bounds.
    UV mid{},radius{};
    auto col=reinterpret_cast<uintptr_t(__thiscall*)(uintptr_t)>(0x535300)(car);
    if(col && centre.z>1.f) {
        Vec lo=read<Vec>(col),hi=read<Vec>(col+12);
        UV mn{2,2},mx{-1,-1};
        bool visible=true;
        const Vec x=read<Vec>(m),y=read<Vec>(m+16),z=read<Vec>(m+32);
        for(unsigned k=0;k<8;++k) {
            Vec q=centre+proj.vector(x*((k&1)?hi.x:lo.x)+y*((k&2)?hi.y:lo.y)+z*((k&4)?hi.z:lo.z));
            if(q.z<.5f){visible=false;break;}
            float x=q.x/q.z,y=q.y/q.z;
            mn={std::min(mn.x,x),std::min(mn.y,y)};
            mx={std::max(mx.x,x),std::max(mx.y,y)};
        }
        if(visible){mid={(mn.x+mx.x)*.5f,(mn.y+mx.y)*.5f};radius={(mx.x-mn.x)*.55f,(mx.y-mn.y)*.55f};}
    }
    // Follow the game's camera update sequence for copying the current scene.
    blurStage="copy current scene";
    if(!copyScene(camera,source,buffer))return;
    const bool useCarbon=settings.blur==2;
    const float normalizedSpeed=std::clamp((speed-10.f)/120.f,0.f,.5f);
    const float exposure=useCarbon ? .024f*normalizedSpeed*(1+boostBlend)*settings.strength
                                   : .014f*strength;
    const float radial=useCarbon ? .18f*boostBlend*smooth((speed-18.f)/32.f)*settings.strength : 0.f;
    const auto filtered=carbon::filter(buffer,w,h,bw,bh,motion,exposure,radial,useCarbon,blurStage,blurResult);
    if(!filtered)return;
    call<void>(0x700CC0);
    call<void>(0x700D70);
    call<int>(set,9,2); // bilinear
    uintptr_t oldAlpha{};
    bool restoreAlpha=call<int>(get,29,&oldAlpha)!=0;
    if(restoreAlpha)call<int>(set,29,8);
    auto draw=read<uintptr_t>(rw+0x34);
    static constexpr auto indices=meshIndices();
    static std::array<ScreenVertex,(cols+1)*(rows+1)> vertices{};
    static int meshWidth{},meshHeight{};
    if(w!=meshWidth || h!=meshHeight) {
        meshWidth=w;
        meshHeight=h;
        for(int y=0;y<=rows;++y)for(int x=0;x<=cols;++x) {
            const float px=float(x)/cols*w-.5f,py=float(y)/rows*h-.5f;
            vertices[y*(cols+1)+x]={px,py,0,1,0,(px+.5f)/w,(py+.5f)/h};
        }
    }
    const float mix=useCarbon ? unitRange(4.f*normalizedSpeed*settings.strength) : unitRange(3.f*strength);
    for(int y=0;y<=rows;++y)for(int x=0;x<=cols;++x) {
        float mask=1;
        if(radius.x>.001f && radius.y>.001f) {
            float dx=(float(x)/cols-mid.x)/radius.x,dy=(float(y)/rows-mid.y)/radius.y;
            mask=smooth((std::sqrt(dx*dx+dy*dy)-.72f)/.55f);
        }
        vertices[y*(cols+1)+x].color=(unsigned(unsigned(255*mask)*mix)<<24)|0xffffff;
    }
    call<int>(set,1,filtered);
    if(call<int>(draw,3,vertices.data(),int(vertices.size()),indices.data(),int(indices.size()))) {
        ++blurFrames;
        blurStage="composite submitted";
    } else blurStage="composite rejected";
    if(useCarbon) {
        call<int>(set,1,buffer);
        // Reintroduce unblurred scenery at increasing Z thresholds using the live
        // scene depth buffer. Never write depth or assume a sampleable D3D9 depth texture.
        float nearZ=read<float>(camera+0x80),farZ=read<float>(camera+0x84);
        if(nearZ>0 && farZ>nearZ) {
            call<int>(set,6,1);
            ScreenVertex layers[12*6];
            unsigned count=0;
            for(int band=0;band<12;++band) {
                float metres=10.f+(band+.5f)*(340.f/12);
                if(metres>=farZ)break;
                float z=farZ/(farZ-nearZ)*(1-nearZ/metres);
                uint32_t color=(uint32_t(std::lround(255.f*.30f/(12.f-.30f*band)))<<24)|0xffffff;
                ScreenVertex q[4]={{-.5f,-.5f,z,1,color,0,0},{w-.5f,-.5f,z,1,color,float(w)/bw,0},
                    {-.5f,h-.5f,z,1,color,0,float(h)/bh},{w-.5f,h-.5f,z,1,color,float(w)/bw,float(h)/bh}};
                for(unsigned corner:{0u,1u,2u,2u,1u,3u}) layers[count++]=q[corner];
            }
            if(count) call<int>(read<uintptr_t>(rw+0x30),3,layers,count);
        }
        auto vignette=effectRaster(lastTick,"UVESVIGNETTE_B");
        if(vignette) {
            call<int>(set,6,0);
            call<int>(set,1,vignette);
            uint32_t tint=(unsigned(255.f*mix)<<24)|0xffffff;
            ScreenVertex q[4]={{-.5f,-.5f,0,1,tint,0,0},{w-.5f,-.5f,0,1,tint,1,0},
                {-.5f,h-.5f,0,1,tint,0,1},{w-.5f,h-.5f,0,1,tint,1,1}};
            call<int>(read<uintptr_t>(rw+0x30),4,q,4);
        }
    }
    if(restoreAlpha)call<int>(set,29,oldAlpha);
    call<int>(set,1,oldTexture);
    call<void>(0x700E00);
}

struct Lamp {
    Vec centre{};
    Vec rearAxis{};
    std::array<Vec,2> previous{};
    std::array<unsigned,2> intervals{};
    unsigned count{};
    float radius{};
    DWORD sampleTime{};
};
std::array<Lamp,2> tracks;
// XenonEffects contrail -> fuelcell_emitter 1875e3d5 -> emitteruv 9ccc9411.
struct WindParticle {
    Vec start{}, velocity{};
    float ageAtBirth{}, lengthTime{};
    uint32_t color{};
    DWORD born{};
};
constexpr unsigned windCount=15;
constexpr float windLife=.25f*(1.f-.25f);
std::array<WindParticle,windCount*7> windParticles{};
size_t nextWind{};
Vec lastWindOrigin{};
DWORD windTick{};
unsigned windPhase{};
bool windActive{},windVisible{};
uint32_t windSeed=0xdeadbeef;
float windRandom(float range) {
    const uint32_t sample=windSeed%0x7fffffff;
    const uint32_t next=windSeed^0x1d872b41;
    const uint32_t temp=next^(next>>5);
    windSeed=temp^next^(temp<<27);
    return range*float(sample)*4.656613e-10f;
}
Vec windPosition(Vec start,Vec velocity,float age) {
    Vec point=start+velocity*age;
    point.z-=2.f*age*age;
    return point;
}
void clearTrails() {
    tracks={};windParticles={};windActive=windVisible=false;
}
void updateWind(Vec origin,float speed,Vec velocity,DWORD now) {
    if(windActive && dot(origin-lastWindOrigin,origin-lastWindOrigin)>400.f)clearTrails();
    lastWindOrigin=origin;
    if(speed<settings.windStart) {
        windActive=false;
        return;
    }
    const DWORD elapsed=windActive?now-windTick:0;
    windTick=now;
    windPhase=windActive?windPhase+elapsed*30:1000;
    windActive=true;
    if(windPhase<1000)return;
    windPhase%=1000;
    windVisible=true;
    const float intensity=.10f+.65f*unitRange((speed-settings.windStart)/settings.windStart);
    const uint32_t color=(uint32_t(42.f*1.15f*intensity*settings.windOpacity)<<24)|0xa3ffd8u;
    Vec drift={-.3f*velocity.x,-.3f*velocity.y,-.1f*velocity.z-1.f};
    // AddXenonEffect copies the identity basis and only the car translation.
    for(unsigned i=0;i<windCount;++i) {
        float lengthTime=float(int(200.f+windRandom(50.f)))/2048.f;
        for(int j=0;j<4;++j)windRandom(0.f); // velocity XYZ and gravity deltas
        Vec offset={windRandom(1.5f)-.75f,windRandom(2.f)-1.f,windRandom(.75f)-.375f};
        float age=float(elapsed)*.001f*i/windCount;
        windParticles[nextWind++%windParticles.size()]={
            windPosition(origin+offset,drift,age),drift,age,lengthTime,color,now};
    }
}
void updateTrails(uintptr_t car,float speed,Vec velocity,bool nitro,DWORD now) {
    auto matrix=read<uintptr_t>(car+0x14);
    if(!matrix){clearTrails();return;}
    Vec origin=read<Vec>(matrix+48);
    if(settings.wind && settings.windOpacity>0)updateWind(origin,speed,velocity,now);
    if(!settings.lights || !nitro) {
        if(tracks[0].radius || tracks[1].radius) tracks={};
        return;
    }
    auto index=read<unsigned short>(car+0x22);
    auto model=index<20000?read<uintptr_t>(0xA9B0C8+4*index):0;
    auto dummies=model?read<uintptr_t>(model+0x5c):0;
    if(!dummies){tracks={};return;}
    Vec marker=read<Vec>(dummies+12); // VEHICLE_DUMMY_LIGHT_REAR_MAIN
    const float size2=dot(marker,marker);
    if(!(size2>=.0225f && size2<=225.f)){tracks={};return;}
    Vec x=read<Vec>(matrix),y=read<Vec>(matrix+16),z=read<Vec>(matrix+32);
    Vec rear=origin+y*marker.y+z*marker.z;
    const BYTE overrideLights=(read<BYTE>(car+0x4a8)>>3)&3;
    bool lightsOn=overrideLights==2 || (overrideLights!=1 && (read<BYTE>(car+0x428)&0x40));
    BYTE active=read<BYTE>(car+0x584);
    for(unsigned side=0;side<tracks.size();++side) {
        auto& t=tracks[side];
        if(!lightsOn || !(active&(side?8:4))) {t={};continue;}
        Vec centre=rear+x*(marker.x*(side?-1.f:1.f));
        // GTA provides positions, but no reliable dimensions for an individual lens.
        const Vec point=centre-y*.055f;
        const auto elapsed=now-t.sampleTime;
        if(t.radius && !elapsed) continue;
        const auto move=t.centre-point;
        if(!t.radius || elapsed>100 || dot(move,move)>=100.f) {
            t={};
        } else {
            t.previous[1]=t.previous[0];
            t.previous[0]=t.centre;
            t.intervals[1]=t.intervals[0];
            t.intervals[0]=elapsed;
            t.count=std::min(2u,t.count+1);
        }
        t.centre=point;
        t.sampleTime=now;
        t.radius=1.f;
        t.rearAxis=y*(-1.f);
    }
}
struct Vertex {Vec position,normal;uint32_t color;float u,v;};
static_assert(sizeof(Vertex)==36);
// Sort the translucent world sprites together before submitting consecutive materials.
struct Sprite {
    float depth;
    uintptr_t raster;
    unsigned blend,offset;
};
constexpr size_t capacity=windParticles.size()+2*(1+3*8)+2*16*7;
std::array<Sprite,capacity> sprites;
std::array<Vertex,capacity*6> spriteVertices,orderedVertices;
unsigned spriteCount{};
Vec cameraAxis{};
void queueSprite(const Vertex* vertices,Vec centre,uintptr_t raster,unsigned blend) {
    float depth=dot(centre,cameraAxis);
    if(spriteCount>=capacity || !std::isfinite(depth))return;
    unsigned offset=spriteCount*6;
    std::copy_n(vertices,6,spriteVertices.begin()+offset);
    sprites[spriteCount++]={depth,raster,blend,offset};
}
void flushSprites() {
    if(!spriteCount)return;
    auto rw=read<uintptr_t>(0xC97B24);
    if(!rw)return;
    const auto get=read<uintptr_t>(rw+0x24),set=read<uintptr_t>(rw+0x20);
    constexpr unsigned states[]={1,3,4,6,7,8,9,10,11,12,14,20,29};
    constexpr unsigned values[]={0,3,3,1,2,0,2,5,2,1,0,1,8};
    constexpr size_t count=sizeof(states)/sizeof(states[0]);
    uintptr_t saved[count]{};
    for(size_t i=0;i<count;++i)if(!call<int>(get,states[i],&saved[i]))return;
    for(size_t i=0;i<count;++i)if(saved[i]!=values[i])call<int>(set,states[i],values[i]);
    std::sort(sprites.begin(),sprites.begin()+spriteCount,[](const Sprite& a,const Sprite& b){
        return a.depth!=b.depth ? a.depth>b.depth : a.offset<b.offset;
    });
    for(unsigned first=0;first<spriteCount;) {
        const auto& material=sprites[first];
        unsigned n=0;
        do {
            std::copy_n(spriteVertices.begin()+sprites[first].offset,6,orderedVertices.begin()+n);
            n+=6;
            ++first;
        } while(first<spriteCount && sprites[first].raster==material.raster && sprites[first].blend==material.blend);
        call<int>(set,1,material.raster);
        call<int>(set,11,material.blend);
        if(call<void*>(0x7ef450,orderedVertices.data(),n,nullptr,25u)){
            call<int>(0x7ef6b0,3);call<int>(0x7ef520);
        }
    }
    for(size_t i=0;i<count;++i)if(states[i]==1 || states[i]==11 || saved[i]!=values[i])call<int>(set,states[i],saved[i]);
}
void drawLamps(uintptr_t m) {
    if(!m)return;
    auto raster=effectRaster(lastTick,"HEADLIGHTGLOW");
    if(!raster)return;
    Vec right=read<Vec>(m),up=read<Vec>(m+16);
    for(const auto& lamp:tracks) {
        if(!lamp.radius)continue;
        Vec toCamera=read<Vec>(m+48)-lamp.centre;
        float distance=length(toCamera);
        if(distance<.01f)continue;
        toCamera=toCamera*(1.f/distance);
        // Carbon car_brakelight entry, flare_params_[2] (second entry is null).
        const float intensity=std::pow(unitRange(dot(lamp.rearAxis,toCamera)),.45f);
        if(intensity<.01f)continue;
        const float scale=lampHalfSizeMetres;
        auto flare=[&](Vec c,float weight) {
            const unsigned alpha=unsigned(240.f*intensity*weight*settings.lampOpacity);
            const unsigned red=unsigned(std::min(255.f,256.f*intensity));
            const unsigned gb=unsigned(50.f*intensity);
            uint32_t color=(alpha<<24)|(red<<16)|(gb<<8)|gb;
            c=c+toCamera*.2f;
            const Vec w=right*scale,h=up*scale;
            Vertex a{c-w+h,{},color,0,0}, b{c+w+h,{},color,1,0};
            Vertex d{c-w-h,{},color,0,1}, e{c+w-h,{},color,1,1};
            Vertex vertices[]={a,b,d,b,e,d};
            queueSprite(vertices,c,raster,2);
        };
        flare(lamp.centre,1.f);
        // Measure each observed interval independently, as in NOSTrailFix.
        // Reconstruct a continuous 60 Hz history at GTA's variable frame rate.
        Vec head=lamp.centre;
        for(unsigned k=0;k<lamp.count;++k) {
            Vec start=k ? lamp.previous[k-1] : lamp.centre;
            Vec step=(lamp.previous[k]-start)*(1000.f/(60.f*lamp.intervals[k]));
            for(unsigned j=1;j<=8;++j) {
                float f=j/8.f;
                flare(head+step*f,(1.f-(k+f)/3.f)*.55f);
            }
            head=head+step;
        }
    }

}

// Carbon VPAK emitter records refer to two particle textures by their BIN keys.
// Keep particles local to the exhaust and advance their ages on GTA's game clock.
uintptr_t exhaustOwner{};
struct ExhaustHistory {
    uintptr_t car{};
    bool active{};
    DWORD tick{};
    std::array<Vec,2> roots{};
    Vec forward{},velocity{};
    std::array<std::array<ExhaustStream,2>,3> streams{};
    unsigned seed=1;

    float random() {
        seed=1664525u*seed+1013904223u;
        return float(seed>>8)/16777216.f;
    }
};
ExhaustHistory exhaustHistory;
void drawExhaust(uintptr_t car,DWORD now,float power,uintptr_t view,Vec velocity) {
    auto& history=exhaustHistory;
    if(!view)return;
    if(read<unsigned>(car+0x40)&0x08000100u){
        history.car=0;return;
    }
    const bool installed=(read<unsigned>(car+0x38c)&0x80000u)!=0;
    auto modelId=read<unsigned short>(car+0x22);
    auto model=modelId<20000 ? read<uintptr_t>(0xA9B0C8+modelId*4) : 0;
    auto dummies=model?read<uintptr_t>(model+0x5c):0;
    auto matrix=read<uintptr_t>(car+0x14);
    if(!dummies || !matrix)return;
    const Vec exhaust=read<Vec>(dummies+6*sizeof(Vec));
    const float size2=dot(exhaust,exhaust);
    if(!(size2>=.0025f && size2<=400.f))return;
    auto fire=effectRaster(now,"FX_STRIPE03_ADDITIVE");
    if(!fire)return;
    if(installed)exhaustOwner=car;
    Vec x=read<Vec>(matrix),forward=read<Vec>(matrix+16),z=read<Vec>(matrix+32);
    Vec anchor=read<Vec>(matrix+48)+forward*exhaust.y+z*exhaust.z;
    std::array<Vec,2> roots={anchor+x*exhaust.x,anchor-x*exhaust.x};
    const auto movement=roots[0]-history.roots[0];
    if(history.car!=car || lastCar!=car || now-history.tick>250 || dot(movement,movement)>625.f) {
        history={};history.car=car;history.tick=now;
        history.roots=roots;history.forward=forward;history.velocity=velocity;
    }
    float dt=(now-history.tick)*.001f;
    history.tick=now;
    if(!power && !history.active) {
        history.roots=roots;history.forward=forward;history.velocity=velocity;
        if(!installed)history.car=0;
        for(auto& layer:history.streams)for(auto& stream:layer)stream.phase=0;
        return;
    }
    auto handling=read<uintptr_t>(car+0x384);
    const int pipes=handling && (read<unsigned>(handling+0xcc)&0x2000) && std::abs(exhaust.x)>.01f ? 2 : 1;
    const auto smokeRaster=settings.exhaustSmoke ? effectRaster(now,"FX_SMK03_BLEND") : 0;
    bool any=false;
    for(unsigned layer=0;layer<(smokeRaster ? 3u : 2u);++layer) {
        const auto& e=exhaustEmitters[layer];
        for(int pipe=0;pipe<pipes;++pipe) {
            auto& stream=history.streams[layer][pipe];
            for(auto& puff:stream.puffs) {
                if(puff.life>0 && (puff.age+=dt)>=puff.life)puff.life=0;
                any|=puff.life>0;
            }
            if(power<=0){stream.phase=0;continue;}
            float rate=e.rate*power;
            stream.phase+=dt*rate;
            while(stream.phase>=1.f) {
                stream.phase-=1.f;
                float age=stream.phase/rate;
                float f=unitRange(1.f-age/dt);
                Vec root=history.roots[pipe]+(roots[pipe]-history.roots[pipe])*f;
                Vec axis=history.forward+(forward-history.forward)*f;
                Vec inherited=history.velocity+(velocity-history.velocity)*f;
                Vec direction=axis*(-1.f);
                if(layer!=2) {
                    // SpreadAngle is 2 degrees total for both fire emitters.
                    direction=direction+(x*(2*history.random()-1)+z*(2*history.random()-1))*.017455f;
                }
                direction=direction*(1.f/std::max(.001f,length(direction)));
                float life=e.life*(1-e.lifeVariance*history.random());
                float strength=.24f+.76f*unitRange(2*power-1);
                auto& puff=stream.puffs[stream.next++%stream.puffs.size()];
                puff={root,inherited+direction*e.speed,age,life,strength,
                      layer==2 ? 6.2831853f*history.random() : 0.f};
                any=true;
            }
        }
    }
    history.roots=roots;history.forward=forward;history.velocity=velocity;
    history.active=any;
    if(!any){if(!installed)history.car=0;return;}
    Vec right=read<Vec>(view),up=read<Vec>(view+16);
    for(unsigned layer:{2u,1u,0u}) {
        // emcar_nos_fire, emcar_nos_fire2 and emcar_nos_glow.
        const bool smoke=layer==2;
        if(smoke && !smokeRaster)continue;
        const auto& e=exhaustEmitters[layer];

        for(int pipe=0;pipe<pipes;++pipe) {
            const auto& stream=history.streams[layer][pipe];
            for(unsigned j=0;j<stream.puffs.size();++j) {
                const auto& puff=stream.puffs[(stream.next+j)%stream.puffs.size()];
                if(puff.life<=0)continue;
                auto weights=exhaustKeyWeights(unitRange(1.f-(puff.life-puff.age)/e.life));
                float size=0;
                for(unsigned k=0;k<4;++k)size+=weights[k]*e.size[k];
                size=.5f*std::max(0.f,size)*(.4f+.6f*puff.strength);
                if(!smoke)size*=1.15f;
                auto channel=[&](unsigned shift) {
                    float value=0;
                    for(unsigned k=0;k<4;++k)value+=weights[k]*((e.color[k]>>shift)&255u);
                    return unsigned(std::clamp(value,0.f,255.f));
                };
                unsigned rgb=(channel(24)<<16)|(channel(16)<<8)|channel(8);
                if(!smoke && settings.flameRGB>=0) {
                    const unsigned brightness=std::max({rgb>>16,(rgb>>8)&255u,rgb&255u});
                    auto tinted=[&](unsigned shift){return ((unsigned(settings.flameRGB)>>shift)&255u)*brightness/255u;};
                    rgb=(tinted(16)<<16)|(tinted(8)<<8)|tinted(0);
                }
                unsigned alpha=unsigned(channel(0)*puff.strength);
                if(!alpha)continue;
                Vec c=puff.position(e.gravity);
                float cs=std::cos(puff.angle),sn=std::sin(puff.angle);
                Vec w=(right*cs+up*sn)*size,h=(up*cs-right*sn)*size;
                auto vertex=[&](float u,float v,float coverage){
                    return Vertex{c+w*(2*u-1)+h*(1-2*v),{},rgb|(unsigned(alpha*coverage)<<24),u,v};
                };
                auto strip=[&](float left,float rightU,float a,float b){
                    Vertex tl=vertex(left,0,a),tr=vertex(rightU,0,b);
                    Vertex bl=vertex(left,1,a),br=vertex(rightU,1,b);
                    Vertex vertices[]={tl,tr,bl,tr,br,bl};
                    queueSprite(vertices,c,smoke?smokeRaster:fire,smoke?6:2);
                };
                if(smoke)strip(0,1,1,1);
                else {strip(0,.25f,0,1);strip(.25f,.75f,1,1);strip(.75f,1,1,0);}
            }
        }
    }
}
uintptr_t exhaustDispatch=0x6a3bd0;
void __fastcall nativeExhaust(uintptr_t car,void*,float power) {
    if(settings.exhaust && drivingNow && exhaustOwner==car && nitroVehicle(car) &&
       !(read<unsigned>(car+0x40)&0x08000100u)) {
        if(read<uintptr_t>(car+0x978) || read<uintptr_t>(car+0x97c))
            reinterpret_cast<void(__thiscall*)(uintptr_t)>(0x6a3e60)(car);
        return;
    }
    reinterpret_cast<void(__thiscall*)(uintptr_t,float)>(exhaustDispatch)(car,power);
}
void drawTracks(DWORD now,uintptr_t view) {
    // MAIN.dds cell (128,192)-(160,224), with its original filtering border.
    // XSpriteManager truncates UV*255 to bytes before converting back to float.
    constexpr float u0=127.f/255,u1=159.f/255;
    constexpr float v0=191.f/255,v1=223.f/255;
    uintptr_t raster=0;
    unsigned used=0;
    if(windVisible)for(auto& w:windParticles) {
        if(!w.color)continue;
        float age=w.ageAtBirth+float(now-w.born)*.001f;
        if(age>windLife){w.color=0;continue;}
        Vec a=windPosition(w.start,w.velocity,age);
        Vec b=windPosition(w.start,w.velocity,age+w.lengthTime);
        constexpr Vec height={0,0,255.f/2048};
        Vertex p{a,{},w.color,u0,v0},q{a+height,{},w.color,u1,v0};
        Vertex r{b+height,{},w.color,u1,v1},t{b,{},w.color,u0,v1};
        if(!used++)raster=effectRaster(now,"WINDTRAIL");
        Vertex vertices[]={p,q,r,p,r,t};
        if(raster)queueSprite(vertices,(p.position+r.position)*.5f,raster,2);
    }
    windVisible=used!=0;
    if(used && raster)++windFrames;
    if(tracks[0].radius || tracks[1].radius){++lampFrames;drawLamps(view);}
}
// Collect final world coordinates and colors at the two active 2DFX emitter calls.
struct Light {Vec pos;float size,range,pull;unsigned rgb,alpha;bool below;};
std::array<Light,512> lights;
unsigned lightCount{},flareFrames{};
uintptr_t previousCorona[5]{};
template<unsigned kind>
void __cdecl observeLight(uint32_t id,uintptr_t entity,unsigned r,unsigned g,unsigned b,unsigned alpha,
    const Vec* pos,float size,float range,uintptr_t textureOrType,unsigned flare,unsigned reflection,
    unsigned los,unsigned trail,float angle,unsigned neon,float pull,unsigned full,float fade,unsigned below,unsigned core) {
    Vec adjusted;
    if constexpr(kind>=2) {
        if(body::enabled && entity && pos) {adjusted=body::lampOffset(entity,*pos);pos=&adjusted;}
    } else if(drivingNow && settings.flares && pos && !entity) {
        unsigned rgb=((r&255)<<16)|((g&255)<<8)|(b&255);
        if(lightCount<lights.size() && rgb && (alpha&255) && size>0 && range>0)
            lights[lightCount++]={*pos,size,range,pull,rgb,alpha&255,(below&255)!=0};
    }
    call<void>(previousCorona[kind],id,entity,r,g,b,alpha,pos,size,range,textureOrType,flare,
        reflection,los,trail,angle,neon,pull,full,fade,below,core);
}
// Keep the dictionary in a private, referenced GTA slot across save loads.
uintptr_t effectRaster(DWORD now,const char* name) {
    static int slot=-1;
    static DWORD failedAt{};
    static bool failed{};
    if(failed && now-failedAt<2000)return 0;
    if(slot<0) {
        HANDLE file=CreateFileW(texturePath.c_str(),GENERIC_READ,FILE_SHARE_READ,nullptr,OPEN_EXISTING,FILE_ATTRIBUTE_NORMAL,nullptr);
        if(file==INVALID_HANDLE_VALUE){failed=true;failedAt=now;return 0;}
        LARGE_INTEGER size{};
        HANDLE mapping=nullptr;
        if(GetFileSizeEx(file,&size) && size.QuadPart>0 && size.HighPart==0)
            mapping=CreateFileMappingW(file,nullptr,PAGE_READONLY,0,0,nullptr);
        CloseHandle(file);
        auto bytes=mapping?MapViewOfFile(mapping,FILE_MAP_READ,0,0,0):nullptr;
        if(mapping)CloseHandle(mapping);
        struct Memory {const void* bytes;DWORD size;};
        Memory mem{bytes,size.LowPart};
        auto stream=bytes?call<uintptr_t>(0x7ECEF0,3,1,&mem):0;
        if(stream) {
            int fresh=call<int>(0x731C80,"whoosh_streaks");
            if(fresh>=0) {
                if(call<bool>(0x731DD0,fresh,stream)) {
                    call<void*>(0x731A00,fresh);
                    slot=fresh;
                } else call<void>(0x731CD0,fresh);
            }
            call<int>(0x7ECE20,stream,nullptr);
        }
        if(bytes)UnmapViewOfFile(bytes);
    }
    auto dict=slot>=0?call<uintptr_t>(0x408340,slot):0;
    auto texture=dict?call<uintptr_t>(0x7F39F0,dict,name):0;
    auto raster=texture?read<uintptr_t>(texture):0;
    failed=!dict;
    if(failed)failedAt=now;
    return raster;
}
// Project through the same GTA function and with the same near pull as the native light sprite.
void streetFlares(Vec velocity,float roadSpeed,DWORD now) {
    if(!lightCount || !(roadSpeed>12.5f) || !std::isfinite(roadSpeed))return;
    auto camera=read<uintptr_t>(0xC1703C);
    auto frame=camera?read<uintptr_t>(camera+4):0;
    auto matrix=frame?call<uintptr_t>(0x7F0990,frame):0;
    auto target=camera?read<uintptr_t>(camera+0x60):0;
    if(!matrix || !target)return;
    float alignment=1.f-unitRange(std::abs(dot(velocity,read<Vec>(matrix)))/roadSpeed);
    float onset=smooth((roadSpeed-12.5f)/15.f);
    float speed=(roadSpeed+20.f*boostBlend)*alignment;
    float brightness=onset*unitRange(speed/95.f);
    if(brightness<.02f)return;
    auto raster=effectRaster(now,"STREAKFLARES_I");
    if(!raster)return;
    float back=onset*(3.f+45.f*unitRange(speed/140.f));
    float width=float(read<int>(target+12)),height=float(read<int>(target+16));
    float nearZ=read<float>(camera+0x80),farZ=read<float>(camera+0x84);
    if(width<=0 || height<=0 || nearZ<=0 || farZ<=nearZ)return;
    Vec eye=read<Vec>(matrix+48);
    float row=float((uint64_t(now)*15/1000)%6)*.125f;
    static std::array<ScreenVertex,lights.size()*6> batch;
    unsigned n=0;
    for(unsigned i=0;i<lightCount;++i) {
        const Light& light=lights[i];
        Vec pos=light.pos,ray=pos-eye;
        const float distance2=dot(ray,ray);
        if(!(distance2>=1.f && distance2<55.f*55.f) || (light.below && ray.z<0))continue;
        float distance=std::sqrt(distance2);
        float distanceGain=1.f-smooth((distance-18.f)/37.f);
        if(distanceGain<=0 || distance>=light.range)continue;
        pos=pos-ray*(std::clamp(light.pull,0.f,distance*.5f)/distance);
        Vec screen{};
        float sx{},sy{};
        if(!call<bool>(0x70CE30,&pos,&screen,&sx,&sy,true,true))continue;
        float range=light.range;
        if(screen.z>=range || range<=0)continue;
        float dx=screen.x-width*.5f,dy=screen.y-height*.5f;
        float radial=std::sqrt(dx*dx+dy*dy);
        if(radial<1.f)continue;
        float extent=distanceGain*radial*back/(screen.z+back);
        float halfWidth=std::clamp(sy*light.size*.22f,height/720.f,height*.025f);
        float endU=std::clamp(10.f*extent*std::hypot(dx/(width*.5f),dy/(height*.5f))/radial,.5f/128,127.5f/128);
        unsigned rgb=light.rgb;
        unsigned alpha=unsigned(light.alpha*distanceGain*brightness*unitRange(2.f*(1.f-screen.z/range)));
        if(!rgb || !alpha || extent<1.f)continue;
        float z=farZ/(farZ-nearZ)*(1.f-nearZ/screen.z);
        auto vertex=[&](float t,int edge) {
            return ScreenVertex{screen.x-(dx*extent*t+dy*halfWidth*edge)/radial,
                screen.y+(-dy*extent*t+dx*halfWidth*edge)/radial,z,1.f/screen.z,
                (alpha<<24)|rgb,t?endU:.5f/128,row+(edge>0?.5f:15.5f)/128};
        };
        for(auto point:{vertex(0,1),vertex(0,-1),vertex(1,-1),vertex(0,1),vertex(1,-1),vertex(1,1)})
            batch[n++]=point;
    }
    auto rw=read<uintptr_t>(0xC97B24);
    bool drawn=false;
    if(n && rw) {
        auto set=read<uintptr_t>(rw+0x20),get=read<uintptr_t>(rw+0x24);
        uintptr_t previous{},oldAlpha{};
        if(call<int>(get,1,&previous)) {
            bool hasAlpha=call<int>(get,29,&oldAlpha)!=0;
            call<void>(0x700CC0);
            call<void>(0x700D70);
            call<int>(set,1,raster);
            call<int>(set,6,1);
            call<int>(set,9,2);
            call<int>(set,11,2);
            if(hasAlpha)call<int>(set,29,8);
            drawn=call<int>(read<uintptr_t>(rw+0x30),3,batch.data(),n)!=0;
            call<int>(set,1,previous);
            if(hasAlpha)call<int>(set,29,oldAlpha);
            call<void>(0x700E00);
        }
    }
    flareFrames+=drawn;
}

using Draw=void(__cdecl*)();
Draw sceneDraw{};
bool sceneStarted{},effectsDone{},canFinishScene{};
void beginSceneDraw() {
    serviceFrame("scene");
    sceneStarted=true;
    body::sceneActive=body::enabled && canFinishScene;
    sceneDraw();
}
bool installExhaustDispatch() {
    constexpr uintptr_t sites[]={0x6a405a,0x6a406b,0x6a40e1};
    // Inspect after ASI startup. Forward the extension's existing bike handler.
    const uintptr_t target=hooks::destination(sites[0]);
    if(!target)return false;
    if(target!=0x6a3bd0) {
        HMODULE owner{};
        if(!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                reinterpret_cast<LPCWSTR>(target),&owner))return false;
        if(owner!=GetModuleHandleW(L"ProperBikeNitro.SA.asi") &&
           owner!=GetModuleHandleW(L"ProperBikeNitroSA.asi") &&
           owner!=GetModuleHandleW(L"ProperBikeNitro.asi"))return false;
    }
    exhaustDispatch=target;
    const auto handler=uintptr_t(nativeExhaust);
    if(!hooks::group({{sites[0],target,handler},{sites[1],target,handler},{sites[2],target,handler}}))return false;
    bikeNitroLayout=target!=0x6a3bd0;
    return true;
}
void renderEffects(bool native) {
    effectsDone=true;
    const bool blur=settings.blur && settings.strength>0;
    const bool wind=settings.wind && settings.windOpacity>0;
    const bool vehicleEffects=blur || wind || settings.lights || settings.exhaust || settings.flares;
    const auto car=drivingNow && vehicleEffects ? call<uintptr_t>(0x56E0D0,-1,false) : 0;
    float strength=0,speed=0;
    Vec velocity{};
    replaceNative=car && blur;
    exhaustOwner=0;
    if(car) {
        velocity=read<Vec>(car+0x44)*50.f;
        speed=length(velocity);
        const float power=(blur || settings.lights || settings.flares || settings.exhaust) ? nitroPower(car) : 0.f;
        const bool nitro=power>.5f;
        const DWORD now=read<DWORD>(0xB7CB84);
        if(lastCar!=car || now-lastTick>250){boostBlend=0;mwReleaseSeconds=5.f;clearTrails();}
        const auto elapsed=now-lastTick;
        lastTick=now;
        if(blur || settings.flares) {
            mwReleaseSeconds=nitro?0.f:std::min(5.f,mwReleaseSeconds+float(elapsed)*.001f);
            boostBlend=nitro?1.f:std::max(0.f,boostBlend-.005f*float(elapsed));
        }
        if(std::isfinite(speed)) {
            if(blur && settings.blur==1)
                strength=settings.strength*std::max(blurDrive(false,speed,0),mwNitro(mwReleaseSeconds)*boostBlend*unitRange(speed/18.f));
            else if(blur)strength=settings.strength*blurDrive(true,speed,boostBlend);
            if((wind && (windActive || speed>=settings.windStart)) ||
               (settings.lights && nitro) || tracks[0].radius || tracks[1].radius)
                updateTrails(car,speed,velocity,nitro,now);
            const bool trails=windVisible || tracks[0].radius || tracks[1].radius;
            const bool exhaust=settings.exhaust && nitroVehicle(car) &&
                ((read<unsigned>(car+0x38c)&0x80000u) || exhaustHistory.car==car);
            if(trails || exhaust) {
                const auto camera=read<uintptr_t>(0xC1703C);
                const auto frame=camera?read<uintptr_t>(camera+4):0;
                const auto view=frame?call<uintptr_t>(0x7F0990,frame):0;
                cameraAxis=view?read<Vec>(view+32):Vec{};
                spriteCount=0;
                if(trails)drawTracks(now,view);
                if(exhaust)drawExhaust(car,now,power,view,velocity);
                if(view)flushSprites();
            }
        }
    }
    lastCar=car;
    if(native)originalRender();
    if(replaceNative)motionBlur(strength,car,velocity,speed);
    else blurStage="inactive";
    if(car && settings.flares)streetFlares(velocity,speed,lastTick);
    wantedFlash();
    lightCount=0;
    replaceNative=false;
}
void render() {
    serviceFrame("effects");
    if(effectsDone)originalRender();
    else renderEffects(true);
}
template<unsigned kind>
bool hookEmitter(uintptr_t site,uintptr_t expected=0) {
    auto target=hooks::destination(site);
    if(!target || (expected && target!=expected))return false;
    previousCorona[kind]=target;
    return hooks::Call{site,target,uintptr_t(observeLight<kind>)}.write();
}
}
void finishScene() {
    if(body::sceneActive)body::finishScene();
    sceneStarted=false;
}
void newFrame() {
    // An external draw may have skipped the HUD and deferred text.
    if(sceneStarted)finishScene();
    if(!effectsDone){lightCount=0;exhaustOwner=0;}
    effectsDone=false;
}
void beforeHud() {
    // A renderer may bypass RenderEffects entirely. Never replay a GTA pass.
    if(sceneStarted && !effectsDone)renderEffects(false);
    finishScene();
}
bool initialize(const wchar_t* path) {
    texturePath=path;
    return installExhaustDispatch();
}
void report(FILE* file) {
    std::fprintf(file,"BlurStage=%s HRESULT=%08lX BlurFrames=%u WindTrailBatches=%u NitroLightBatches=%u FlareFrames=%u\n",
                 blurStage,static_cast<unsigned long>(blurResult),blurFrames,windFrames,lampFrames,flareFrames);
}
void configure(Options value){
    if(!value.wind || value.windOpacity<=0) { windParticles={}; windActive=windVisible=false; }
    if(!value.lights)tracks={};
    if(!value.exhaust){exhaustHistory={};exhaustOwner=0;}
    if(settings.exhaustSmoke && !value.exhaustSmoke)exhaustHistory.streams[2]={};
    if(!value.wantedFlash)wanted={};
    if(body::enabled!=value.bodyMotion)body::history={};
    body::enabled=value.bodyMotion;
    body::hopGain=value.wheelHopGain;
    settings=value;
}
void driving(bool active){drivingNow=active;}
unsigned install(bool hud) {
    unsigned status=0;
    canFinishScene=hud;
    if(hooks::chain(0x53ead3,originalRender,render))status|=1;
    if(hooks::chain(0x53eabf,sceneDraw,beginSceneDraw))status|=2;
    // Each draw site can be occupied independently.
    unsigned bit=4;
    for(const uintptr_t site:{0x553c52u,0x553cb8u,0x553d8fu,0x732c48u}) {
        if(hooks::group({{site,0x553260,uintptr_t(body::render)}}))status|=bit;
        bit<<=1;
    }
    if(hookEmitter<2>(0x6e0d01,0x6fc580))status|=64;
    if(hookEmitter<3>(0x6e0df7,0x6fc580))status|=128;
    if(hookEmitter<4>(0x6e1a2d,0x6fc580))status|=256;
    if(read<uint32_t>(0x6fd033)==0xeb54c483 && hookEmitter<0>(0x6fd02e))status|=512;
    if(read<uint32_t>(0x49dd51)==0x8314468b && hookEmitter<1>(0x49dd4c))status|=1024;
    if((status&1) && hooks::group({{0x704e8a,0x7030a0,uintptr_t(stockSpeed)}}))status|=2048;
    return status;
}
}
