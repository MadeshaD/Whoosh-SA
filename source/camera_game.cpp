#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include "hooks.hpp"
#include <cstring>
#include <vector>
#include "camera_game.hpp"
#include "chase_collision.hpp"
#include "game.hpp"

namespace whoosh::camera {
namespace {
constexpr uintptr_t cameraAddress=0xB6F028;
constexpr uintptr_t gameFrame=0xB7CB4C;
template<class T> void write(uintptr_t p,const T& v) {
    std::memcpy(reinterpret_cast<void*>(p),&v,sizeof(v));
}
using FindCar=uintptr_t(__cdecl*)(int,bool);
using FindPed=uintptr_t(__cdecl*)(int);
using SurfaceRoughness=unsigned(__thiscall*)(uintptr_t,unsigned);
struct State {
    uintptr_t vehicle{};
    unsigned frame{}, zoom{};
    VehicleType type{};
    std::array<float,4> compression{};
    Vec boxMin{},boxMax{};
    bool hasBox{};
    float entryTime{}, previousFov{}, trafficLift{};
    unsigned trafficFrame{};
    Cubic trafficX{}, trafficY{}, trafficZ{};
    Pose previousView{};
    Vec previousCentre{};
    bool switchView{}, usedRoof{};
    Profile profile{};
    Vehicle shape{};
    Controller controller{};
    Response effect{};
    ChaseTravel travel{};
};
State state;
Profile selected{};
float fovFactor=1, returnTimeout=3, returnSpeed=2;
bool enableHudShake=true;
VehicleOptions vehicles;
RoofOptions roofOptions;
float trafficRollGain=1;
struct ExitBlend {
    Pose last{};
    float fov{},elapsed{};
    unsigned frame{};
    bool valid{};
};
ExitBlend exitBlend;

using Draw=void(__cdecl*)();

Draw nextHud=reinterpret_cast<Draw>(0x53E230), nextAfter=reinterpret_cast<Draw>(0x58D490), nextFonts=reinterpret_cast<Draw>(0x71A210);

uintptr_t playerVehicle(unsigned active, uintptr_t view, unsigned mode, unsigned zoom) {
    const auto c=cameraAddress;
    if(!supported(mode,zoom)) return 0;
    if(read<uint8_t>(c+0x58)) {
        // A stock chase-to-chase transition still belongs to the same driving
        // camera. Keep the displayed pose/FOV through this transition.
        if(!zoom || !state.vehicle || !state.zoom) return 0;
        const auto other=c+0x174+(1u-active)*0x238;
        const auto otherMode=read<uint16_t>(other+0xC);
        if((otherMode!=18 && otherMode!=22) || read<uintptr_t>(other+0x21C)!=state.vehicle ||
           read<uintptr_t>(view+0x21C)!=state.vehicle) return 0;
    }
    auto car=reinterpret_cast<FindCar>(0x56E0D0)(-1,false);
    if(!car || car!=read<uintptr_t>(view+0x21C) || car!=read<uintptr_t>(c+0x958) ||
       !vehicles.allows(read<VehicleType>(car+0x594))) return 0;
    auto ped=reinterpret_cast<FindPed>(0x56E210)(-1);
    return ped && ped==read<uintptr_t>(car+0x460) ? car : 0;
}
void updateInput(uintptr_t car, uintptr_t mat, uintptr_t view, unsigned frame, unsigned zoom, float dt) {
    const Vec centre=read<Vec>(mat+0x30);
    const bool reset=state.vehicle!=car ||
                     (frame-state.frame)>1 || length(centre-state.shape.centre)>20.f;
    if(reset) {
        state={};
        state.vehicle=car;
        state.type=read<VehicleType>(car+0x594);
        using ModelBounds=uintptr_t(__thiscall*)(uintptr_t);
        const auto model=reinterpret_cast<ModelBounds>(0x535300)(car);
        if(model) {
            state.boxMin=read<Vec>(model);
            state.boxMax=read<Vec>(model+12);
            state.hasBox=true;
            state.shape.roof=state.boxMax.z;
            state.shape.rearExtent=-state.boxMin.y;
        }
    }
    const bool viewChanged=state.zoom!=zoom || state.usedRoof!=roofOptions.enabled || state.profile!=selected;
    if(!reset && viewChanged && exitBlend.valid) {
        state.switchView=true;
        state.previousFov=exitBlend.fov;
        state.previousView=exitBlend.last;
        state.previousCentre=state.shape.centre;
        state.entryTime=0;
    } else if(!reset && frame==state.frame) {
        return;
    }
    state.zoom=zoom;
    state.profile=selected;
    state.usedRoof=roofOptions.enabled;
    state.frame=frame;
    state.shape.centre=centre;
    state.shape.up=read<Vec>(mat+0x20);
    state.shape.forward=read<Vec>(mat+0x10);
    Input input;
    input.profile=selected;
    input.zoom=zoom;
    input.dt=dt; input.returnTimeout=returnTimeout; input.returnSpeed=returnSpeed;
    input.velocity=read<Vec>(car+0x44)*50.f;
    input.forward=state.shape.forward;
    input.viewFront=read<Vec>(cameraAddress+0x984);
    if(zoom && read<uint16_t>(view+0xC)==18) {
        // Mouse deltas belong to the active GTA chase camera. Its final render
        // matrix may already include a scripted blend, shake or another draw.
        const Vec raw=read<Vec>(view+0x190);
        const float norm2=dot(raw,raw);
        if(norm2>.98f && norm2<1.02f) input.viewFront=raw;
    }

    const bool mouseHold=read<uint8_t>(0xB6EC2E) && (std::abs(read<float>(0xB73424))>0 ||
        std::abs(read<float>(0xB73428))>0);
    const bool stick=std::abs(int(read<int16_t>(0xB73458+4)))>8 ||
                     std::abs(int(read<int16_t>(0xB73458+6)))>8;
    input.manualLook=mouseHold || stick;

    const auto type=state.type;
    input.braking=usesRoadBrakes(type) && read<float>(car+0x4A0)>.01f;
    const bool carWheels=hasCarWheels(type);
    if(usesRoadBrakes(type))input.gearChange=playerShift(car,read<unsigned>(0xb7cb84));
    input.grounded=carWheels && read<uint8_t>(car+0x960)>0;
    auto handling=read<uintptr_t>(car+0x384);
    if(handling) input.topSpeed=read<float>(handling+0x2C+0x5C)*50.f;
    input.handbrake=cameraHandbrake(type,(read<uint8_t>(car+0x428)&0x20u)!=0);
    input.nitro=nitroActive(car);
    input.contact=read<uintptr_t>(car+0xDC)!=0 && read<float>(car+0xD8)>0;
    input.hittingWorld=input.contact &&
                       std::abs(dot(read<Vec>(car+0xE0),input.forward))>.25f;
    float totalWeight=0;
    unsigned contacts=0;
    for(unsigned i=0;carWheels && i<4;++i) {
        // The completed sample is kept after ProcessControl resets its working array.
        const float compression=read<float>(car+0x7E4+4*i);
        const float change=std::abs(compression-state.compression[i]);
        state.compression[i]=compression;
        if(!input.grounded || !(compression>=0 && compression<1.f)) continue;
        const auto surface=read<uint8_t>(car+0x724+44*i+0x24);
        if(surface>=179) continue;
        const unsigned roughness=reinterpret_cast<SurfaceRoughness>(0x55E810)(0xB79538,surface);
        const Road road=wheelSurface(surface,roughness);
        totalWeight+=road.amplitude;
        input.road.frequency+=road.amplitude*road.frequency;
        ++contacts;
        if(!reset)
            input.roadPulse=std::max(input.roadPulse,change/(30.f*dt));
    }
    if(totalWeight>0 && contacts) {
        input.road.amplitude=totalWeight/contacts;
        input.road.frequency/=totalWeight;
    }
    if(!reset) state.entryTime=std::min(.55f,state.entryTime+dt);
    state.effect=state.controller.step(input);
}
void trafficMotion(Placement& placement,uintptr_t playerCar,uintptr_t matrix,float dt,unsigned frame,bool liftEye) {
    const Vec eye=placement.eye;
    const Vec carRight=read<Vec>(matrix),forward=state.shape.forward;
    const Vec velocity=trafficRollGain>0 ? read<Vec>(playerCar+0x44)*50.f : Vec{};
    const float speed=length(velocity);
    const float drive=unitRange((speed-.5f)/12.f);
    if(state.trafficFrame!=frame) {
        state.trafficFrame=frame;
        const Vec offset=(state.boxMin+state.boxMax)*.5f;
        const Vec centre=state.shape.centre+carRight*offset.x+forward*offset.y+state.shape.up*offset.z;
        const Vec heading=drive>0 ? velocity*(1/speed) : Vec{};
        const Vec middle=(centre+eye)*.5f;
        std::array<uintptr_t,32> candidates{};
        short count{};
        if(liftEye || drive>0)reinterpret_cast<Nearby>(0x564a20)(middle,14.f+length(eye-middle),false,&count,short(candidates.size()),
                                            candidates.data(),false,true,false,false,false);
        float lift=0,nearest2=36;
        Vec influence{};
        for(int i=0;i<count && i<int(candidates.size());++i) {
            const auto other=candidates[i];
            if(!other || other==playerCar)continue;
            const auto m=read<uintptr_t>(other+0x14);
            if(!m)continue;
            const auto box=reinterpret_cast<uintptr_t(__thiscall*)(uintptr_t)>(0x535300)(other);
            if(!box)continue;
            const Vec x=read<Vec>(m),y=read<Vec>(m+16),up=read<Vec>(m+32),origin=read<Vec>(m+48);
            const Vec lo=read<Vec>(box),hi=read<Vec>(box+12);
            const Vec half=(hi-lo)*.5f,mid=(lo+hi)*.5f;
            if(liftEye) {
                const Vec delta=eye-origin;
                const Vec local{dot(delta,x),dot(delta,y),dot(delta,up)};
                lift=std::max(lift,trafficRoof(local-mid,half,up.z));
            }
            if(drive==0)continue;
            const Vec otherCentre=origin+x*mid.x+y*mid.y+up*mid.z;
            const Vec otherVelocity=read<Vec>(other+0x44)*50.f;
            const Vec relative=otherVelocity-velocity;
            // Sample the interval so a short close pass survives a long GTA frame.
            for(float fraction:{.25f,.75f})
                influence=influence+trafficInfluence(otherCentre-centre-relative*(dt*fraction),
                                                     heading,speed,otherVelocity,nearest2)*.5f;
        }
        if(lift!=state.trafficLift)state.trafficLift+=(lift-state.trafficLift)*(1-std::exp(-41.59f*dt));
        if(drive==0) {
            state.trafficX={};state.trafficY={};state.trafficZ={};
        } else {
            const Vec current{state.trafficX.value,state.trafficY.value,state.trafficZ.value};
            const bool reversing=dot(current,carRight)*dot(influence,carRight)<0;
            const float distanceBlend=unitRange((nearest2-9.f)/27.f);
            const float duration=.18f+.06f*distanceBlend+(reversing ? .09f : 0.f);
            state.trafficX.advance(influence.x,duration,dt);
            state.trafficY.advance(influence.y,duration,dt);
            state.trafficZ.advance(influence.z,duration,dt);
        }
    }
    if(liftEye)placement.eye.z+=state.trafficLift;
    if(drive==0)return;
    const Vec bias{state.trafficX.value,state.trafficY.value,state.trafficZ.value};
    placement.up=placement.up+bias*(.48f*drive*trafficRollGain/std::max(1.f,length(bias)));
}
bool traceGeometry(Vec from, Vec to, ColPoint& hit) {
    uintptr_t entity{};
    // Match GTA's camera sector lists. Dummy entities have no object camera policy.
    constexpr bool buildings=true, vehicles=true, peds=false, objects=true, dummies=false;
    constexpr bool seeThrough=false, checkCameraIgnore=true, shootThrough=false;
    return reinterpret_cast<Trace>(0x56BA00)(from,to,hit,entity,buildings,vehicles,peds,
                                          objects,dummies,seeThrough,checkCameraIgnore,shootThrough);
}
bool hitGeometry(Vec from,Vec to,Vec& point) {
    ColPoint hit{};
    if(!traceGeometry(from,to,hit))return false;
    point=hit.position;
    return true;
}

void writePose(const Pose& pose,const Pose& native) {
    const auto base=cameraAddress+0x974;
    Vec right=cross(pose.front,pose.up);
    if(dot(read<Vec>(base),cross(native.front,native.up))<0) right=right*(-1);
    write(base,right); write(base+16,pose.front); write(base+32,pose.up); write(base+48,pose.position);
}
// Process_FollowCar_SA stores the look-at and the second history point
// before CameraColDetAndReact changes the eye. Their separation is the
// requested distance for this model and zoom, even when the stock eye hit a wall.
ChaseFrame stockChase(uintptr_t view,const Vehicle& vehicle) {
    const Vec focus=read<Vec>(view+0x148);
    const float distance=length(read<Vec>(view+0x1E4)-focus);
    const float maximum=read<float>(view+0xD0);
    if(!(maximum>0 && maximum<=200 &&
         length(focus-vehicle.centre)<std::max(5.f,vehicle.rearExtent+vehicle.roof+2.f))) return {};
    return {focus,(distance>.25f && distance<=maximum+1.f) ? distance : maximum};
}
float releaseCamera(float nativeFov) {
    if(state.vehicle) state={};
    if(exitBlend.valid) exitBlend={};
    return nativeFov;
}
float applyCamera(float nativeFov) {
    const float dt=read<float>(0xB7CB5C)*.02f;
    const auto active=read<uint8_t>(cameraAddress+0x59);
    // The world viewer uses the third CCam even while the player targets a car.
    if(selected==Profile::Native || !gameplay() || !(dt>0 && dt<=.15f) ||
       read<uint8_t>(cameraAddress+0x56) || active>=2 ||
       !read<uint8_t>(cameraAddress+0x2B) || read<unsigned>(cameraAddress+0xB0) ||
       read<uint8_t>(cameraAddress+0x39) || read<uint8_t>(cameraAddress+0x3D) ||
       read<uint8_t>(cameraAddress+0x43) || read<uint8_t>(cameraAddress+0xCB5)) {
        return releaseCamera(nativeFov);
    }
    // Yield when the game branches past all the matrix stores. A call or
    // detour to an extension may still run them and return the normal pose.
    constexpr uintptr_t store=0x52C768, afterStores=0x52C7D7;
    const auto opcode=read<uint8_t>(store);
    if((opcode==0xEB && store+2+read<int8_t>(store+1)==afterStores) ||
       (opcode==0xE9 && store+5+read<int32_t>(store+1)==afterStores))
        return releaseCamera(nativeFov);
    const auto view=cameraAddress+0x174+active*0x238;
    const unsigned mode=read<uint16_t>(view+0xC);
    unsigned zoom=read<unsigned>(cameraAddress+0xB4);
    const auto car=playerVehicle(active,view,mode,zoom);
    const auto mat=car ? read<uintptr_t>(car+0x14) : 0;
    if(!mat && !exitBlend.valid) {
        if(state.vehicle) state={};
        return nativeFov;
    }
    const auto base=cameraAddress+0x974;
    const Pose native{read<Vec>(base+48),read<Vec>(base+16),read<Vec>(base+32)};
    const unsigned frame=read<unsigned>(gameFrame);
    if(!mat) {
        if(state.vehicle) state={};
        const auto ped=reinterpret_cast<FindPed>(0x56E210)(-1);
        const bool playerExit=ped &&
            (mode==4 || mode==18 || mode==16 || mode==22) &&
            (read<uintptr_t>(view+0x21C)==ped || !reinterpret_cast<FindCar>(0x56E0D0)(-1,false));
        if(!playerExit || frame-exitBlend.frame>1 ||
           length(native.position-exitBlend.last.position)>18.f) {
            exitBlend={}; return nativeFov;
        }
        if(exitBlend.frame!=frame) exitBlend.elapsed+=dt;
        exitBlend.frame=frame;
        const float t=unitRange(exitBlend.elapsed/.45f), w=t*t*(3-2*t);
        if(t>=1) { exitBlend={}; return nativeFov; }
        const Vec eye=limitTravel(native.position,native.position+(exitBlend.last.position-native.position)*(1-w),.2f,hitGeometry);
        const Vec front=blendBearing(exitBlend.last.front,native.front,w);
        Placement end{eye,eye,eye+front,exitBlend.last.up*(1-w)+native.up*w};
        writePose(orient(end,eye),native);
        return exitBlend.fov+(nativeFov-exitBlend.fov)*w;
    }
    if(read<unsigned>(view+0x28)!=3) {
        // GTA's discrete look commands include the combined rear view.
        return releaseCamera(nativeFov);
    }
    const bool repeated=exitBlend.valid && exitBlend.frame==frame &&
        length(native.position-exitBlend.last.position)<.0001f &&
        dot(native.front,exitBlend.last.front)>.999999f;
    if(!repeated && !read<uint8_t>(cameraAddress+0x58)) {
        const Vec offset=native.position-read<Vec>(view+0x19C);
        if(dot(offset,offset)>16.f || dot(native.front,read<Vec>(view+0x190))<.85f) {
            return releaseCamera(nativeFov);
        }
    }
    const bool roof=roofOptions.enabled;
    if(roof && zoom==2) {
        const bool cycling=state.vehicle==car && state.usedRoof && state.profile==selected;
        zoom=cycling && state.zoom==1 ? 3u : 1u;
        write(cameraAddress+0xB4,zoom);
    }
    if(repeated && state.vehicle==car && state.zoom==zoom && state.usedRoof==roof &&
       state.profile==selected) return exitBlend.fov;
    updateInput(car,mat,view,frame,zoom,dt);
    const Response& effect=state.effect;
    if((zoom && effect.lag==0) || (!zoom && effect.targetHeight==0)) return nativeFov;
    const ChaseFrame chase=(mode==18 && zoom && !roof) ? stockChase(view,state.shape) : ChaseFrame{};
    Placement desired=place(native,state.shape,effect,zoom==0,roofOptions,chase);
    if(!std::isfinite(dot(desired.anchor,desired.anchor)) || !std::isfinite(dot(desired.eye,desired.eye)) ||
       !std::isfinite(dot(desired.look,desired.look)) || !std::isfinite(dot(native.position,native.position)))
        return nativeFov;
    const float t=state.entryTime/.55f;
    const float blend=t*t*(3-2*t);
    Pose start=native;
    float startFov=nativeFov;
    if(state.switchView && blend<1) {
        start=state.previousView;
        start.position=start.position+(state.shape.centre-state.previousCentre);
        startFov=state.previousFov;
    }
    const float fov=startFov+blend*(std::clamp((drawFov(selected,mode,zoom,nativeFov)+effect.nitroFov)*fovFactor,35.f,125.f)-startFov);
    if(blend==0 && !zoom) return nativeFov;
    const float reach=std::max(.25f,length(desired.look-desired.eye));
    const Vec desiredFront=(desired.look-desired.eye)*(1.f/reach);
    if(zoom) {
        const Vec from=start.position-desired.anchor, to=desired.eye-desired.anchor;
        const float a=length(from), b=length(to);
        if(a>.01f && b>.01f)
            desired.eye=desired.anchor+blendBearing(from*(1/a),to*(1/b),blend)*(a+(b-a)*blend);
    } else desired.eye=start.position+(desired.eye-start.position)*blend;
    desired.look=desired.eye+blendBearing(start.front,desiredFront,blend)*reach;
    desired.up=start.up+(desired.up-start.up)*blend;
    constexpr uintptr_t ignoreEntity=0xB7CD68;
    const auto previous=read<uintptr_t>(ignoreEntity);
    write(ignoreEntity,car);
    const auto rwCam=read<uintptr_t>(0xC1703C);
    const float nearZ=rwCam ? std::clamp(read<float>(rwCam+0x80),.10f,1.f) : .3f;
    const float halfW=rwCam ? std::clamp(read<float>(rwCam+0x68),.1f,3.f) : 1.f;
    const float halfH=rwCam ? std::clamp(read<float>(rwCam+0x6c),.1f,3.f) : .75f;
    Pose pose;
    if(usesRoadBrakes(state.type))
        trafficMotion(desired,car,mat,dt,frame,zoom!=0);
    if(zoom) {
        const ChaseBody body{state.shape.centre,read<Vec>(mat),state.shape.forward,state.shape.up,
                             state.boxMin,state.boxMax,state.hasBox};
        auto cast=[](Vec from,Vec to,ChaseHit& hit) {
            ColPoint result{};
            if(!traceGeometry(from,to,result)) return false;
            hit={result.position,result.normal};
            return true;
        };
        pose=resolveChase(desired,body,{nearZ,halfW,halfH},state.travel,dt,cast);
    } else {
        state.travel={};
        pose=orient(desired,limitTravel(desired.anchor,desired.eye,.12f,hitGeometry));
    }
    write(ignoreEntity,previous);
    writePose(pose,native);
    exitBlend={pose,fov,0,frame,true};
    return fov;
}
// Prepare the FOV argument before the game's dispatch. Other camera mods
// can own the following call regardless of ASI load order.
extern "C" float __cdecl whooshPrepareFov(float value) { return applyCamera(value); }
#if defined(_MSC_VER)
__declspec(naked) void prepareCamera() {
    __asm {
        push dword ptr [esp]
        pushfd
        pushad
        push dword ptr [esp+84h]
        call whooshPrepareFov
        add esp,4
        fstp dword ptr [esp+28h]
        popad
        popfd
        mov edx,[esp+4]
        ret
    }
}
#else
__attribute__((naked)) void prepareCamera() {
    __asm__("pushl (%esp)\n pushfl\n pushal\n pushl 0x84(%esp)\n"
            "call _whooshPrepareFov\n addl $4,%esp\n fstps 0x28(%esp)\n"
            "popal\n popfl\n movl 4(%esp),%edx\n ret");
}
#endif

// The game HUD and its deferred text use RenderWare screen-space vertices.
// Transform only those two draws. Keep UVs, depth, color and caller storage intact.
using Vertex=HudVertex;
using Line=int(__cdecl*)(Vertex*,int,int,int);
using Triangle=int(__cdecl*)(Vertex*,int,int,int,int);
using Prim=int(__cdecl*)(int,Vertex*,int);
using Indexed=int(__cdecl*)(int,Vertex*,int,uint16_t*,int);
struct Dispatch { Line line; Triangle triangle; Prim primitive; Indexed indexed; };
static_assert(sizeof(Dispatch)==16);
Dispatch original{};
float screenX{},screenY{},hudScale{1};
bool inScope{}, forwarding{};
std::vector<Vertex> largeBatch;

template<class Draw> int submit(Vertex* input,int count,Draw draw) {
    if(forwarding || !input || count<=0 || count>65536) return draw(input);
    std::array<Vertex,96> local;
    Vertex* copy=local.data();
    if(static_cast<size_t>(count)>local.size()) {
        try { largeBatch.resize(count); }
        catch(...) { return draw(input); }
        copy=largeBatch.data();
    }
    scaleHudVertices(input,copy,count,screenX,screenY,hudScale);
    struct Guard { Guard(){forwarding=true;} ~Guard(){forwarding=false;} } guard;
    return draw(copy);
}
int __cdecl line(Vertex* v,int n,int a,int b) {
    return submit(v,n,[&](Vertex* q){return original.line(q,n,a,b);});
}
int __cdecl triangle(Vertex* v,int n,int a,int b,int c) {
    return submit(v,n,[&](Vertex* q){return original.triangle(q,n,a,b,c);});
}
int __cdecl primitive(int type,Vertex* v,int n) {
    return submit(v,n,[&](Vertex* q){return original.primitive(type,q,n);});
}
int __cdecl indexed(int type,Vertex* v,int n,uint16_t* indices,int size) {
    return submit(v,n,[&](Vertex* q){return original.indexed(type,q,n,indices,size);});
}
constexpr Dispatch scaled{line,triangle,primitive,indexed};
struct HudScope {
    uintptr_t slots{};
    HudScope() {
        if(!enableHudShake || inScope || selected!=Profile::Carbon || !state.vehicle ||
           state.frame!=read<unsigned>(gameFrame) || state.effect.hudScale<=1.00001f ||
           !gameplay()) return;
        auto rw=read<uintptr_t>(0xC97B24), camera=read<uintptr_t>(0xC1703C);
        auto raster=camera ? read<uintptr_t>(camera+0x60) : 0;
        if(!rw || !raster) return;
        const int w=read<int>(raster+12),h=read<int>(raster+16);
        if(w<=0 || h<=0) return;
        original=read<Dispatch>(rw+0x28);
        if(!original.line || !original.triangle || !original.primitive || !original.indexed) return;
        screenX=w*.5f; screenY=h*.5f;
        hudScale=state.effect.hudScale;
        slots=rw+0x28;
        inScope=true;
        write(slots,scaled);
    }
    ~HudScope() {
        if(slots) {
            write(slots,original);
            inScope=false;
        }
    }
};
void __cdecl hud() { HudScope scope; nextHud(); }
void __cdecl afterFade() { HudScope scope; nextAfter(); }
void __cdecl fonts() { HudScope scope; nextFonts(); }

template<class Fn> bool replaceBranch(uintptr_t addr,uint8_t opcode,Fn& previous,Fn to) {
    if(read<uint8_t>(addr)!=opcode) return false;
    auto target=addr+5+read<int32_t>(addr+1);
    if(target==reinterpret_cast<uintptr_t>(to)) return true;
    // An ASI loaded earlier may already be handling this same call site.
    // Chain its code if it retained the call/jump and the surrounding layout.
    if(!executableTarget(target)) return false;
    auto operand=reinterpret_cast<void*>(addr+1);
    DWORD protect;
    if(!VirtualProtect(operand,4,PAGE_EXECUTE_READWRITE,&protect)) return false;
    const uint32_t relative=reinterpret_cast<uintptr_t>(to)-(addr+5);
    previous=reinterpret_cast<Fn>(target);
    write(addr+1,relative);
    FlushInstructionCache(GetCurrentProcess(),operand,4);
    DWORD unused;
    VirtualProtect(operand,4,protect,&unused);
    return true;
}
}

void select(Profile p,float factor,VehicleOptions options,float timeout,float speed,bool hudShake, RoofOptions roof,float rollGain) {
    trafficRollGain=rollGain;
    roofOptions=roof;
    enableHudShake=hudShake;
    returnTimeout=timeout; returnSpeed=speed;
    if(state.vehicle && !options.allows(state.type)) { state={}; exitBlend={}; }
    vehicles=options;
    fovFactor=factor;
    if(p==Profile::Native) { state={}; exitBlend={}; }
    selected=p;
}
bool active() {return state.vehicle && state.frame==read<unsigned>(gameFrame);}
void installGame() {
    constexpr uintptr_t argument=0x52C971;
    const uint8_t original[]={0x8b,0x54,0x24,0x58,0x52};
    if(!std::memcmp(reinterpret_cast<const void*>(argument),original,sizeof(original))) {
        DWORD old;
        auto* code=reinterpret_cast<void*>(argument);
        if(VirtualProtect(code,sizeof(original),PAGE_EXECUTE_READWRITE,&old)) {
            write(argument+1,uint32_t(reinterpret_cast<uintptr_t>(&prepareCamera)-argument-5));
            write(argument,uint8_t(0xe8));
            FlushInstructionCache(GetCurrentProcess(),code,sizeof(original));
            DWORD unused;
            VirtualProtect(code,sizeof(original),old,&unused);
        }
    }
    replaceBranch(0x53EB12,0xE8,nextHud,hud);
    replaceBranch(0x53EBA2,0xE8,nextAfter,afterFade);
    replaceBranch(0x53EBB1,0xE8,nextFonts,fonts);
}
extern "C" __declspec(dllexport) float __cdecl WhooshGetHudScale() {
    return enableHudShake && selected==Profile::Carbon && active() && gameplay()
        ? state.effect.hudScale : 1.f;
}
}
