#pragma once
#include "body_motion.hpp"
#include "game.hpp"
#include <memory>
#include <new>

namespace whoosh::visuals::body {
struct VehicleMotion {
    uintptr_t vehicle{},clump{};
    DWORD tick{};
    unsigned model{};
    BodyMotion motion{};
    BodyRoadNoise roadNoise{};
    unsigned previousGear{};
    float weight{},frontAxle{},halfWidth{},rearRadius{};
    Vec angles{};
    std::array<float,2> rearSlope{};
};
inline bool enabled{};
inline float hopGain=2.f;
extern std::array<std::array<VehicleMotion,4>,64> history;
inline const VehicleMotion* sample(uintptr_t car,uintptr_t clump,uintptr_t matrix,float distance2) {
    const DWORD now=read<DWORD>(0xB7CB84);
    const auto model=read<uint16_t>(car+0x22);
    auto& bucket=history[((car>>4)^(car>>10))%history.size()];
    auto* entry=&bucket.front();
    for(auto& slot:bucket) {
        if(slot.vehicle==car){entry=&slot;break;}
        if(!slot.vehicle || now-slot.tick>now-entry->tick)entry=&slot;
    }
    const auto elapsed=now-entry->tick;
    const bool same=entry->vehicle==car && entry->clump==clump && entry->model==model;
    if(same && !elapsed)return entry;
    const unsigned gear=read<uint8_t>(car+0x4b4);
    const auto velocity=read<Vec>(car+0x44)*50.f;
    if(!std::isfinite(dot(velocity,velocity)))return nullptr;
    const bool player=read<uint8_t>(car+0x1dd)!=0;
    const int playerChange=player ? playerShift(car,now) : 0;
    if(!same || elapsed>200) {
        const auto box=reinterpret_cast<uintptr_t(__thiscall*)(uintptr_t)>(0x535300)(car);
        if(!box)return {};
        *entry={};
        entry->vehicle=car;entry->clump=clump;entry->model=model;
        const Vec hi=read<Vec>(box+12),size=hi-read<Vec>(box);
        entry->weight=BodyMotion::heavy(read<float>(car+0x8c),size);
        entry->halfWidth=std::max(.4f,size.x*.5f);
        const auto info=model<20000 ? read<uintptr_t>(0xA9B0C8+4*model) : 0;
        if(info)entry->rearRadius=.5f*read<float>(info+0x44);
        entry->motion.previousVelocity=velocity;
        entry->previousGear=gear;
        const auto frontWheel=read<uintptr_t>(car+0x650);
        entry->frontAxle=frontWheel && read<uintptr_t>(frontWheel+4)==read<uintptr_t>(clump+4)
            ? std::max(0.f,read<Vec>(frontWheel+64).y) : std::max(0.f,hi.y)*.65f;
    } else {
        const Vec forward=read<Vec>(matrix+16);
        RearWheelHop hop{};
        float revs=0,power=0,burnoutSlip=0;
        Vec roadPose{};
        int wheelSide=1;
        if(distance2<30*30) {
            const float roadSpeed=std::abs(dot(velocity,forward));
            const float spin=unitRange(read<float>(car+0x4bc));
            const float gas=unitRange(read<float>(car+0x49c));
            const bool burnout=read<uint8_t>(car+0x86a)!=0;
            const auto flags=read<uint8_t>(car+0x428);
            const bool handThrottle=(flags&0x20) && gas>.1f;
            // DrawPerformanceCar supplies engine vibration only before first gear or while staging.
            const bool staging=burnout || (roadSpeed<.5f && gas>.1f &&
                (handThrottle || read<float>(car+0x4a0)>.1f));
            const float speed=(staging || handThrottle || (player && gear)) ? length(velocity) : 0.f;
            const float burnoutScale=(staging || handThrottle) ? gas*unitRange(1-speed/2.24f) : 0;
            const bool wheelHop=hopGain>0 && entry->weight<1;
            const float tolerance=player ? (!gear ? 71.f : .5f+unitRange((speed-10.f)/61.f)) : 1.f;
            unsigned contacts=0;
            bool rough=false;
            for(unsigned i=0;i<4;++i) {
                const float compression=read<float>(car+0x7e4+4*i);
                if(!(compression>=0 && compression<1))continue;
                contacts|=1u<<i;
                rough=rough || (roadSpeed>0 && BodyRoadNoise::roughSurface(read<uint8_t>(car+0x724+44*i+0x24)));
                const bool rear=(i&1)!=0;
                if(!burnoutScale && !(rear && wheelHop))continue;
                const int state=read<int>(car+0x968+4*i);
                if(state==1 && spin>burnoutSlip){burnoutSlip=spin;wheelSide=i<2 ? -1 : 1;}
                if(!rear)continue;
                float strength=0;
                // Stock rolling and sideways-skidding wheels turn at road speed.
                // Fixed wheels stop rotating; spinning wheels have a GTA angular speed.
                if((state==3 && wheelHop) || (state==1 && entry->rearRadius>0 && std::isfinite(entry->rearRadius))) {
                    const Vec offset=read<Vec>(car+0x724+44*i)-read<Vec>(matrix+48);
                    Vec pointSpeed;
                    // CPhysical::GetSpeed, as called by CAutomobile::PreRender.
                    using GetSpeed=Vec*(__thiscall*)(uintptr_t,Vec*,Vec);
                    reinterpret_cast<GetSpeed>(0x542ce0)(car,&pointSpeed,offset);
                    const float contact=50.f*dot(pointSpeed,forward);
                    const float tread=state==3 ? 0 : -read<float>(car+0x848+4*i)*50.f*entry->rearRadius;
                    strength=RearWheelHop::strength(tread,contact,tolerance);
                    if(state==1 && strength>burnoutSlip){burnoutSlip=strength;wheelSide=i<2 ? -1 : 1;}
                }
                hop.sample(i==1,(contacts&2)!=0,strength);
            }
            roadPose=entry->roadNoise.step(contacts,rough,roadSpeed,elapsed*.001f,
                                          entry->weight,std::max(.5f,entry->frontAxle),entry->halfWidth);
            // GTA may keep the driven wheels locked with the handbrake held.
            if(handThrottle && contacts && (flags&0x10))burnoutSlip=1.f;
            burnoutSlip*=burnoutScale;
            if((!gear || staging) && (flags&0x10)) {
                revs=std::max(spin,unitRange(std::abs(read<float>(car+0x964))));
                power=gas;
            }
        } else entry->roadNoise={};
        int change=playerChange;
        if(!player && gear && entry->previousGear && gear!=entry->previousGear)
            change=gear>entry->previousGear ? int(gear) : -int(gear);
        entry->previousGear=gear;
        const float clock=float(now%60000)*.001f;
        const float agility=1-entry->weight;
        for(unsigned side=0;side<2;++side)
            entry->rearSlope[side]=hop.tireSlope(side,clock,hopGain*agility*agility);
        entry->angles=entry->motion.step(velocity,read<Vec>(matrix),forward,elapsed*.001f,
                                         entry->weight,revs,hop,clock,change,distance2<30*30,power,burnoutSlip,wheelSide,hopGain);
        entry->angles.z*=entry->frontAxle;
        entry->angles=entry->angles+roadPose;
    }
    entry->tick=now;
    return entry;
}
// RenderWare modelling matrix, including the flag/padding words between axes.
struct alignas(16) Transform {
    Vec x; uint32_t flags;
    Vec y; uint32_t padY;
    Vec z; uint32_t padZ;
    Vec pos; uint32_t padPos;
    Vec vector(Vec v) const {return x*v.x+y*v.y+z*v.z;}
    Vec local(Vec v) const {return {dot(v,x),dot(v,y),dot(v,z)};}
};
static_assert(sizeof(Transform)==64);
struct SavedFrame {
    uintptr_t frame;
    Transform original;
    void set(const Transform& value) const {
        std::memcpy(reinterpret_cast<void*>(frame+16),&value,sizeof(value));
        reinterpret_cast<void(__cdecl*)(uintptr_t)>(0x7f0910)(frame);
    }
};
// Keep only vehicle frames alive through the scene's attachment/effects pass.
struct ScenePose {
    uintptr_t owner{};
    int reference{};
    uintptr_t clump{};
    struct Frame {
        SavedFrame saved;
        unsigned node;
        Transform applied;
    };
    std::array<Frame,7> frames;
    unsigned count{};

    void restore() const {
        const auto pool=read<uintptr_t>(0xb74494);
        if(!pool || (unsigned(reference)>>8)>=read<unsigned>(pool+8) ||
           reinterpret_cast<uintptr_t(__cdecl*)(int)>(0x54fff0)(reference)!=owner || read<uintptr_t>(owner+0x18)!=clump)return;
        for(unsigned i=count;i--;) {
            const auto& f=frames[i];
            const auto live=f.node ? read<uintptr_t>(owner+0x648+4*f.node) : read<uintptr_t>(clump+4);
            if(live==f.saved.frame && !std::memcmp(reinterpret_cast<void*>(live+16),&f.applied,64))
                f.saved.set(f.saved.original);
        }
    }
};
extern std::array<ScenePose,256> scenePoses;
extern std::array<unsigned,scenePoses.size()> activeSlots;
extern unsigned activeCount;
extern bool sceneActive;
inline ScenePose* sceneSlot(uintptr_t car) {
    unsigned index=((car>>4)^(car>>10))%scenePoses.size();
    for(unsigned i=0;i<scenePoses.size();++i) {
        auto& slot=scenePoses[index];
        if(!slot.owner || slot.owner==car)return &slot;
        index=(index+1)%scenePoses.size();
    }
    return nullptr;
}
inline void finishScene() {
    sceneActive=false;
    while(activeCount) {
        auto& slot=scenePoses[activeSlots[--activeCount]];
        slot.restore();
        slot.owner=0;
    }
}
inline Transform localRotation(Vec angles) {
    const float sr=std::sin(angles.x),cr=std::cos(angles.x);
    const float sp=std::sin(angles.y),cp=std::cos(angles.y);
    return Transform{{cr,0,-sr},0,{sr*sp,cp,cr*sp},0,{sr*cp,-sp,cr*cp},0,{0,0,angles.z},0};
}
inline const VehicleMotion* renderMotion(uintptr_t car,uintptr_t clump,uintptr_t matrix) {
    const Vec delta=read<Vec>(matrix+48)-read<Vec>(0xb6f028+0x974+48);
    const float distance2=dot(delta,delta);
    if(!(distance2<80*80))return {};
    return sample(car,clump,matrix,distance2);
}
inline Vec lampOffset(uintptr_t car,Vec offset) {
    if(!gameplay() || read<unsigned>(car+0x594)>2)return offset;
    const auto matrix=read<uintptr_t>(car+0x14),clump=read<uintptr_t>(car+0x18);
    if(!matrix || !clump)return offset;
    const auto motion=renderMotion(car,clump,matrix);
    if(!motion)return offset;
    const Vec angles=motion->angles;
    if(std::abs(angles.x)+std::abs(angles.y)+std::abs(angles.z)<=1.e-6f)return offset;
    const Transform rotation=localRotation(angles);
    return rotation.vector(offset)+rotation.pos;
}
inline void __cdecl render(uintptr_t car) {
    const auto draw=reinterpret_cast<void(__cdecl*)(uintptr_t)>(0x553260);
    if(!enabled || (read<uint8_t>(car+0x36)&7)!=2 || read<unsigned>(car+0x594)>2 || !gameplay()) {
        draw(car);return;
    }
    auto pending=sceneActive ? sceneSlot(car) : nullptr;
    if(pending && pending->owner) {
        pending->restore();
        pending->count=0;
    }
    const auto matrix=read<uintptr_t>(car+0x14),clump=read<uintptr_t>(car+0x18);
    if(!matrix || !clump || !read<uintptr_t>(clump+4)){draw(car);return;}
    const auto motion=renderMotion(car,clump,matrix);
    if(!motion){draw(car);return;}
    const Vec angles=motion->angles;
    if(!(std::abs(angles.x)+std::abs(angles.y)+std::abs(angles.z)>1.e-6f) && !motion->rearSlope[0] && !motion->rearSlope[1]){draw(car);return;}
    const auto root=read<uintptr_t>(clump+4);
    std::array<SavedFrame,16> saved; // one vehicle, six wheels, driver and eight passengers
    unsigned count=0;
    auto save=[&](uintptr_t frame)->SavedFrame& {
        auto& item=saved[count++];
        item={frame,read<Transform>(frame+16)};
        return item;
    };
    auto& vehicle=save(root);
    const auto& original=vehicle.original;
    const Transform rotation=localRotation(angles);
    Transform pose=original;
    pose.x=original.vector(rotation.x);
    pose.y=original.vector(rotation.y);
    pose.z=original.vector(rotation.z);
    pose.pos=original.pos+original.vector(rotation.pos);
    pose.flags &= ~0x20000u;
    vehicle.set(pose);
    std::array<unsigned,7> nodes{};
    // Stock wheel frames are children of the vehicle root. Cancel the root
    // rotation on these frames while retaining wheel steering and suspension.
    for(unsigned n=2;n<=7;++n) {
        const auto frame=read<uintptr_t>(car+0x648+4*n);
        if(!frame || read<uintptr_t>(frame+4)!=root)continue;
        bool duplicate=false;
        for(unsigned j=1;j<count;++j)duplicate|=saved[j].frame==frame;
        if(duplicate)continue;
        nodes[count]=n;
        auto& wheel=save(frame);
        auto local=wheel.original;
        local.x=rotation.local(local.x);local.y=rotation.local(local.y);
        local.z=rotation.local(local.z);
        // UpdateTires displaces each grounded rear tire along vehicle up
        // before UpdateRenderMatrix compensates it for the chassis rotation.
        if(n==4 || n==7)
            local.pos.z+=motion->rearSlope[n==7 ? 0 : 1]*std::max(0.f,motion->frontAxle-local.pos.y);
        local.pos=rotation.local(local.pos-rotation.pos);
        local.flags &= ~0x20000u;
        wheel.set(local);
    }
    const unsigned vehicleFrames=count;
    struct Palette {
        std::unique_ptr<Transform[]> large;
        Transform** slot{};
        Transform* original{};
    };
    static Transform small[9][48]{};
    static bool borrowed[9]{};
    Palette palettes[9];
    auto turn=[&](Vec axis){return pose.vector(original.local(axis));};
    const Transform turnWorld{turn({1,0,0}),0,turn({0,1,0}),0,turn({0,0,1}),0,{},0};
    auto moveWithBody=[&](Transform matrix) {
        matrix.x=turnWorld.vector(matrix.x);
        matrix.y=turnWorld.vector(matrix.y);
        matrix.z=turnWorld.vector(matrix.z);
        matrix.pos=pose.pos+turnWorld.vector(matrix.pos-original.pos);
        matrix.flags &= ~0x20000u;
        return matrix;
    };
    for(unsigned n=0;n<9;++n) {
        const auto ped=read<uintptr_t>(car+0x460+4*n);
        const auto skin=ped ? read<uintptr_t>(ped+0x18) : 0;
        const auto frame=skin ? read<uintptr_t>(skin+4) : 0;
        if(!frame || read<uintptr_t>(frame+4))continue;
        auto hierarchy=reinterpret_cast<uintptr_t(__cdecl*)(uintptr_t)>(0x734a40)(skin);
        // A world-space HAnim palette already contains the final animated
        // bones, including modifications made by other renderers this frame.
        if(hierarchy && !(read<unsigned>(hierarchy)&0x4000)) {
            auto& palette=palettes[n];
            auto slot=reinterpret_cast<Transform**>(hierarchy+8);
            const int bones=read<int>(hierarchy+4);
            if(*slot && bones>0 && bones<=4096) {
                Transform* scratch=small[n];
                if(bones<=48 && !borrowed[n])borrowed[n]=true;
                else {
                    palette.large.reset(new(std::nothrow) Transform[bones]);
                    scratch=palette.large.get();
                    if(!scratch)continue;
                }
                for(int i=0;i<bones;++i)scratch[i]=moveWithBody((*slot)[i]);
                palette.original=*slot;
                palette.slot=slot;
                *slot=scratch;
            }
        }
        auto& seat=save(frame);
        seat.set(moveWithBody(seat.original));
    }
    draw(car);
    for(unsigned n=9;n--;) {
        auto& palette=palettes[n];
        if(!palette.slot)continue;
        const auto temporary=palette.large ? palette.large.get() : small[n];
        if(*palette.slot==temporary)*palette.slot=palette.original;
        if(!palette.large)borrowed[n]=false;
    }
    // Nested vehicle draws may have claimed an empty slot during draw(car).
    if(pending && pending->owner && pending->owner!=car)pending=sceneSlot(car);
    const unsigned keep=pending ? vehicleFrames : 0;
    while(count>keep) {
        auto& item=saved[--count];
        item.set(item.original);
    }
    if(keep) {
        if(!pending->owner)activeSlots[activeCount++]=unsigned(pending-scenePoses.data());
        pending->owner=car;
        pending->reference=reinterpret_cast<int(__cdecl*)(uintptr_t)>(0x54ffc0)(car);
        pending->clump=clump;
        pending->count=keep;
        for(unsigned i=0;i<keep;++i)
            pending->frames[i]={saved[i],nodes[i],read<Transform>(saved[i].frame+16)};
    }
}
}
