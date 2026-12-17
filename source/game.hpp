#pragma once
#include "detector.hpp"
#include "gear.hpp"
#include <cstring>

namespace whoosh {
template<class T> T read(uintptr_t p) {
    T v;
    std::memcpy(&v,reinterpret_cast<const void*>(p),sizeof(v));
    return v;
}
struct EngineShift { uintptr_t car{}; unsigned frame{}; int gear{}; };
inline EngineShift engineShift{};
inline bool observingEngine{};
inline int playerShift(uintptr_t car,unsigned now) {
    static uintptr_t vehicle{};
    static unsigned tick{};
    static GearSample previous{};
    static int event{};
    if(car==vehicle && now==tick)return event;
    const GearSample current{read<uint8_t>(car+0x4b4),read<uint8_t>(car+0x1e2),read<uint8_t>(car+0x1e1)};
    const bool fresh=car==vehicle && now-tick<=200;
    const bool ready=engineShift.car==car && read<unsigned>(0xb7cb4c)-engineShift.frame<=1;
    event=gearChange(fresh ? previous : GearSample{},current,ready ? engineShift.gear : 0,observingEngine);
    engineShift={};
    vehicle=car;
    previous=current;
    tick=now;
    return event;
}
using Nearby=void(__cdecl*)(const Vec&,float,bool,short*,short,uintptr_t*,bool,bool,bool,bool,bool);
struct ColPoint { Vec position; float pad; Vec normal; uint8_t rest[16]; };
static_assert(sizeof(ColPoint)==44);
using Trace=bool(__cdecl*)(const Vec&,const Vec&,ColPoint&,uintptr_t&,
                          bool,bool,bool,bool,bool,bool,bool,bool);
// Enabled only when the installed bike extension owns the exhaust dispatch.
inline bool bikeNitroLayout{};
inline bool nitroVehicle(uintptr_t car) {
    return car && (read<unsigned>(car+0x590)==0 ||
                   (bikeNitroLayout && read<unsigned>(car+0x594)==9));
}
inline bool nitroCycle(uintptr_t car) {
    return nitroVehicle(car) && (read<unsigned>(car+0x38c)&0x80000u) &&
           read<float>(car+0x8a4)<0;
}
inline bool nitroActive(uintptr_t car) {
    return nitroCycle(car) && read<float>(car+0x49c)>0.f &&
           (read<uint8_t>(car+0x428)&0x10) && !(read<uint8_t>(car+0x42b)&0x40);
}
// GTA keeps feeding the exhaust at half power during the active charge on lift-off.
inline float activeNitroPower(uintptr_t car) {
    if(!(read<uint8_t>(car+0x428)&0x10) || (read<uint8_t>(car+0x42b)&0x40))return 0;
    const float gas=read<float>(car+0x49c);
    return gas>0 ? .5f+.5f*std::min(gas,1.f) : .5f;
}
inline float nitroPower(uintptr_t car) {
    return nitroCycle(car) ? activeNitroPower(car) : 0.f;
}
inline bool gameplay() {
    return !read<uint8_t>(0xBA67A4) && !read<uint8_t>(0xB7CB48) &&
           !read<uint8_t>(0xB7CB49) && !read<uint8_t>(0xB5F851);
}
}
