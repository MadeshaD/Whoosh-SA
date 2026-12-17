#pragma once
#include <windows.h>
#include <cstdint>
#include <cstring>

namespace whoosh {
// All sources are on GTA's main thread. A frame can reach more than one.
void serviceFrame(const char* source);

namespace hooks {
inline bool mapped(uintptr_t address,size_t size,bool code=false) {
    MEMORY_BASIC_INFORMATION m{};
    if(!VirtualQuery(reinterpret_cast<const void*>(address),&m,sizeof(m)) ||
       m.State!=MEM_COMMIT || (m.Protect&(PAGE_NOACCESS|PAGE_GUARD)))return false;
    if(code && !(m.Protect&(PAGE_EXECUTE|PAGE_EXECUTE_READ|PAGE_EXECUTE_READWRITE|PAGE_EXECUTE_WRITECOPY)))return false;
    return size<=m.RegionSize && address-uintptr_t(m.BaseAddress)<=m.RegionSize-size;
}
inline uintptr_t destination(uintptr_t site) {
    auto p=reinterpret_cast<const uint8_t*>(site);
    if(!mapped(site,5,true) || *p!=0xe8)return 0;
    uint32_t offset;
    std::memcpy(&offset,p+1,4);
    uintptr_t target=site+5+offset;
    return mapped(target,1,true) ? target : 0;
}
inline bool replace(uintptr_t at,const void* before,const void* after,size_t size) {
    auto p=reinterpret_cast<void*>(at);
    DWORD old;
    if(std::memcmp(p,before,size)!=0 || !VirtualProtect(p,size,PAGE_EXECUTE_READWRITE,&old))return false;
    const bool match=std::memcmp(p,before,size)==0;
    if(match) {
        std::memcpy(p,after,size);
        FlushInstructionCache(GetCurrentProcess(),p,size);
    }
    VirtualProtect(p,size,old,&old);
    return match;
}
struct Call {
    uintptr_t site,from,to;
    bool write(bool undo=false) const {
        const uint32_t a=from-site-5,b=to-site-5;
        if(*reinterpret_cast<const uint8_t*>(site)!=0xe8)return false;
        return replace(site+1,undo?&b:&a,undo?&a:&b,4);
    }
};
// Suppression of a native effect requires every call in its group.
template<size_t N> bool group(const Call (&calls)[N]) {
    for(const auto& c:calls)if(!c.from || destination(c.site)!=c.from)return false;
    for(size_t i=0;i<N;++i)if(!calls[i].write()) {
        while(i)calls[--i].write(true);
        return false;
    }
    return true;
}
template<class Fn> bool chain(uintptr_t site, Fn& previous,Fn handler) {
    const auto target=destination(site),to=reinterpret_cast<uintptr_t>(handler);
    if(!target || target==to)return false;
    previous=reinterpret_cast<Fn>(target);
    return Call{site,target,to}.write();
}
}
}
