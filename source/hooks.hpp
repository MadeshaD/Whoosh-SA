#pragma once
#include <windows.h>
#include <cstdint>

namespace whoosh {
inline bool executableTarget(uintptr_t target) {
    MEMORY_BASIC_INFORMATION info{};
    return VirtualQuery(reinterpret_cast<const void*>(target),&info,sizeof(info)) &&
           info.State==MEM_COMMIT && !(info.Protect&PAGE_GUARD) &&
           (info.Protect&(PAGE_EXECUTE|PAGE_EXECUTE_READ|PAGE_EXECUTE_READWRITE|PAGE_EXECUTE_WRITECOPY));
}
}
