#pragma once
namespace whoosh {
struct GearSample { unsigned physical{},audio{},engine{}; };
inline int gearChange(GearSample previous,GearSample current,int engineEvent,bool observingEngine) {
    if(!previous.physical || !current.physical)return 0;
    if(engineEvent)return engineEvent;
    if(current.physical<previous.physical)return -int(current.physical);
    if(!observingEngine && previous.engine==3 && current.engine==3 &&
       current.audio>previous.audio && current.audio<=5)return int(current.audio);
    return 0;
}
}
