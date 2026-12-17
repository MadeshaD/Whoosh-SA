#pragma once
#include <cstdio>
namespace whoosh::visuals {
struct Options {
    int blur=2;
    int flameRGB=-1;
    bool exhaustSmoke=true, bodyMotion=true, wantedFlash=true;
    bool exhaust=true, wind=true, lights=true, flares=true;
    float strength=.55f, windStart=120.f/3.6f, windOpacity=1, wheelHopGain=2, lampOpacity=1;
};
void configure(Options value);
bool initialize(const wchar_t* path);
unsigned install(bool hud);
void newFrame();
void beforeHud();
void finishScene();
void report(FILE* file);
void driving(bool active);
}
