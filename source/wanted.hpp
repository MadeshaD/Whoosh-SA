#pragma once
#include "detector.hpp"

namespace whoosh::visuals {
struct WantedLook {float pulse{}, palette{}, radial{};};
struct WantedTransition {
    uintptr_t owner{};
    int previous=-1;
    uint32_t lastGame{},startGame{},startReal{};
    bool running{};
    WantedLook step(uintptr_t player,int stars,uint32_t game,uint32_t real) {
        if(owner!=player || game<lastGame || !player || stars<0 || stars>6) {
            *this={};
            if(!player || stars<0 || stars>6)return {};
        }
        owner=player;
        lastGame=game;
        if(previous>=0 && stars>previous) {
            running=true;
            startGame=game;startReal=real;
        }
        previous=stars;
        if(!stars || game-startGame>=10000)running=false;
        if(!running)return {};
        auto curve=[](float t,float a,float b,float c){
            t=unitRange(t);
            const float u=1-t;
            return u*(u*u*a+3*t*u*b+3*t*t*c);
        };
        return {4*curve(float(real-startReal)/600,.4736842f,1.947368f,-.1578947f),
                curve(float(game-startGame)/5000,.9827586f,.9827586f,.5862069f),
                curve(float(game-startGame)/10000,1.f,1.078947f,.631579f)};
    }
};
}
