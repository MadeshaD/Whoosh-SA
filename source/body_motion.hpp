#pragma once
#include "detector.hpp"

namespace whoosh {
// Completed wheel compression in GTA order: front left, rear left, front right, rear right.
struct BodyRoadNoise {
    float phase{};
    static bool roughSurface(unsigned id) {
        return id==2 || id==3 || (id>=5 && id<=7) || (id>=9 && id<=15) || id==17 ||
               (id>=19 && id<=22) || (id>=24 && id<=33) || id==40 ||
               (id>=74 && id<=88) || id==100 || id==101 || id==110 || (id>=115 && id<=126) ||
               (id>=128 && id<=134) || (id>=140 && id<=143) || (id>=145 && id<=153) ||
               id==155 || id==156 || id==160;
    }
    Vec step(unsigned contacts,bool rough,float speed,float dt,float weight,float axle,float halfWidth) {
        if(!rough || !contacts || speed<=0){phase=0;return {};}
        // MW and Carbon simsurface RenderNoise: 10 Hz, 1 degree, 0..50 m/s.
        const float intensity=unitRange(speed/50.f),frequency=10.f*intensity;
        phase+=dt*frequency;
        phase-=std::floor(phase);
        const float amplitude=.01745329252f*intensity*(1-.65f*weight);
        float pitch=.5f*amplitude*std::sin(6.2831853f*phase);
        float roll=amplitude*std::sin(6.2831853f*(phase+.33f*frequency));
        if(!(contacts&5))pitch=std::abs(pitch);
        if(!(contacts&10))pitch=-std::abs(pitch);
        if(!(contacts&12))roll=std::abs(roll);
        if(!(contacts&3))roll=-std::abs(roll);
        return {roll,pitch,std::max(axle*std::abs(pitch),halfWidth*std::abs(roll))};
    }
};
struct RearWheelHop {
    float angles{},height{};
    std::array<float,2> wheels{};
    static float strength(float tread,float contact,float tolerance) {
        // DrawCar passes absolute longitudinal slip above the suspension tolerance.
        return unitRange((std::abs(tread-contact)-tolerance-1.f)*.25f);
    }
    float tireSlope(unsigned side,float clock,float scale) const {
        if(wheels[side]<=0 || scale<=0)return 0;
        constexpr float rad=.01745329252f, omega=24.f*6.28318530718f;
        const float angle=.3f*rad*scale*wheels[side]*std::abs(std::sin((clock+.5f)*omega));
        return std::sin(angle);
    }
    void sample(bool left,bool leftGrounded,float value) {
        // RenderConn processes rear right before rear left. Height keeps the largest lift.
        wheels[left ? 0 : 1]=value;
        if(left || !leftGrounded)angles=value;
        height=std::max(height,value);
    }
};
struct BodyMotion {
    Vec previousVelocity{};
    float roll{},pitch{},shift{},longitudinal{},shiftLoad{},previousPower{},torqueRoll{};
    float burnoutTime{},burnoutRoll{};
    int burnoutSide{};
    unsigned gear=1;
    // Map GTA mass and collision-box dimensions continuously between the two
    // ranges of ecar body controls. The scale belongs to the GTA adaptation.
    static float heavy(float mass,Vec size) {
        // pvehicle.MASS in both VPAKs and KIT00_BODY_A bounds in CARS.
        const float massFraction=unitRange((mass-1238.f)/(5000.f-1238.f));
        const float volumeFraction=unitRange((size.x*size.y*size.z-6.321f)/(96.217f-6.321f));
        return 1.f-(1.f-massFraction)*(1.f-volumeFraction);
    }
    Vec step(Vec velocity,Vec right,Vec forward,float dt,float weight,float revs,
             RearWheelHop rearSlip,float clock,int change,bool engineInRange=true,float power=0,float burnoutSlip=0,int wheelSide=1,float hopGain=1) {
        constexpr float rad=.01745329252f, circle=6.28318530718f;
        const Vec accel=(velocity-previousVelocity)*(1.f/(9.8f*dt));
        const float side=dot(accel,right),speed=length(velocity);
        const float input=std::clamp(dot(accel,forward),-2.f,2.f);
        if(input!=longitudinal)longitudinal+=(input-longitudinal)*(-std::expm1(-dt/.14f));
        const float along=longitudinal;
        const float agility=1-weight;
        const bool braking=along<0;
        const float amplitude=braking ? 1+2*agility : 3*agility;
        const float range=braking ? .5f+.5f*weight : .5f;
        auto seek=[dt](float now,float goal,float rate){
            return now+std::clamp(goal-now,-rate*dt,rate*dt);
        };
        // Positive GTA roll about local forward lowers the right side.
        const float targetRoll=(speed>=1 && std::abs(side)>=.2f) ?
            -std::clamp(side,-1.f,1.f)*(2-weight) : 0;
        // UpdateBodyAnimation applies another 1/g only to the longitudinal ramp.
        const float targetPitch=(speed>=1 && std::abs(along)>=.2f) ?
            amplitude*std::clamp(along/(9.8f*range),-1.f,1.f) : 0;
        roll=seek(roll,targetRoll,8);
        if(targetPitch!=pitch) {
            const float eased=pitch+(targetPitch-pitch)*(-std::expm1(-dt/.12f));
            pitch=seek(pitch,eased,braking ? 6+11*agility : 17);
        }
        if(engineInRange && change) {
            shiftLoad=unitRange((std::abs(along)-.1f)/.4f);
            gear=unsigned(std::abs(change));
            shift=change>0 ? 1.f : -1.f;
        }
        previousVelocity=velocity;
        float nod=0;
        if(engineInRange && shift!=0) {
            nod=std::sin(std::abs(shift)*3.14159265f)*2.25f*agility*shiftLoad*
                std::pow(.95f,float(gear-1))*(shift<0?.25f:1.f);
            shift=seek(shift,0,8.f/2.25f);
        } else shift=0;
        const float vibration=revs>0 ? agility*revs*(.1f+.2f*revs)*std::sin(clock*circle*10.f) : 0;
        float delta=power-previousPower;
        if(std::abs(delta)<.005f)delta=0;
        previousPower+=delta;
        const float maxTorque=3*agility*power*revs;
        torqueRoll=std::min(maxTorque,seek(torqueRoll,maxTorque*unitRange(delta/(dt*.2f)),6));
        // SuspensionRacer alternates axle traction on a two-second timer.
        // Express that transfer in the GTA render pose at stationary wheelspin.
        if(burnoutSlip>.01f) {
            if(!burnoutSide)burnoutSide=wheelSide;
            burnoutTime+=dt;
            if(burnoutTime>=2){burnoutTime-=2;burnoutSide=-burnoutSide;}
        } else {burnoutTime=0;burnoutSide=0;}
        const float bank=1.6f*agility*burnoutSlip*float(burnoutSide);
        burnoutRoll=seek(burnoutRoll,bank,3.f);
        float renderRoll=roll+vibration+torqueRoll+burnoutRoll, renderPitch=pitch-nod;
        float lift=0;
        if(rearSlip.height>0 && agility>0 && hopGain>0) {
            const float scale=hopGain*agility*agility;
            renderRoll+=.15f*scale*rearSlip.angles*std::abs(std::sin(clock+24*circle*.25f));
            const float bounce=.2f*scale*std::abs(std::sin(clock*circle*24.f));
            renderPitch+=bounce*rearSlip.angles;
            lift=std::sin(rad*bounce*rearSlip.height);
        }
        return {rad*renderRoll,rad*renderPitch,lift};
    }
};
}
