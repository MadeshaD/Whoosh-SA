#include "../source/motion.hpp"
#include "../source/wanted.hpp"
#include "../source/body_motion.hpp"
#include "../source/gear.hpp"
#include <cassert>
using namespace whoosh;
using namespace whoosh::visuals;
int main(){
    GearSample first{1,1,3},early{2,1,3},shifted{2,2,3};
    assert(gearChange(first,early,0,true)==0);
    assert(gearChange(early,early,0,true)==0);
    assert(gearChange(early,shifted,2,true)==2);
    assert(gearChange(shifted,shifted,0,true)==0);
    assert(gearChange(shifted,first,0,true)==-1);
    assert(gearChange(early,shifted,0,false)==2);
    for(int fps:{25,60,144}) {
        BodyMotion motion;
        float low=1,high=-1;
        for(int frame=0;frame<4*fps;++frame) {
            const float dt=1.f/fps;
            const auto v=motion.step({},{1,0,0},{0,1,0},dt,0,1,{1,1},frame*dt,0,true,1,1,-1);
            low=std::min(low,v.x);high=std::max(high,v.x);
        }
        assert(low<-.02f && high>.02f);
        for(int frame=0;frame<fps;++frame)
            motion.step({},{1,0,0},{0,1,0},1.f/fps,0,0,{},0,0);
        assert(motion.burnoutRoll==0 && !motion.burnoutSide);
    }
    for(int fps:{25,60,144}) {
        BodyMotion motion;
        BodyRoadNoise noise;
        float dt=1.f/fps,v=12;
        motion.previousVelocity={0,v,0};
        for(int sign:{1,-1}) {
            for(int i=0;i<fps;++i) {
                v+=sign*2.94f*dt;
                motion.step({0,v,0},{1,0,0},{0,1,0},dt,0,0,{},i*dt,0);
            }
            assert(sign*motion.pitch>.17f && sign*motion.pitch<.20f);
        }
        auto wheelPose=[&](unsigned mask,bool rough,float speed){
            return noise.step(mask,rough,speed,dt,0,1.3f,.85f);
        };
        assert(length(wheelPose(15,false,v))==0);
        assert(length(wheelPose(0,true,v))==0);
        assert(length(wheelPose(15,true,0))==0);
        float peak=0;
        for(int i=0;i<fps;++i)peak=std::max(peak,length(wheelPose(15,true,20)));
        assert(peak>.005f && peak<.025f);
    }
    assert(RearWheelHop::strength(20,20,.5f)==0);
    assert(RearWheelHop::strength(10,12,1)==0);
    assert(RearWheelHop::strength(0,4,.5f)==.625f);
    RearWheelHop uneven;
    uneven.sample(true,true,0);
    uneven.sample(false,true,1);
    assert(uneven.height==1 && uneven.angles==0);
    constexpr float crest=1.f/96.f;
    assert(uneven.tireSlope(0,crest,1)==0 && uneven.tireSlope(1,crest,0)==0);
    assert(std::abs(uneven.tireSlope(1,crest,1)-.005236f)<.00001f);
    assert(std::abs(uneven.tireSlope(1,crest,2)-.010472f)<.00001f);
    uneven={};
    uneven.sample(false,false,1);
    assert(uneven.height==1 && uneven.angles==1);
    BodyMotion spinning;
    auto hop=spinning.step({},{1,0,0},{0,1,0},.016f,0,1,{1,1},.016f,0,true,.75f);
    assert(hop.z>0 && spinning.torqueRoll>0);
    for(int i=0;i<20;++i)spinning.step({},{1,0,0},{0,1,0},.016f,0,1,{1,1},.032f+i*.016f,0,true,.75f);
    assert(spinning.torqueRoll==0);
    assert(spinning.step({},{1,0,0},{0,1,0},.016f,0,0,{},.4f,0).z==0);
    WantedTransition heat;
    assert(heat.step(1,2,900,100).palette==0);
    auto flash=heat.step(1,3,1000,200);
    assert(flash.pulse>1.8f && flash.palette>.98f);
    assert(heat.step(1,3,1050,800).pulse==0);
    assert(heat.step(1,3,3500,3300).palette>0);
    assert(heat.step(1,3,6000,5300).palette==0);
    assert(heat.step(1,4,6010,5400).pulse>0);
    assert(heat.step(1,0,6020,5410).palette>0);
    assert(heat.step(1,0,16010,15400).radial==0 && !heat.running);
    assert(heat.step(1,5,1000,5411).palette==0);
    assert(heat.step(2,6,1010,5412).palette==0);
    BodyMotion light,truck;
    const float h=BodyMotion::heavy(11000,{2.6f,8,3});
    assert(h==1 && BodyMotion::heavy(1238,{1.66f,4.39f,.86f})==0);
    for(int i=0;i<120;++i) {
        const Vec velocity{.1f*i,15.f+.1f*i,0};
        light.step(velocity,{1,0,0},{0,1,0},1.f/60,0,0,{},i/60.f,0);
        truck.step(velocity,{1,0,0},{0,1,0},1.f/60,h,0,{},i/60.f,0);
    }
    assert(light.roll<truck.roll && truck.roll<0 && light.pitch>truck.pitch && truck.pitch==0);
    for(unsigned fps:{30u,60u,144u}) {
        BodyMotion loaded,steady;
        const float dt=1.f/fps;
        float peak=0,lastPitch=0;
        for(unsigned i=0;i<2*fps;++i) {
            Vec v{0,20+4.f*i*dt,0};
            const auto pose=loaded.step(v,{1,0,0},{0,1,0},dt,0,0,{},i*dt,i==fps ? 2 : 0);
            const auto baseline=steady.step(v,{1,0,0},{0,1,0},dt,0,0,{},i*dt,0);
            peak=std::max(peak,baseline.y-pose.y);
        }
        assert(peak>.02f && peak<.04f);
        for(unsigned i=0;i<fps;++i) {
            Vec v{0,28+(i%2 ? .15f : 0.f),0};
            const auto pose=steady.step(v,{1,0,0},{0,1,0},dt,0,0,{},i*dt,0);
            if(i)assert(std::abs(pose.y-lastPitch)<.12f*dt);
            lastPitch=pose.y;
        }
    }
    for(unsigned i=0;i<8;++i) {
        auto center=nitrousRadialTap({.5f,.5f},.18f,i);
        assert(center.x==.5f && center.y==.5f);
        auto off=nitrousRadialTap({0,1},0,i);
        assert(off.x==0 && off.y==1);
    }
    auto corner=nitrousRadialTap({0,1},.18f,7);
    assert(corner.x>.08f && corner.y<.92f);
    float sum=0;
    for(float w:carbonWeights) sum+=w;
    assert(std::abs(sum-1)<1e-6f);
    // Trace the actual 8-bit blend coefficients with one nonzero input tap.
    for(bool carbon:{false,true}) {
        assert(spatialAlpha(carbon,0)==255);
        for(unsigned impulse=0;impulse<8;++impulse) {
            long pixel=217; // arbitrary previous target
            for(unsigned tap=0;tap<8;++tap) {
                auto a=spatialAlpha(carbon,tap);
                pixel=std::lround((a*(tap==impulse ? 255.f : 0.f)+(255-a)*pixel)/255.f);
            }
            constexpr float mw[]{1,2,2,3,3,2,2,1};
            float weight=carbon ? carbonWeights[impulse] : mw[impulse]/16;
            assert(std::abs(pixel-255*weight)<=2);
        }
    }
    // Filter a one-pixel stripe at high speed. Ignore sub-visible tails.
    for(bool carbon:{false,true}) {
        std::array<float,512> input{},output{};
        input[256]=1;
        for(unsigned pass=1;pass<=(carbon?3u:2u);++pass) {
            for(int x=0;x<512;++x) {
                output[x]=0;
                for(unsigned tap=0;tap<8;++tap) {
                    float u=spatialTap({x/512.f,.5f},{1,0,0},.04f,carbon,pass,tap,512,256).x*512;
                    int a=std::clamp(int(std::floor(u)),0,510);
                    float f=unitRange(u-a);
                    constexpr float mw[]{1,2,2,3,3,2,2,1};
                    output[x]+=(input[a]*(1-f)+input[a+1]*f)*(carbon?carbonWeights[tap]:mw[tap]/16);
                }
            }
            input=output;
        }
        float energy=0;int runs=0,count=0;bool inside=false;
        for(float v:input) {energy+=v;if(v>.001f){runs+=!inside;++count;}inside=v>.001f;}
        assert(std::abs(energy-1)<1e-4f && runs==1 && count>8);
    }
    assert(blurDrive(true,0,1)==0 && blurDrive(false,0,1)==0);
    // Perspective view in normalized raster coordinates, looking down world Y.
    Projection view{{1,0,0},{.5f,.5f,1},{0,-1,0},{}};
    UV c{.5f,.5f}, edge{.9f,.5f};
    auto forward=view.vector({0,1,0});
    auto zoom=sampleMotion(edge,forward,.1f);
    assert(zoom.x<edge.x && zoom.y==edge.y);
    assert(sampleMotion(c,forward,.1f).x==c.x);
    assert(sampleMotion(edge,view.vector({0,-1,0}),.1f).x>edge.x);
    for(float dir:{-1.f,1.f}){
        auto side=view.vector({dir,0,0});
        auto a=sampleMotion(c,side,.1f),b=sampleMotion(edge,side,.1f);
        assert((a.x-c.x)*dir>0 && a.y==c.y && b.y==edge.y);
        assert(std::abs((a.x-c.x)-(b.x-edge.x))<1e-6f);
        assert(std::abs(sampleMotion(c,side,.2f).x-c.x)>std::abs(a.x-c.x));
    }
}
