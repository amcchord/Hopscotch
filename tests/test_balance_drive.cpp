#include "balance_drive.h"
#include "config.h"
#include <cassert>
#include <iostream>
#include <random>

static const balance_math::DriveConfig c = {
    BALANCE_DRIVE_ANGLE_K, BALANCE_DRIVE_RATE_K, BALANCE_DRIVE_SPEED_K,
    BALANCE_DRIVE_ERROR_LIMIT, BALANCE_DRIVE_ACCEL_LIMIT, BALANCE_DRIVE_HANDOFF_RATE, 0, 0, 0
};
int main() {
    {   // v2 speed integral: a persistent deficit builds lean demand, bounded,
        // and resets when driving stops (it never feeds the equilibrium estimate).
        balance_math::DriveConfig ci = c;
        ci.speed_integral_gain = BALANCE_DRIVE_SPEED_KI; ci.speed_integral_limit = BALANCE_DRIVE_SPEED_I_LIMIT;
        ci.speed_integral_band = BALANCE_DRIVE_SPEED_I_BAND;
        {   // outside the band (lean-up lag) the integral does not accumulate
            balance_math::BalanceDrive w; w.step(true,0,0,0,5,0,0,.005f,30,ci);
            assert(w.speedIntegral()==0);
        }
        balance_math::BalanceDrive d;
        auto first=d.step(true,0,0,1.5f,3,0,0,.005f,30,ci);   // 1.5 rad/s too slow (inside the band)
        balance_math::DriveResult r=first;
        for(int i=0;i<200;++i) r=d.step(true,0,0,1.5f,3,0,r.speed,.005f,30,ci);   // 1 s
        assert(r.acceleration < first.acceleration - 2.9f);                        // ~1.5 rad more integral x 2
        for(int i=0;i<2000;++i) r=d.step(true,0,0,1.5f,3,0,0,.005f,30,ci);
        assert(std::fabs(d.speedIntegral()+BALANCE_DRIVE_SPEED_I_LIMIT)<1e-4f);    // bounded
        assert(std::fabs(r.acceleration-(c.speed_gain*-1.5f-BALANCE_DRIVE_SPEED_KI*BALANCE_DRIVE_SPEED_I_LIMIT))<1e-3f);
        d.step(false,0,0,0,0,0,0,.005f,30,ci);
        assert(d.speedIntegral()==0);                                              // reset on stop
        r=d.step(true,0,0,1.5f,3,0,0,.005f,30,ci);
        assert(std::fabs(d.speedIntegral()+.0075f)<1e-5f);                         // fresh start
        balance_math::BalanceDrive p; auto pr=p.step(true,0,0,1.5f,3,0,0,.005f,30,c);
        assert(p.speedIntegral()==0 && pr.acceleration==c.speed_gain*-1.5f);      // default: P only
    }
    balance_math::BalanceDrive drive;
    auto tick=[&](bool enabled,float err,float rate,float speed,float target,
                  float pd=0,float previous=0,float dt=.005f,float limit=30) {
        return drive.step(enabled,err,rate,speed,target,pd,previous,dt,limit,c);
    };
    for(float pd : {-40.f,-2.f,0.f,2.f,40.f}) {
        auto r=tick(false,0,0,0,0,pd);
        assert(r.raw==pd && r.speed==balance_math::clamp(pd,-30,30) && !r.active);
    }
    for(int sign : {-1,1}) {
        drive.reset();
        // From equilibrium, a speed request immediately initiates the lean
        // with opposite wheel acceleration, independent of equilibrium I.
        auto r=tick(true,0,0,0,sign*20.f,0,sign*2.f);
        assert(r.active && sign*r.acceleration<0);
        assert(std::fabs(r.speed-sign*2.f-r.acceleration*.005f)<.000001f);
        assert(std::fabs(r.acceleration)==c.speed_gain*c.speed_error_limit);
        // Large tilt must retain full balance authority even while the
        // intended travel error is clipped. A small combined cap loses catches.
        r=tick(true,sign*20.f,0,0,sign*20.f);
        assert(r.acceleration==sign*c.acceleration_limit);
        for(int i=0;i<1000;++i) r=tick(true,sign*20.f,0,0,0);
        assert(r.speed==sign*30.f && sign*r.raw>30);
        // Stored actuator state cannot wind up beyond the motor cap.
        r=tick(true,0,0,0,sign*20.f);
        assert(sign*r.speed<30 && sign*r.speed>29);
        // Soft-deadman reduced wheel limit is honored immediately.
        r=tick(true,0,0,0,0,0,0,.005f,4);
        assert(std::fabs(r.speed)<=4);
        float previous=r.speed;
        for(int i=0;i<100;++i) {
            r=tick(false,0,0,0,0,-sign*2.f);
            assert(std::fabs(r.speed-previous)<=c.handoff_rate*.005f+.000001f);
            previous=r.speed;
        }
        assert(r.speed==-sign*2.f && !r.active);
        r=tick(false,0,0,0,0,1.25f);
        assert(r.raw==1.25f && !r.active); // original PD after completed handoff
    }
    for(float bad : {0.f,-.1f,.021f,NAN,INFINITY}) {
        tick(true,0,0,0,20);
        const auto r=tick(true,0,0,0,20,0,0,bad);
        assert(!r.active && r.raw==0 && r.speed==0);
    }
    for(int field=0;field<6;++field) {
        float args[6]={0,0,0,20,0,0};args[field]=NAN;
        auto r=tick(true,args[0],args[1],args[2],args[3],args[4],args[5]);
        assert(!r.active && r.raw==0);
    }
    std::mt19937 rng(19);std::uniform_real_distribution<float> input(-40,40);
    float previous=0;
    for(int i=0;i<50000;++i) {
        const auto r=tick(i%17!=0,input(rng),input(rng),input(rng),input(rng),input(rng),previous);
        assert(std::isfinite(r.speed) && std::fabs(r.speed)<=30);
        assert(std::fabs(r.acceleration)<=c.acceleration_limit);
        const auto mixed=balance_math::mix(r.speed,input(rng),30);
        assert(std::fabs(mixed.left)<=30 && std::fabs(mixed.right)<=30);
        assert(std::fabs((mixed.left+mixed.right)*.5f-r.speed)<.00001f);
        previous=r.speed;
    }
    const auto mixed=balance_math::mix(20,-BALANCE_PILOT_MAX_TURN,30);
    assert(mixed.left==24.5f && mixed.right==15.5f);
    balance_math::DriveRateFilter rate_filter;
    assert(rate_filter.update(0,.005f,.006f)==0);
    float filtered=0;
    for (int i=0;i<4;++i) filtered=rate_filter.update(10,.005f,.006f);
    assert(filtered>9 && filtered<10); // >90% response in 20 ms
    assert(rate_filter.update(NAN,.005f,.006f)==0);
    assert(rate_filter.update(7,.005f,.006f)==7); // fresh reinitialization
    assert(rate_filter.update(7,.03f,.006f)==0);
    assert(rate_filter.update(7,.005f,-1)==0);
    assert(rate_filter.update(7,.005f,NAN)==0);
    balance_math::DriveArmRecovery arms;
    const balance_math::DriveArmConfig ac={
        BALANCE_DRIVE_ARM_SCALE,BALANCE_DRIVE_ARM_LIMIT,BALANCE_DRIVE_ARM_HEADROOM,
        BALANCE_DRIVE_ARM_ERROR,BALANCE_DRIVE_ARM_OUTWARD_RATE,BALANCE_DRIVE_ARM_CONFIRM_MS,
        BALANCE_DRIVE_ARM_SEVERE_ERROR,BALANCE_DRIVE_ARM_SEVERE_RATE};
    auto emergency=[&](bool driving,float command,float speed_error,float angle_error,
                       float body_rate,float dt=.02f) {
        return arms.update(driving,command,speed_error,angle_error,body_rate,dt,30,
                           BALANCE_ARM_ASSIST_THRESH,ac);
    };
    for (int sign : {-1,1}) {
        arms.reset();
        for(int i=0;i<20;++i) {
            // Intentional cruise/braking below the physical rail is ordinary.
            assert(!emergency(true,sign*20,sign*4,sign*3,-sign*10));
            // Even near the rail, a body closing on its target is not outward.
            assert(!emergency(true,sign*29,sign*4,sign*3,sign*10));
        }
        assert(!emergency(true,sign*28,sign*4,sign*3,-sign*10));
        assert(!emergency(true,sign*28,sign*4,sign*3,-sign*10));
        assert(emergency(true,sign*28,sign*4,sign*3,-sign*10));
        assert(!emergency(false,sign*28,sign*4,sign*3,-sign*10));
        assert(!emergency(true,sign*28,sign*4,sign*3,-sign*10));
        assert(!emergency(true,sign*28,sign*4,sign*3,-sign*10));
        // Direction change must restart confirmation; no oscillatory shortcut.
        assert(!emergency(true,-sign*28,-sign*4,-sign*3,sign*10));
        assert(!emergency(true,sign*28,sign*4,sign*3,-sign*10,.2f));
        assert(!emergency(true,sign*28,sign*4,sign*3,-sign*10));
        arms.reset();
        assert(emergency(true,sign*15,sign*4,sign*9,-sign*25)); // immediate severe catch
        assert(!emergency(true,sign*29,0,sign*9,-sign*25)); // no velocity disturbance
        assert(!emergency(true,NAN,sign*4,sign*9,-sign*25));
        assert(std::fabs(balance_math::DriveArmRecovery::ordinary(sign*1.f,ac))<=.120001f);
        assert(std::fabs(balance_math::DriveArmRecovery::ordinary(sign*.1f,ac)-sign*.03f)<.000001f);
    }
    std::cout<<"Acceleration drive checks passed: untouched PD, immediate lean, balance authority, anti-windup, handoff, invalid inputs, 50000 bounded mixer updates, fast fresh-sample rate filter, graded and direction-confirmed emergency arms\n";
}
