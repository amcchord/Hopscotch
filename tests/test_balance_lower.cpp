#include "balance_lower.h"
#include <cassert>
#include <cstring>
#include <iostream>
#include <limits>
using namespace balance_math;

struct Rig {
    BalanceLower lower;
    LowerInput in{88,0,0,0,0,0,0,0,0,0,0,true};
    bool fast_selected = false;
    uint32_t now = UINT32_MAX-1000; // Run confirmation/deadlines through rollover.
    void tick(bool follow=true) {
        now+=20;
        lower.step(now,.02f,in);
        if (follow && lower.overridesArms()) { in.arm_left=lower.left(); in.arm_right=lower.right(); }
    }
    void start() { assert(lower.request(now,in,1.768f,-1.767f,fast_selected)); }
    void prepare() {
        start();
        for(int i=0;i<25;++i) tick();
        assert(lower.phase()==LowerPhase::Reaching && !lower.committed());
    }
    void commit() {
        prepare();
        for(int i=0;i<400 && !lower.committed();++i) tick();
        assert(lower.phase()==LowerPhase::Committing && lower.committed() && !lower.supported());
        assert(in.arm_left<=-1.71f && in.arm_right>=1.71f);
    }
    void fall() {
        commit();
        in.tilt-=.2f; in.rate=-1.1f; tick();
        in.tilt-=1.1f; in.rate=-8;
        for(int i=0;i<27;++i) tick();
        assert(lower.phase()==LowerPhase::Catching && !lower.supported());
        assert(lower.wheelCommand()<0 && lower.wheelCommand()>=-2);
    }
    void catchFall() {
        fall();
        in.torque_left=.6f; in.torque_right=-.6f; in.rate=-6; tick();
        const float caught_left=lower.left(),caught_right=lower.right();
        in.rate=-2; in.torque_left=.3f; in.torque_right=-.3f;
        for(int i=0;i<3;++i) tick();
        assert(!lower.supported());
        tick();
        assert(lower.phase()==LowerPhase::Descending && lower.supported());
        assert(lower.armSpeed()==.3f);
        assert(lower.left()>=caught_left && lower.left()<=caught_left+.061f);
        assert(lower.right()<=caught_right && lower.right()>=caught_right-.061f);
    }
};

int main() {
    { // CH6 mode is latched only on accepted request, independently per maneuver.
      Rig r; r.fast_selected=true; r.start(); assert(r.lower.fast());
      assert(!r.lower.request(r.now,r.in,1.768f,-1.767f,false));
      assert(r.lower.fast()); r.lower.reset(); assert(!r.lower.fast());
      r.in.healthy=false;
      assert(!r.lower.request(r.now,r.in,1.768f,-1.767f,true));
      assert(!r.lower.fast()); r.in.healthy=true; r.fast_selected=false;
      r.start(); assert(!r.lower.fast());
    }
    { // v15 quick laydown: identical to normal until the first measured
      // contact, then descends at once (no two-arm dwell) and ramps the arm
      // return to 2.5 rad/s within 150 ms.
      Rig normal, fast; fast.fast_selected=true;
      normal.fall(); fast.fall();
      assert(normal.lower.left()==fast.lower.left() && normal.lower.right()==fast.lower.right());
      assert(normal.lower.wheelCommand()==fast.lower.wheelCommand());
      normal.in.torque_left=fast.in.torque_left=.6f; normal.in.rate=fast.in.rate=-6;
      fast.tick(); assert(fast.lower.phase()==LowerPhase::Catching);   // one arm only: no yield
      fast.in.torque_right=-.25f;                                       // second arm partly bearing
      normal.in.torque_right=-.25f;
      normal.tick(); fast.tick();
      assert(normal.lower.phase()==LowerPhase::Catching && !normal.lower.supported());
      assert(fast.lower.phase()==LowerPhase::Descending && fast.lower.supported());
      fast.in.torque_left=fast.in.torque_right=0; fast.in.tilt=60; fast.in.rate=-40;
      float b=fast.lower.left(), step=0;
      for(int i=0;i<10;++i) { fast.tick(); step=fast.lower.left()-b; b=fast.lower.left(); }
      assert(fast.lower.phase()==LowerPhase::Descending);
      const LowerConfig cfg;
      assert(std::fabs(step-cfg.fast_lower_speed*.02f)<.002f);   // full speed (-40 needs no easing)
      assert(std::fabs(fast.lower.armSpeed()-cfg.fast_motor_speed)<.0001f);
      fast.in.rate=-cfg.fast_descent_rate-.5f; b=fast.lower.left(); fast.tick(); assert(fast.lower.left()==b); // pause
      fast.in.rate=-100; fast.tick(); assert(fast.lower.active()); // 65 deg/s global limit raised to 150
      fast.in.tilt=.5f*(cfg.fast_taper_hi+cfg.fast_taper_lo); fast.in.rate=-8; fast.in.arm_left=fast.lower.left(); fast.in.arm_right=fast.lower.right();
      b=fast.lower.left(); fast.tick();
      {   // taper: half blend at 12.5 deg
        const float sp=cfg.lower_speed+.5f*(cfg.fast_lower_speed-cfg.lower_speed);
        const float dr=cfg.descent_rate+.5f*(cfg.fast_descent_rate-cfg.descent_rate);
        assert(std::fabs(fast.lower.left()-b-sp*.02f*std::min(1.f,(-8.f+dr)/(dr*.4f)))<.0002f);
      }
      fast.in.tilt=cfg.fast_taper_lo; b=fast.lower.left(); fast.tick();
      assert(std::fabs(fast.lower.left()-b-.004f)<.0001f && fast.lower.armSpeed()==.30f);
      fast.in.tilt=0;fast.in.rate=0;fast.in.wheel_left=fast.in.wheel_right=0;
      fast.tick(); assert(fast.lower.phase()==LowerPhase::GroundHold);
    }
    { // v17 (2026-11-29 sigloss-5): the body bounced off the arms from the
      // first contact back toward upright. Hold the arms until it is back down
      // within 1.5 deg of the lowest supported tilt, then resume the return.
      Rig r; r.fast_selected=true; r.fall();
      r.in.torque_left=.6f; r.in.torque_right=-.25f; r.in.rate=-6; r.tick();
      assert(r.lower.phase()==LowerPhase::Descending);
      const float contact=r.in.tilt;
      r.in.torque_left=r.in.torque_right=0;
      const float rebound[]={13,21.8f,37.8f,48.6f,46.3f,40.1f,32.3f,25.4f,21.5f,18.7f,14.8f,9.8f,5.6f};
      for(float rate:rebound) { r.in.rate=rate; r.in.tilt+=rate*.02f; r.tick(); }
      const float held=r.lower.left(); assert(r.in.tilt>contact+5);
      int ticks=0;
      for(float rate=0; r.in.tilt>contact+1.5f+.01f; rate-=3.f) {   // falls back, rate <= 4: still lifted
        r.in.rate=rate; r.in.tilt+=rate*.02f; r.tick(); ++ticks;
        if(r.in.tilt>contact+1.5f+.01f) assert(r.lower.left()==held && r.lower.phase()==LowerPhase::Descending);
      }
      assert(ticks>5);
      r.in.rate=-40; r.in.tilt=contact+1.0f; r.tick();
      assert(r.lower.left()>held);                                   // back on the arms: return resumes
      // Small ride-down wobble below the hold margin never pauses the return.
      float b=r.lower.left(); r.in.rate=2; r.in.tilt=contact+1.2f; r.tick(); assert(r.lower.left()>b);
    }
    { // Low holding torque no longer parks a quick descent (v12 regression
      // was a 0.24 rad/s crawl); the arms keep returning.
      Rig r;r.fast_selected=true;r.fall();
      r.in.torque_left=.6f;r.in.torque_right=-.25f;r.in.rate=-6;r.tick();
      assert(r.lower.phase()==LowerPhase::Descending);
      r.in.tilt=82.825f;r.in.rate=0;r.in.torque_left=.0455f;r.in.torque_right=.030f;
      const float initial=r.lower.left();
      for(int i=0;i<30;++i)r.tick();
      assert(r.lower.left()>initial+.6f);
      r.in.rate=4.01f;const float paused=r.lower.left();r.tick();assert(r.lower.left()==paused);
    }
    { // Quick descent keeps feedback, free-fall and global rate guards.
      for(int fault=0;fault<3;++fault) {
        Rig r;r.fast_selected=true;r.fall();
        r.in.torque_left=.6f;r.in.torque_right=-.25f;r.in.rate=-6;r.tick();
        assert(r.lower.phase()==LowerPhase::Descending);
        if(fault==0)r.in.healthy=false;
        if(fault==1){r.in.tilt=50;r.in.rate=-145;}
        if(fault==2)r.in.rate=150.01f;
        for(int i=0;i<6 && r.lower.active();++i)r.tick();
        assert(r.lower.phase()==LowerPhase::Fault);
        if(fault==1) assert(std::strcmp(r.lower.reason(),"lower_support_lost")==0);
      }
    }
    const float nan=std::numeric_limits<float>::quiet_NaN();
    { Rig r; r.in.healthy=false; assert(!r.lower.request(r.now,r.in,1.77f,-1.77f)); }
    for(float bad:{0.f,.5f,4.f,nan}) { Rig r; assert(!r.lower.request(r.now,r.in,bad,-1.77f)); }
    { Rig r; assert(!r.lower.request(r.now,r.in,1.77f,1.77f)); }
    { Rig r; r.in.wheel_left=r.in.wheel_right=10; r.start();
      for(int i=0;i<100;++i) r.tick();
      assert(r.lower.phase()==LowerPhase::Stopping && !r.lower.overridesArms());
      assert(!r.lower.request(r.now,r.in,1.77f,-1.77f));
      r.in.wheel_left=r.in.wheel_right=0;
      for(int i=0;i<24;++i) r.tick();
      assert(!r.lower.committed()); r.tick(); assert(r.lower.phase()==LowerPhase::Reaching); }
    { // Deliberate departure precedes contact. The v1 contact-first deadlock
      // must never return: quiet measured preparation is enough to commit.
      Rig r; r.commit(); assert(r.in.torque_left==0 && r.in.torque_right==0); }
    { // The recorded 4.46-degree backwards target must never reach the PD
      // while arms deploy. Outside this phase ordinary control is unchanged.
      Rig r; assert(r.lower.preparationSetpoint(92)==92); r.prepare();
      assert(r.lower.preparationSetpoint(92.46f)==88);
      assert(r.lower.preparationSetpoint(87)==87);
      r.in.rate=-8; r.in.velocity_left=-4; r.in.velocity_right=4;
      for(int i=0;i<30 && !r.lower.committed();++i) r.tick();
      assert(r.lower.committed()); // no upright/stationary wait during a forward fall
      assert(r.lower.preparationSetpoint(92)==92); }
    { // Pause a backwards disturbance, continue an expected forward departure.
      Rig r; r.prepare(); r.tick(); const float held=r.lower.left();
      r.in.rate=5; r.tick(); assert(r.lower.left()==held);
      r.in.rate=-8; r.tick(); assert(r.lower.left()<held); }
    { // No multi-degree backward excursion is accepted in preparation.
      Rig r; r.prepare(); r.in.tilt+=1.6f; r.tick();
      assert(r.lower.phase()==LowerPhase::Canceling && !r.lower.committed()); }
    { // Physical v5 stopped before contact: the final preparation sample was
      // falling forward with one wheel already over 6 rad/s. Hand off at the
      // earlier measured moving-arm frame, without widening that wheel limit.
      Rig r; r.in.tilt=87.885f; r.prepare();
      r.in.tilt=85.721f; r.in.rate=-19.553f; r.in.error=2.163f;
      r.in.arm_left=-1.671f; r.in.arm_right=1.639f;
      r.in.velocity_left=-3.096f; r.in.velocity_right=3.163f;
      r.in.wheel_left=1.695f; r.in.wheel_right=4.490f;
      r.tick(false);
      assert(r.lower.committed() && !r.lower.supported());
      assert(std::fabs(r.lower.wheelCommand()-3.0925f)<.001f);
      // A subsequent qualified two-arm impact must enter continuous return,
      // not finish or hold merely because the arms are supporting the body.
      r.in.wheel_left=r.in.wheel_right=r.lower.wheelCommand();
      r.in.arm_left=-1.85f; r.in.arm_right=1.85f;
      r.in.tilt=82; r.in.rate=-30;
      for(int i=0;i<6;++i) r.tick(false);
      r.in.tilt=80; r.in.rate=-6;
      r.in.torque_left=.6f; r.in.torque_right=-.6f;
      r.in.velocity_left=.3f; r.in.velocity_right=-.3f;
      for(int i=0;i<5;++i) r.tick();
      assert(r.lower.supported() && r.lower.phase()==LowerPhase::Descending);
      const float first=r.lower.left();
      for(int i=0;i<40;++i) { r.in.tilt-=.1f; r.tick(); }
      assert(r.lower.active() && r.lower.left()>first+.1f);
      assert(r.lower.right()<-first-.1f);
    }
    { // The early route needs two moving, sufficiently deployed arms plus
      // measured forward departure. A jam, one late arm, upright stillness or
      // a backward disturbance cannot unlock it.
      for(int missing=0;missing<7;++missing) {
        Rig r; r.prepare(); r.in.tilt=86; r.in.rate=-10;
        r.in.arm_left=-1.65f; r.in.arm_right=1.65f;
        r.in.velocity_left=-1; r.in.velocity_right=1;
        if(missing==0) r.in.arm_right=1.5f;
        if(missing==1) r.in.velocity_left=0;
        if(missing==2) r.in.velocity_right=0;
        if(missing==3) r.in.tilt=88;
        if(missing==4) r.in.rate=3;
        if(missing==5) r.in.torque_left=.8f;
        if(missing==6) r.in.torque_right=-.8f;
        r.tick(false); assert(!r.lower.committed());
      }
    }
    { // The catch first parks short of the recorded impact pose. A slow
      // extended search is permitted only after six measured forward degrees.
      Rig r; r.fall(); assert(std::fabs(r.lower.left())<=1.851f);
      r.in.tilt=81; r.tick(); assert(r.lower.armSpeed()==.5f);
      assert(r.lower.left() < -1.85f); }
    { // Arm acceleration torque alone cannot qualify contact without observed
      // forward departure and body deceleration.
      Rig r; r.fall(); r.in.torque_left=r.in.torque_right=.8f;
      r.in.rate=-9; r.tick(); assert(r.lower.armSpeed()==2.f && !r.lower.supported()); }
    { Rig r; r.fall(); const float command=r.lower.wheelCommand();
      for(int i=0;i<10;++i) r.tick(); assert(r.lower.wheelCommand()==command); }
    { // Forward fall is measured, never assumed after a timer or wheel request.
      Rig r; r.commit(); r.in.torque_left=r.in.torque_right=1;
      for(int i=0;i<100 && r.lower.active();++i) r.tick();
      assert(r.lower.phase()==LowerPhase::Fault && !r.lower.supported());
      assert(std::strcmp(r.lower.reason(),"lower_no_forward_fall")==0); }
    { // No catch: bounded launch then timeout, with arms retained (not retracted).
      Rig r; r.fall(); float left=r.lower.left();
      for(int i=0;i<150 && r.lower.active();++i) r.tick();
      assert(r.lower.phase()==LowerPhase::Fault && !r.lower.supported());
      assert(std::strcmp(r.lower.reason(),"lower_missed_catch")==0);
      assert(r.lower.left()<=left && r.lower.wheelCommand()==0); }
    { Rig r; r.fall(); r.in.torque_left=.8f; r.in.torque_right=0; r.in.rate=-1;
      for(int i=0;i<20;++i) r.tick(); assert(!r.lower.supported()); }
    { // Load without slowing the falling body is not a catch.
      Rig r; r.fall(); r.in.torque_left=r.in.torque_right=.8f; r.in.rate=-30;
      for(int i=0;i<20;++i) r.tick(); assert(!r.lower.supported()); }
    { // Hold an arm at the first impact. Do not require it to stall with a
      // growing target error or keep pushing it through the floor.
      Rig r; r.fall(); r.in.torque_left=.8f; r.in.velocity_left=.4f; r.in.rate=-6; r.tick();
      float left=r.lower.left(),right=r.lower.right(); r.in.torque_left=.3f;
      for(int i=0;i<10;++i) r.tick();
      assert(r.lower.left()>=left && r.lower.left()<=left+.061f);
      assert(r.lower.right()<=right && r.lower.right()>=right-.061f);
      assert(!r.lower.supported()); } // One loaded arm cannot qualify support.
    { // Regression: measured first v2 impact. Right load was just under 0.4Nm;
      // it must stop advancing with the left rather than pushing another frame.
      Rig r; r.fall(); r.in.tilt=82.511f; r.in.rate=-38.43f; r.tick(false);
      r.in.arm_left=-1.922f; r.in.arm_right=1.912f;
      r.in.velocity_left=-1.31f; r.in.velocity_right=1.349f;
      r.in.torque_left=-.525f; r.in.torque_right=.385f; r.in.rate=-28.789f;
      r.tick(false);
      assert(r.lower.left()>=r.in.arm_left && r.lower.left()<=r.in.arm_left+.061f);
      assert(r.lower.right()<=r.in.arm_right && r.lower.right()>=r.in.arm_right-.061f);
      assert(!r.lower.supported()); }
    { Rig r; r.commit(); r.in.tilt+=3; r.tick();
      assert(r.lower.phase()==LowerPhase::Fault && !r.lower.supported());
      assert(std::strcmp(r.lower.reason(),"lower_wrong_direction")==0); }
    { // Recorded v3 impact and next frame. Loaded rebound must continue the
      // return instead of freezing upright. It is NOT completed or supported
      // until measured two-arm return and calm body support qualify.
      Rig r; r.fall(); r.in.tilt=82; r.in.rate=-35; r.tick(false);
      r.in.arm_left=-1.902f; r.in.arm_right=1.893f;
      r.in.velocity_left=-1.272f; r.in.velocity_right=1.328f;
      r.in.torque_left=-.454f; r.in.torque_right=.189f; r.in.rate=-11.405f;
      r.tick(false); const float first=r.lower.left();
      assert(first>r.in.arm_left && r.lower.right()<r.in.arm_right);
      r.in.arm_left=-1.927f; r.in.arm_right=1.918f;
      r.in.velocity_left=-1.232f; r.in.velocity_right=1.295f;
      r.in.torque_left=-.918f; r.in.torque_right=.921f;
      r.in.tilt=82.558f; r.in.rate=45.776f; r.tick(false);
      assert(r.lower.active() && r.lower.left()>first && !r.lower.supported());
      assert(r.lower.armSpeed()==.5f);
      r.in.rate=0; r.in.velocity_left=.25f; r.in.velocity_right=-.25f;
      for(int i=0;i<20 && r.lower.active();++i) r.tick();
      assert(r.lower.supported() && r.lower.phase()==LowerPhase::Descending);
      assert(r.lower.left()>first+.06f); // full return, not v3 capped retreat
      assert(r.lower.phase()!=LowerPhase::Complete && r.in.tilt>80); }
    { // Rebound without load, persistent rebound, and backwards travel still
      // fault. Contact is no excuse to waive the global 65 deg/s limit.
      for(int fault=0;fault<4;++fault) {
        Rig r; r.fall(); r.in.torque_left=.8f; r.in.torque_right=-.8f;
        r.in.rate=0; r.tick(false);
        r.in.rate=45;
        if(fault==0) r.in.torque_left=r.in.torque_right=0;
        if(fault==1) r.now+=301;
        if(fault==2) r.in.tilt=91;
        if(fault==3) r.in.rate=66;
        // v14: an unsupported rebound must last 40 ms, one tick more than before.
        for(int i=0;i<5 && r.lower.active();++i) r.tick(false);
        assert(r.lower.phase()==LowerPhase::Fault);
      } }
    { // Recorded v6 contact: both arms loaded at 30.030 s, then alternately
      // unload as the targets reverse. Instantaneous two-arm/4deg/s dwell
      // never passed, leaving wheels coasting until a second rebound fault.
      Rig r; r.in.tilt=87.306f; r.prepare();
      r.in.tilt=86.19f; r.in.rate=-8.368f;
      r.in.arm_left=-1.640f; r.in.arm_right=1.614f;
      r.in.velocity_left=-3.323f; r.in.velocity_right=3.216f;
      r.in.wheel_left=3.123f; r.in.wheel_right=3.153f;
      r.tick(false); assert(r.lower.committed());
      r.in.arm_left=-1.85f; r.in.arm_right=1.85f;
      r.in.tilt=82.53f; r.in.rate=-38.775f;
      r.in.velocity_left=-.211f; r.in.velocity_right=.118f;
      for(int i=0;i<8;++i) r.tick(false);
      const float coast=r.lower.wheelCommand();
      struct Contact { float tilt,rate,lv,rv,lt,rt; };
      const Contact recorded[]={
        {81.896f,-19.615f,.081f,.081f,-.489f,.453f},
        {81.707f,1.212f,-.052f,.042f,-.409f,.377f},
        {81.676f,6.867f,.023f,-.235f,-.175f,.010f},
        {81.797f,8.649f,.292f,-.348f,.110f,-.207f},
        {82.018f,8.964f,.250f,-.408f,.051f,-.228f}
      };
      float previous=coast;
      for(const auto& x:recorded) {
        r.in.tilt=x.tilt;r.in.rate=x.rate;
        r.in.velocity_left=x.lv;r.in.velocity_right=x.rv;
        r.in.torque_left=x.lt;r.in.torque_right=x.rt;
        r.tick(false);
        assert(r.lower.active());
        assert(r.lower.wheelCommand()<previous);
        assert(previous-r.lower.wheelCommand()<=.16001f);   // 8 rad/s^2 x 20 ms (v14)
        previous=r.lower.wheelCommand();
      }
      assert(r.lower.supported() && r.lower.phase()==LowerPhase::Descending);
      r.in.rate=-2;const float first=r.lower.left();
      for(int i=0;i<40;++i) { r.in.tilt-=.1f;r.tick(); }
      assert(r.lower.left()>first+.1f && r.lower.phase()!=LowerPhase::Complete);
    }
    { // V8 physical catch: reversal inertia delays qualification, then a
      // small loaded rebound reaches 17deg/s and resets the old 12deg/s dwell.
      Rig r; r.fall(); r.in.tilt=83.572f; r.in.rate=-39.388f;
      r.in.arm_left=-1.827f; r.in.arm_right=1.817f;
      r.tick(false);
      struct Contact { float tilt,rate,left,right,lv,rv,lt,rt; };
      const Contact samples[]={
        {82.387f,-8.689f,-1.848f,1.839f,-.289f,.216f,-.453f,.421f},
        {82.231f,7.501f,-1.852f,1.843f,-.170f,.158f,-.527f,.406f},
        {82.390f,8.517f,-1.851f,1.837f,.006f,-.213f,-.179f,-.102f},
        {82.297f,4.400f,-1.846f,1.830f,.247f,-.253f,.095f,-.371f},
        {82.786f,16.999f,-1.838f,1.822f,.295f,-.499f,.290f,-.268f},
        {83.129f,13.180f,-1.829f,1.812f,.422f,-.425f,.146f,-.249f}
      };
      for(unsigned i=0;i<sizeof(samples)/sizeof(samples[0]);++i) {
        const auto& x=samples[i];r.in.tilt=x.tilt;r.in.rate=x.rate;
        r.in.arm_left=x.left;r.in.arm_right=x.right;
        r.in.velocity_left=x.lv;r.in.velocity_right=x.rv;
        r.in.torque_left=x.lt;r.in.torque_right=x.rt;r.tick(false);
        assert(r.lower.active());
        if(i<5) assert(!r.lower.supported());
      }
      assert(r.lower.supported() && r.lower.phase()==LowerPhase::Descending);
      assert(r.lower.armSpeed()==.30f); // Exit the faster impact-softening path.
    }
    { // The wider confirmation window is only for bounded, recently loaded
      // rocking. It cannot turn missing support or a large/high/late rebound
      // into a catch, nor waive the measured arm-return velocity requirements.
      for(int missing=0;missing<7;++missing) {
        Rig r;r.fall();r.in.tilt=82;r.in.rate=-6;
        r.in.velocity_left=.2f;r.in.velocity_right=-.2f;
        r.in.torque_left=.6f;r.in.torque_right=-.6f;r.tick();
        r.in.rate=17;
        if(missing==1) r.in.torque_left=0;
        if(missing==2) r.in.rate=20.01f;
        if(missing==3) r.in.tilt=83.51f;
        if(missing==4) r.now+=301;
        if(missing==5) r.in.velocity_left=.71f;
        if(missing==6) r.in.velocity_right=.11f;
        for(int i=0;i<4 && r.lower.active();++i) r.tick();
        assert(r.lower.supported()==(missing==0));
      }
    }
    { // A single two-arm impact followed by complete unloading cannot
      // qualify an 80ms support dwell using the 60ms observation grace.
      Rig r;r.fall();r.in.rate=0;r.in.velocity_left=r.in.velocity_right=0;
      r.in.torque_left=r.in.torque_right=.8f;r.tick();
      r.in.torque_left=r.in.torque_right=0;
      for(int i=0;i<10;++i) { r.tick();assert(!r.lower.supported()); }
    }
    { // First contact may be one arm much earlier. The real-time dwell
      // starts from BOTH contacts, not the old one-arm impact timestamp.
      Rig r;r.fall();r.in.rate=0;r.in.velocity_left=r.in.velocity_right=0;
      r.in.torque_left=.8f;r.in.torque_right=0;
      for(int i=0;i<10;++i) r.tick();
      r.in.torque_right=.8f;r.tick();
      r.in.torque_left=r.in.torque_right=0;
      for(int i=0;i<10;++i) { r.tick();assert(!r.lower.supported()); }
    }
    { // v14 handoff settle: physical 2026-11-28 run 2 committed at 2.04/5.61
      // rad/s; the right RS05 still read 6.08 one tick later while converging
      // on the upright controller's final 6.07 command. V13 aborted there.
      Rig r; r.in.tilt=87.885f; r.prepare();
      r.in.tilt=83.146f; r.in.rate=-18.97f; r.in.error=2.63f;
      r.in.arm_left=-1.671f; r.in.arm_right=1.639f;
      r.in.velocity_left=-3.24f; r.in.velocity_right=3.21f;
      r.in.wheel_left=2.04f; r.in.wheel_right=5.61f;
      r.tick(false);
      assert(r.lower.committed() && std::fabs(r.lower.wheelCommand()-3.825f)<.001f);
      r.in.tilt=82.78f; r.in.rate=-23.65f; r.in.wheel_left=2.31f; r.in.wheel_right=6.08f;
      r.tick(false); assert(r.lower.active());
      r.in.wheel_left=2.61f; r.in.wheel_right=4.81f; r.in.rate=-24.9f;
      r.tick(false); assert(r.lower.active());
      r.in.wheel_left=r.in.wheel_right=3.6f; r.in.rate=-30;
      for(int i=0;i<12;++i) r.tick(false);
      assert(r.lower.active());
      // After the 200 ms settle window the original immediate limit applies.
      r.in.wheel_right=6.01f; r.tick(false);
      assert(r.lower.phase()==LowerPhase::Fault && r.lower.wheelCommand()==0);
      assert(std::strcmp(r.lower.reason(),"lower_motion_limit")==0); }
    { // Within the window, overspeed must not persist for 60 ms ...
      Rig r; r.commit(); r.in.wheel_right=6.2f;
      r.tick(false); assert(r.lower.active());
      r.tick(false); assert(r.lower.active());
      r.tick(false); assert(r.lower.phase()==LowerPhase::Fault);
      assert(std::strcmp(r.lower.reason(),"lower_motion_limit")==0); }
    { // ... a dip below 6 restarts that timer ...
      Rig r; r.commit();
      for(float w:{6.2f,6.1f,5.9f,6.1f,6.05f}) { r.in.wheel_left=-w; r.tick(false); assert(r.lower.active()); }
    }
    { // ... and the hard ceiling still aborts on the first sample.
      Rig r; r.commit(); r.in.wheel_left=-7.51f; r.tick(false);
      assert(r.lower.phase()==LowerPhase::Fault);
      assert(std::strcmp(r.lower.reason(),"lower_motion_limit")==0); }
    { // v14 operator freshness: a Bluetooth pilot gap (2026-11-28 trial,
      // mid-descent) no longer ends the maneuver unless it reaches 200 ms.
      Rig r; r.in.operator_ok=false; assert(!r.lower.request(r.now,r.in,1.768f,-1.767f));
      r.in.operator_ok=true; r.catchFall();
      r.in.operator_ok=false;
      for(int i=0;i<9;++i) { r.tick(); assert(r.lower.phase()==LowerPhase::Descending); }
      r.in.operator_ok=true; r.tick(); assert(r.lower.phase()==LowerPhase::Descending);
      r.in.operator_ok=false;
      for(int i=0;i<9;++i) { r.tick(); assert(r.lower.active()); }  // timer restarted
      r.tick(); assert(r.lower.phase()==LowerPhase::Fault && r.lower.wheelCommand()==0);
      assert(std::strcmp(r.lower.reason(),"lower_operator_stale")==0); }
    { // Hardware health is still an immediate fault, with its own reason.
      Rig r; r.commit(); r.in.healthy=false; r.tick(false);
      assert(r.lower.phase()==LowerPhase::Fault);
      assert(std::strcmp(r.lower.reason(),"lower_invalid_feedback")==0); }
    { // v14: one vibration spike in preparation (trial 5: +15.1 deg/s) is
      // not a disturbance; two consecutive ticks are; tilt stays immediate.
      Rig r; r.prepare();
      r.in.rate=15.1f; r.tick(); assert(r.lower.phase()==LowerPhase::Reaching);
      r.in.rate=-5.8f; r.tick(); assert(r.lower.phase()==LowerPhase::Reaching);
      r.in.rate=-36; r.tick(); assert(r.lower.phase()==LowerPhase::Reaching);
      r.in.rate=-36; r.tick(); assert(r.lower.phase()==LowerPhase::Fault);       // forward: abort (v16b)
      assert(std::strcmp(r.lower.reason(),"lower_prepare_disturbed")==0 && !r.lower.canceled());
      Rig k; k.prepare(); k.in.rate=16; k.tick(); assert(k.lower.phase()==LowerPhase::Reaching);
      k.in.rate=16; k.tick(); assert(k.lower.phase()==LowerPhase::Canceling && k.lower.canceled());   // backward: cancel
      Rig b; b.prepare(); b.in.rate=0; b.in.tilt+=1.6f; b.tick();
      assert(b.lower.phase()==LowerPhase::Canceling && !b.lower.committed()); }
    { // v16 (2026-11-28 sigloss-4): a disturbance while the arms deploy returns
      // them to where they rested at 1 rad/s; the robot keeps balancing.
      Rig r; r.prepare();
      for(int i=0;i<8;++i) r.tick();
      const float deployed=r.in.arm_left; assert(deployed<-.3f && r.in.arm_right>.3f);
      r.in.rate=33; r.tick(); r.in.rate=43; r.tick();
      assert(r.lower.phase()==LowerPhase::Canceling && r.lower.overridesArms() && r.lower.active());
      assert(r.lower.armSpeed()==1.0f && r.lower.wheelCommand()==0 && !r.lower.committed());
      assert(r.lower.preparationSetpoint(80.f)==80.f);
      assert(r.lower.preparationSetpoint(95.f)==88.f);   // v16b: the reach cap stays while canceling
      r.in.rate=20;                                      // still moving: the cancel carries on
      float prev=r.lower.left(); int ticks=0;
      while(r.lower.active() && ticks<200) {
        r.tick(); ++ticks;
        assert(r.lower.left()>=prev && r.lower.left()-prev<=.0201f);   // bounded, monotonic return
        prev=r.lower.left();
      }
      assert(r.lower.phase()==LowerPhase::Complete && r.lower.canceled() && !r.lower.supported());
      assert(std::fabs(r.lower.left())<.001f && std::fabs(r.lower.right())<.001f);
      assert(ticks>=static_cast<int>(-deployed/.02f) && ticks<=static_cast<int>(-deployed/.02f)+3);
      assert(std::strcmp(r.lower.reason(),"lower_prepare_disturbed")==0);
      r.lower.reset(); r.in.rate=0; r.start(); assert(!r.lower.canceled()); }
    { // v16: before commit the motion limits cancel (the upright controller
      // still balances); in Stopping that ends the request at once.
      Rig r; r.prepare(); r.tick(); r.in.rate=70; r.tick();
      assert(r.lower.phase()==LowerPhase::Canceling);
      assert(std::strcmp(r.lower.reason(),"lower_motion_limit")==0);
      r.tick(); assert(r.lower.phase()==LowerPhase::Canceling);   // not re-judged while canceling
      Rig s; s.start(); s.tick(); s.in.tilt=120; s.tick();
      assert(s.lower.phase()==LowerPhase::Complete && s.lower.canceled() && !s.lower.overridesArms());
      // Hardware health still faults at once, canceling or not.
      Rig h; h.prepare(); h.in.rate=36; h.tick(); h.tick(); assert(h.lower.phase()==LowerPhase::Canceling);
      h.in.healthy=false; h.tick(); assert(h.lower.phase()==LowerPhase::Fault); }
    { // v16: arms that cannot return within 4 s still fault.
      Rig r; r.prepare();
      for(int i=0;i<8;++i) r.tick();
      r.in.rate=36; r.tick(); r.tick(false); assert(r.lower.phase()==LowerPhase::Canceling);
      for(int i=0;i<199;++i) { r.tick(false); assert(r.lower.phase()==LowerPhase::Canceling); }
      r.tick(false); r.tick(false);
      assert(r.lower.phase()==LowerPhase::Fault && std::strcmp(r.lower.reason(),"lower_cancel_timeout")==0); }
    { // v14 hop lowering (hybrid22-1, 2026-11-28): the arms were already at
      // -1.6 rad at commit and met the carpet ~80-100 ms later. With a 100 ms
      // first-load delay the impact was invisible and the +25 deg/s rebound
      // aborted as unsupported; it must count as a supported impact.
      Rig r; r.in.tilt=85.f; r.prepare();
      r.in.tilt=83.88f; r.in.rate=-7.9f; r.in.arm_left=-1.67f; r.in.arm_right=1.65f;
      r.in.velocity_left=-2.98f; r.in.velocity_right=3.12f; r.in.torque_left=.33f; r.in.torque_right=.01f;
      r.in.wheel_left=r.in.wheel_right=3.41f;
      r.tick(false); assert(r.lower.committed());
      struct Row { float tilt, rate, al, ar, vl, vr, tl, tr; };
      const Row rows[] = {
        {83.63f,-14.7f,-1.71f,1.70f,-1.38f,1.80f, .26f,-.06f},
        {82.96f,-20.1f,-1.76f,1.76f,-1.20f,1.28f, .11f, .05f},
        {82.44f,-29.1f,-1.80f,1.79f,-1.34f,1.57f, .08f, .12f},
        {81.68f,-28.6f,-1.83f,1.82f,-1.07f,1.21f,-.19f,-.01f},
        {81.41f, -2.8f,-1.84f,1.83f, -.38f, .49f,-.46f, .67f},   // impact, +80 ms
        {81.64f, 25.5f,-1.85f,1.84f, -.29f, .38f,-.34f, .48f},   // rebound
        {81.90f, 15.0f,-1.85f,1.84f, -.10f, .20f,-.40f, .45f},
        {82.00f,  5.0f,-1.85f,1.84f,  .05f,-.05f,-.42f, .44f},
      };
      for(const auto& x:rows) {
        r.in.tilt=x.tilt; r.in.rate=x.rate; r.in.arm_left=x.al; r.in.arm_right=x.ar;
        r.in.velocity_left=x.vl; r.in.velocity_right=x.vr; r.in.torque_left=x.tl; r.in.torque_right=x.tr;
        r.in.wheel_left=r.in.wheel_right=r.lower.wheelCommand();
        r.tick(false);
        assert(r.lower.active());
      }
    }
    { Rig r; r.prepare(); r.in.wheel_left=-6.2f; r.tick();
      assert(r.lower.phase()==LowerPhase::Fault && !r.lower.committed());   // wheel limit: abort
      assert(std::strcmp(r.lower.reason(),"lower_prepare_disturbed")==0); }
    { // v16b replay, 2026-11-29 drive-s075b: arms 1.67 rad out, body departing
      // forward (tilt 82.9 vs 85.5 prepare, error +2.6), wheels pass 6 rad/s.
      // v16 canceled and ran the robot 1.2 m forward; this must abort.
      Rig r; r.in.tilt=85.5f; r.prepare();
      r.in.arm_left=-1.67f; r.in.arm_right=1.67f; r.in.velocity_left=r.in.velocity_right=0;
      r.in.tilt=82.9f; r.in.rate=-9.4f; r.in.error=2.56f; r.in.wheel_left=6.10f; r.in.wheel_right=6.05f;
      r.tick(false);
      assert(r.lower.phase()==LowerPhase::Fault && !r.lower.canceled());
      // A backward tip with the arms already past 1 rad also aborts.
      Rig b; b.in.tilt=85.5f; b.prepare();
      b.in.arm_left=-1.2f; b.in.arm_right=1.2f; b.in.rate=33; b.tick(false); b.in.rate=43; b.tick(false);
      assert(b.lower.phase()==LowerPhase::Fault && !b.lower.canceled());
      // A cancel that starts chasing the body (wheel > 8 or error > 6) aborts.
      Rig c; c.prepare(); c.in.rate=36; c.tick(); c.tick(); assert(c.lower.phase()==LowerPhase::Canceling);
      c.in.rate=0; c.in.error=6.5f; c.tick(); assert(c.lower.phase()==LowerPhase::Fault);
      assert(std::strcmp(c.lower.reason(),"lower_cancel_unstable")==0); }
    { Rig r; r.prepare();
      for(int i=0;i<802 && r.lower.active();++i) { r.tick(false); assert(std::fabs(r.lower.left()-r.in.arm_left)<=.24001f); }
      assert(r.lower.phase()==LowerPhase::Complete && r.lower.canceled() && !r.lower.committed());
      assert(std::strcmp(r.lower.reason(),"lower_prepare_timeout")==0); }
    { Rig r; r.in.wheel_left=20; r.start();
      for(int i=0;i<702;++i) r.tick();
      assert(r.lower.phase()==LowerPhase::Complete && !r.lower.committed());
      assert(std::strcmp(r.lower.reason(),"lower_stop_timeout")==0); }
    { Rig r; assert(r.lower.request(r.now,r.in,-1.77f,1.77f));
      for(int i=0;i<100;++i) r.tick(); assert(r.lower.left()>0 && r.lower.right()<0); }
    for(int fault=0;fault<4;++fault) {
      Rig r; r.catchFall();
      if(fault==0) r.in.healthy=false;
      if(fault==1) r.in.rate=-70;
      if(fault==2) r.in.wheel_left=6.1f;
      if(fault==3) r.in.arm_left=nan;
      r.tick(false); assert(r.lower.phase()==LowerPhase::Fault && r.lower.wheelCommand()==0); }
    { // Successful v7 descent spent 11.37s tracking its slow targets with
      // <=0.021rad error. V8 advances supported targets 50% faster, while
      // preserving the motor cap and rate pause through a recorded disturbance.
      Rig r; r.catchFall(); r.in.rate=-6.7f;
      const float start=r.lower.left();
      for(int i=0;i<50;++i) { r.in.tilt-=.14f; r.tick(); }
      assert(r.lower.left()>start+.235f && r.lower.left()<start+.245f);
      assert(r.lower.armSpeed()==.30f);
      const float held=r.lower.left();
      for(float rate:{-22.752f,-12.01f,7.684f}) {
        r.in.rate=rate; r.tick(false);
        assert(r.lower.active() && r.lower.left()==held);
      }
      r.in.rate=-6.7f; r.tick(); assert(r.lower.left()>held);
    }
    { Rig r; r.catchFall(); const float held=r.lower.left(); r.in.rate=-20; r.tick(false);
      assert(r.lower.left()==held); }
    { Rig r; r.catchFall(); r.in.rate=-30; r.in.torque_left=r.in.torque_right=0;
      for(int i=0;i<5;++i) r.tick(false);
      assert(r.lower.phase()==LowerPhase::Fault);
      assert(std::strcmp(r.lower.reason(),"lower_support_lost")==0); }
    { Rig r; r.catchFall();
      for(int i=0;i<151;++i) r.tick(); assert(r.lower.phase()==LowerPhase::Fault);
      assert(std::strcmp(r.lower.reason(),"lower_descent_timeout")==0); }
    { Rig r; r.catchFall();
      for(int i=0;i<600 && r.lower.phase()!=LowerPhase::Retracting;++i) {
        r.in.tilt=std::max(0.f,r.in.tilt-.2f); r.in.rate=r.in.tilt>0?-10:0; r.tick();
      }
      assert(r.lower.phase()==LowerPhase::Retracting);
      for(int i=0;i<300 && r.lower.active();++i) r.tick();
      assert(r.lower.phase()==LowerPhase::Complete && r.lower.supported());
      assert(std::strcmp(r.lower.reason(),"lower_complete")==0); }
    for(float ref:{-5.5f,0.f}) { // flat is judged against the measured flat reference
      Rig r; r.in.flat_ref=-5.5f; r.catchFall();
      for(int i=0;i<600 && r.lower.phase()!=LowerPhase::Retracting;++i) {
        r.in.tilt=std::max(-5.5f,r.in.tilt-.2f); r.in.rate=r.in.tilt>-5.5f?-10:0; r.tick();
      }
      assert(r.lower.phase()==LowerPhase::Retracting);
      r.in.flat_ref=ref;
      for(int i=0;i<400 && r.lower.active();++i) r.tick();
      if(ref<0) assert(r.lower.phase()==LowerPhase::Complete && std::strcmp(r.lower.reason(),"lower_complete")==0);
      else assert(r.lower.phase()==LowerPhase::Fault && std::strcmp(r.lower.reason(),"lower_retract_timeout")==0);
    }
    { Rig r; r.in.flat_ref=40.f; r.catchFall();   // bounded: a bad reference cannot call 30 deg flat
      for(int i=0;i<200;++i) { r.in.tilt=30; r.in.rate=0; r.tick(); }
      assert(r.lower.phase()!=LowerPhase::Retracting && r.lower.phase()!=LowerPhase::Complete); }
    { // Command/feedback sign disagreement is tolerated briefly, then aborts.
      Rig r; r.commit(); r.in.rate=0;
      for(int i=0;i<15;++i) r.tick();
      assert(r.lower.wheelCommand()<-.3f); r.in.wheel_left=.8f;
      for(int i=0;i<4;++i) { r.tick(false); assert(r.lower.active()); }
      r.tick(false); assert(std::strcmp(r.lower.reason(),"lower_wheel_direction")==0);
    }
    // The actual fast sender uses this stricter fall-owner freshness/command
    // gate. It does not affect ordinary balance or pilot driving.
    for(float command:{-6.f,-2.f,-.4f,0.f,.65f,2.f,6.f}) {
      auto fresh=lowerWheelCommand(command,100); assert(!fresh.fault && fresh.value==command);
      auto stale=lowerWheelCommand(command,101); assert(stale.fault && stale.value==0);
    }
    for(float bad:{nan,6.1f,-6.1f,std::numeric_limits<float>::infinity()}) {
      auto out=lowerWheelCommand(bad,0); assert(out.fault && out.value==0);
    }
    std::cout << "Lowering checks passed: prepare, v14 handoff settle and operator debounce, deliberate forward departure, measured catch, independent arm hold, missed/false catch, faults, deadlines/rollover, landing and fast sender gate\n";
}
