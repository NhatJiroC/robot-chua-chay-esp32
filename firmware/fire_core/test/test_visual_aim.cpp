#include "../fire_core.h"
#include <initializer_list>
#include <stdio.h>

static int failures=0, checks=0;
#define VERIFY(c) do { ++checks; if(!(c)) {++failures; printf("FAIL line %d: %s\n",__LINE__,#c);} } while(0)

struct Fixture {
  fc::Core c; uint32_t t=1000, seq=0;
  bool sensors=true;
  Fixture() { c.cfg.camTransitMaxMs=0; c.requestMode(fc::MODE_AUTO,t); }
  fc::Output step(bool camera=true,float x=0,float y=0,float sonar=30,bool fire=true,bool imageOk=true) {
    fc::FlameSample f={{4095,(uint16_t)(sensors ? 1000 : 4095),4095},true};
    fc::SmokeSample s={(int16_t)(sensors ? 600 : 300),300,true,true}; fc::SonarSample so={sonar,true};
    c.onFlame(f,t); c.onSmoke(s,t); c.onSonar(so,t);
    if(camera && t%100==0) { fc::CameraPacket p={1,++seq,imageOk,fire,x,y,0}; c.onCamera(p,t); }
    fc::Output out=c.step(t); t+=20; return out;
  }
};

int main() {
  { // One centered frame cannot be counted again at every 20 ms step.
    Fixture f; fc::Output o;
    do{o=f.step();}while(o.state!=fc::ST_AIM && f.t<5000);
    VERIFY(o.state==fc::ST_AIM);
    for(int i=0;i<25;++i) {o=f.step(false);VERIFY(!o.pump);VERIFY(o.aimFrames<=1);}
    uint32_t seqBefore=f.seq; bool fired=false;
    for(int i=0;i<30;++i) {o=f.step();if(o.pump){fired=true;break;}}
    VERIFY(fired);VERIFY(o.aimFrames>=3);VERIFY(f.seq-seqBefore>=2);
  }
  { // Two other votes cannot substitute for camera centering in this mode.
    Fixture f;
    for(int i=0;i<150;++i) VERIFY(!f.step(false).pump);
  }
  { // A vertical target beyond the configured range must not provoke body-spin loops.
    Fixture f; f.c.configureServos(0,0,-15,-5,-10,f.t);
    fc::Output o;
    for(int i=0;i<600;++i) {o=f.step(true,0,.8f);VERIFY(!o.pump);VERIFY(o.tiltDeg<=-5 && o.tiltDeg>=-15);}
    VERIFY(o.state==fc::ST_AIM);VERIFY(o.reason==fc::R_TILT_LIMIT);
    VERIFY(o.block&fc::B_TILT_LIMIT);VERIFY(o.tiltLimited);
  }
  { // Follow height while approaching; no home-reset on every approach cycle.
    Fixture f; fc::Output o; float target=8;
    bool approached=false, trackedWhileFar=false, fired=false;
    for(int i=0;i<600;++i) {
      float err=tanf((target-f.c.output().tiltDeg)*.0174532925f)/tanf(22.5f*.0174532925f);
      o=f.step(true,0,fc::clampf(err,-.95f,.95f),i<250?100.f:30.f);
      if(o.state==fc::ST_APPROACH) {approached=true;if(o.tiltDeg>0)trackedWhileFar=true;}
      if(o.pump){fired=true;break;}
    }
    VERIFY(approached);VERIFY(trackedWhileFar);VERIFY(fired);VERIFY(fc::absf(o.tiltDeg-target)<3);
  }
  { // Reapplying identical servo geometry must not prevent settling forever.
    Fixture f; f.c.configureServos(0,0,-30,30,-10,f.t);
    fc::Output o; bool fired=false;
    for(int i=0;i<150;++i) {
      f.c.configureServos(0,0,-30,30,-10,f.t);
      o=f.step();if(o.pump){fired=true;break;}
    }
    VERIFY(fired);
  }
  { // The image is independent of nozzle tilt. A constant error is an absolute setpoint.
    Fixture linked;
    linked.c.configureServos(0, 0, -25, 5, -10, linked.t);
    Fixture f;
    f.c.cfg.cameraFollowsTilt = false;
    f.c.cfg.fixedCameraCenterTiltDeg = -10.f;
    f.c.configureServos(0, 0, -25, 5, -10, f.t);
    const float expected = -10.f + atanf(-.22f * tanf(.392699082f)) * 57.2957795f;
    bool pumped = false;
    fc::Output o;
    for (int i = 0; i < 3250; ++i) {
      linked.step(true, 0, -.22f);
      o = f.step(true, 0, -.22f);
      pumped |= o.pump;
    }
    VERIFY(fabsf(linked.c.output().tiltDeg + 25.f) < .2f);
    VERIFY(!pumped);
    VERIFY(o.block & fc::B_CAMERA_MOUNT);
    VERIFY(o.aimFrames >= 3);
    VERIFY(fabsf(o.tiltDeg - expected) < .2f);
    VERIFY(o.tiltDeg > -25.f);
    // The target returns to the crosshair. The reference is the calibrated nozzle angle.
    for (int i = 0; i < 100; ++i) o = f.step();
    VERIFY(fabsf(o.tiltDeg + 10.f) < .2f);
  }
  { // Successful aim still needs fresh frames after the nozzle settles and a calibrated mount.
    Fixture f;
    f.c.cfg.cameraFollowsTilt = false;
    f.c.cfg.fixedCameraPitchCalibrated = true;
    f.c.cfg.fixedCameraCenterTiltDeg = -8.f;
    bool fired = false;
    for (int i = 0; i < 150; ++i) {
      const auto o = f.step(true, 0, .2f);
      if (o.pump) {
        VERIFY(o.aimFrames >= f.c.cfg.aimStableFrames);
        VERIFY(o.tiltDeg > -8.f && o.tiltDeg < 0.f);
        fired = true;
        break;
      }
    }
    VERIFY(fired);
  }
  { // Installed camera mount: cropped range, polarity from manual mapping and lost-frame hold.
    Fixture f;
    f.sensors = false;
    f.c.cfg.cameraFollowsTilt = false;
    f.c.cfg.fixedCameraPitchSign = -1;
    f.c.cfg.fixedCameraPreviewDeg = 5.f;
    f.c.configureServos(0, 0, -25, 5, -10, f.t);
    fc::Output o;
    for (int i = 0; i < 100; ++i) o = f.step(true, 0, -.72f);
    VERIFY(fabsf(o.tiltDeg + 5.f) < .2f);
    VERIFY(o.camVote && o.votes == 1 && !o.left && !o.right && !o.pump);
    for (int i = 0; i < 45; ++i) {
      o = f.step(true, 0, 0, 30, false, false);
      VERIFY(fabsf(o.tiltDeg + 5.f) < .2f);
      VERIFY(!o.camVote && !o.votes && !o.aimFrames && !o.left && !o.right && !o.pump);
    }
    for (int i = 0; i < 29; ++i) o = f.step(true, 0, 0, 30, false, true);
    VERIFY(fabsf(o.tiltDeg + 10.f) < .2f);
    for (int i = 0; i < 60; ++i) o = f.step(true, 0, .8f);
    VERIFY(fabsf(o.tiltDeg + 15.f) < .2f);
    VERIFY(o.camVote && !o.pump);
  }
  for (const float distance : {24.f, 30.f, 34.f}) {
    Fixture f;
    f.c.cfg.cameraFollowsTilt = false;
    f.c.cfg.fixedCameraPitchCalibrated = true;
    f.c.cfg.fixedCameraCenterTiltDeg = -8.f;
    f.c.cfg.fixedCameraRangeCm = 30.f;
    bool fired = false, tooNear = false;
    for (int i = 0; i < 200; ++i) {
      const auto o = f.step(true, 0, 0, distance);
      fired |= o.pump;
      tooNear |= (o.block & fc::B_MOUNT_RANGE) != 0;
      if (distance < 28.f) VERIFY(!o.left && !o.right);
    }
    VERIFY(fired == (distance == 30.f)); VERIFY(tooNear == (distance == 24.f));
  }
  printf("visual aim: %d/%d checks passed\n",checks-failures,checks);
  return failures?1:0;
}
