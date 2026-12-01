// A deliberately simple output-dependent plant, NOT a calibrated motor model.
// A wheel can lose traction after initially producing the signed movement proof.
#include <cassert>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include "continuous_wheel_control.h"
using Drive = ContinuousWheelControl;
using Mode = Drive::Mode;
using Pins = Drive::PinMode;
constexpr Drive::LoadedProfile profile{
    {0.000990f, 115, 170}, {0.000994f, 95, 135},
    180, 205, 235, 5, 20, 450, 15, 180,
#ifndef SIE_V163_BASELINE
    165,
#endif
    0.140f, 0.090f, 100.f, 40.f, 0.2f, 0.025f,
    1.5f, 0.025f, 4000.f, 60, 100, 300,
};
struct PlantWheel {
  int launch_pwm, sustain_pwm, direction;
  bool moving = false, dropout = false, jam = false, lost = false;
  int ticks = 0, after_loss_pwm = 0;
  int ticks_per_step = 1;
  int step(Drive::WheelOutput output) {
    if (output.mode != Pins::DRIVE || output.pwm * direction <= 0) {
      moving = false;
      return 0;
    }
    if (dropout && !lost && ticks >= 25) {
      lost = true;
      moving = false;
    }
    const int pwm = std::abs(output.pwm);
    if (lost) {
      if (pwm > after_loss_pwm) after_loss_pwm = pwm;
      if (jam) return 0;
    }
    if (!moving && pwm >= (lost ? 225 : launch_pwm)) moving = true;
    if (moving && pwm < sustain_pwm) moving = false;
    if (!moving) return 0;
    ticks += ticks_per_step;
    return direction * ticks_per_step;
  }
};
struct Rig {
  Drive drive;
  uint64_t now = 100;
  WheelEncoderTotals sample{100000, {}, {}};
  explicit Rig(bool loaded) : drive(loaded ? &profile : nullptr) {
    assert(drive.enter(now, drive.epoch(), now + 250));
    for (int i=0; i<26; ++i) tick(0,0);
    assert(drive.arm(now, drive.epoch(), now + 250));
  }
  void tick(int r, int l) {
    now += 20;
    sample.monotonicUs += 20000;
    sample.right.ticks += r;
    sample.left.ticks += l;
    drive.tick(now, &sample);
    if (drive.output().right.mode == Pins::DRIVE || drive.output().left.mode == Pins::DRIVE)
      drive.noteDriveApplied();
  }
  void command(int r, int l) {
    assert(drive.target(now, drive.epoch(), drive.sequence()+1, now+250, r,l));
  }
};
void no_start() {
  Rig rig(false); // The v16.2 160-PWM PI law, with modelled real drive outputs.
  PlantWheel right{215,170,1}, left{225,135,1};
  for (int i=0;i<80 && rig.drive.mode()==Mode::ARMED;++i) {
    if (i%3==0) rig.command(81,80);
    const auto out=rig.drive.output();
    rig.tick(right.step(out.right),left.step(out.left));
  }
  assert(rig.drive.mode()==Mode::FAULT && !strcmp(rig.drive.reason(),"WHEEL_PROGRESS_MISSING"));
  assert(right.ticks==0 && left.ticks==0);
  printf("160_PWM model: %s, R=%d L=%d\n",rig.drive.reason(),right.ticks,left.ticks);
}
void loaded_start() {
  Rig rig(true);
  PlantWheel right{215,170,1}, left{225,135,1};
  // 100 ticks/s under drive is an illustrative rolling model, not a
  // measured plant. Movement depends on applied PWM, not velocity demand.
  right.ticks_per_step = left.ticks_per_step = 2;
  for (int i=0;i<60 && rig.drive.mode()==Mode::ARMED;++i) {
    if(i%3==0) rig.command(81,80);
    const auto out=rig.drive.output();
    rig.tick(right.step(out.right),left.step(out.left));
  }
  assert(rig.drive.mode()==Mode::ARMED && right.ticks>=15 && left.ticks>=15);
  printf("loaded forward: R=%d L=%d\n",right.ticks,left.ticks);
}
void pivot(bool right_loss, bool jam, bool stop, bool silence) {
  Rig rig(true);
  const int rs=right_loss?-1:1, ls=-rs;
  PlantWheel right{215,165,rs}, left{225,165,ls};
  PlantWheel &affected=right_loss?right:left;
  affected.dropout=true; affected.jam=jam;
  uint64_t plateau=0;
  bool interrupted=false;
  for(int i=0;i<110 && rig.drive.mode()==Mode::ARMED;++i) {
    if (i%3==0 && !(silence && interrupted)) rig.command(51*rs,51*ls);
    const auto out=rig.drive.output();
    const int r=right.step(out.right), l=left.step(out.left);
    rig.tick(r,l);
    if(affected.lost && !plateau) plateau=rig.now;
    if(plateau && rig.now-plateau>=(silence?20U:100U) && !interrupted && (stop||silence)) {
      interrupted=true;
      if(stop) rig.drive.priorityStop(rig.now);
    }
  }
  assert(plateau && affected.ticks>=25);
  printf("pivot %s %s: %s R=%d L=%d post-drop max PWM=%d\n",
         right_loss?"RIGHT":"LEFT",jam?"jam":"load",rig.drive.reason(),right.ticks,left.ticks,affected.after_loss_pwm);
  if(stop||silence) {
    assert(interrupted && rig.drive.mode()!=Mode::ARMED);
    assert(!strcmp(rig.drive.reason(),stop?"STOP_REQUESTED":"COMMAND_WATCHDOG"));
    assert(rig.drive.output().right.mode==Pins::BRAKE && rig.drive.output().left.mode==Pins::BRAKE);
    return;
  }
#ifdef SIE_V163_BASELINE
  assert(rig.drive.mode()==Mode::FAULT && !strcmp(rig.drive.reason(),"WHEEL_PROGRESS_MISSING"));
  assert(affected.ticks==25 && affected.after_loss_pwm<225);
#else
  if(jam) {
    assert(rig.drive.mode()==Mode::FAULT && !strcmp(rig.drive.reason(),"WHEEL_PROGRESS_MISSING"));
    assert(!strcmp(rig.drive.faultWheel(),right_loss?"RIGHT":"LEFT"));
    assert(affected.ticks==25 && rig.now-plateau<=300);
    const auto &snapshot = rig.drive.faultSnapshot();
    const auto &wheel = right_loss ? snapshot.right : snapshot.left;
    assert(wheel.recovering && wheel.no_progress_ms >= 300);
    assert(std::abs(wheel.last_drive_pwm) == 235);
  } else {
    assert(rig.drive.mode()==Mode::ARMED && affected.ticks>40);
    assert(affected.after_loss_pwm>=225 && affected.after_loss_pwm<=235);
  }
#endif
}
#ifndef SIE_V163_BASELINE
void neutral() {
  Rig rig(true);
  rig.command(81,80);
  rig.tick(0,0);
  const auto epoch = rig.drive.epoch();
  for(int i=0;i<60;++i) {
    rig.command(0,0);
    rig.tick(0,0);
    assert(rig.drive.mode()==Mode::ARMED && rig.drive.epoch()==epoch);
    assert(rig.drive.output().right.mode==Pins::BRAKE && rig.drive.output().left.mode==Pins::BRAKE);
  }
  rig.command(81,80);
  rig.tick(0,0);
  assert(rig.drive.mode()==Mode::ARMED && rig.drive.output().right.pwm==180);
  // Repeated fresh neutral must not postpone the inherited settle protection.
  for(int i=0;i<60;++i) {
    rig.command(0,0);
    rig.tick(1,1);
  }
  assert(rig.drive.mode()==Mode::FAULT && !strcmp(rig.drive.reason(),"STOP_SETTLE_TIMEOUT"));
}
#endif
// Replay real accepted mutations on a NEW boot/epoch in the illustrative
// plant. Host receipt time is quantized to the 20 ms simulated control tick;
// no old lease or boot identifier is reused. Not a physical trajectory replay.
void trace(bool loaded, bool dropout, bool expect_fault) {
  Rig rig(loaded);
  PlantWheel right{215,170,1}, left{225,135,1};
  right.ticks_per_step = left.ticks_per_step = 2;
  int end_us = 0, event_count = 0;
  assert(std::scanf("%d %d", &end_us, &event_count)==2);
  struct Event {int us, op, r,l;};
  Event events[64]{};
  assert(event_count>0 && event_count<=64);
  for(int i=0;i<event_count;++i)
    assert(std::scanf("%d %d %d %d",&events[i].us,&events[i].op,&events[i].r,&events[i].l)==4);
  int j=0;
  bool pivoting=false;
  for(int us=0;us<=end_us+20000 && rig.drive.mode()!=Mode::FAULT;us+=20000) {
    while(j<event_count && events[j].us<=us) {
      const auto &e=events[j++];
      if(e.op==1) {
        if(j!=1) assert(rig.drive.arm(rig.now,rig.drive.epoch(),rig.now+250));
      } else if(e.op==2) {
        if(e.r*e.l<0 && !pivoting) {
          pivoting=true;
          right=PlantWheel{215,165,e.r>0?1:-1};
          left=PlantWheel{225,165,e.l>0?1:-1};
          left.dropout=dropout;
        }
        rig.command(e.r,e.l);
      } else if(e.op==3) {
        rig.drive.priorityStop(rig.now);
      } else assert(false);
    }
    const auto out=rig.drive.output();
    rig.tick(right.step(out.right),left.step(out.left));
  }
  printf("actual command trace model: %s consumed=%d/%d R=%d L=%d PWM_after_loss=%d\n",
         rig.drive.reason(),j,event_count,right.ticks,left.ticks,left.after_loss_pwm);
  if(expect_fault) {
    assert(rig.drive.mode()==Mode::FAULT && !strcmp(rig.drive.reason(),"WHEEL_PROGRESS_MISSING"));
  } else {
    assert(j==event_count && rig.drive.mode()==Mode::ARMED);
    assert(right.ticks>=15 && left.ticks>=15);
    if(dropout) assert(pivoting && left.lost && left.ticks>25);
  }
}

int main(int argc,char **argv) {
  assert(argc==2);
  if(!strcmp(argv[1],"no_start")) no_start();
  else if(!strcmp(argv[1],"loaded_start")) loaded_start();
  else if(!strcmp(argv[1],"pivot_left")) pivot(false,false,false,false);
  else if(!strcmp(argv[1],"pivot_right")) pivot(true,false,false,false);
  else if(!strcmp(argv[1],"jam_left")) pivot(false,true,false,false);
  else if(!strcmp(argv[1],"jam_right")) pivot(true,true,false,false);
  else if(!strcmp(argv[1],"stop")) pivot(false,true,true,false);
  else if(!strcmp(argv[1],"watchdog")) pivot(false,true,false,true);
  else if(!strcmp(argv[1],"trace_old_start")) trace(false,false,true);
  else if(!strcmp(argv[1],"trace_loaded_start")) trace(true,false,false);
#ifdef SIE_V163_BASELINE
  else if(!strcmp(argv[1],"trace_pivot")) trace(true,true,true);
#else
  else if(!strcmp(argv[1],"trace_pivot")) trace(true,true,false);
#endif
#ifndef SIE_V163_BASELINE
  else if(!strcmp(argv[1],"neutral")) neutral();
#endif
  else return 2;
}
