// Exercises the real controller with fake feedback and UART.
#include "../../src/ArmControl.cpp"
#include <cassert>
uint32_t fakeNow=1000;
Console Serial;
int fakePositions[7]={0,500,600,600,600,0,600};
int failedId=-1, sends=0;
int frozenId=-1, statusErrorId=-1;
int fakeGripperLoad=0;
void cmd(const char *s) { char b[160]; strcpy(b,s); command(b); }
void ticks(int n) { while(n--) { fakeNow+=20; armTick(); } }
int main() {
  assert(manualScale(1600.0f/32768)==0);
  failedId=3; armBegin(); ticks(110); assert(!armed && sends==0);
  failedId=-1;
  fakePositions[2]=533; fakePositions[3]=1023; // Outside configured/EPROM limits.
  ticks(110);
  armPublishGamepad(0,0,0,false,false,false,false);
  ticks(30); assert(armed && !faulted);
  assert(target[1]==533 && target[2]==1023); // No boot snap to configured range.
  armPublishGamepad(0,1,1,false,false,false,false);
  ticks(10); assert(target[1]==533 && target[2]<1023 && armed); // Outward blocked, inward allowed.
  armPublishGamepad(0,-1,0,false,false,false,false);
  ticks(30); assert(target[1]>555 && !faulted);
  // Hold past minimum for seconds: no hidden target below 555, no velocity windup.
  armPublishGamepad(0,1,0,false,false,false,false);
  ticks(200); assert(target[1]==555 && velocity[1]==0 && armed);
  armPublishGamepad(0,-1,0,false,false,false,false);
  ticks(1); assert(target[1]>555 && velocity[1]>0 && !faulted);
  ticks(200); assert(target[1]==1003 && velocity[1]==0);
  armPublishGamepad(0,1,0,false,false,false,false);
  ticks(1); assert(target[1]<1003 && velocity[1]<0);
  servoMin[1]=570; // A tighter EEPROM limit wins over configured min=555.
  ticks(200); assert(target[1]==570 && velocity[1]==0 && !faulted);
  armPublishGamepad(0,-1,0,false,false,false,false);
  ticks(1); assert(target[1]>570);
  armPublishGamepad(1,0,0,false,false,false,false);
  ticks(150); assert(target[0]==1003 && velocity[0]==0 && !faulted);
  armPublishGamepad(-1,0,0,false,false,false,false);
  ticks(1); assert(target[0]<1003 && source==Source::Manual);
  // Sustained loss, servo status, lag and loop delay must not latch manual fault.
  failedId=3; statusErrorId=2; frozenId=1;
  ticks(100); assert(armed && !faulted);
  float before=target[0]; fakeNow+=500; armTick();
  assert(armed && !faulted && fabsf(target[0]-before)<=20.01f);
  armPublishGamepad(0,0,0,false,false,false,true); ticks(1);
  assert(!slow && armed);
  armPublishGamepad(0,0,0,false,false,false,false); ticks(30);
  // A blocked gripper keeps its commanded goal; next A reverses without Home.
  frozenId=6;
  armPublishGamepad(0,0,0,false,false,true,false); ticks(300);
  assert(armed && !faulted && !gripping && target[4]==350);
  armPublishGamepad(0,0,0,false,false,false,false); ticks(1);
  armPublishGamepad(0,0,0,false,false,true,false); ticks(300);
  assert(armed && !gripping && target[4]==800);
  armPublishGamepad(0,0,0,false,false,false,false); ticks(1);
  armPublishGamepad(0,0,0,false,false,false,false,true); ticks(300);
  assert(target[4]==1023 && !gripping && gripService && armed);
  ticks(50); assert(target[4]==1023); // Holding B cannot toggle or reset.
  frozenId=-1; failedId=-1; statusErrorId=-1; fakePositions[6]=1023; ticks(5);
  cmd("disarm");
  armPublishGamepad(0,0,0,false,false,false,false); ticks(5); cmd("arm");
  ticks(10); assert(armed && target[4]==1023 && gripService); // No snap on rearm.
  armPublishGamepad(0,0,0,false,false,false,false); ticks(1);
  armPublishGamepad(0,0,0,false,false,true,false); ticks(300);
  assert(target[4]==800 && !gripService); // A exits service to open position.
  armPublishGamepad(0,0,0,false,false,false,false); ticks(1);
  armPublishGamepad(0,0,0,false,false,true,false); ticks(300);
  assert(target[4]==350);
  // Open, then close onto an object at raw650; signed load must use magnitude + 20 extra squeeze.
  armPublishGamepad(0,0,0,false,false,false,false); ticks(1);
  armPublishGamepad(0,0,0,false,false,true,false); ticks(150);
  assert(target[4]==800);
  frozenId=6; fakePositions[6]=650; fakeGripperLoad=-gripperContactLoad;
  armPublishGamepad(0,0,0,false,false,false,false); ticks(1);
  armPublishGamepad(0,0,0,false,false,true,false); ticks(1);
  ticks(1); assert(gripLoadHits==1 && gripping);
  failedId=6; ticks(1); assert(gripLoadHits==0 && gripping); // Failed read cannot confirm contact.
  failedId=-1; ticks(1); assert(gripLoadHits==1);
  fakeGripperLoad=0; ticks(1); assert(gripLoadHits==0); // A lone load spike is ignored.
  fakeGripperLoad=-gripperContactLoad; ticks(2);
  assert(armed && !faulted && !gripping && !gripSenseActive && target[4]==630 && velocity[4]==0);
  ticks(30); assert(target[4]==630); // Hold, no automatic renewed squeeze.
  frozenId=-1;
  armPublishGamepad(0,0,0,false,false,false,false); ticks(1);
  armPublishGamepad(0,0,0,false,false,true,false); ticks(150);
  assert(target[4]==800 && !gripSenseActive); // Opening ignores load threshold.
  armPublishGamepad(0,0,0,false,false,false,false); ticks(1);
  armPublishGamepad(0,0,0,false,false,false,false,true); ticks(150);
  assert(target[4]==1023 && !gripSenseActive); // B service also ignores it.
  armPublishGamepad(0,0,0,false,false,false,false); ticks(1);
  armPublishGamepad(0,0,0,false,false,true,false); ticks(150);
  fakeGripperLoad=0;
  failedId=-1; statusErrorId=-1; frozenId=-1;
  // Console grip close / grip open & sanitizeAndDispatch checks.
  {
    char spaced[] = "  GRIP   CLOSE  ";
    sanitizeAndDispatch(spaced, strlen(spaced));
    assert(gripping && gripSenseActive && gripGoal==350);
    ticks(250);
    assert(!gripping && !gripSenseActive && target[4]==350);
    char openCmd[] = " grip open ";
    sanitizeAndDispatch(openCmd, strlen(openCmd));
    assert(gripping && !gripSenseActive && gripGoal==800);
    ticks(150);
    assert(!gripping && target[4]==800);
    cmd("grip service");
    assert(gripService && gripping && !gripSenseActive && gripGoal==1023);
    ticks(150);
    assert(!gripping && gripService && target[4]==1023);
    cmd("home"); // Auto rejects starting while ID6 is in 1023 service mode.
    assert(source==Source::Manual);
    cmd("grip open");
    assert(!gripService && gripping && gripGoal==800);
    ticks(150);
    assert(!gripping && !gripService && target[4]==800);
  }
  armGamepadDisconnected(); ticks(40); assert(source==Source::Hold);
  before=target[0];
  armPublishGamepad(1,0,0,false,false,false,false); ticks(30);
  assert(source==Source::Hold && target[0]==before);
  cmd("disarm"); ticks(30); assert(!armed);
  cmd("grip close"); assert(!gripping && !gripSenseActive); // Ignored when disarmed.
  // Torque off / free-move / torque on without snap-back.
  cmd("torque off"); assert(torqueDisabled && !armed);
  fakePositions[1]=520; fakePositions[2]=640; fakePositions[3]=580; fakePositions[4]=700; fakePositions[6]=750;
  cmd("torque on"); assert(!torqueDisabled && target[0]==520 && target[1]==640 && target[2]==580 && target[3]==700 && target[4]==750);
  cmd("torque off"); assert(torqueDisabled);
  fakePositions[1]=505; fakePositions[2]=610; fakePositions[3]=590; fakePositions[4]=650; fakePositions[6]=780;
  armPublishGamepad(0,0,0,false,false,false,false);
  cmd("arm"); assert(armed && !torqueDisabled && target[0]==505 && target[1]==610 && target[4]==780);
  cmd("disarm"); ticks(5); assert(!armed);
  cmd("telem"); assert(!armed && !faulted);
  // The optional AUTO path retains its own fault handling.
  fakePositions[1]=500; fakePositions[2]=600; fakePositions[3]=600;
  ticks(5); armPublishGamepad(0,0,0,false,false,false,false); cmd("arm");
  assert(armed); cmd("move 500 600 600 600 600"); assert(source==Source::Auto);
  failedId=3; ticks(25); assert(faulted && !armed);

  // Scan resets stale failure counters; Auto runs at autoSpeedFactor and tolerates small droop.
  failedId=-1;
  cmd("scan");
  for(int i=0;i<jointCount;++i) assert(feedback[i].failures==0);
  fakePositions[1]=503; fakePositions[2]=725; fakePositions[3]=599; fakePositions[4]=755; fakePositions[6]=800;
  ticks(5); cmd("arm"); assert(armed && !faulted);
  cmd("move 503 925 899 955 800");
  assert(source==Source::Auto && autoSeconds<2.2f);
  ticks(80);
  frozenId=2; fakePositions[2]=925-11; // 11 raw gravity droop (< autoReachTolerance=14) near target.
  ticks(60);
  assert(source==Source::Hold && !faulted);
  frozenId=-1;

  // Pick & Place completes even when a rigid object holds gripper 20 raw shy of squeezed target.
  cmd("arm"); assert(armed);
  cmd("pick 180 0 50 180 80 50 -50");
  assert(source==Source::Auto && ppTotal==6);
  bool simulatedContact=false, releasedObject=false;
  for(int stepTick=0; stepTick<1200 && source==Source::Auto; ++stepTick) {
    fakeNow+=20; armTick();
    if(ppCurrentStep==1 && ppState==PPState::Gripping && !simulatedContact) {
      frozenId=6; fakePositions[6]=650; fakeGripperLoad=-gripperContactLoad;
      simulatedContact=true;
    }
    if(ppCurrentStep==4 && ppState==PPState::Gripping && !releasedObject) {
      frozenId=-1; fakeGripperLoad=0;
      releasedObject=true;
    }
  }
  assert(simulatedContact && releasedObject);
  assert(!faulted && source==Source::Hold && ppCurrentStep==-1);

  // Test save 1..20, pick A to B (using point B's pitch), and home command.
  cmd("save 0"); cmd("save 21");
  assert(!savedPoints.points[0].valid);
  // Guide arm in torque-off free-move mode to save point 1 and point 2.
  cmd("torque off");
  float rawP1[4], rawP2[4];
  float p1Pitch = -40.0f, p2Pitch = -60.0f;
  assert(solveIK(180.0f, 0.0f, 50.0f, p1Pitch, rawP1));
  for(int i=0;i<4;++i) fakePositions[ids[i]]=lroundf(rawP1[i]);
  ticks(5);
  cmd("save 1");
  assert(savedPoints.points[0].valid && fabsf(savedPoints.points[0].x-180.0f)<2.0f && fabsf(savedPoints.points[0].z-50.0f)<2.0f);

  assert(solveIK(180.0f, 80.0f, 55.0f, p2Pitch, rawP2));
  for(int i=0;i<4;++i) fakePositions[ids[i]]=lroundf(rawP2[i]);
  ticks(5);
  cmd("save 2");
  assert(savedPoints.points[1].valid && fabsf(savedPoints.points[1].y-80.0f)<2.0f && fabsf(savedPoints.points[1].pitch-p2Pitch)<1.0f);
  cmd("points");

  // Empty point rejection
  cmd("arm"); assert(armed);
  cmd("pick 1 to 3");
  assert(source==Source::Manual);

  // pick 1 to 2 separates pitch: Step 1 uses point #1 pitch, Step 4 uses point #2 pitch.
  cmd("pick 1 to 2");
  assert(source==Source::Auto && ppTotal==6);
  float expectedPick[4], expectedPlace[4];
  float chkP1 = savedPoints.points[0].pitch, chkP2 = savedPoints.points[1].pitch;
  assert(solveIKAdaptive(savedPoints.points[0].x, savedPoints.points[0].y, savedPoints.points[0].z, chkP1, expectedPick));
  assert(solveIKAdaptive(savedPoints.points[1].x, savedPoints.points[1].y, savedPoints.points[1].z, chkP2, expectedPlace));
  for(int i=0;i<4;++i) {
    assert(fabsf(ppPath[1].raw[i]-expectedPick[i])<0.5f);
    assert(fabsf(ppPath[4].raw[i]-expectedPlace[i])<0.5f);
  }
  for(int stepTick=0; stepTick<1200 && source==Source::Auto; ++stepTick) {
    fakeNow+=20; armTick();
  }
  assert(!faulted && source==Source::Hold && ppCurrentStep==-1);

  // Low-to-High Pick & Place with extreme pitch difference (real RESULT case: pick 1 to 3).
  cmd("torque off");
  float rawReal1[4], rawReal3[4];
  assert(solveIK(213.0f, -2.5f, 27.0f, -69.7f, rawReal1));
  for(int i=0;i<4;++i) fakePositions[ids[i]]=lroundf(rawReal1[i]);
  ticks(5); cmd("save 1");
  assert(solveIK(50.1f, 206.5f, 283.0f, 4.3f, rawReal3));
  for(int i=0;i<4;++i) fakePositions[ids[i]]=lroundf(rawReal3[i]);
  ticks(5); cmd("save 3");

  // Start from upright 'stand' just like hardware logs.
  cmd("arm"); assert(armed);
  cmd("stand"); ticks(200);
  assert(!faulted && source==Source::Hold);

  cmd("arm"); assert(armed);
  cmd("pick 1 to 3");
  assert(source==Source::Auto && ppTotal==6);
  // Hover Pick (Step 0) must lean shoulder J2 forward (>800) with downward pitch, not freeze upright (~728).
  assert(ppPath[0].plannedZ > 60.0f && ppPath[0].plannedZ < 75.0f);
  assert(fabsf(ppPath[0].plannedPitch - (-69.7f)) < 2.0f && ppPath[0].raw[1] > 800.0f);
  // Pick (Step 1) keeps downward wrist (J4>800), not contorted down near min limit (~492).
  assert(fabsf(ppPath[1].plannedPitch - (-69.7f)) < 2.0f && ppPath[1].raw[3] > 800.0f);
  // Lift (Step 2) maintains pick pitch while lifting higher than Step 0.
  assert(fabsf(ppPath[2].plannedPitch - (-69.7f)) < 2.0f && ppPath[2].plannedZ >= ppPath[0].plannedZ);
  // Hover Place (Step 3) & Retract (Step 5) never dip below high Place Z=283mm.
  assert(ppPath[3].plannedZ >= 282.5f && fabsf(ppPath[3].plannedPitch - 4.3f) < 2.0f);
  assert(ppPath[4].plannedZ >= 282.5f && fabsf(ppPath[4].plannedPitch - 4.3f) < 2.0f);
  assert(ppPath[5].plannedZ >= 282.5f && fabsf(ppPath[5].plannedPitch - 4.3f) < 2.0f);
  for(int stepTick=0; stepTick<1600 && source==Source::Auto; ++stepTick) {
    fakeNow+=20; armTick();
  }
  assert(!faulted && source==Source::Hold && ppCurrentStep==-1);

  // High-to-Low reverse (pick 3 to 1) stays above shelf on Pick and clears table above Z1=27mm on Place.
  cmd("arm"); assert(armed);
  cmd("pick 3 to 1");
  assert(source==Source::Auto && ppTotal==6);
  assert(ppPath[0].plannedZ >= 282.5f && ppPath[2].plannedZ >= 282.5f);
  assert(ppPath[3].plannedZ >= 65.0f && ppPath[5].plannedZ >= 65.0f);
  for(int stepTick=0; stepTick<1600 && source==Source::Auto; ++stepTick) {
    fakeNow+=20; armTick();
  }
  assert(!faulted && source==Source::Hold && ppCurrentStep==-1);

  // 8-arg Pick & Place across an 80-deg pitch flip guards mid-segment sag (no plunging below table).
  PickPlaceWaypoint flipPath[6];
  int minL5[5], maxL5[5];
  for(int i=0;i<5;++i) { minL5[i]=lowerLimit(i); maxL5[i]=upperLimit(i); }
  assert(generatePickAndPlacePath(180.0f, 0.0f, 20.0f, -70.0f,
                                  180.0f, 0.0f, 20.0f, 10.0f, flipPath, minL5, maxL5) == 6);
  for(int s=0; s<5; ++s) {
    for(int q=1; q<=3; ++q) {
      float u=0.25f*q, interp[4], mx, my, mz, mp;
      for(int j=0;j<4;++j) interp[j]=flipPath[s].raw[j]+(flipPath[s+1].raw[j]-flipPath[s].raw[j])*u;
      forwardKinematics(interp, mx, my, mz, mp);
      assert(mz >= 12.0f);
    }
  }

  // Soft/below-threshold stalled jaw in PP closing clamps target[4] instead of straining at 350.
  cmd("arm"); assert(armed);
  cmd("pick 180 0 50 180 80 50 -50 -60");
  assert(source==Source::Auto && ppTotal==6);
  bool simulatedSoftJam=false, releasedSoftJam=false;
  float clampedHoldRaw = -1.0f;
  for(int stepTick=0; stepTick<1400 && source==Source::Auto; ++stepTick) {
    fakeNow+=20; armTick();
    if(ppCurrentStep==1 && ppState==PPState::Gripping && !simulatedSoftJam) {
      frozenId=6; fakePositions[6]=620; fakeGripperLoad=-100; // Below gripperContactLoad=250.
      simulatedSoftJam=true;
    }
    if(ppCurrentStep==2 && clampedHoldRaw < 0.0f) {
      clampedHoldRaw = target[4];
    }
    if(ppCurrentStep==4 && ppState==PPState::Gripping && !releasedSoftJam) {
      frozenId=-1; fakeGripperLoad=0;
      releasedSoftJam=true;
    }
  }
  assert(simulatedSoftJam && releasedSoftJam);
  assert(fabsf(clampedHoldRaw - (620.0f - KIN_GRIPPER_SQUEEZE_EXTRA)) <= 1.0f);
  assert(!faulted && source==Source::Hold && ppCurrentStep==-1);

  // Test home command returns to standard working pose (homeX, homeY, homeZ, homePitch)
  cmd("arm"); assert(armed);
  cmd("home");
  assert(source==Source::Auto);
  ticks(200);
  assert(!faulted && source==Source::Hold);
  float fkRaw[4] = {(float)fakePositions[1], (float)fakePositions[2], (float)fakePositions[3], (float)fakePositions[4]};
  float hx, hy, hz, hp;
  forwardKinematics(fkRaw, hx, hy, hz, hp);
  assert(fabsf(hx-homeX)<3.0f && fabsf(hy-homeY)<3.0f && fabsf(hz-homeZ)<3.0f && fabsf(hp-homePitch)<2.0f);

  // Test stand command returns upright straight to sky (X=0, Y=0, Z=H+L1+L2+L3, Pitch=90)
  cmd("arm"); assert(armed);
  cmd("stand");
  assert(source==Source::Auto);
  ticks(200);
  assert(!faulted && source==Source::Hold);
  float standFkRaw[4] = {(float)fakePositions[1], (float)fakePositions[2], (float)fakePositions[3], (float)fakePositions[4]};
  float sx, sy, sz, sp;
  forwardKinematics(standFkRaw, sx, sy, sz, sp);
  const float fullHeight = KINEMATICS_H_BASE + KINEMATICS_L1 + KINEMATICS_L2 + KINEMATICS_L3;
  assert(fabsf(sx)<2.0f && fabsf(sy)<2.0f && fabsf(sz-fullHeight)<2.0f && fabsf(sp-90.0f)<1.5f);

  puts("PASS: manual boot outside limits, endpoint reversal, feedback loss/status/lag, speed change, delayed loop, blocked gripper, USB stop, AUTO fault, fast AUTO droop, Pick-Place rigid grip, save 1..20, pick A to B, home & stand");
}
