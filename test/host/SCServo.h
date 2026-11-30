#pragma once
#include <cassert>
#define SCSCL_MIN_ANGLE_LIMIT_L 9
#define SCSCL_MAX_ANGLE_LIMIT_L 11
extern int fakePositions[7];
extern int failedId, sends;
extern int frozenId, statusErrorId;
extern int fakeGripperLoad;
struct SCSCL {
  HardwareSerial *pSerial=nullptr;
  unsigned long IOTimeOut=0;
  int last=1;
  int Ping(int id) { assert(id!=5); return id; }
  int getState() { return last==statusErrorId ? 4 : 0; }
  int getLastError() { return last==failedId ? 1 : 0; }
  int readWord(int,int address) { return address==9 ? 20 : 1003; }
  int FeedBack(int id) { assert(id!=5); last=id; return id==failedId ? -1 : 15; }
  int ReadPos(int) { return fakePositions[last]; }
  int ReadSpeed(int) { return 0; }
  int ReadLoad(int) { return last==6 ? fakeGripperLoad : 0; }
  int ReadVoltage(int) { return 74; }
  int ReadTemper(int) { return 29; }
  int ReadCurrent(int) { return 0; }
  int EnableTorque(int id, int enable) { assert(id!=5); last=id; (void)enable; return id==failedId ? 0 : 1; }
  void SyncWritePos(uint8_t *ids,uint8_t n,uint16_t *p,uint16_t *t,uint16_t *s) {
    ++sends;
    for(int i=0;i<n;++i) {
      assert(ids[i]!=5 && t[i]==0 && s[i]>0);
      assert(p[i]<=1023);
      if(ids[i]==6) assert(p[i]<=1023); // B explicitly requests service position.
      if(ids[i]!=frozenId) fakePositions[ids[i]]=p[i];
    }
  }
};
