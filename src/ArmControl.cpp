#include "ArmControl.h"
#include "RobotConfig.h"
#include "Kinematics.h"
#include <SCServo.h>
#include <Preferences.h>
#include <math.h>
#ifdef ESP_PLATFORM
#include "driver/gpio.h"
#endif

namespace {
using namespace robot;
struct Pad {
  float axes[4] = {};
  bool connected = false, a = false, home = false, b = false;
  uint32_t timestamp = 0, aEdges = 0, homeEdges = 0, bEdges = 0, generation = 0;
};
portMUX_TYPE padMux = portMUX_INITIALIZER_UNLOCKED;
Pad sharedPad;
Pad snapshot() {
  portENTER_CRITICAL(&padMux);
  Pad p = sharedPad;
  portEXIT_CRITICAL(&padMux);
  return p;
}
struct Feedback {
  bool valid = false;
  bool lastReadOk = false;
  uint32_t failures = 0;
  uint32_t at = 0;
  int position = -1, speed = 0, load = 0, voltage = 0, temperature = 0, current = 0;
  uint8_t state = 0, error = 0;
};
// Only Arduino loop/setup accesses this bus. USB callbacks publish input only.
class ServoBus {
  HardwareSerial uart{1};
#ifdef ESP_PLATFORM
  struct FlushedSCSCL : public SCSCL {
    void wFlushSCS() override {
      if (pSerial) pSerial->flush();
    }
  } sc;

  enum class FrameMatch : uint8_t { None, Standard, ClippedHeader };

  static FrameMatch parseStatusFrame(const uint8_t *rx, size_t count, uint8_t id,
                                     uint8_t expectedLen, uint8_t &outState,
                                     const uint8_t *&outPayload) {
    const size_t fullBytes = size_t(expectedLen) + 4;
    for (size_t i = 0; i + fullBytes <= count; ++i) {
      if (rx[i] != 0xFF || rx[i + 1] != 0xFF) continue;
      if (rx[i + 2] != id || rx[i + 3] != expectedLen) continue;
      uint8_t sum = rx[i + 2] + rx[i + 3] + rx[i + 4];
      for (uint8_t k = 0; k < expectedLen - 2; ++k) sum += rx[i + 5 + k];
      if (static_cast<uint8_t>(~sum) == rx[i + 5 + (expectedLen - 2)]) {
        outState = rx[i + 4];
        outPayload = &rx[i + 5];
        return FrameMatch::Standard;
      }
    }
    const size_t clippedBytes = size_t(expectedLen) + 3;
    const size_t maxClipIdx = (expectedLen > 2 && count >= clippedBytes) ? (count - clippedBytes + 1) : 1;
    for (size_t i = 0; i < maxClipIdx && i + clippedBytes <= count; ++i) {
      if (rx[i] != 0xFF || rx[i + 1] != id || rx[i + 2] != expectedLen) continue;
      uint8_t sum = rx[i + 1] + rx[i + 2] + rx[i + 3];
      for (uint8_t k = 0; k < expectedLen - 2; ++k) sum += rx[i + 4 + k];
      if (static_cast<uint8_t>(~sum) == rx[i + 4 + (expectedLen - 2)]) {
        outState = rx[i + 3];
        outPayload = &rx[i + 4];
        return FrameMatch::ClippedHeader;
      }
    }
    return FrameMatch::None;
  }

  bool transact(uint8_t id, uint8_t inst, const uint8_t *params, uint8_t paramLen,
                uint8_t expectedDataLen, uint8_t *outData, uint8_t &outState,
                uint8_t &outErr) {
    uint8_t tx[16];
    const uint8_t msgLen = 2 + paramLen;
    tx[0] = 0xFF; tx[1] = 0xFF; tx[2] = id; tx[3] = msgLen; tx[4] = inst;
    uint8_t txSum = id + msgLen + inst;
    for (uint8_t i = 0; i < paramLen; ++i) {
      tx[5 + i] = params[i];
      txSum += params[i];
    }
    const size_t txLen = 6 + paramLen;
    tx[5 + paramLen] = static_cast<uint8_t>(~txSum);

    while (uart.read() != -1) {}
    uart.write(tx, txLen);
    uart.flush();

    uint8_t rx[64];
    size_t count = 0;
    const uint8_t expectedLen = expectedDataLen + 2;
    const uint32_t startUs = micros();
    uint32_t lastByteUs = startUs;
    auto echoOffset = [&](size_t rxCount) -> size_t {
      if (rxCount >= txLen && memcmp(rx, tx, txLen) == 0) return txLen;
      if (txLen > 1 && rxCount >= txLen - 1 && memcmp(rx, tx + 1, txLen - 1) == 0) return txLen - 1;
      return 0;
    };
    while (uint32_t(micros() - startUs) < 5000U) {
      int value = uart.read();
      if (value >= 0) {
        if (count < sizeof(rx)) rx[count++] = static_cast<uint8_t>(value);
        lastByteUs = micros();
        const size_t startIdx = echoOffset(count);
        const uint8_t *payload = nullptr;
        FrameMatch match = parseStatusFrame(rx + startIdx, count - startIdx, id,
                                            expectedLen, outState, payload);
        if (match != FrameMatch::None) {
          if (expectedDataLen > 0 && outData && payload) memcpy(outData, payload, expectedDataLen);
          outErr = 0;
          delayMicroseconds(150);
          return true;
        }
      } else {
        const size_t startIdx = echoOffset(count);
        if (count > startIdx && uint32_t(micros() - startUs) > 2500U &&
            uint32_t(micros() - lastByteUs) > 1200U) {
          break;
        }
        delayMicroseconds(40);
      }
    }
    outErr = 1;
    delayMicroseconds(150);
    return false;
  }
#else
  SCSCL sc;
#endif
public:
  // Read-only probe: preserve raw RX bytes which the library parser discards.
  // Called only while disarmed, from the sole UART owner.
  void diagnose() {
    for (int j = 0; j < jointCount; ++j) {
      const uint8_t id = ids[j];
      const uint8_t ping[] = {0xFF, 0xFF, id, 2, 1, static_cast<uint8_t>(~(id + 2 + 1))};
      uint8_t rx[64]; size_t count = 0;
      uint32_t start = millis();
      while (uart.read() != -1 && millis() - start < 5) {}
      uart.write(ping, sizeof(ping)); uart.flush();
      start = millis();
      while (millis() - start < 15) {
        int value = uart.read();
        if (value >= 0 && count < sizeof(rx)) rx[count++] = static_cast<uint8_t>(value);
        else delay(1);
      }
      bool echo = false, reply = false, clipped = false;
      for (size_t i = 0; i + 6 <= count; ++i) {
        if (memcmp(rx + i, ping, 6) == 0) { echo = true; continue; }
        if (rx[i] == 255 && rx[i + 1] == 255 && rx[i + 2] == id && rx[i + 3] == 2 &&
            static_cast<uint8_t>(rx[i + 2] + rx[i + 3] + rx[i + 4] + rx[i + 5]) == 255) reply = true;
      }
      if (!reply && count >= 5 && rx[0] == 255 && rx[1] == id && rx[2] == 2 &&
          static_cast<uint8_t>(rx[1] + rx[2] + rx[3] + rx[4]) == 255) clipped = true;
      char hex[193] = {};
      for (size_t i = 0; i < count; ++i) snprintf(hex + 3 * i, sizeof(hex) - 3 * i, "%02X ", rx[i]);
      Serial.printf("BUS PROBE ID%u TX=FF FF %02X 02 01 %02X RX[%u]=%s\r\n",
                    id, id, ping[5], unsigned(count), count ? hex : "NONE");
      Serial.printf("BUS PROBE ID%u result=%s echo=%u (read-only, 1Mbps, 15ms)\r\n",
                    id, reply ? "STATUS_PACKET" : clipped ? "STATUS_CLIPPED_FF" : count ? "NO_VALID_STATUS" : "NO_RX_BYTES", echo);
    }
  }
  void begin() {
    uart.begin(baud, SERIAL_8N1, uartRx, uartTx);
#ifdef ESP_PLATFORM
    gpio_pullup_en(static_cast<gpio_num_t>(uartRx));
#endif
    sc.pSerial = &uart;
    sc.IOTimeOut = 5; // milliseconds per library receive operation
  }
  bool inspect(int i, int &lo, int &hi) {
#ifdef ESP_PLATFORM
    uint8_t state = 0, err = 0;
    if (!transact(ids[i], 0x01, nullptr, 0, 0, nullptr, state, err) || state) return false;
    uint8_t buf[2] = {};
    const uint8_t pLo[2] = {SCSCL_MIN_ANGLE_LIMIT_L, 2};
    if (!transact(ids[i], 0x02, pLo, 2, 2, buf, state, err) || state) return false;
    lo = (int(buf[0]) << 8) | buf[1];
    const uint8_t pHi[2] = {SCSCL_MAX_ANGLE_LIMIT_L, 2};
    if (!transact(ids[i], 0x02, pHi, 2, 2, buf, state, err) || state) return false;
    hi = (int(buf[0]) << 8) | buf[1];
    return hi > lo && hi <= 1023;
#else
    if (sc.Ping(ids[i]) != ids[i] || sc.getState()) return false;
    lo = sc.readWord(ids[i], SCSCL_MIN_ANGLE_LIMIT_L);
    if (lo < 0 || sc.getState()) return false;
    hi = sc.readWord(ids[i], SCSCL_MAX_ANGLE_LIMIT_L);
    return hi > lo && hi <= 1023 && sc.getState() == 0;
#endif
  }
  bool read(int i, Feedback &f) {
    f.lastReadOk = false;
#ifdef ESP_PLATFORM
    uint8_t mem[15] = {};
    uint8_t state = 0, err = 0;
    const uint8_t params[2] = {SCSCL_PRESENT_POSITION_L, sizeof(mem)};
    if (!transact(ids[i], 0x02, params, 2, sizeof(mem), mem, state, err)) {
      f.error = err;
      ++f.failures;
      return false;
    }
    f.error = 0;
    f.state = state;
    const int position = (int(mem[0]) << 8) | mem[1];
    if (position < 0 || position > 1023) { ++f.failures; return false; }
    int spd = (int(mem[2]) << 8) | mem[3];
    if (spd & (1 << 15)) spd = -(spd & ~(1 << 15));
    int ld = (int(mem[4]) << 8) | mem[5];
    if (ld & (1 << 10)) ld = -(ld & ~(1 << 10));
    int cur = (int(mem[13]) << 8) | mem[14];
    if (cur & (1 << 15)) cur = -(cur & ~(1 << 15));
    f.position = position;
    f.speed = spd;
    f.load = ld;
    f.voltage = mem[6];
    f.temperature = mem[7];
    f.current = cur;
    f.at = millis();
    f.valid = true; f.lastReadOk = true;
    return f.valid;
#else
    int result = sc.FeedBack(ids[i]);
    f.error = sc.getLastError();
    if (result != 15 || f.error) { ++f.failures; return false; }
    const int position=sc.ReadPos(-1);
    if(position<0 || position>1023) { ++f.failures; return false; }
    f.state = sc.getState();
    f.position = position;
    f.speed = sc.ReadSpeed(-1); f.load = sc.ReadLoad(-1);
    f.voltage = sc.ReadVoltage(-1); f.temperature = sc.ReadTemper(-1);
    f.current = sc.ReadCurrent(-1);
    f.at = millis();
    f.valid = true; f.lastReadOk = true;
    return f.valid;
#endif
  }
  void send(const float *position, const StoredConfig &config) {
    uint8_t addresses[jointCount];
    uint16_t raw[jointCount], times[jointCount] = {}, speeds[jointCount];
    for (int i = 0; i < jointCount; ++i) {
      addresses[i] = ids[i]; raw[i] = lroundf(position[i]);
      speeds[i] = config.joints[i].nativeSpeed;
    }
    // Time=0: host streams positions; native speed must be tested on hardware.
    sc.SyncWritePos(addresses, jointCount, raw, times, speeds);
    uart.flush();
  }
  bool setTorque(int i, bool enable) {
#ifdef ESP_PLATFORM
    uint8_t state = 0, err = 0;
    const uint8_t params[2] = {SCSCL_TORQUE_ENABLE, static_cast<uint8_t>(enable ? 1 : 0)};
    for (int attempt = 0; attempt < 3; ++attempt) {
      if (transact(ids[i], 0x03, params, 2, 0, nullptr, state, err)) return true;
    }
    return false;
#else
    return sc.EnableTorque(ids[i], enable ? 1 : 0) == 1 && sc.getLastError() == 0;
#endif
  }
} bus;
StoredConfig config;
Feedback feedback[jointCount];
int servoMin[jointCount], servoMax[jointCount];
float target[jointCount] = {}, velocity[jointCount] = {};
enum class Source { Hold, Manual, Auto };
Source source = Source::Hold;
bool inspected = false, armed = false, faulted = false, slow = true;
bool neutralRequired = true, gripping = false, torqueDisabled = false;
bool startupPending = true, recoveryPending = false;
uint32_t neutralSince = 0, lastScanAt = 0, lastWaitLog = 0;
float gripGoal = 0;
bool gripClosing = false;
bool gripService = false;
bool gripSenseActive = false;
uint8_t gripLoadHits = 0;
uint32_t trackingSince[jointCount] = {};
uint32_t tickAt = 0, aSeen = 0, homeSeen = 0, bSeen = 0, generationSeen = 0;
uint32_t deadlineMisses = 0;
int pollIndex = 0;
float autoStart[jointCount], autoEnd[jointCount], autoSeconds = 0;
uint32_t autoAt = 0, autoStable = 0;

// Trạng thái điều khiển chuỗi tự động gắp thả (Pick and Place)
PickPlaceWaypoint ppPath[6];
int ppTotal = 0;
int ppCurrentStep = -1;
enum class PPState { None, Moving, Gripping, Pausing };
PPState ppState = PPState::None;
uint32_t ppTimer = 0;

struct SavedPoint {
  bool valid = false;
  float x = 0, y = 0, z = 0, pitch = -40.0f;
};
struct SavedPointStore {
  uint32_t version = 1;
  SavedPoint points[maxSavedPoints];
};
SavedPointStore savedPoints;
char autoModeLabel[12] = "AUTO";
uint32_t lastAutoLogAt = 0;

float clamp(float x, float lo, float hi) { return fmaxf(lo, fminf(hi, x)); }
float axis(float x) {
  if (fabsf(x) <= deadband) return 0;
  return copysignf((fminf(fabsf(x), 1) - deadband) / (1 - deadband), x);
}
float manualScale(float x) {
  const float input=axis(x);
  if(input==0) return 0;
  // Percent of configured host speed, not measured servo maximum speed.
  return copysignf(slow ? 0.30f+0.30f*fabsf(input) : 0.60f+0.40f*fabsf(input),input);
}
bool neutral(const Pad &p) {
  for (float v : p.axes) if (axis(v) != 0) return false;
  return !p.a && !p.home && !p.b;
}
void readCurrentRaw4(float outRaw[4]) {
  for (int i = 0; i < 4; ++i) {
    outRaw[i] = feedback[i].valid ? (float)feedback[i].position : target[i];
  }
}
void printAutoTelemetryHeader() {
  Serial.println("+--------+--------+--------+--------+--------+--------+--------------------------+------------+--------+-------+-------+-----------------+----+");
  Serial.println("| Step   |  t(s)  |  X(mm) |  Y(mm) |  Z(mm) | Pitch  | Raw [J1,J2,J3,J4,G]      | ErrMax     | AgeMax | Vmin  | Load  | Fail[1,2,3,4,6] | St |");
  Serial.println("+--------+--------+--------+--------+--------+--------+--------------------------+------------+--------+-------+-------+-----------------+----+");
}
void printAutoTelemetryFooter() {
  Serial.println("+--------+--------+--------+--------+--------+--------+--------------------------+------------+--------+-------+-------+-----------------+----+");
}
void printAutoTelemetryRow(uint32_t now) {
  float curRaw4[4];
  readCurrentRaw4(curRaw4);
  float x, y, z, pitch;
  forwardKinematics(curRaw4, x, y, z, pitch);
  int gRaw = feedback[4].valid ? feedback[4].position : lroundf(target[4]);
  char rawBuf[28];
  snprintf(rawBuf, sizeof(rawBuf), "%d,%d,%d,%d,%d",
           int(lroundf(curRaw4[0])), int(lroundf(curRaw4[1])),
           int(lroundf(curRaw4[2])), int(lroundf(curRaw4[3])), gRaw);
  float errMax = 0.0f;
  uint8_t errId = ids[0];
  uint32_t ageMax = 0;
  float vMin = 99.9f;
  int loadMax = 0;
  uint8_t stMask = 0;
  const uint32_t sampleNow = millis();
  for (int i = 0; i < jointCount; ++i) {
    if (feedback[i].valid) {
      const float err = fabsf(target[i] - feedback[i].position);
      if (err >= errMax) {
        errMax = err;
        errId = ids[i];
      }
      const uint32_t age = (sampleNow > feedback[i].at) ? (sampleNow - feedback[i].at) : 0;
      if (age > ageMax) ageMax = age;
      if (feedback[i].voltage > 0) vMin = fminf(vMin, feedback[i].voltage / 10.0f);
      const int ld = abs(feedback[i].load);
      if (ld > loadMax) loadMax = ld;
    }
    stMask |= feedback[i].state;
  }
  if (vMin > 90.0f) vMin = 0.0f;
  char errBuf[14];
  snprintf(errBuf, sizeof(errBuf), "%5.1f(J%u)", errMax, errId);
  char failBuf[20];
  snprintf(failBuf, sizeof(failBuf), "%lu,%lu,%lu,%lu,%lu",
           (unsigned long)feedback[0].failures, (unsigned long)feedback[1].failures,
           (unsigned long)feedback[2].failures, (unsigned long)feedback[3].failures,
           (unsigned long)feedback[4].failures);
  const float tSec = (now >= autoAt) ? (now - autoAt) / 1000.0f : 0.0f;
  Serial.printf("| %-6s | %6.2f | %6.1f | %6.1f | %6.1f | %6.1f | %-24s | %-10s | %4lums | %4.1fV | %5d | %-15s | %02X |\r\n",
                autoModeLabel, tSec, x, y, z, pitch, rawBuf, errBuf,
                (unsigned long)ageMax, vMin, loadMax, failBuf, stMask);
  lastAutoLogAt = now;
}
void stop(const char *why, bool fault = false) {
  if (source == Source::Auto) {
    printAutoTelemetryRow(millis());
    printAutoTelemetryFooter();
  }
  gripSenseActive=false; gripLoadHits=0;
  startupPending = false; recoveryPending = false; neutralSince = 0;
  source = Source::Hold; gripping = false; neutralRequired = true;
  ppTotal = 0; ppCurrentStep = -1; ppState = PPState::None;
  if (fault) { faulted = true; armed = false; }
  // No torque-off: gravity-loaded arm retains its last commanded position.
  Serial.printf("ARM %s: %s\n", fault ? "FAULT" : "STOP", why);
}
bool fresh(int i) {
  return feedback[i].valid && millis() - feedback[i].at <= feedbackMaxAge &&
         feedback[i].state == 0;
}
int lowerLimit(int i) { return config.joints[i].minimum > servoMin[i] ? config.joints[i].minimum : servoMin[i]; }
int upperLimit(int i) { return config.joints[i].maximum < servoMax[i] ? config.joints[i].maximum : servoMax[i]; }
void checkGripperContact(bool newSample) {
  if(!gripSenseActive || !newSample) return;
  const auto &f=feedback[4];
  if(!f.lastReadOk || !fresh(4)) { gripLoadHits=0; return; }
  if(abs(f.load)<gripperContactLoad) { gripLoadHits=0; return; }
  if(++gripLoadHits<gripperContactSamples) return;
  // Khóa kẹp chặt: ép sâu thêm KIN_GRIPPER_SQUEEZE_EXTRA để giữ chặt vật
  int tightTarget = lroundf(clamp((float)f.position - KIN_GRIPPER_SQUEEZE_EXTRA,
                                  (float)lowerLimit(4), (float)upperLimit(4)));
  target[4]=tightTarget;
  gripGoal=target[4]; velocity[4]=0; gripping=false;
  gripSenseActive=false; gripLoadHits=0;
  Serial.printf("GRIP LOCKED load=%d threshold=%d holdRaw=%d\r\n",
                abs(f.load),gripperContactLoad,tightTarget);
}
void jointFault(int i,const char *reason) {
  Serial.printf("ID%u %s: measured=%d target=%.1f age=%lu comm=%u state=%02X failures=%lu\r\n",
                ids[i],reason,feedback[i].position,target[i],
                (unsigned long)(millis()-feedback[i].at),feedback[i].error,feedback[i].state,
                (unsigned long)feedback[i].failures);
  for (int j = 0; j < jointCount; ++j) {
    Serial.printf("  [FAULT SNAPSHOT ID%u] pos=%d tgt=%.1f age=%lums V=%.1fV state=%02X comm=%u fail=%lu\r\n",
                  ids[j], feedback[j].position, target[j],
                  (unsigned long)(millis() - feedback[j].at),
                  feedback[j].voltage / 10.0f, feedback[j].state, feedback[j].error,
                  (unsigned long)feedback[j].failures);
  }
  stop(reason,true);
}
bool ready() {
  if (!inspected) return false;
  for (int i = 0; i < jointCount; ++i) {
    const auto &c = config.joints[i];
    if (!validConfig(c, i) || !fresh(i)) return false;
  }
  return true;
}
void reportBlockers() {
  for(int i=0;i<jointCount;++i) {
    if(!fresh(i)) {
      Serial.printf("BLOCK ID%u: feedback invalid/stale/error; comm=%u state=%02X\r\n",
                    ids[i],feedback[i].error,feedback[i].state);
    } else if(servoMin[i]<0 || servoMax[i]<=servoMin[i]) {
      Serial.printf("BLOCK ID%u: EEPROM limits not read/invalid\r\n",ids[i]);
    } else if(!validConfig(config.joints[i],i) || lowerLimit(i)>=upperLimit(i)) {
      Serial.printf("BLOCK ID%u: invalid configuration or empty operating range\r\n",ids[i]);
    }
  }
}
void inspect(bool verbose=true, bool fullReset=true) {
  lastScanAt = millis();
  armed = false; faulted = false; source = Source::Hold; gripping = false;
  gripSenseActive = false; gripLoadHits = 0;
  neutralRequired = true;
  bool allOk = true;
  for (int i = 0; i < jointCount; ++i) {
    if (fullReset) {
      servoMin[i] = servoMax[i] = -1;
      feedback[i].valid = false;
      feedback[i].failures = 0;
      feedback[i].error = 0;
      trackingSince[i] = 0;
    }
    bool eepromOk = !fullReset && servoMin[i] >= 0 && servoMax[i] > servoMin[i] && servoMax[i] <= 1023;
    if (!eepromOk) {
      for (int attempt = 0; attempt < 3 && !eepromOk; ++attempt) {
        int lo = -1, hi = -1;
        if (bus.inspect(i, lo, hi)) {
          servoMin[i] = lo;
          servoMax[i] = hi;
          eepromOk = true;
        }
      }
      if (!eepromOk && fullReset) { servoMin[i] = servoMax[i] = -1; }
    }
    bool fbOk = !fullReset && fresh(i);
    if (!fbOk) {
      for (int attempt = 0; attempt < 3 && !fbOk; ++attempt) {
        fbOk = bus.read(i, feedback[i]);
      }
    }
    bool ok = eepromOk && fbOk;
    allOk &= ok;
    velocity[i] = 0;
    if (verbose) Serial.printf("ID %u: %s EEPROM range=%d..%d position=%d state=%02X comm=%u effective=%d..%d\r\n",
                  ids[i], ok ? "OK" : "ERROR", servoMin[i], servoMax[i],
                  feedback[i].position, feedback[i].state, feedback[i].error, lowerLimit(i), upperLimit(i));
  }
  inspected = allOk;
  if (!inspected && verbose) Serial.println("BUS: no valid connection. Check adapter logic power, GND, TX/RX and jumper.");
}
void printFK() {
  float curRaw4[4];
  readCurrentRaw4(curRaw4);
  float x, y, z, pitch;
  forwardKinematics(curRaw4, x, y, z, pitch);
  float t1, r, zCyl, pCyl;
  forwardKinematicsCyl(curRaw4, t1, r, zCyl, pCyl);
  Serial.println("\n>>> [FORWARD KINEMATICS (FK)]:");
  Serial.printf("    * Cartesian   : X = %.1f mm | Y = %.1f mm | Z = %.1f mm | Pitch = %.1f deg\n", x, y, z, pitch);
  Serial.printf("    * Cylindrical : Theta1 = %.1f deg | Reach R = %.1f mm | Height Z = %.1f mm\n", t1, r, zCyl);
  Serial.printf("    * Raw Servos  : [J1:%.0f, J2:%.0f, J3:%.0f, J4:%.0f, Gripper:%.0f]\n",
                curRaw4[0], curRaw4[1], curRaw4[2], curRaw4[3],
                feedback[4].valid ? (float)feedback[4].position : target[4]);
}

bool startAutoPose(const float pose[5], bool allowFromAuto = false, const char *label = "AUTO") {
  Pad p = snapshot();
  const bool validSource = (source == Source::Manual) || (allowFromAuto && source == Source::Auto);
  if (!armed) { Serial.println("Auto rejected: not armed (run 'arm' first)"); return false; }
  if (faulted) { Serial.println("Auto rejected: fault latched (run 'scan' when disarmed)"); return false; }
  if (!validSource) { Serial.println("Auto rejected: requires Manual state (run 'arm' first)"); return false; }
  if (p.connected && !neutral(p)) { Serial.println("Auto rejected: center gamepad sticks and release buttons"); return false; }
  for (float v : velocity) if (fabsf(v) > 0.01f) { Serial.println("Wait for stop"); return false; }
  autoSeconds = 0.85f;
  for (int i = 0; i < jointCount; ++i) {
    const auto &c = config.joints[i];
    if (!fresh(i) && feedback[i].valid && feedback[i].state == 0) {
      bus.read(i, feedback[i]);
    }
    if (!fresh(i)) {
      Serial.printf("Auto rejected: ID%u feedback stale/error (comm=%u state=%02X)\r\n",
                    ids[i], feedback[i].error, feedback[i].state);
      return false;
    }
    if (target[i] < lowerLimit(i) || target[i] > upperLimit(i)) {
      Serial.printf("Auto rejected: ID%u start %.1f outside limit (%d..%d)\r\n",
                    ids[i], target[i], lowerLimit(i), upperLimit(i));
      return false;
    }
    if (!isfinite(pose[i]) || pose[i] < lowerLimit(i) || pose[i] > upperLimit(i)) {
      Serial.printf("ID%u target %.1f outside limit (%d..%d)\n", ids[i], pose[i], lowerLimit(i), upperLimit(i));
      return false;
    }
    float d = fabsf(pose[i] - target[i]);
    autoSeconds = fmaxf(autoSeconds, fmaxf(1.875f * d / (c.speed * autoSpeedFactor), sqrtf(5.774f * d / c.acceleration)));
  }
  for (int i = 0; i < jointCount; ++i) { autoStart[i] = target[i]; autoEnd[i] = pose[i]; }
  gripping = false; gripSenseActive = false; gripLoadHits = 0;
  snprintf(autoModeLabel, sizeof(autoModeLabel), "%s", label ? label : "AUTO");
  autoAt = millis(); autoStable = 0; source = Source::Auto;
  if (!allowFromAuto) {
    printAutoTelemetryHeader();
    printAutoTelemetryRow(autoAt);
  }
  return true;
}

bool runIKTarget(float x, float y, float z, float pitch, const char *label) {
  int minL[4], maxL[4];
  for (int i = 0; i < 4; ++i) { minL[i] = lowerLimit(i); maxL[i] = upperLimit(i); }
  float goalRaw[4];
  float adaptP = pitch;
  if (!solveIKAdaptive(x, y, z, adaptP, goalRaw, minL, maxL)) {
    Serial.printf("[%s ERROR] Target (%.1f, %.1f, %.1f, P=%.1f) is unreachable or out of limits!\n",
                  label, x, y, z, pitch);
    return false;
  }
  float ikPose[5] = {goalRaw[0], goalRaw[1], goalRaw[2], goalRaw[3], target[4]};
  Serial.printf(">>> [%s] Target: X=%.1f Y=%.1f Z=%.1f | Pitch=%.1f deg -> Raw: [%.0f, %.0f, %.0f, %.0f]\n",
                label, x, y, z, adaptP, goalRaw[0], goalRaw[1], goalRaw[2], goalRaw[3]);
  if (startAutoPose(ikPose, false, label)) {
    Serial.println("Motion started; stop or gamepad cancels");
    return true;
  }
  return false;
}

bool runPickAndPlace(float x1, float y1, float z1, float pitch1,
                     float x2, float y2, float z2, float pitch2) {
  int minL[5], maxL[5];
  for (int i = 0; i < 5; ++i) { minL[i] = lowerLimit(i); maxL[i] = upperLimit(i); }
  int count = generatePickAndPlacePath(x1, y1, z1, pitch1, x2, y2, z2, pitch2, ppPath, minL, maxL);
  if (count <= 0) {
    Serial.printf("[PICK ERROR] Coordinates (%.1f, %.1f, %.1f | P=%.1f) or (%.1f, %.1f, %.1f | P=%.1f) unreachable/unsafe!\n",
                  x1, y1, z1, pitch1, x2, y2, z2, pitch2);
    return false;
  }
  ppTotal = 0; ppCurrentStep = -1; ppState = PPState::None;
  Serial.printf(">>> [PICK & PLACE STARTED] Pick(%.1f, %.1f, %.1f | P=%.1f) -> Place(%.1f, %.1f, %.1f | P=%.1f) | HoverZ=%.1f/%.1f/%.1f RetractZ=%.1f (6 steps)\n",
                x1, y1, z1, ppPath[1].plannedPitch,
                x2, y2, z2, ppPath[4].plannedPitch,
                ppPath[0].plannedZ, ppPath[2].plannedZ, ppPath[3].plannedZ, ppPath[5].plannedZ);
  float startRaw4[4];
  readCurrentRaw4(startRaw4);
  float startX, startY, startZ, startPitch;
  forwardKinematics(startRaw4, startX, startY, startZ, startPitch);

  if (startAutoPose(ppPath[0].raw, false, "PP 1/6")) {
    ppTotal = count;
    ppCurrentStep = 0;
    ppState = PPState::Moving;
    if (ppPath[1].plannedZ < 35.0f && fabsf(ppPath[1].plannedPitch) < 50.0f) {
      Serial.printf("[PICK WARN] Low Pick Z=%.1fmm with shallow Pitch=%.1fdeg: lower jaw may touch table when open!\r\n",
                    ppPath[1].plannedZ, ppPath[1].plannedPitch);
    }
    if (fabsf(ppPath[1].plannedPitch - pitch1) > 8.0f || fabsf(ppPath[4].plannedPitch - pitch2) > 8.0f) {
      Serial.printf("[PICK WARN] Pitch adapted near boundary: P1 %.1f->%.1f, P2 %.1f->%.1f deg\r\n",
                    pitch1, ppPath[1].plannedPitch, pitch2, ppPath[4].plannedPitch);
    }
    if (startZ < fminf(z1, ppPath[0].plannedZ) - 15.0f && fabsf(startRaw4[0] - ppPath[0].raw[0]) > 130.0f) {
      Serial.printf("[PICK WARN] Starting from low Z=%.1fmm across large J1 swing: ensure path to HoverZ=%.1fmm is clear!\r\n",
                    startZ, ppPath[0].plannedZ);
    }
    return true;
  }
  return false;
}

bool runPickAndPlace(float x1, float y1, float z1, float x2, float y2, float z2, float pitch) {
  return runPickAndPlace(x1, y1, z1, pitch, x2, y2, z2, pitch);
}

void refreshAllFeedback(int attempts = 2) {
  for (int i = 0; i < jointCount; ++i) {
    for (int a = 0; a < attempts; ++a) {
      if (bus.read(i, feedback[i])) break;
    }
  }
}
bool setAllTorque(bool enable) {
  if (!enable) {
    if (armed || source != Source::Hold) {
      stop("torque off");
    } else {
      startupPending = false;
      recoveryPending = false;
      neutralSince = 0;
    }
    armed = false;
    for (float &v : velocity) v = 0;
    bool allOk = true;
    Serial.print("TORQUE OFF:");
    for (int i = 0; i < jointCount; ++i) {
      bool ok = bus.setTorque(i, false);
      allOk &= ok;
      Serial.printf(" ID%u=%s", ids[i], ok ? "OK" : "FAIL");
    }
    Serial.println();
    torqueDisabled = true;
    Serial.println("Free-move mode active: support the arm while guiding; run 'fk' to read coords, 'torque on' or 'arm' to lock.");
    return allOk;
  }

  // Refresh live position of all 5 servos before re-enabling torque so GOAL_POSITION matches PRESENT_POSITION (no snap-back).
  refreshAllFeedback(3);
  for (int i = 0; i < jointCount; ++i) {
    if (!feedback[i].lastReadOk || feedback[i].position < 0 || feedback[i].position > 1023) {
      Serial.printf("TORQUE ON aborted: cannot read live position of ID%u (comm=%u state=%02X)\r\n",
                    ids[i], feedback[i].error, feedback[i].state);
      return false;
    }
  }
  for (int i = 0; i < jointCount; ++i) {
    target[i] = feedback[i].position;
    velocity[i] = 0;
    trackingSince[i] = 0;
  }
  bus.send(target, config);
  bool allOk = true;
  Serial.print("TORQUE ON:");
  for (int i = 0; i < jointCount; ++i) {
    bool ok = bus.setTorque(i, true);
    allOk &= ok;
    Serial.printf(" ID%u=%s", ids[i], ok ? "OK" : "FAIL");
  }
  Serial.println();
  if (allOk) {
    torqueDisabled = false;
    Serial.printf("Locked at measured pose [J1:%.0f, J2:%.0f, J3:%.0f, J4:%.0f, G:%.0f]\r\n",
                  target[0], target[1], target[2], target[3], target[4]);
  }
  return allOk;
}
void status() {
  if (!armed) refreshAllFeedback(1);
  Serial.printf("ARM armed=%d torque=%d fault=%d source=%u slow=%d neutralRequired=%d deadlineMiss=%lu\n",
                armed, !torqueDisabled, faulted, unsigned(source), slow, neutralRequired, (unsigned long)deadlineMisses);
  for (int i = 0; i < jointCount; ++i) {
    const auto &f = feedback[i]; const auto &c = config.joints[i];
    Serial.printf("ID%u measured=%d target=%.1f valid=%d age=%lu state=%02X comm=%u "
                  "speed=%d PWM=%d V=%.1f T=%d currentRaw=%d range=%d..%d dir=%d vmax=%.1f accel=%.1f native=%d lastReadOK=%d readFailures=%lu\n",
                  ids[i], f.position, target[i], f.valid, (unsigned long)(millis()-f.at),
                  f.state, f.error, f.speed, f.load, f.voltage/10.0f, f.temperature, f.current,
                  c.minimum, c.maximum, c.direction, c.speed, c.acceleration, c.nativeSpeed,
                  f.lastReadOk,(unsigned long)f.failures);
  }
  printFK();
}
void printTelemetry() {
  if (!armed && inspected) refreshAllFeedback(1);
  uint8_t validMask = 0;
  int pos[jointCount];
  for (int i = 0; i < jointCount; ++i) {
    if (fresh(i)) validMask |= static_cast<uint8_t>(1U << i);
    pos[i] = feedback[i].valid ? feedback[i].position : -1;
  }
  Serial.printf("TELEM bus=%d armed=%d torque=%d fault=%d src=%u slow=%d nr=%d mask=%02X "
                "m=%d,%d,%d,%d,%d t=%.1f,%.1f,%.1f,%.1f,%.1f "
                "min=%d,%d,%d,%d,%d max=%d,%d,%d,%d,%d pp=%d,%d\n",
                inspected, armed, !torqueDisabled, faulted, unsigned(source), slow,
                neutralRequired, validMask,
                pos[0], pos[1], pos[2], pos[3], pos[4],
                target[0], target[1], target[2], target[3], target[4],
                lowerLimit(0), lowerLimit(1), lowerLimit(2), lowerLimit(3), lowerLimit(4),
                upperLimit(0), upperLimit(1), upperLimit(2), upperLimit(3), upperLimit(4),
                ppCurrentStep, int(ppState));
}

void command(char *line) {
  if (!strcmp(line,"bus")) {
    if(armed) { Serial.println("Disarm before bus probe"); return; }
    bus.diagnose(); tickAt=millis(); return;
  }
  if (!strcmp(line, "status")) { status(); return; }
  if (!strcmp(line, "telem")) { printTelemetry(); return; }
  if (!strcmp(line, "stop")) { stop("console"); return; }
  if (!strcmp(line, "scan")) {
    if (armed) { Serial.println("Use stop, then disarm before scan"); return; }
    inspect(); return;
  }
  if (!strcmp(line, "disarm")) {
    stop("disarm");
    // Freeze last point without cutting torque. No further motion packets.
    armed = false; for (float &v : velocity) v = 0;
    return;
  }
  if (!strcmp(line, "torque")) {
    Serial.printf("Torque is %s. Usage: torque on | torque off\r\n", torqueDisabled ? "OFF" : "ON");
    return;
  }
  if (!strcmp(line, "torque off")) {
    setAllTorque(false);
    return;
  }
  if (!strcmp(line, "torque on")) {
    setAllTorque(true);
    return;
  }
  if (!strcmp(line, "arm")) {
    Pad p = snapshot();
    bool moving=false;
    for(float v:velocity) moving |= fabsf(v)>0.01f;
    if (armed && (source!=Source::Hold || moving)) {
      Serial.println("ARM rejected: already armed/moving (run 'stop' first)"); return;
    }
    if (faulted) {
      Serial.println("ARM rejected: fault latched (run 'scan' when disarmed or press/release HOME)"); return;
    }
    if (p.connected && !neutral(p)) {
      Serial.println("ARM rejected: center gamepad sticks and release buttons first"); return;
    }
    refreshAllFeedback(2);
    if (!ready()) {
      Serial.println("ARM rejected: servo bus not ready or invalid config (check 'status' / 'scan')");
      reportBlockers();
      return;
    }
    if (torqueDisabled && !setAllTorque(true)) {
      Serial.println("ARM rejected: failed to re-enable torque safely at current pose"); return;
    }
    for (int i=0; i<jointCount; ++i) { target[i]=feedback[i].position; velocity[i]=0; trackingSince[i]=0; }
    gripClosing=target[4]<(gripperClosed+gripperOpen)/2;
    gripService=target[4]>gripperOpen;
    gripGoal=target[4];
    gripping=false; gripSenseActive=false; gripLoadHits=0;
    armed=true; neutralRequired=false; source=Source::Manual;
    startupPending=false; recoveryPending=false; neutralSince=0;
    aSeen=p.aEdges; homeSeen=p.homeEdges; bSeen=p.bEdges; generationSeen=p.generation;
    Serial.println("ARM enabled from measured pose"); return;
  }
  int id, lo, hi, dir, native; float speed, accel; char extra;
  if (sscanf(line, "joint %d %d %d %d %f %f %d %c", &id,&lo,&hi,&dir,&speed,&accel,&native,&extra)==7) {
    if (armed) { Serial.println("Disarm before configuration"); return; }
    for (int i=0; i<jointCount; ++i) if (ids[i]==id) {
      JointConfig c; c.minimum=lo; c.maximum=hi; c.direction=dir;
      c.speed=speed; c.acceleration=accel; c.nativeSpeed=native;
      if (validConfig(c,i)) { config.joints[i]=c; Serial.println("Joint configured in RAM; save explicitly"); }
      else Serial.println("Invalid joint configuration");
      return;
    }
    Serial.println("Unknown ID (5 is not used)"); return;
  }
  int ptIdx = 0; char ptExtra = 0;
  if (sscanf(line, "save %d %c", &ptIdx, &ptExtra) == 1) {
    if (ptIdx < 1 || ptIdx > maxSavedPoints) {
      Serial.printf("Point index must be 1..%d\r\n", maxSavedPoints);
      return;
    }
    if (!armed) refreshAllFeedback(1);
    bool posOk = true;
    for (int i = 0; i < 4; ++i) posOk &= feedback[i].valid;
    if (!armed && !posOk) {
      Serial.println("Save point rejected: cannot read servo positions (run 'scan' or check bus)");
      return;
    }
    float curRaw4[4];
    readCurrentRaw4(curRaw4);
    float x, y, z, pitch;
    forwardKinematics(curRaw4, x, y, z, pitch);
    savedPoints.points[ptIdx - 1] = {true, x, y, z, pitch};
    Preferences prefs;
    bool ok = prefs.begin("robot-arm", false);
    size_t bytes = ok ? prefs.putBytes("waypoints", &savedPoints, sizeof(savedPoints)) : 0;
    if (ok) prefs.end();
    Serial.printf("Saved Point #%d: X=%.1f Y=%.1f Z=%.1f Pitch=%.1f deg (%s)\r\n",
                  ptIdx, x, y, z, pitch,
                  bytes == sizeof(savedPoints) ? "saved to NVS" : "RAM only");
    return;
  }
  if (!strcmp(line, "points")) {
    int count = 0;
    for (int i = 0; i < maxSavedPoints; ++i) {
      const auto &pt = savedPoints.points[i];
      if (!pt.valid) continue;
      if (count == 0) Serial.println("Saved FK points:");
      Serial.printf("  #%2d: X=%6.1f mm | Y=%6.1f mm | Z=%6.1f mm | Pitch=%5.1f deg\r\n",
                    i + 1, pt.x, pt.y, pt.z, pt.pitch);
      ++count;
    }
    if (count == 0) Serial.println("No saved points (use 'save 1'..'save 20')");
    return;
  }
  if (!strcmp(line,"save")) {
    if (armed) { Serial.println("Disarm before save"); return; }
    for (int i=0;i<jointCount;++i) if (!validConfig(config.joints[i],i)) {
      Serial.println("Configure all five joints first"); return;
    }
    Preferences prefs;
    bool ok=prefs.begin("robot-arm",false);
    size_t bytes=ok ? prefs.putBytes("config",&config,sizeof(config)) : 0;
    prefs.end(); Serial.println(bytes==sizeof(config) ? "Saved application config to ESP32 NVS" : "Save failed"); return;
  }
  if (!strcmp(line, "fk")) {
    if (!armed) refreshAllFeedback(1);
    printFK(); return;
  }
  if (!strcmp(line, "home")) {
    runIKTarget(homeX, homeY, homeZ, homePitch, "HOME");
    return;
  }
  if (!strcmp(line, "stand")) {
    float standRaw[4];
    anglesToRaw(0.0f, 90.0f, 0.0f, 0.0f, standRaw);
    float standPose[5] = {standRaw[0], standRaw[1], standRaw[2], standRaw[3], target[4]};
    Serial.printf(">>> [STAND] Moving upright: Raw=[%.0f, %.0f, %.0f, %.0f] (X=0.0, Y=0.0, Z=%.1f, Pitch=90.0)\r\n",
                  standRaw[0], standRaw[1], standRaw[2], standRaw[3],
                  KINEMATICS_H_BASE + KINEMATICS_L1 + KINEMATICS_L2 + KINEMATICS_L3);
    if (startAutoPose(standPose, false, "STAND")) {
      Serial.println("Motion started; stop or gamepad cancels");
    }
    return;
  }
  float pose[5];
  if (sscanf(line,"move %f %f %f %f %f %c",&pose[0],&pose[1],&pose[2],&pose[3],&pose[4],&extra)==5) {
    Serial.printf(">>> [MOVE] Target Raw: [%.0f, %.0f, %.0f, %.0f, %.0f]\r\n",
                  pose[0], pose[1], pose[2], pose[3], pose[4]);
    if (startAutoPose(pose, false, "MOVE")) {
      Serial.println("AUTO raw pose started; stop or gamepad input cancels");
    }
    return;
  }
  float ikX, ikY, ikZ, ikP = -40.0f;
  char ikExtra;
  int ikArgs = sscanf(line, "ik %f %f %f %f %c", &ikX, &ikY, &ikZ, &ikP, &ikExtra);
  if (ikArgs < 3) ikArgs = sscanf(line, "tcp %f %f %f %f %c", &ikX, &ikY, &ikZ, &ikP, &ikExtra);
  if (ikArgs == 3 || ikArgs == 4) {
    runIKTarget(ikX, ikY, ikZ, ikP, "IK");
    return;
  }

  int idx1 = 0, idx2 = 0;
  char toExtra = 0;
  if (sscanf(line, "pick %d to %d %c", &idx1, &idx2, &toExtra) == 2) {
    if (idx1 < 1 || idx1 > maxSavedPoints || idx2 < 1 || idx2 > maxSavedPoints) {
      Serial.printf("Point index must be 1..%d\r\n", maxSavedPoints);
      return;
    }
    const auto &p1 = savedPoints.points[idx1 - 1];
    const auto &p2 = savedPoints.points[idx2 - 1];
    if (!p1.valid || !p2.valid) {
      Serial.printf("Saved point missing (P%d=%s, P%d=%s); use 'save %d' / 'save %d' first\r\n",
                    idx1, p1.valid ? "OK" : "EMPTY",
                    idx2, p2.valid ? "OK" : "EMPTY", idx1, idx2);
      return;
    }
    Serial.printf(">>> [PICK %d -> %d] Pitch: P#%d=%.1f deg -> P#%d=%.1f deg\r\n",
                  idx1, idx2, idx1, p1.pitch, idx2, p2.pitch);
    runPickAndPlace(p1.x, p1.y, p1.z, p1.pitch, p2.x, p2.y, p2.z, p2.pitch);
    return;
  }

  float px1, py1, pz1, px2, py2, pz2, ppCustomP1 = -40.0f, ppCustomP2 = -40.0f;
  char ppExtra;
  int ppArgs = sscanf(line, "pick %f %f %f %f %f %f %f %f %c",
                      &px1, &py1, &pz1, &px2, &py2, &pz2, &ppCustomP1, &ppCustomP2, &ppExtra);
  if (ppArgs == 6 || ppArgs == 7) {
    runPickAndPlace(px1, py1, pz1, ppCustomP1, px2, py2, pz2, ppCustomP1);
    return;
  }
  if (ppArgs == 8) {
    runPickAndPlace(px1, py1, pz1, ppCustomP1, px2, py2, pz2, ppCustomP2);
    return;
  }

  auto requireManualGrip = [&]() -> bool {
    if (!armed || faulted) {
      Serial.println("Gripper rejected: run 'arm' first (bus must be ready and not faulted)");
      return false;
    }
    if (source != Source::Manual || neutralRequired) {
      Serial.println("Gripper rejected: requires neutral manual state (stop AUTO first)");
      return false;
    }
    return true;
  };
  auto setManualGrip = [&](bool service, bool closing, float goal, bool sense) {
    gripService = service;
    gripClosing = closing;
    gripGoal = goal;
    gripping = true;
    gripSenseActive = sense;
    gripLoadHits = 0;
  };
  if (!strcmp(line, "grip open")) {
    if (!requireManualGrip()) return;
    setManualGrip(false, false, gripperOpen, false);
    Serial.printf("Gripper opening to %d\r\n", gripperOpen); return;
  }
  if (!strcmp(line, "grip close")) {
    if (!requireManualGrip()) return;
    setManualGrip(false, true, gripperClosed, true);
    Serial.printf("Gripper closing to %d with contact load sensing\r\n", gripperClosed); return;
  }
  if (!strcmp(line, "grip service")) {
    if (!requireManualGrip()) return;
    setManualGrip(true, false, gripperService, false);
    Serial.printf("Gripper opening to service position %d (run 'grip open' or 'grip close' before Auto)\r\n",
                  gripperService);
    return;
  }
  float gRaw; char gExtra;
  if (sscanf(line, "grip %f %c", &gRaw, &gExtra) == 1 && isfinite(gRaw)) {
    if (!requireManualGrip()) return;
    const float clampedGoal = clamp(gRaw, (float)lowerLimit(4), (float)upperLimit(4));
    setManualGrip(false, clampedGoal < target[4], clampedGoal, false);
    Serial.printf("Gripper target set to %.1f\r\n", gripGoal); return;
  }

  Serial.printf("Unknown command: '%s' (len=%u)\r\n", line, unsigned(strlen(line)));
  Serial.println("Commands: status | fk | home | stand | save [1..20] | points | ik X Y Z [P] | pick X1 Y1 Z1 X2 Y2 Z2 [P1 [P2]] | pick A to B | grip open|close|service | move J1 J2 J3 J4 G | torque on|off | stop | arm | disarm | scan");
}
void sanitizeAndDispatch(char *raw, size_t rawLen) {
  size_t w = 0;
  bool prevSpace = true;
  for (size_t i = 0; i < rawLen; ++i) {
    unsigned char c = static_cast<unsigned char>(raw[i]);
    if (c == '\t') c = ' ';
    if (c < 0x20 || c >= 0x7F) continue;
    if (c == ' ') {
      if (prevSpace) continue;
      prevSpace = true;
      raw[w++] = ' ';
    } else {
      prevSpace = false;
      if (c >= 'A' && c <= 'Z') c = static_cast<unsigned char>(c + ('a' - 'A'));
      raw[w++] = static_cast<char>(c);
    }
  }
  if (w > 0 && raw[w - 1] == ' ') --w;
  raw[w] = '\0';
  if (w > 0) command(raw);
}
void console() {
  static char line[160]; static size_t length = 0; static bool overflow = false;
  static uint8_t escState = 0;
  for (int budget = 0; budget < 32 && Serial.available(); ++budget) {
    int rawCh = Serial.read();
    if (rawCh < 0) break;
    unsigned char ch = static_cast<unsigned char>(rawCh);
    if (escState == 1) {
      if (ch == '[') { escState = 2; continue; }
      if (ch == 'O') { escState = 3; continue; }
      escState = 0;
    } else if (escState == 2) {
      if (ch >= 0x40 && ch <= 0x7E) escState = 0;
      continue;
    } else if (escState == 3) {
      escState = 0;
      continue;
    }
    if (ch == 0x1B) { escState = 1; continue; }
    if (ch == '\r' || ch == '\n') {
      if (overflow) Serial.println("Command too long");
      else if (length) sanitizeAndDispatch(line, length);
      length = 0; overflow = false;
    } else if (ch == '\b' || ch == 127) {
      if (length) --length;
    } else if (ch == '\t' || (ch >= 0x20 && ch < 0x7F)) {
      if (length + 1 < sizeof(line)) line[length++] = static_cast<char>(ch);
      else overflow = true;
    }
  }
}
}

void armPublishGamepad(float lx,float ly,float ry,bool up,bool down,bool a,bool home,bool b) {
  portENTER_CRITICAL(&padMux);
  sharedPad.axes[0]=lx; sharedPad.axes[1]=ly; sharedPad.axes[2]=ry;
  sharedPad.axes[3]=float(up)-float(down);
  if(a && !sharedPad.a) ++sharedPad.aEdges;
  if(home && !sharedPad.home) ++sharedPad.homeEdges;
  if(b && !sharedPad.b) ++sharedPad.bEdges;
  sharedPad.a=a; sharedPad.home=home; sharedPad.b=b;
  sharedPad.connected=true; sharedPad.timestamp=millis();
  portEXIT_CRITICAL(&padMux);
}
void armGamepadDisconnected() {
  portENTER_CRITICAL(&padMux);
  sharedPad.connected=false; ++sharedPad.generation;
  portEXIT_CRITICAL(&padMux);
}
void armBegin() {
  Preferences prefs;
  if(prefs.begin("robot-arm",false)) {
    StoredConfig loaded;
    if(prefs.getBytesLength("config")==sizeof(loaded) &&
       prefs.getBytes("config",&loaded,sizeof(loaded))==sizeof(loaded) &&
       (loaded.version>=2 && loaded.version<=6)) {
      if(loaded.version<5) {
        loaded.joints[1].direction=-loaded.joints[1].direction;
        loaded.joints[2].direction=-loaded.joints[2].direction;
      }
      if(loaded.version<6) {
        loaded.joints[4].minimum=gripperClosed;
        loaded.joints[4].maximum=gripperOpen;
      }
      bool valid=true;
      for(int i=0;i<jointCount;++i) valid &= validConfig(loaded.joints[i],i);
      if(valid) {
        if(loaded.version==2) {
          // Preserve saved mechanical limits and directions of the other joints.
          for(int i=0;i<4;++i) {
            loaded.joints[i].speed=config.joints[i].speed;
            loaded.joints[i].acceleration=config.joints[i].acceleration;
            loaded.joints[i].nativeSpeed=config.joints[i].nativeSpeed;
          }
          loaded.joints[3].direction=-loaded.joints[3].direction;
          loaded.version=3;
          Serial.println("Config v2 -> v3 in RAM: faster manual, wrist reversed; limits preserved. Save optional.");
        }
        if(loaded.version==3) {
          loaded.joints[4].speed=config.joints[4].speed;
          loaded.joints[4].acceleration=config.joints[4].acceleration;
          loaded.joints[4].nativeSpeed=config.joints[4].nativeSpeed;
          loaded.version=4;
          Serial.println("Config v4: faster gripper, existing limits/directions preserved.");
        }
        loaded.version=6;
        config=loaded;
      }
    }
    SavedPointStore loadedPts;
    if (prefs.getBytesLength("waypoints") == sizeof(loadedPts) &&
        prefs.getBytes("waypoints", &loadedPts, sizeof(loadedPts)) == sizeof(loadedPts) &&
        loadedPts.version == 1) {
      int validPts = 0;
      for (int i = 0; i < maxSavedPoints; ++i) {
        const auto &pt = loadedPts.points[i];
        if (pt.valid && isfinite(pt.x) && isfinite(pt.y) && isfinite(pt.z) && isfinite(pt.pitch)) {
          savedPoints.points[i] = pt;
          ++validPts;
        }
      }
      if (validPts > 0) Serial.printf("Loaded %d saved FK point(s) from NVS.\r\n", validPts);
    }
    prefs.end();
  }
  bus.begin(); inspect(); tickAt=millis();
  Serial.printf("SCS225 UART1 TX GPIO%d RX GPIO%d 1Mbps.\r\n", uartTx, uartRx);
  Serial.println("Waiting for bus + neutral gamepad 500ms. After stop/fault: press/release HOME with sticks centered.");
}
void armTick() {
  console();
  uint32_t now=millis(), elapsed=now-tickAt;
  if(elapsed<periodMs) return;
  tickAt=now;
  if(elapsed>40) ++deadlineMisses;
  bool gripSample= pollIndex==4;
  bus.read(pollIndex,feedback[pollIndex]); pollIndex=(pollIndex+1)%jointCount;
  // Keep arm polling unchanged; while sensing, additionally read ID6 each tick.
  if(gripSenseActive && !gripSample) { bus.read(4,feedback[4]); gripSample=true; }
  Pad p=snapshot();
  if(source==Source::Hold) {
    if(p.connected && p.homeEdges!=homeSeen) { recoveryPending=true; neutralSince=0; }
    homeSeen=p.homeEdges; aSeen=p.aEdges; bSeen=p.bEdges;
    if(startupPending && !inspected && now-lastScanAt>=2000) {
      inspect(false, false); tickAt=millis(); return;
    }
    bool stationary=true;
    for(float v:velocity) stationary &= fabsf(v)<0.01f;
    if(!torqueDisabled && (startupPending || recoveryPending) && p.connected && neutral(p) && (!armed || stationary)) {
      if(!neutralSince) neutralSince=now;
      if(now-neutralSince>=500) {
        if(recoveryPending && (!inspected || faulted)) {
          if(now-lastScanAt>=2000) { inspect(false, faulted); tickAt=millis(); }
          neutralSince=0; return;
        }
        if(ready()) { char armCommand[]="arm"; command(armCommand); return; }
      }
    } else neutralSince=0;
    if((startupPending || recoveryPending) && now-lastWaitLog>=10000) {
      lastWaitLog=now;
      uint8_t validMask=0;
      for(int i=0;i<jointCount;++i) if(fresh(i)) validMask|=1U<<i;
      Serial.printf("WAIT bus=%u feedbackMask=%02X/1F pad=%u neutral=%u ready=%u\r\n",
                    inspected,validMask,p.connected,neutral(p),ready());
      reportBlockers();
      if(!armed && !inspected) { bus.diagnose(); tickAt=millis(); return; }
    }
  }
  if(!armed) return;
  if(source==Source::Auto && elapsed>100) { stop("control deadline exceeded",true); return; }
  // Manual is open-loop jog by request. Feedback is telemetry only once armed.
  for(int i=0;source==Source::Auto && i<jointCount;++i) {
    if(!fresh(i) && feedback[i].valid && feedback[i].state==0) {
      bus.read(i,feedback[i]);
    }
    if(!fresh(i)) { jointFault(i,"feedback stale or servo status error"); return; }
    // Commands remain strictly clamped; allow small measurement/deadband noise.
    if(feedback[i].position<lowerLimit(i)-5 || feedback[i].position>upperLimit(i)+5) {
      jointFault(i,"measured position outside limits (+/-5 raw tolerance)"); return;
    }
    const float ageSeconds=(millis()-feedback[i].at)/1000.0f;
    const float tolerance=trackingTolerance+config.joints[i].speed*ageSeconds;
    if(fabsf(target[i]-feedback[i].position)>tolerance) {
      if(!trackingSince[i]) trackingSince[i]=now;
      if(now-trackingSince[i]>=trackingDwellMs && feedback[i].lastReadOk) {
        jointFault(i,"persistent following error"); return;
      }
    } else trackingSince[i]=0;
  }
  // Event-driven USB controllers need not report unchanged input repeatedly.
  static bool padWasConnected = false;
  if (p.connected) {
    padWasConnected = true;
    if (p.generation != generationSeen) generationSeen = p.generation;
  } else if (padWasConnected) {
    padWasConnected = false;
    if (source != Source::Hold) stop("USB input lost; neutral + arm required");
  }
  bool home=p.homeEdges!=homeSeen, a=p.aEdges!=aSeen, b=p.bEdges!=bSeen;
  homeSeen=p.homeEdges; aSeen=p.aEdges; bSeen=p.bEdges;
  if(home) {
    slow=!slow;
    if(source==Source::Auto) stop("mode changed");
    Serial.println(slow ? "MANUAL 30-60%" : "MANUAL 60-100%");
  }
  if(source==Source::Auto && p.connected && (!neutral(p) || a || home || b)) stop("manual override");
  // Do not integrate a large jump after a delayed loop iteration.
  float dt=fminf(elapsed/1000.0f,0.04f);
  if(source==Source::Auto) {
    const bool motionPhase = (ppCurrentStep < 0 || ppState == PPState::Moving);
    if(motionPhase) {
      float u=clamp((now-autoAt)/(autoSeconds*1000),0,1);
      float blend=u*u*u*(10+u*(-15+6*u));
      bool reached=u>=1;
      const bool holdingObjectInPP = (ppCurrentStep >= 2 && ppCurrentStep <= 4);
      for(int i=0;i<jointCount;++i) {
        target[i]=autoStart[i]+(autoEnd[i]-autoStart[i])*blend;
        velocity[i]=(autoEnd[i]-autoStart[i])*30*u*u*(1-u)*(1-u)/autoSeconds;
        if (i == 4 && holdingObjectInPP) continue;
        reached &= feedback[i].lastReadOk && fabsf(feedback[i].position-autoEnd[i])<=autoReachTolerance;
      }
      if(reached) { if(!autoStable) autoStable=now; }
      else autoStable=0;

      if(autoStable && now-autoStable>=250) {
        if(ppCurrentStep >= 0 && ppCurrentStep < ppTotal) {
          if(ppPath[ppCurrentStep].isStopAndAct) {
            ppState = PPState::Gripping;
            ppTimer = now;
            gripClosing = ppPath[ppCurrentStep].gripperClosing;
            gripGoal = clamp((float)(gripClosing ? KIN_GRIPPER_CLOSED_RAW : KIN_GRIPPER_OPEN_RAW),
                             (float)lowerLimit(4), (float)upperLimit(4));
            gripping = true;
            gripSenseActive = gripClosing;
            gripLoadHits = 0;
            snprintf(autoModeLabel, sizeof(autoModeLabel), "PP %dG", ppCurrentStep + 1);
            Serial.printf(">>> [PICK & PLACE STEP %d/6] %s gripper...\n",
                          ppCurrentStep + 1, gripClosing ? "CLOSING" : "OPENING");
          } else {
            ppState = PPState::Pausing;
            ppTimer = now;
          }
        } else {
          stop("AUTO reached");
        }
      } else if(now-autoAt>autoSeconds*1000+6000) {
        for (int i = 0; i < jointCount; ++i) {
          if (i == 4 && holdingObjectInPP) continue;
          const float err = fabsf(feedback[i].position - autoEnd[i]);
          if (!feedback[i].lastReadOk || err > autoReachTolerance) {
            Serial.printf("AUTO timeout detail ID%u: measured=%d goal=%.1f err=%.1f ok=%d\r\n",
                          ids[i], feedback[i].position, autoEnd[i], err, feedback[i].lastReadOk);
          }
        }
        stop("AUTO timeout",true);
      }
    }

    if(ppCurrentStep >= 0 && ppCurrentStep < ppTotal) {
      if(ppState == PPState::Gripping) {
        checkGripperContact(gripSample);
        if(gripping) {
          float diff = gripGoal - target[4];
          float rate = gripClosing ? gripperClosingSpeed : config.joints[4].speed;
          float maxStep = rate * dt;
          float nextGripTarget = (fabsf(diff) <= maxStep)
                                     ? gripGoal
                                     : clamp(target[4] + copysignf(maxStep, diff),
                                             static_cast<float>(lowerLimit(4)), static_cast<float>(upperLimit(4)));
          if (gripClosing && feedback[4].lastReadOk && feedback[4].valid) {
            // Giữ target[4] không vượt quá vị trí đo > 55 raw để tránh lỗi following error khi gặp vật mềm/kẹt nhẹ
            const float softLeadFloor = clamp(static_cast<float>(feedback[4].position) - 55.0f,
                                              static_cast<float>(lowerLimit(4)), static_cast<float>(upperLimit(4)));
            nextGripTarget = fmaxf(nextGripTarget, softLeadFloor);
          }
          target[4] = nextGripTarget;
          if(fabsf(gripGoal - target[4]) <= 0.5f) {
            target[4] = gripGoal;
            gripping = false;
            gripSenseActive = false; gripLoadHits = 0;
          }
        }
        if(!gripping || (now - ppTimer >= 4200)) {
          if (gripClosing && feedback[4].lastReadOk &&
              feedback[4].position - target[4] > KIN_GRIPPER_SQUEEZE_EXTRA + 20) {
            target[4] = clamp(static_cast<float>(feedback[4].position - KIN_GRIPPER_SQUEEZE_EXTRA),
                              static_cast<float>(lowerLimit(4)), static_cast<float>(upperLimit(4)));
            gripGoal = target[4];
            velocity[4] = 0;
            Serial.printf(">>> [PICK & PLACE GRIP CLAMP] Held at raw=%.0f (measured=%d)\n",
                          target[4], feedback[4].position);
          }
          gripping = false; gripSenseActive = false; gripLoadHits = 0;
          ppState = PPState::Pausing;
          ppTimer = now;
        }
      } else if(ppState == PPState::Pausing) {
        if(now - ppTimer >= 200) {
          ppCurrentStep++;
          if(ppCurrentStep < ppTotal) {
            float nextPose[5];
            for (int k = 0; k < 5; ++k) nextPose[k] = ppPath[ppCurrentStep].raw[k];
            if (ppCurrentStep >= 2 && ppCurrentStep <= 4) {
              nextPose[4] = clamp(target[4], (float)lowerLimit(4), (float)upperLimit(4));
            }
            ppState = PPState::Moving;
            char stepLabel[12];
            snprintf(stepLabel, sizeof(stepLabel), "PP %d/6", ppCurrentStep + 1);
            Serial.printf(">>> [PICK & PLACE STEP %d/6] Moving...\n", ppCurrentStep + 1);
            if (!startAutoPose(nextPose, true, stepLabel)) {
              stop("PICK & PLACE aborted");
            }
          } else {
            ppCurrentStep = -1;
            ppState = PPState::None;
            stop("PICK & PLACE complete!");
          }
        }
      }
    }
    if (source == Source::Auto && (uint32_t)(now - lastAutoLogAt) >= autoTelemetryPeriodMs) {
      printAutoTelemetryRow(now);
    }
  } else {
    if(b && source==Source::Manual && !neutralRequired) {
      gripSenseActive=false; gripLoadHits=0;
      gripService=true; gripClosing=false;
      gripGoal=gripperService; gripping=true;
      Serial.println("Gripper B: service position 1023");
    } else if(a && source==Source::Manual && !neutralRequired) {
      // After service, first A returns to 800; subsequent A toggles 350/800.
      gripClosing=gripService ? false : !gripClosing;
      gripService=false;
      gripGoal=gripClosing ? gripperClosed : gripperOpen;
      gripping=true;
      gripSenseActive=gripClosing; gripLoadHits=0;
    }
    // Do not count feedback acquired before this tick's A/B command.
    if(!a && !b) checkGripperContact(gripSample);
    for(int i=0;i<jointCount;++i) {
      const auto &c=config.joints[i]; float desired=0;
      if(source==Source::Manual && !neutralRequired) {
        if(i<4) {
          if(p.connected) desired=manualScale(p.axes[i])*c.direction*c.speed;
        } else if(gripping) {
          float distance=gripGoal-target[i];
          const float speed=gripClosing && !gripService ? fminf(c.speed,gripperClosingSpeed) : c.speed;
          desired=copysignf(fminf(speed,sqrtf(2*c.acceleration*fabsf(distance))),distance);
        }
      }
      // Clamp the integrator to application intersected with servo EEPROM limits.
      // If booted outside that range, preserve the pose and permit inward jog only.
      // Gripper A/B service goals remain independent of the arm joint limits.
      if(i<4 && lowerLimit(i)>=upperLimit(i)) { velocity[i]=0; continue; }
      const float lo=i==4 ? fminf(target[i],gripperClosed) : fminf(target[i],lowerLimit(i));
      const float hi=i==4 ? fmaxf(target[i],gripping ? gripGoal : gripperOpen) : fmaxf(target[i],upperLimit(i));
      if((target[i]<=lo && velocity[i]<0) || (target[i]>=hi && velocity[i]>0)) velocity[i]=0;
      desired=clamp(desired,-sqrtf(2*c.acceleration*fmaxf(0,target[i]-lo)),
                    sqrtf(2*c.acceleration*fmaxf(0,hi-target[i])));
      velocity[i]+=clamp(desired-velocity[i],-c.acceleration*dt,c.acceleration*dt);
      float next=target[i]+velocity[i]*dt;
      if(i==4 && gripping && (gripGoal-target[i])*(gripGoal-next)<=0) { next=gripGoal; velocity[i]=0; }
      target[i]=clamp(next,lo,hi);
      if(target[i]!=next || (target[i]<=lo && velocity[i]<0) ||
         (target[i]>=hi && velocity[i]>0)) velocity[i]=0;
    }
    if(gripping) {
      if(fabsf(target[4]-gripGoal)<0.5f && fabsf(velocity[4])<0.01f) {
        gripping=false;
        gripSenseActive=false;
        gripLoadHits=0;
        Serial.println("Gripper target sent (actual position not enforced)");
      }
    }
  }
  if(armed) bus.send(target,config);
}
