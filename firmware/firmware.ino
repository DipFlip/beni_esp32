/*
 * Beni ESP32-C3 Serial-to-BLE Xbox Series X Gamepad Bridge
 *
 * Presents the ESP32-C3 as an Xbox Wireless Controller (VID 0x045E, PID 0x0B13)
 * over BLE HID so iOS GCController / Mondo app receives stick and button inputs
 * sent from a host computer over USB serial.
 *
 * Serial protocol (115200 / USB-CDC, newline-terminated ASCII):
 *   S <lx> <ly> <rx> <ry> <lt> <rt> <hat> <buttons>
 *     lx, ly, rx, ry : -32767..32767 (0 = center; HID Y negative = stick up)
 *     lt, rt         : 0..32767      (0 = released)
 *     hat            : 0..8          (0=center, 1=N, 2=NE, 3=E, 4=SE, 5=S, 6=SW, 7=W, 8=NW)
 *     buttons        : decimal or 0x hex bitmask:
 *                      0x0001 A      0x0002 B      0x0004 X      0x0008 Y
 *                      0x0010 LB     0x0020 RB     0x0040 LS     0x0080 RS
 *                      0x0100 SELECT 0x0200 START  0x0400 GUIDE  0x0800 SHARE
 *   STOP             - center all sticks and release all buttons immediately
 *   PING             - replies PONG
 *   STATUS           - replies connection, watchdog, and BLE address info
 *   WATCHDOG <ms>    - set deadman timeout (50..10000 ms, default 300 ms)
 *   PAIR             - disconnect active peer and advertise for new pairing
 *   CLEARBONDS       - clear all stored BLE bonds and reboot
 *   HELP             - print command summary
 */

#include <Arduino.h>
#include <BleGamepad.h>
#include <NimBLEDevice.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

namespace {

constexpr uint32_t kDefaultWatchdogMs = 300;
constexpr uint32_t kMinWatchdogMs = 50;
constexpr uint32_t kMaxWatchdogMs = 10000;
constexpr size_t kLineBufSize = 128;

class BeniBleGamepad : public BleGamepad {
 public:
  using BleGamepad::BleGamepad;

 protected:
  void onStarted(NimBLEServer *pServer) override {
    // Enable scan response so "Xbox Wireless Controller" (26 bytes) fits in the
    // scan response packet instead of overflowing the 31-byte primary adv packet.
    pServer->getAdvertising()->enableScanResponse(true);
  }
};

BeniBleGamepad bleGamepad;
BleGamepadConfiguration config;

struct PadState {
  int16_t lx = 0;
  int16_t ly = 0;
  int16_t rx = 0;
  int16_t ry = 0;
  int16_t lt = 0;
  int16_t rt = 0;
  uint8_t hat = HAT_CENTERED;
  uint16_t buttons = 0;

  bool isNeutral() const {
    return lx == 0 && ly == 0 && rx == 0 && ry == 0 &&
           lt == 0 && rt == 0 && hat == HAT_CENTERED && buttons == 0;
  }
};

PadState currentState;
uint32_t watchdogMs = kDefaultWatchdogMs;
uint32_t lastCmdMs = 0;
bool wasConnected = false;

char lineBuf[kLineBufSize];
size_t lineLen = 0;
bool lineOverflow = false;

int16_t clampStick(long v) {
  if (v < -32767) return -32767;
  if (v > 32767) return 32767;
  return static_cast<int16_t>(v);
}

int16_t clampTrigger(long v) {
  if (v < 0) return 0;
  if (v > 32767) return 32767;
  return static_cast<int16_t>(v);
}

uint8_t clampHat(long v) {
  if (v < 0 || v > 8) return HAT_CENTERED;
  return static_cast<uint8_t>(v);
}

void applyState(const PadState &s, bool sendNow) {
  currentState = s;
  bleGamepad.setLeftThumb(s.lx, s.ly);
  bleGamepad.setRightThumb(s.rx, s.ry);
  bleGamepad.setTriggers(s.lt, s.rt);
  bleGamepad.setHat1(static_cast<signed char>(s.hat));
  bleGamepad.setButtonsFromMask(static_cast<uint64_t>(s.buttons & 0x07FFu));
  if (s.buttons & 0x0800u) {
    bleGamepad.pressSpecialButton(BACK_BUTTON);
  } else {
    bleGamepad.releaseSpecialButton(BACK_BUTTON);
  }
  if (sendNow && bleGamepad.isConnected()) {
    bleGamepad.sendReport();
  }
}

void neutralize(bool sendNow) {
  PadState neutral;
  applyState(neutral, sendNow);
}

void printStatus() {
  std::string selfAddr = NimBLEDevice::getAddress().toString();
  Serial.printf(
      "STATUS connected=%d active=%d watchdog_ms=%lu self=%s peer=%s mode=XInputSeriesX\n",
      bleGamepad.isConnected() ? 1 : 0,
      currentState.isNeutral() ? 0 : 1,
      static_cast<unsigned long>(watchdogMs),
      selfAddr.c_str(),
      bleGamepad.getStringAddress().c_str());
}

void handleStateCommand(const char *args) {
  long vals[8];
  const char *p = args;
  for (int i = 0; i < 8; ++i) {
    while (*p == ' ' || *p == '\t') ++p;
    if (*p == '\0') {
      Serial.println("ERR expected 8 args: S lx ly rx ry lt rt hat buttons");
      return;
    }
    char *end = nullptr;
    vals[i] = (i == 7) ? static_cast<long>(strtoul(p, &end, 0)) : strtol(p, &end, 10);
    if (end == p) {
      Serial.println("ERR bad number in S command");
      return;
    }
    p = end;
  }

  PadState next;
  next.lx = clampStick(vals[0]);
  next.ly = clampStick(vals[1]);
  next.rx = clampStick(vals[2]);
  next.ry = clampStick(vals[3]);
  next.lt = clampTrigger(vals[4]);
  next.rt = clampTrigger(vals[5]);
  next.hat = clampHat(vals[6]);
  next.buttons = static_cast<uint16_t>(vals[7] & 0x0FFFu);

  lastCmdMs = millis();
  applyState(next, true);
}

void handleLine(char *line) {
  while (*line == ' ' || *line == '\t') ++line;
  size_t n = strlen(line);
  while (n > 0 && (line[n - 1] == ' ' || line[n - 1] == '\t' || line[n - 1] == '\r')) {
    line[--n] = '\0';
  }
  if (n == 0) return;

  if ((line[0] == 'S' || line[0] == 's') && (line[1] == ' ' || line[1] == '\t')) {
    handleStateCommand(line + 2);
    return;
  }

  // Uppercase command verb for case-insensitive control commands.
  char cmd[24];
  size_t ci = 0;
  while (line[ci] != '\0' && line[ci] != ' ' && line[ci] != '\t' && ci + 1 < sizeof(cmd)) {
    cmd[ci] = static_cast<char>(toupper(static_cast<unsigned char>(line[ci])));
    ++ci;
  }
  cmd[ci] = '\0';
  const char *rest = line + ci;
  while (*rest == ' ' || *rest == '\t') ++rest;

  if (strcmp(cmd, "PING") == 0) {
    Serial.println("PONG");
  } else if (strcmp(cmd, "STATUS") == 0) {
    printStatus();
  } else if (strcmp(cmd, "STOP") == 0) {
    lastCmdMs = millis();
    neutralize(true);
    Serial.println("OK STOP");
  } else if (strcmp(cmd, "WATCHDOG") == 0) {
    char *end = nullptr;
    unsigned long ms = strtoul(rest, &end, 10);
    if (end == rest || ms < kMinWatchdogMs || ms > kMaxWatchdogMs) {
      Serial.printf("ERR watchdog must be %lu..%lu ms\n",
                    static_cast<unsigned long>(kMinWatchdogMs),
                    static_cast<unsigned long>(kMaxWatchdogMs));
      return;
    }
    watchdogMs = static_cast<uint32_t>(ms);
    Serial.printf("OK WATCHDOG %lu\n", static_cast<unsigned long>(watchdogMs));
  } else if (strcmp(cmd, "PAIR") == 0) {
    neutralize(true);
    NimBLEServer *srv = NimBLEDevice::getServer();
    if (srv) {
      for (uint16_t handle : srv->getPeerDevices()) {
        srv->disconnect(handle);
      }
      srv->startAdvertising();
    }
    Serial.println("OK PAIR");
  } else if (strcmp(cmd, "CLEARBONDS") == 0) {
    neutralize(true);
    Serial.println("OK CLEARBONDS");
    Serial.flush();
    delay(50);
    bleGamepad.deleteAllBonds(true);
  } else if (strcmp(cmd, "HELP") == 0) {
    Serial.println("CMDS: S lx ly rx ry lt rt hat buttons | STOP | PING | STATUS | WATCHDOG ms | PAIR | CLEARBONDS");
  } else {
    Serial.printf("ERR unknown command: %s\n", cmd);
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(200);

  config.setGamepadMode(GamepadMode::XInputSeriesX);
  config.setAutoReport(false);
  bleGamepad.begin(&config);

  lastCmdMs = millis();
  neutralize(false);

  Serial.println("READY beni-esp32-gamepad mode=XInputSeriesX");
}

void loop() {
  const bool connected = bleGamepad.isConnected();
  if (connected && !wasConnected) {
    wasConnected = true;
    neutralize(true);
    Serial.println("EVENT CONNECTED");
  } else if (!connected && wasConnected) {
    wasConnected = false;
    neutralize(false);
    Serial.println("EVENT DISCONNECTED");
  }

  bool readAny = false;
  while (Serial.available() > 0) {
    readAny = true;
    int ch = Serial.read();
    if (ch < 0) break;
    if (ch == '\n') {
      if (!lineOverflow) {
        lineBuf[lineLen] = '\0';
        handleLine(lineBuf);
      } else {
        Serial.println("ERR line too long");
      }
      lineLen = 0;
      lineOverflow = false;
    } else if (ch != '\r') {
      if (lineLen + 1 < kLineBufSize) {
        lineBuf[lineLen++] = static_cast<char>(ch);
      } else {
        lineOverflow = true;
      }
    }
  }

  const uint32_t now = millis();
  if (!currentState.isNeutral() && (now - lastCmdMs >= watchdogMs)) {
    neutralize(true);
    Serial.println("EVENT WATCHDOG_STOP");
  }

  if (!readAny) {
    delay(1);
  }
}
