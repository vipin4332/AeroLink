// PC tests for aerolink_core.h and aerolink_flog.h
#include <cassert>
#include <cstdio>
#include <cstring>

#define UPLINK_POLICY 1
#define ALLOW_VEHICLE_COMMANDS 1
#include "../firmware/AeroLink/aerolink_core.h"
#include "../firmware/AeroLink/aerolink_flog.h"

static void testFrame() {
  uint8_t out[AL_MAX_FRAME], in[5] = {1, 2, 3, 4, 5}, seq, type, len;
  const uint8_t* p;
  size_t n = alBuild(out, 7, AL_TYPE_MAV, in, sizeof(in));
  assert(alParse(out, n, &seq, &type, &p, &len) == AL_OK);
  assert(seq == 7 && type == AL_TYPE_MAV && len == 5 && memcmp(p, in, 5) == 0);
  out[5] ^= 1;
  assert(alParse(out, n, &seq, &type, &p, &len) == AL_E_CRC);
}

static bool allowed(float p2, uint16_t cmd) {
  uint8_t f[64];
  size_t n = mavBuildCommandLong(f, 0, 255, 190, 1, 1, cmd, 1, p2);
  MavParser parser;
  bool done = false;
  for (size_t i = 0; i < n; i++) done = parser.feed(f[i]);
  assert(done);
  return mavUplinkWhitelisted(parser.frame());
}

static void testFilter() {
  assert(allowed(0, MAV_CMD_ARM_DISARM));
  assert(!allowed(21196, MAV_CMD_ARM_DISARM));   // force disarm
  assert(!allowed(0, 246));                      // reboot
}

static uint8_t flashMem[64 * FLOG_SECTOR];
static uint64_t clockUs = 0;
static int fRead(uint32_t o, void* b, size_t n) { memcpy(b, flashMem + o, n); return 0; }
static int fWrite(uint32_t o, const void* b, size_t n) { memcpy(flashMem + o, b, n); return 0; }
static int fErase(uint32_t o, size_t n) { memset(flashMem + o, 0xFF, n); return 0; }
static uint64_t fNow() { return clockUs += 1000; }
static void fOut(const uint8_t*, size_t) {}

static void testLog() {
  static FlightLog<64, 4096> log;
  static const FlogOps ops = {fRead, fWrite, fErase, fNow, fOut};
  memset(flashMem, 0xFF, sizeof(flashMem));
  FlogCfg c = {sizeof(flashMem), 8 * FLOG_SECTOR, 'A', 0, 0, 0, 0};
  assert(log.begin(&ops, sizeof(flashMem), c));
  assert(log.startFlight(false) == 1);
  uint8_t hb[32];
  size_t n = mavBuildHeartbeat(hb, 0, 1, 1);
  for (int i = 0; i < 100; i++) { log.record(hb, (uint16_t)n); clockUs += 2000000; log.service(i); }
  log.stopFlight();
  assert(log.recs == 100 && log.drops == 0 && log.ioErr == 0);
}

int main() {
  testFrame();
  testFilter();
  testLog();
  puts("all tests passed");
}
