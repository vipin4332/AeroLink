/* AeroLink v2.5  -  custom MAVLink telemetry link
 *
 *   Pixhawk TELEM2 <-> ESP32(AIR) <-> CC1101 ~~~ CC1101 <-> ESP32(GROUND) <-> USB <-> Mission Planner / QGC
 *
 * Files:
 *   AeroLink.ino        main logic
 *   aerolink_config.h   user settings (role, pins, RF, modes)
 *   aerolink_core.h     protocol: CRC, frame, MAVLink parser, uplink filter
 *   aerolink_flog.h     flight log engine: .tlog in flash, quota, auto-delete
 *
 * Protocol (half-duplex ping-pong):
 *   AIR transmits (data or BEACON), GROUND replies at once (uplink data or ACK).
 *   GROUND never transmits on its own, so the two sides do not collide.
 *
 * Sections: 1. Common   2. AIR unit   3. GROUND unit */

#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include <Preferences.h>
#include "esp_system.h"
#include "aerolink_config.h"
#include "aerolink_core.h"

#ifndef FLIGHT_LOG
#define FLIGHT_LOG 0
#endif
#if FLIGHT_LOG
#include "aerolink_flog.h"
#include "esp_partition.h"
#include "esp_timer.h"
#endif

#ifndef UPLINK_DENY_ACK
#define UPLINK_DENY_ACK 1
#endif
#ifndef AERO_DIAG
#define AERO_DIAG 0                  /* 1 = per-second [DIAG] line (radio timing / error counters) */
#endif
#ifndef GROUND_REPLY_DELAY_US
#define GROUND_REPLY_DELAY_US 0      /* GROUND waits this long before replying (0 = original behaviour) */
#endif
/* defaults, so that the sketch still compiles with an older config file */
#ifndef RF_PQT
#define RF_PQT 4
#endif
#ifndef RF_PQT_STRICT
#define RF_PQT_STRICT 7
#endif
#ifndef USE_PQT_DEFAULT
#define USE_PQT_DEFAULT 1
#endif
#ifndef TX_WAIT_MS
#define TX_WAIT_MS 40
#endif
#ifndef AUTO_RECOVER
#define AUTO_RECOVER 1
#endif
#ifndef RECOVER_BAD_STREAK
#define RECOVER_BAD_STREAK 10
#endif
#ifndef RECOVER_TX_FAIL_STREAK
#define RECOVER_TX_FAIL_STREAK 5
#endif
#ifndef RECOVER_BAD_QUIET_MS
#define RECOVER_BAD_QUIET_MS 1000     /* re-initialise on a bad streak only if no good frame arrived for this long */
#endif
#ifndef NO_RX_REARM_MS
#define NO_RX_REARM_MS 5000
#endif
#ifndef RECOVER_LINK_DOWN_MS
#define RECOVER_LINK_DOWN_MS 10000
#endif
#ifndef SERIAL_CMDS
#define SERIAL_CMDS 1
#endif
#ifndef USB_WAIT_MS
#define USB_WAIT_MS 2000
#endif
#ifndef BOOT_INFO
#define BOOT_INFO 1
#endif

#ifndef BUILD_FLIGHT
#define BUILD_FLIGHT 0
#endif
#ifndef FLIGHT_LOG_START_MODE
#define FLIGHT_LOG_START_MODE 1       /* 1 = on ARM, 2 = at boot (bench), 0 = serial command only */
#endif
#ifndef FLIGHT_LOG_QUOTA_KB
#define FLIGHT_LOG_QUOTA_KB 6144
#endif
#ifndef FLIGHT_LOG_RESERVE_KB
#define FLIGHT_LOG_RESERVE_KB 1536
#endif
#ifndef FLIGHT_LOG_TAIL_S
#define FLIGHT_LOG_TAIL_S 5
#endif
#ifndef FLIGHT_LOG_HB_TIMEOUT_S
#define FLIGHT_LOG_HB_TIMEOUT_S 10
#endif
#ifndef FLIGHT_LOG_BUF_KB
#define FLIGHT_LOG_BUF_KB 16
#endif
#ifndef FLIGHT_LOG_ERASE_GAP_MS
#define FLIGHT_LOG_ERASE_GAP_MS 1000
#endif
#ifndef LOG_ENABLE
#define LOG_ENABLE 1                 /* 0 = print nothing on Serial (flight) */
#endif
#ifndef UPLINK_NOTICE
#define UPLINK_NOTICE 1
#endif
#ifndef AIR_NOTICE_COMPID
#define AIR_NOTICE_COMPID 192
#endif
#ifndef NOTICE_PER_KEY_MS
#define NOTICE_PER_KEY_MS 10000
#endif
#ifndef NOTICE_MIN_GAP_MS
#define NOTICE_MIN_GAP_MS 1000
#endif

#define UL(x) ((unsigned long)(x))

/* Written for RadioLib 7.x (compile-tested with 7.5.0).
 * 8.x changes CC1101::begin() and the interrupt API, so it will not compile there. */
#if defined(RADIOLIB_VERSION_MAJOR) && (RADIOLIB_VERSION_MAJOR >= 8)
  #error "RadioLib 8.x is not supported. Install RadioLib 7.5.0 from the Arduino Library Manager."
#endif

/* Guard against flying with bench settings */
#if BUILD_FLIGHT
  #if (NODE_ROLE == ROLE_AIR) && SIMULATE_PIXHAWK
    #error "BUILD_FLIGHT=1 needs SIMULATE_PIXHAWK 0, otherwise a fake HEARTBEAT replaces the Pixhawk"
  #endif
  #if UPLINK_POLICY == 2
    #error "BUILD_FLIGHT=1 does not allow UPLINK_POLICY 2 (allow everything)"
  #endif
#endif
#if FLIGHT_LOG
static_assert(FLIGHT_LOG_QUOTA_KB >= 64 && (FLIGHT_LOG_QUOTA_KB % 4) == 0, "FLIGHT_LOG_QUOTA_KB must be at least 64 and a multiple of 4");
static_assert(FLIGHT_LOG_RESERVE_KB * 2 <= FLIGHT_LOG_QUOTA_KB, "FLIGHT_LOG_RESERVE_KB cannot exceed half of the quota");
static_assert(FLIGHT_LOG_BUF_KB >= 4 && FLIGHT_LOG_BUF_KB <= 64, "FLIGHT_LOG_BUF_KB must be between 4 and 64");
#endif
/* reject power levels the CC1101 does not support */
static_assert(RF_TX_POWER_DBM == -30 || RF_TX_POWER_DBM == -20 || RF_TX_POWER_DBM == -15 || RF_TX_POWER_DBM == -10 ||
              RF_TX_POWER_DBM == 0 || RF_TX_POWER_DBM == 5 || RF_TX_POWER_DBM == 7 || RF_TX_POWER_DBM == 10,
              "Invalid RF_TX_POWER_DBM for CC1101: use -30, -20, -15, -10, 0, 5, 7 or 10 dBm");

/* Print nothing when LOG_ENABLE is 0, or when USB carries MAVLink (ground with text mode off) */
#if (!LOG_ENABLE) || ((NODE_ROLE == ROLE_GROUND) && (USB_TEXT_MODE == 0))
  #define LOGF(...)  do {} while (0)
#else
  #define LOGF(...)  Serial.printf(__VA_ARGS__)
#endif

/* ======================================================================
 * 1. COMMON
 * ====================================================================== */
CC1101 radio = new Module(PIN_CS, PIN_GDO0, RADIOLIB_NC, RADIOLIB_NC);

static volatile bool rxFlag = false;               /* set by the ISR: a packet arrived (GDO0 also toggles at the end of TX) */
static volatile uint32_t isrCnt = 0, isrUs = 0;    /* diagnostics: GDO0 interrupt count and time */
void IRAM_ATTR onRadioIrq(void) {
  rxFlag = true;
#if AERO_DIAG
  isrUs = micros(); isrCnt++;                      /* diagnostics only, so the flight ISR stays short */
#endif
}

static AlRxStats rxs;                              /* receive statistics (loss, crc ...) */
static uint8_t   txSeq = 0;                        /* sequence number of transmitted frames */
static int       lastRssi = -127;                  /* RSSI of the last frame (dBm) */
static uint32_t  cTxFrames = 0, cRxBytes = 0;
static uint32_t  lastGoodRxMs = 0;                 /* time of the last good frame */

/* --- recovery / PQT / TX-done diagnostics --- */
static Preferences prefs;
static bool      usePqt = USE_PQT_DEFAULT;         /* saved in NVS (toggle with 'p') */
static uint32_t  cReinit = 0, cBadBurst = 0, cTxFail = 0, cTxViaIrq = 0, cTxViaSpi = 0;
static uint32_t  consecBad = 0, consecTxFail = 0;
static int       lastBadN = 0, lastBadRssi = 0;
static uint32_t  rxRefMs = 0, lastNoRxMs = 0, lastDeepMs = 0;

#if AERO_DIAG
static uint32_t dTxN = 0, dTxErr = 0, dTxDurSum = 0, dTxDurMax = 0, dArmSum = 0, dArmN = 0, dArmErr = 0;
static int      dTxLastSt = 0;
static uint32_t dBadZero = 0, dBadBig = 0, dBadParse = 0, dLastBadN = 0;
static uint32_t dLatSum = 0, dLatMax = 0, dLatN = 0;
static void diagPrint() {
  LOGF("[DIAG] isr=%lu | tx n=%lu err=%lu lastSt=%d dur avg/max=%lu/%lu us done irq/spi=%lu/%lu | rxArm avg=%lu us err=%lu"
       " | bad: len0=%lu lenBig=%lu (last n=%lu) parse=%lu hwcrc=%lu | replyLat avg/max=%lu/%lu us | reinit=%lu\n",
       UL(isrCnt), UL(dTxN), UL(dTxErr), dTxLastSt, UL(dTxN ? dTxDurSum / dTxN : 0), UL(dTxDurMax),
       UL(cTxViaIrq), UL(cTxViaSpi),
       UL(dArmN ? dArmSum / dArmN : 0), UL(dArmErr), UL(dBadZero), UL(dBadBig), UL(dLastBadN), UL(dBadParse),
       UL(rxs.crcErr), UL(dLatN ? dLatSum / dLatN : 0), UL(dLatMax), UL(cReinit));
}
static void diagBanner() {
  LOGF("[DIAG] freq=%.3f br=%.1f dev=%.1f bw=%.1f pre=%d sync=%02X%02X pwr=%d pqt=%d replyDelay=%luus\n",
       (double)RF_FREQ_MHZ, (double)RF_BITRATE_KBPS, (double)RF_FREQDEV_KHZ, (double)RF_RXBW_KHZ,
       (int)RF_PREAMBLE_BITS, (int)RF_SYNC_H, (int)RF_SYNC_L, (int)RF_TX_POWER_DBM,
       (int)(usePqt ? RF_PQT : RF_PQT_STRICT), UL(GROUND_REPLY_DELAY_US));
}
#endif

static bool isLinkUp(uint32_t now) {
  return lastGoodRxMs != 0 && (now - lastGoodRxMs) < LINK_TIMEOUT_MS;
}

/* Print why the board restarted (brownout means the 3.3 V rail is dropping) and library versions */
static void printBootInfo() {
#if BOOT_INFO
  esp_reset_reason_t rr = esp_reset_reason();
  const char* name = "OTHER"; (void)name;
  switch (rr) {
    case ESP_RST_POWERON:  name = "POWER-ON (normal start)"; break;
    case ESP_RST_SW:       name = "SOFTWARE reset"; break;
    case ESP_RST_PANIC:    name = "PANIC / CRASH"; break;
    case ESP_RST_INT_WDT:  name = "INTERRUPT WATCHDOG"; break;
    case ESP_RST_TASK_WDT: name = "TASK WATCHDOG"; break;
    case ESP_RST_WDT:      name = "WATCHDOG"; break;
    case ESP_RST_BROWNOUT: name = "BROWNOUT (3.3 V supply dropped)"; break;
    default: break;
  }
  LOGF("Reset reason: %d = %s\n", (int)rr, name);
#ifdef RADIOLIB_VERSION_MAJOR
  LOGF("RadioLib   : %d.%d.%d\n", (int)RADIOLIB_VERSION_MAJOR, (int)RADIOLIB_VERSION_MINOR, (int)RADIOLIB_VERSION_PATCH);
#endif
#ifdef ESP_ARDUINO_VERSION_MAJOR
  LOGF("ESP32 core : %d.%d.%d\n", (int)ESP_ARDUINO_VERSION_MAJOR, (int)ESP_ARDUINO_VERSION_MINOR, (int)ESP_ARDUINO_VERSION_PATCH);
#endif
#endif
}

/* Wait briefly for the native USB serial console (skipped in MAVLink mode) */
static void usbWait() {
#if USB_WAIT_MS && LOG_ENABLE && !((NODE_ROLE == ROLE_GROUND) && (USB_TEXT_MODE == 0))
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0) < (uint32_t)USB_WAIT_MS) delay(10);
#endif
}

/* Load the PQT choice from NVS and print boot info. Call before rfInit(). */
static void commonBoot() {
  prefs.begin("aero", false);
  usePqt = prefs.getBool("pqt", USE_PQT_DEFAULT);
  printBootInfo();
}

/* Apply preamble length and PQT. The threshold is always passed explicitly. */
static int rfApplyPreamble() {
  int q = usePqt ? RF_PQT : RF_PQT_STRICT;
  int st = radio.setPreambleLength(RF_PREAMBLE_BITS, q);
  LOGF("PQT=%d (%s): setPreambleLength(%d,%d) -> %d  (0 = OK)\n", q, usePqt ? "low threshold" : "strict", (int)RF_PREAMBLE_BITS, q, st);
  return st;
}

/* Full radio configuration from chip reset, shared by rfInit and rfReinit. Does not arm RX. */
static bool rfConfigure() {
  int16_t st = radio.begin(RF_FREQ_MHZ, RF_BITRATE_KBPS, RF_FREQDEV_KHZ, RF_RXBW_KHZ,
                           RF_TX_POWER_DBM, RF_PREAMBLE_BITS);
  if (st != RADIOLIB_ERR_NONE) { LOGF("radio.begin() error code = %d\n", (int)st); return false; }
  st = radio.setSyncWord(RF_SYNC_H, RF_SYNC_L);
  if (st != RADIOLIB_ERR_NONE) { LOGF("setSyncWord() error code = %d\n", (int)st); return false; }
  if (rfApplyPreamble() != RADIOLIB_ERR_NONE) LOGF("WARNING: preamble/PQT not set, using defaults\n");
  radio.setPacketReceivedAction(onRadioIrq);
  return true;
}

static bool rfInit() {
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);   /* ESP32-S3: SPI pins are assigned here */
  if (!rfConfigure()) return false;
  int16_t st = radio.startReceive();
  if (st != RADIOLIB_ERR_NONE) { LOGF("startReceive() error code = %d\n", (int)st); return false; }
  return true;
}

/* If init fails (wiring / 3.3 V), blink the LED quickly and retry after about 2 s */
static void rfInitOrRetry() {
  while (!rfInit()) {
    LOGF("CC1101 init failed: check wiring, 3.3V and CSN pin. Retrying in 2 s\n");
    for (int i = 0; i < 16; i++) { digitalWrite(PIN_LED, i & 1); delay(125); }
    SPI.end();
  }
}

/* Full re-init after SPI errors or repeated bad packets / TX errors. Does not arm RX, the caller does. */
static bool rfReinit() {
  cReinit++;
  LOGF("[RECOVERY #%lu] re-initialising radio\n", UL(cReinit));
  /* After a chip reset GDO0 outputs a ~135 kHz clock until RadioLib configures it. With the interrupt
   * still attached, each re-init caused about 20,000 spurious interrupts and ~150 ms of deafness, so detach it first. */
  radio.clearPacketReceivedAction();
  SPI.end();
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);
  if (!rfConfigure()) { LOGF("[RECOVERY] radio init FAILED (check wiring / power)\n"); return false; }
  rxFlag = false;
  return true;
}

/* Start RX and check the result. On failure: standby and retry, then re-init the radio. */
static bool rfArmRx() {
  int16_t st = radio.startReceive();
  if (st == RADIOLIB_ERR_NONE) return true;
#if AERO_DIAG
  dArmErr++;
#endif
  LOGF("[RX-ARM] startReceive() error %d -> standby + retry\n", (int)st);
  radio.standby();
  st = radio.startReceive();
  if (st == RADIOLIB_ERR_NONE) return true;
#if AUTO_RECOVER
  LOGF("[RX-ARM] retry failed (%d) -> radio re-init\n", (int)st);
  if (!rfReinit()) return false;
  st = radio.startReceive();
  if (st != RADIOLIB_ERR_NONE) { LOGF("[RX-ARM] still failing after re-init: %d\n", (int)st); return false; }
  return true;
#else
  return false;
#endif
}

/* ---- Read CC1101 registers directly over SPI (independent of GDO0) ----
 * hdr: config register = 0x80|addr, status register = 0xC0|addr */
static uint8_t cc1101ReadReg(uint8_t hdr) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_CS, LOW);
  delayMicroseconds(5);
  SPI.transfer(hdr);
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
  return v;
}
/* MARCSTATE (status reg 0x35): 1 = IDLE, 13 = RX, 19 = TX, 22 = TX FIFO underflow.
 * Per the datasheet it can read wrong while changing, so read until two values match. */
static uint8_t cc1101Marc() {
  uint8_t a = cc1101ReadReg(0xC0 | 0x35) & 0x1F;
  for (int i = 0; i < 3; i++) {
    uint8_t b = cc1101ReadReg(0xC0 | 0x35) & 0x1F;
    if (a == b) break;
    a = b;
  }
  return a;
}

/* Send a packet and wait for TX to finish.
 * radio.transmit() relies on GDO0 alone; on the test board no GDO0 signal appeared during TX, which gave
 * error -5, a long timeout and a missed reply window. TX is therefore complete on the GDO0 falling edge (IRQ)
 * or on the chip state (SPI), whichever comes first.   *via: 0 = timeout, 1 = IRQ, 2 = SPI */
static int16_t rfTransmit(const uint8_t* data, size_t len, uint8_t* via) {
  *via = 0;
  uint32_t t0 = micros();
  int16_t st = radio.startTransmit((uint8_t*)data, len);
  if (st != RADIOLIB_ERR_NONE) { radio.standby(); return st; }
  rxFlag = false;                                   /* discard any edge from before TX started */
  bool seenTx = false;
  while (true) {
    uint32_t el = micros() - t0;
    if (rxFlag) { *via = 1; break; }                /* GDO0 falling edge: TX finished */
    if (el >= 1000) {
      uint8_t m = cc1101Marc();
      if (m == 22) { st = -1; break; }              /* TX FIFO underflow */
      if (m == 19) seenTx = true;
      /* the chip was in TX and has now left it: packet sent */
      if (seenTx && m != 19 && m != 20 && m != 16 && m != 21 && !(m >= 8 && m <= 12)) { *via = 2; break; }
      if (el > 15000UL && (m == 1 || m == 13 || m == 18)) { *via = 2; break; }
    }
    if (el > (uint32_t)TX_WAIT_MS * 1000UL) { st = RADIOLIB_ERR_TX_TIMEOUT; break; }
    delayMicroseconds(100);
  }
  if (st == RADIOLIB_ERR_NONE) { if (*via == 1) cTxViaIrq++; else cTxViaSpi++; }
  int16_t fs = radio.finishTransmit();              /* standby + TX FIFO flush */
  if (st == RADIOLIB_ERR_NONE && fs != RADIOLIB_ERR_NONE) st = fs;
  return st;
}

/* Send one AeroLink frame (blocking, 3 to 15 ms) and return to receive mode */
static bool rfSend(uint8_t type, const uint8_t* payload, uint8_t len) {
  uint8_t frame[AL_MAX_FRAME];
  size_t n = alBuild(frame, txSeq++, type, payload, len);
  uint8_t via = 0;
  uint32_t t0 = micros();
  int16_t st = rfTransmit(frame, n, &via);
  uint32_t t1 = micros();
  bool ok = (st == RADIOLIB_ERR_NONE);
  if (ok) {
    consecTxFail = 0;
  } else {
    cTxFail++;
    if (cTxFail <= 5 || (cTxFail % 50) == 0)
      LOGF("[TX] error %d (via=%u, %lu us) fail#%lu\n", (int)st, (unsigned)via, UL(t1 - t0), UL(cTxFail));
#if AUTO_RECOVER
    if (++consecTxFail >= RECOVER_TX_FAIL_STREAK) {
      consecTxFail = 0;
      LOGF("[RECOVERY] %d consecutive TX errors -> radio re-init\n", (int)RECOVER_TX_FAIL_STREAK);
      rfReinit();
    }
#endif
  }
  rxFlag = false;                 /* GDO0 toggles at the end of TX; do not treat it as a received packet */
  rfArmRx();
  uint32_t t2 = micros();
  cTxFrames++;
#if AERO_DIAG
  dTxN++;
  if (!ok) { dTxErr++; dTxLastSt = (int)st; }
  dTxDurSum += (t1 - t0); if ((t1 - t0) > dTxDurMax) dTxDurMax = t1 - t0;
  dArmSum += (t2 - t1); dArmN++;
#else
  (void)t0; (void)t1; (void)t2;
#endif
  return ok;
}

/* Counts consecutive bad packets. On reaching RECOVER_BAD_STREAK:
 *  - if a good frame arrived recently it is a 433 MHz noise burst; re-init would only cost ~150 ms, so just count it
 *  - if nothing good arrived for RECOVER_BAD_QUIET_MS the radio is stuck, so re-initialise it */
static void rfNoteBad(int n, int rssi) {
  lastBadN = n; lastBadRssi = rssi;
#if AUTO_RECOVER
  if (++consecBad >= RECOVER_BAD_STREAK) {
    consecBad = 0;
    uint32_t nowb = millis();
    bool healthy = (lastGoodRxMs != 0) && ((nowb - lastGoodRxMs) < RECOVER_BAD_QUIET_MS);
    if (healthy) {
      cBadBurst++;
      if (cBadBurst <= 5 || (cBadBurst % 20) == 0)
        LOGF("[BAD-BURST #%lu] %d bad packets but link is healthy (last bad: len=%d, rssi=%d dBm) -> no re-init\n",
             UL(cBadBurst), (int)RECOVER_BAD_STREAK, lastBadN, lastBadRssi);
    } else {
      LOGF("[RECOVERY] %d bad packets in a row and no good frame for %lu ms: radio is stuck\n",
           (int)RECOVER_BAD_STREAK, UL(lastGoodRxMs ? nowb - lastGoodRxMs : 0));
      rfReinit();                 /* the caller re-arms RX */
    }
  }
#endif
}

/* Read and validate a received packet. Returns AL_OK or an error code. Leaves the radio IDLE,
 * so the caller must call rfArmRx() or rfSend(). */
static int rfReadFrame(uint8_t* type, uint8_t* seq, uint8_t* pl, uint8_t* plen, int* rssi) {
  uint8_t buf[AL_MAX_FRAME + 4];
  size_t n = radio.getPacketLength();
  if (n == 0 || n > AL_MAX_FRAME) {
    rxs.bad++;
#if AERO_DIAG
    if (n == 0) dBadZero++; else dBadBig++;
    dLastBadN = (uint32_t)n;
#endif
    /* RadioLib caches the value of getPacketLength() and only readData() clears it. Returning early on a
     * bad length left it cached, so every later packet counted as bad until reset. Always call readData()
     * here: it clears the cache, flushes the FIFO and puts the radio in IDLE. */
    (void)radio.readData(buf, sizeof(buf));
    rfNoteBad((int)n, (int)radio.getRSSI());
    return AL_E_LEN;
  }
  int16_t st = radio.readData(buf, n);
  *rssi = (int)radio.getRSSI();
  if (st != RADIOLIB_ERR_NONE) { rxs.crcErr++; rfNoteBad((int)n, *rssi); return AL_E_CRC; }    /* CC1101 hardware CRC failed */
  const uint8_t* p = NULL;
  int r = alParse(buf, n, seq, type, &p, plen);
  if (r != AL_OK) {                                                    /* software CRC / length check failed */
    rxs.bad++;
#if AERO_DIAG
    dBadParse++;
#endif
    rfNoteBad((int)n, *rssi);
    return r;
  }
  consecBad = 0;
  memcpy(pl, p, *plen);
  return AL_OK;
}

/* Silence watchdog, called from the housekeeping of both roles */
static void rfWatchdog(uint32_t now) {
#if AUTO_RECOVER
  uint32_t ref = (lastGoodRxMs > rxRefMs) ? lastGoodRxMs : rxRefMs;
  uint32_t silent = now - ref;
  if (silent >= NO_RX_REARM_MS && (now - lastNoRxMs) >= NO_RX_REARM_MS) {
    lastNoRxMs = now;
    LOGF("[WATCHDOG] no good frame for %lu s (GD0 level=%d). Is the other board on? Check antenna and RF settings. Re-arming RX.\n",
         UL(silent / 1000), (int)digitalRead(PIN_GDO0));
    rfArmRx();
  }
  if (silent >= RECOVER_LINK_DOWN_MS && (now - lastDeepMs) >= RECOVER_LINK_DOWN_MS) {
    lastDeepMs = now;
    if (rfReinit()) rfArmRx();
  }
#else
  (void)now;
#endif
}

/* Serial commands (newline): p = PQT 4<->7, r = radio re-init.  Returns true if handled. */
#if SERIAL_CMDS
static bool rfHandleCmd(char c) {
  if (c == 'p') {
    usePqt = !usePqt;
    prefs.putBool("pqt", usePqt);
    radio.standby();
    rfApplyPreamble();
    rfArmRx();
    LOGF("NOTE: PQT changes only this board's receiver. Press 'p' on both boards.\n");
    return true;
  }
  if (c == 'r') {
    if (rfReinit()) rfArmRx();
    return true;
  }
  return false;
}
#endif

/* ---------------------------------------------------------------- FLIGHT LOG glue */
#if FLIGHT_LOG
static FlightLog<(FLIGHT_LOG_QUOTA_KB * 1024u) / FLOG_SECTOR, (FLIGHT_LOG_BUF_KB * 1024u)> flog;
static const esp_partition_t* flPart = NULL;
static int  flRead(uint32_t off, void* b, size_t n)        { return esp_partition_read(flPart, off, b, n) == ESP_OK ? 0 : -1; }
static int  flWrite(uint32_t off, const void* b, size_t n) { return esp_partition_write(flPart, off, b, n) == ESP_OK ? 0 : -1; }
static int  flErase(uint32_t off, size_t n)                { return esp_partition_erase_range(flPart, off, n) == ESP_OK ? 0 : -1; }
static uint64_t flNowUs()                                  { return (uint64_t)esp_timer_get_time(); }
static void flOut(const uint8_t* p, size_t n) {            /* replies to log commands go to USB Serial */
  size_t o = 0;
  while (o < n) { size_t k = n - o > 512 ? 512 : n - o; Serial.write(p + o, k); o += k; }
}
static const FlogOps flOps = {flRead, flWrite, flErase, flNowUs, flOut};

/* Find the log partition at boot: "aerolog", else ffat, else spiffs */
static void flogBoot() {
  flPart = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "aerolog");
  if (!flPart) flPart = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_FAT, NULL);
  if (!flPart) flPart = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, NULL);
  if (!flPart) { LOGF("[FLOG] no log partition (pick a 16MB FATFS partition scheme). Flight log disabled.\n"); return; }
  FlogCfg c;
  c.quotaBytes   = (uint32_t)FLIGHT_LOG_QUOTA_KB * 1024u;
  c.reserveBytes = (uint32_t)FLIGHT_LOG_RESERVE_KB * 1024u;
  c.kind         = (NODE_ROLE == ROLE_AIR) ? 'A' : 'G';
  c.tailMs       = (uint32_t)FLIGHT_LOG_TAIL_S * 1000u;
  c.hbTimeoutMs  = (uint32_t)FLIGHT_LOG_HB_TIMEOUT_S * 1000u;
  c.eraseGapMs   = (uint32_t)FLIGHT_LOG_ERASE_GAP_MS;
  c.floorFlight  = prefs.getUInt("flt", 0);
  if (flog.begin(&flOps, flPart->size, c))
    LOGF("[FLOG] ready: partition '%s' %lu KB, quota %lu KB, %lu sectors, mode=%d\n", flPart->label, UL(flPart->size / 1024),
         UL(FLIGHT_LOG_QUOTA_KB), UL(flog.sectors()), (int)FLIGHT_LOG_START_MODE);
  else LOGF("[FLOG] init failed (partition too small?)\n");
}

/* `struct MavFrame` is spelled out so that the Arduino auto-generated prototypes also compile. */
/* A complete frame from the Pixhawk: track ARM/DISARM, learn GPS time, then log it */
static void flogOnDownFrame(const struct MavFrame& f) {
  if (f.compid == 1) {
    if (f.msgid == 0) {                              /* HEARTBEAT: base_mode bit 0x80 = ARMED */
      uint8_t p[9]; memset(p, 0, sizeof(p));
      memcpy(p, f.data + f.payloadOff, f.payloadLen < sizeof(p) ? f.payloadLen : sizeof(p));
      if (p[4] != 6 /* not a GCS */) {
#if FLIGHT_LOG_START_MODE == 1
        flog.onHeartbeat((p[6] & 0x80) != 0, millis());
#endif
      }
    } else if (f.msgid == 2) {                       /* SYSTEM_TIME: time_unix_usec (GPS) */
      uint8_t p[8]; memset(p, 0, sizeof(p));
      memcpy(p, f.data + f.payloadOff, f.payloadLen < sizeof(p) ? f.payloadLen : sizeof(p));
      uint64_t u = 0; for (int i = 7; i >= 0; i--) u = (u << 8) | p[i];
      flog.setUnix(u);
    }
  }
  flog.record(f.data, f.total);
}

/* Each loop: one page write or maintenance, and save the flight counter for a new flight */
static void flogLoop(uint32_t now) {
#if FLIGHT_LOG_START_MODE == 2
  static bool autoStarted = false;
  if (!autoStarted && flog.isReady()) { autoStarted = true; flog.startFlight(false); }
#endif
  flog.service(now);
  uint32_t id;
  if (flog.takeStarted(&id)) { prefs.putUInt("flt", id); LOGF("[FLOG] flight %lu started\n", UL(id)); }
}
#endif /* FLIGHT_LOG */

/* Serial command line: log commands (ls, info, get N, rm N, rmall, format, logstart, logstop) and p / r / s */
#if SERIAL_CMDS || FLIGHT_LOG
static void roleStats();                             /* defined separately by each role */
static char    cmdBuf[40];
static uint8_t cmdLen = 0;
static void cmdLine(const char* l) {
#if FLIGHT_LOG
  if (flog.command(l)) return;
#endif
#if SERIAL_CMDS
  if (l[0] && !l[1]) { if (l[0] == 's') roleStats(); else rfHandleCmd(l[0]); }
#endif
}
static uint32_t cmdLastMs = 0;
static void cmdFeed(char c) {
  uint32_t nowc = millis();
  if (cmdLen && (nowc - cmdLastMs) > 2000) cmdLen = 0;   /* discard a half-typed line after 2 s */
  cmdLastMs = nowc;
  if (c == '\r' || c == '\n') { if (cmdLen) { cmdBuf[cmdLen] = 0; cmdLen = 0; cmdLine(cmdBuf); } return; }
  if (cmdLen < sizeof(cmdBuf) - 1) cmdBuf[cmdLen++] = c;
}
#endif

/* ======================================================================
 * 2. AIR UNIT (on the drone)
 * ====================================================================== */
#if NODE_ROLE == ROLE_AIR

static ByteFifo<2048> txFifo;        /* Pixhawk -> radio queue */
static MavParser upParser;           /* parses uplink (ground to Pixhawk) frames for filtering */
static bool     waitingReply = false, replyGot = false;
static uint32_t txStartUs = 0, txEndMs = 0, lastTxMs = 0, oldestMs = 0;
static uint32_t lastUpByteMs = 0, lastStatMs = 0;
#if SIMULATE_PIXHAWK
static uint32_t lastFakeMs = 0;
#endif
static uint32_t cAckOk = 0, cAckTimeout = 0, cUpPass = 0, cUpBlock = 0, cDropped = 0, rttAvgUs = 0;
static int8_t   gRssi = -127;        /* signal strength of our frames as heard by GROUND (dBm) */
static uint8_t  gLoss = 0;           /* air-to-ground loss % measured by GROUND */
#if SIMULATE_PIXHAWK
static uint8_t  fakeSeq = 0;
#endif
static bool     prevLinkUp = false;

/* --- Blocked uplink commands: reply COMMAND_ACK(DENIED) to the GCS instead of letting it time out --- */
struct DenyAck { uint16_t cmd; uint8_t gcsSys, gcsComp, srcSys, srcComp; };
static DenyAck   denyQ[4];
static uint8_t   denyN = 0;
static MavParser dnParser;           /* Pixhawk->radio stream: frame boundaries + vehicle sysid */
static uint8_t   vehSysId = 1, denySeq = 0;
static uint32_t  lastDnByteMs = 0;
static uint32_t  cDenyQ = 0, cDenySent = 0;          /* DENIED acks: queued / added to the downlink */

/* --- Notice: rate-limited STATUSTEXT telling the GCS what the filter blocked --- */
#if UPLINK_NOTICE
#define NOTICE_KEYS 8
static char      noticeText[51];
static bool      noticePend = false;
static uint8_t   noticeSeq = 0;
static uint32_t  noticeLastMs = 0;
static uint32_t  noticeKey[NOTICE_KEYS], noticeKeyMs[NOTICE_KEYS];
#endif

/* Push queued DENIED acks (and the pending notice) into the downlink queue, only between two Pixhawk frames. */
static void airInjectPending() {
#if UPLINK_NOTICE
  bool havePending = denyN || noticePend;
#else
  bool havePending = denyN;
#endif
  if (!havePending || !dnParser.idle() || txFifo.avail() > (FIFO_HIGH_WATER - 64)) return;
  while (denyN) {
    uint8_t f[32];
    /* the ACK must come from the (sysid, compid) the command was sent to, or QGC will not match it */
    uint8_t sys  = denyQ[0].srcSys  ? denyQ[0].srcSys  : vehSysId;
    uint8_t comp = denyQ[0].srcComp ? denyQ[0].srcComp : 1;
    size_t n = mavBuildCommandAck(f, denySeq++, sys, comp, denyQ[0].cmd, MAV_RESULT_DENIED,
                                  denyQ[0].gcsSys, denyQ[0].gcsComp);
    for (size_t i = 0; i < n; i++) txFifo.push(f[i]);
    cDenySent++;
    LOGF("[DENY-ACK] sent: command=%u DENIED (as sys=%u comp=%u -> gcs %u/%u)\n",
         (unsigned)denyQ[0].cmd, (unsigned)sys, (unsigned)comp, (unsigned)denyQ[0].gcsSys, (unsigned)denyQ[0].gcsComp);
    for (uint8_t i = 1; i < denyN; i++) denyQ[i - 1] = denyQ[i];
    denyN--;
  }
#if UPLINK_NOTICE
  if (noticePend) {
    uint8_t f[80];
    size_t n = mavBuildStatusText(f, noticeSeq++, vehSysId, AIR_NOTICE_COMPID, 4, noticeText);   /* 4 = WARNING */
    for (size_t i = 0; i < n; i++) txFifo.push(f[i]);
    noticePend = false;
  }
#endif
}

#if !SIMULATE_PIXHAWK
/* One complete Pixhawk frame went into txFifo: learn sysid, log COMMAND_ACK, then allow injection. */
static void airOnPixhawkFrame(const struct MavFrame& f) {
#if FLIGHT_LOG
  flogOnDownFrame(f);
#endif
  if (f.msgid == 0 && f.compid == 1 && f.sysid != 0 && f.payloadLen >= 5) vehSysId = f.sysid;
  uint16_t cmd; uint8_t res;
  if (mavParseCommandAck(f, &cmd, &res)) LOGF("[Pixhawk COMMAND_ACK] command=%u result=%u (%s)\n", (unsigned)cmd, (unsigned)res, mavResultName(res));
  airInjectPending();
}
#endif

/* Move Pixhawk (or simulated heartbeat) bytes into txFifo */
static void airPump() {
#if SIMULATE_PIXHAWK
  if (millis() - lastFakeMs >= 200) {              /* fake vehicle: 5 Hz HEARTBEAT */
    lastFakeMs = millis();
    uint8_t f[32];
    size_t n = mavBuildHeartbeat(f, fakeSeq++, 1, 1);
    for (size_t i = 0; i < n; i++) txFifo.push(f[i]);
#if FLIGHT_LOG
    flog.record(f, (uint16_t)n);                   /* bench test: log the simulated HEARTBEAT too */
#endif
  }
#else
  while (Serial2.available()) {
    uint8_t b = (uint8_t)Serial2.read();
    if (!txFifo.push(b)) { cDropped++; continue; }
    lastDnByteMs = millis();
    if (dnParser.feed(b)) airOnPixhawkFrame(dnParser.frame());
  }
#endif
  airInjectPending();
  if (txFifo.avail() > FIFO_HIGH_WATER) {          /* queue too full: drop old telemetry */
    size_t d = txFifo.avail() - FIFO_KEEP;
    txFifo.discard(d);
    cDropped += d;
  }
}

static void airQueueDeny(const struct MavFrame& f, uint16_t cmd, uint8_t tsys, uint8_t tcomp) {
#if UPLINK_DENY_ACK
  for (uint8_t i = 0; i < denyN; i++) if (denyQ[i].cmd == cmd) return;      /* already queued */
  if (denyN >= sizeof(denyQ) / sizeof(denyQ[0])) {                          /* queue full: drop the oldest entry */
    for (uint8_t i = 1; i < denyN; i++) denyQ[i - 1] = denyQ[i];
    denyN--;
  }
  denyQ[denyN++] = {cmd, f.sysid, f.compid, tsys, tcomp};
  cDenyQ++;
  LOGF("[DENY-ACK] queued: command=%u (from GCS %u/%u to target %u/%u)\n",
       (unsigned)cmd, (unsigned)f.sysid, (unsigned)f.compid, (unsigned)tsys, (unsigned)tcomp);
#else
  (void)f; (void)cmd; (void)tsys; (void)tcomp;
#endif
}

#if UPLINK_NOTICE
static const char* mavMsgName(uint32_t id) {
  switch (id) {
    case 23:  return "PARAM_SET";
    case 39: case 44: case 45: case 73: return "MISSION upload";
    case 69:  return "MANUAL_CONTROL";
    case 70:  return "RC override";
    case 110: return "FILE_TRANSFER";
    default:  return NULL;
  }
}

/* Queue a notice without spamming: once per item per NOTICE_PER_KEY_MS, with NOTICE_MIN_GAP_MS between any two */
static void airQueueNotice(uint32_t key, const char* text) {
  uint32_t now = millis();
  if (noticePend || (noticeLastMs && (now - noticeLastMs) < NOTICE_MIN_GAP_MS)) return;
  int slot = -1;
  for (int i = 0; i < NOTICE_KEYS; i++) {
    if (noticeKeyMs[i] && noticeKey[i] == key) {
      if ((now - noticeKeyMs[i]) < NOTICE_PER_KEY_MS) return;
      slot = i; break;
    }
  }
  if (slot < 0) {                                   /* use a free slot, else the oldest */
    slot = 0;
    for (int i = 0; i < NOTICE_KEYS; i++) {
      if (!noticeKeyMs[i]) { slot = i; break; }
      if (noticeKeyMs[i] < noticeKeyMs[slot]) slot = i;
    }
  }
  noticeKey[slot] = key;
  noticeKeyMs[slot] = now ? now : 1;
  strncpy(noticeText, text, 50);
  noticeText[50] = 0;
  noticeLastMs = now ? now : 1;
  noticePend = true;
}

static void airNoticeBlocked(uint32_t msgid, bool isCmd, uint16_t cmd) {
  char t[51];
  uint32_t key;
  if ((isCmd && cmd == MAV_CMD_SET_MSG_INTERVAL) || (!isCmd && msgid == 66)) {
    key = isCmd ? (100000UL + cmd) : 66UL;
    snprintf(t, sizeof(t), "AeroLink: rate req blocked, use SR2_* params");
  } else if (isCmd) {
    key = 100000UL + cmd;
    snprintf(t, sizeof(t), "AeroLink: command %u blocked by uplink filter", (unsigned)cmd);
  } else {
    key = msgid;
    const char* nm = mavMsgName(msgid);
    if (nm) snprintf(t, sizeof(t), "AeroLink: %s blocked by uplink filter", nm);
    else    snprintf(t, sizeof(t), "AeroLink: uplink msg %lu blocked", UL(msgid));
  }
  airQueueNotice(key, t);
}
#endif

/* Uplink bytes: assemble MAVLink frames, filter them, then forward to the Pixhawk */
static void airUplinkBytes(const uint8_t* p, uint8_t n) {
  lastUpByteMs = millis();
  for (uint8_t i = 0; i < n; i++) {
    if (!upParser.feed(p[i])) continue;            /* frame not complete yet */
    const MavFrame& f = upParser.frame();
#if UPLINK_POLICY == 0
    bool ok = false;
#elif UPLINK_POLICY == 2
    bool ok = true;
#else
    bool ok = mavUplinkWhitelisted(f);
#endif
    uint16_t cmd = 0; uint8_t tsys = 0, tcomp = 0;
    bool isCmd = mavCommandInfo(f, &cmd, &tsys, &tcomp);
    if (ok) {
#if !SIMULATE_PIXHAWK
      Serial2.write(f.data, f.total);
#endif
      cUpPass++;
#if FLIGHT_LOG
      flog.record(f.data, f.total);                /* also log frames sent from the GCS to the Pixhawk */
#endif
      if (isCmd && cmd != MAV_CMD_REQUEST_MESSAGE && cmd != MAV_CMD_REQUEST_AP_CAPS)
        LOGF("[uplink PASS] command=%u -> Pixhawk\n", (unsigned)cmd);
    } else {
      cUpBlock++;
      if (isCmd) {
        LOGF("[uplink BLOCKED] msgid=%lu command=%u -> COMMAND_ACK DENIED\n", UL(f.msgid), (unsigned)cmd);
        airQueueDeny(f, cmd, tsys, tcomp);
      } else {
        LOGF("[uplink BLOCKED] msgid=%lu\n", UL(f.msgid));
      }
#if UPLINK_NOTICE
      airNoticeBlocked(f.msgid, isCmd, cmd);
#endif
    }
  }
}

/* Handle a received packet (ground reply or late frame) */
static void airHandleRx() {
  uint8_t type = 0, seq = 0, plen = 0, pl[AL_MAX_PAYLOAD];
  int rssi = -127;
  int r = rfReadFrame(&type, &seq, pl, &plen, &rssi);
  rfArmRx();
  if (r != AL_OK) return;
  lastGoodRxMs = millis();
  lastRssi = rssi;
  cRxBytes += plen;
  bool gap = alStatsGood(rxs, seq);
  if (gap) upParser.reset();                       /* a frame was lost: discard the partial MAVLink frame */
  if (waitingReply && !replyGot) {                 /* reply to our transmission: measure round-trip time */
    replyGot = true;
    uint32_t rtt = micros() - txStartUs;
    rttAvgUs = rttAvgUs ? (rttAvgUs * 7 + rtt) / 8 : rtt;
  }
  if (type == AL_TYPE_ACK && plen >= 3) {
    gRssi = (int8_t)pl[1];
    gLoss = pl[2];
  } else if (type == AL_TYPE_MAV && plen) {
    airUplinkBytes(pl, plen);
  }
}

/* Transmit if a frame is full, FLUSH_MS has passed or a beacon is due */
static void airTxTick() {
  uint32_t now = millis();
  size_t avail = txFifo.avail();
  if (avail && !oldestMs) oldestMs = now;
  if (!avail) oldestMs = 0;
  bool flush  = (avail >= AL_MAX_PAYLOAD) || (avail && (now - oldestMs) >= FLUSH_MS);
  bool beacon = (now - lastTxMs) >= BEACON_MS;
  if (!flush && !beacon) return;

  uint8_t pl[AL_MAX_PAYLOAD];
  uint8_t n = (uint8_t)txFifo.pop(pl, AL_MAX_PAYLOAD);
  txStartUs = micros();
  rfSend(n ? AL_TYPE_MAV : AL_TYPE_BEACON, pl, n);
  txEndMs = millis();
  lastTxMs = txEndMs;
  waitingReply = true;
  replyGot = false;
  oldestMs = txFifo.avail() ? txEndMs : 0;
}

static void airPrintStats(uint32_t now, bool linkUp) {
#if STATS_CSV
  LOGF("%lu,AIR,%lu,%lu,%lu,%.1f,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%d,%u,%d\n",
       UL(now), UL(cTxFrames), UL(cAckOk), UL(cAckTimeout), (double)rttAvgUs / 1000.0,
       UL(rxs.good), UL(rxs.lost), UL(rxs.crcErr), UL(rxs.bad),
       UL(cUpPass), UL(cUpBlock), UL(cDropped), (int)gRssi, (unsigned)gLoss, (int)linkUp);
#else
  LOGF("[AIR %lus] link=%s | tx=%lu ack=%lu timeout=%lu rtt=%.1fms | rx=%lu lost=%lu crc=%lu bad=%lu"
       " | uplink pass=%lu block=%lu denyAck q/sent=%lu/%lu | dropped=%lu | ground rssi=%d loss=%u%% | reinit=%lu bursts=%lu\n",
       UL(now / 1000), linkUp ? "UP" : "LOST", UL(cTxFrames), UL(cAckOk), UL(cAckTimeout),
       (double)rttAvgUs / 1000.0, UL(rxs.good), UL(rxs.lost), UL(rxs.crcErr), UL(rxs.bad),
       UL(cUpPass), UL(cUpBlock), UL(cDenyQ), UL(cDenySent), UL(cDropped), (int)gRssi, (unsigned)gLoss, UL(cReinit), UL(cBadBurst));
#endif
}

/* Serial commands (AIR USB never carries MAVLink, so always active) */
#if SERIAL_CMDS || FLIGHT_LOG
static void roleStats() { airPrintStats(millis(), isLinkUp(millis())); }
#endif
static void airSerialCmds() {
#if SERIAL_CMDS || FLIGHT_LOG
  while (Serial.available()) cmdFeed((char)Serial.read());
#endif
}

static void airHousekeeping() {
  uint32_t now = millis();
  bool linkUp = isLinkUp(now);
  /* LED: steady = link up, 2 Hz blink = no link */
  digitalWrite(PIN_LED, linkUp ? HIGH : (uint8_t)((now / 250) & 1));
  if (linkUp != prevLinkUp) { prevLinkUp = linkUp; LOGF("[link %s]\n", linkUp ? "UP" : "LOST"); }
  if (!upParser.idle() && (now - lastUpByteMs) > 500) upParser.reset();
  if (!dnParser.idle() && (now - lastDnByteMs) > 300) dnParser.reset();
  airSerialCmds();
#if FLIGHT_LOG
  flogLoop(now);
#endif
  rfWatchdog(now);                                 /* long silence: re-arm RX / re-init radio */
  if (now - lastStatMs >= 1000) { lastStatMs = now; airPrintStats(now, linkUp);
#if AERO_DIAG
    diagPrint();
#endif
  }
}

void setup() {
  pinMode(PIN_LED, OUTPUT);
  Serial.setRxBufferSize(512);
  Serial.begin(USB_BAUD);
  usbWait();
  delay(300);
#if !SIMULATE_PIXHAWK
  Serial2.setRxBufferSize(1024);
  Serial2.begin(PIXHAWK_BAUD, SERIAL_8N1, PIN_PIX_RX, PIN_PIX_TX);
#endif
  LOGF("\nAeroLink v2.5 AIR | simulate=%d uplink_policy=%d reply_window=%lums\n",
       SIMULATE_PIXHAWK, UPLINK_POLICY, UL(REPLY_WINDOW_MS));
  commonBoot();
#if FLIGHT_LOG
  flogBoot();
#endif
  rfInitOrRetry();
  rxRefMs = millis();
#if AERO_DIAG
  diagBanner();
#endif
#if STATS_CSV
  LOGF("t_ms,role,tx,ack,timeout,rtt_ms,rx,lost,crc,bad,upPass,upBlock,dropped,groundRssi,groundLoss,link\n");
#endif
}

void loop() {
  airPump();                                       /* 1. queue Pixhawk data */
  if (rxFlag) { rxFlag = false; airHandleRx(); }   /* 2. anything from the radio? */
  if (waitingReply) {                              /* 3. waiting for the ground reply */
    if (replyGot)                                         { waitingReply = false; cAckOk++; }
    else if ((millis() - txEndMs) >= REPLY_WINDOW_MS)     { waitingReply = false; cAckTimeout++; }
    else { airHousekeeping(); return; }
  }
  airTxTick();                                     /* 4. anything to send? */
  airHousekeeping();                               /* 5. LED, stats print */
}

#endif /* AIR */

/* ======================================================================
 * 3. GROUND UNIT (next to the laptop)
 * ====================================================================== */
#if NODE_ROLE == ROLE_GROUND

static ByteFifo<512> upFifo;         /* laptop -> radio (uplink) queue */
static MavParser dnParser;           /* finds downlink frame boundaries and the vehicle sysid */
static uint8_t  vehSysId = 0, injSeq = 0;
static uint32_t lastDnByteMs = 0, lastStatMs = 0, lastInjectMs = 0, lastPeriodicMs = 0, lastKickMs = 0;
static uint32_t snapGood = 0, snapLost = 0, cUpSent = 0;
static bool     prevLinkUp = false;
#if FLIGHT_LOG && !USB_TEXT_MODE
static MavParser upSniff;            /* QGC uplink frame boundaries, to tell text commands apart */
static uint32_t lastUpSniffMs = 0;
#endif
static bool     pendFlag = false;    /* is a STATUSTEXT waiting to be sent? */
static uint8_t  pendSev = 6;
static char     pendText[51];

/* Queue a message for the GCS (sent by groundInject()) */
static void queueStatus(uint8_t severity, const char* text) {
  strncpy(pendText, text, 50);
  pendText[50] = 0;
  pendSev = severity;
  pendFlag = true;
}

/* Reply to an AIR frame at once: uplink data if any, otherwise a short ACK */
static void groundReply(uint8_t rxSeq, int rssi) {
#if AERO_DIAG
  { uint32_t lat = micros() - isrUs; dLatSum += lat; dLatN++; if (lat > dLatMax) dLatMax = lat; }
#endif
#if GROUND_REPLY_DELAY_US
  delayMicroseconds(GROUND_REPLY_DELAY_US);       /* give AIR time to switch from TX to RX */
#endif
  uint8_t pl[AL_MAX_PAYLOAD];
  size_t n = upFifo.pop(pl, AL_MAX_PAYLOAD);
  if (n) {
    rfSend(AL_TYPE_MAV, pl, (uint8_t)n);
    cUpSent += n;
  } else {
    uint8_t a[3];
    a[0] = rxSeq;
    a[1] = (uint8_t)(int8_t)constrain(rssi, -127, 0);
    a[2] = rxs.lossPct;
    rfSend(AL_TYPE_ACK, a, 3);
  }
}

/* Downlink payload: forward to the PC and feed the parser */
static void groundDeliver(const uint8_t* p, uint8_t n) {
  lastDnByteMs = millis();
  cRxBytes += n;
#if !USB_TEXT_MODE
  Serial.write(p, n);
#endif
  for (uint8_t i = 0; i < n; i++) {
    if (!dnParser.feed(p[i])) continue;
    const MavFrame& f = dnParser.frame();
    if (f.msgid == 0 && f.compid == 1 && f.sysid != 0 && f.payloadLen >= 5) vehSysId = f.sysid;
#if FLIGHT_LOG
    flogOnDownFrame(f);
#endif
  }
}

static void groundHandleRx() {
  uint8_t type = 0, seq = 0, plen = 0, pl[AL_MAX_PAYLOAD];
  int rssi = -127;
  int r = rfReadFrame(&type, &seq, pl, &plen, &rssi);
  if (r != AL_OK) { rfArmRx(); return; }
  lastGoodRxMs = millis();
  lastRssi = rssi;
  bool gap = alStatsGood(rxs, seq);
  groundReply(seq, rssi);                          /* reply FIRST (AIR is waiting) */
  if (gap) dnParser.reset();
  if (type == AL_TYPE_MAV && plen) groundDeliver(pl, plen);
}

/* Insert STATUSTEXT into the MAVLink stream, only between two frames */
static void groundInject() {
#if INJECT_STATUSTEXT && !USB_TEXT_MODE
  uint32_t now = millis();
  if (!vehSysId || !dnParser.idle()) return;
  if (now - lastInjectMs < 1000) return;                         /* rate limit */
  if (!pendFlag && isLinkUp(now) && (now - lastPeriodicMs) >= STATUSTEXT_PERIOD_MS) {
    lastPeriodicMs = now;
    uint32_t dGood = rxs.good - snapGood, dLost = rxs.lost - snapLost;
    snapGood = rxs.good; snapLost = rxs.lost;
    char t[51];
    snprintf(t, sizeof(t), "AeroLink: lost %lu/%lu pkts, RSSI %d dBm", UL(dLost), UL(dGood + dLost), lastRssi);
    queueStatus(6, t);                                           /* 6 = INFO */
  }
  if (!pendFlag) return;
  uint8_t f[80];
  size_t n = mavBuildStatusText(f, injSeq++, vehSysId, INJECT_COMPID, pendSev, pendText);
  Serial.write(f, n);
  pendFlag = false;
  lastInjectMs = now;
#endif
}

static void groundPrintStats(uint32_t now, bool linkUp) {
#if STATS_CSV
  LOGF("%lu,GND,%lu,%lu,%lu,%lu,%u,%d,%lu,%lu,%u,%d\n",
       UL(now), UL(rxs.good), UL(rxs.lost), UL(rxs.crcErr), UL(rxs.bad),
       (unsigned)rxs.lossPct, lastRssi, UL(cRxBytes), UL(cUpSent), (unsigned)vehSysId, (int)linkUp);
#else
  LOGF("[GND %lus] link=%s | rx=%lu lost=%lu crc=%lu bad=%lu | loss(last100)=%u%% rssi=%d | rxBytes=%lu upBytes=%lu | vehSysId=%u | reinit=%lu bursts=%lu\n",
       UL(now / 1000), linkUp ? "UP" : "LOST", UL(rxs.good), UL(rxs.lost), UL(rxs.crcErr), UL(rxs.bad),
       (unsigned)rxs.lossPct, lastRssi, UL(cRxBytes), UL(cUpSent), (unsigned)vehSysId, UL(cReinit), UL(cBadBurst));
#endif
}

#if SERIAL_CMDS || FLIGHT_LOG
static void roleStats() { groundPrintStats(millis(), isLinkUp(millis())); }
#endif

static void groundHousekeeping() {
  uint32_t now = millis();
  bool linkUp = isLinkUp(now);
  digitalWrite(PIN_LED, linkUp ? HIGH : (uint8_t)((now / 250) & 1));
  if (linkUp != prevLinkUp) {
    prevLinkUp = linkUp;
    LOGF("[link %s]\n", linkUp ? "UP" : "LOST");
    queueStatus(linkUp ? 6 : 4, linkUp ? "AeroLink: link UP" : "AeroLink: link LOST");   /* 4 = WARNING */
  }
  if (!linkUp) {
    upFifo.clear();                                /* never send stale uplink commands */
    if (now - lastKickMs >= 500) { lastKickMs = now; rfArmRx(); }   /* restart RX in case the radio is stuck */
  }
  if (!dnParser.idle() && (now - lastDnByteMs) > 300) dnParser.reset();
#if FLIGHT_LOG
  flogLoop(now);
#if !USB_TEXT_MODE
  if (!upSniff.idle() && (now - lastUpSniffMs) > 300) upSniff.reset();
#endif
#endif
  rfWatchdog(now);                                 /* long silence: re-arm RX / re-init radio */
  if (now - lastStatMs >= 1000) { lastStatMs = now; groundPrintStats(now, linkUp);
#if AERO_DIAG
    diagPrint();
#endif
  }
}

void setup() {
  pinMode(PIN_LED, OUTPUT);
  Serial.setRxBufferSize(1024);
  Serial.begin(USB_BAUD);
  usbWait();
  delay(300);
  LOGF("\nAeroLink v2.5 GROUND | uplink_policy=%d\n", UPLINK_POLICY);
  commonBoot();
#if FLIGHT_LOG
  flogBoot();
#endif
  rfInitOrRetry();
  rxRefMs = millis();
#if AERO_DIAG
  diagBanner();
#endif
#if STATS_CSV
  LOGF("t_ms,role,rx,lost,crc,bad,lossPct,rssi,rxBytes,upBytes,vehSysId,link\n");
#endif
}

void loop() {
  if (rxFlag) { rxFlag = false; groundHandleRx(); }          /* 1. frame from AIR? reply */
  while (Serial.available()) {                               /* 2. data from the laptop */
    uint8_t b = (uint8_t)Serial.read();
#if !USB_TEXT_MODE
#if FLIGHT_LOG
    /* MAVLink mode: printable text outside a frame is a log command (close QGC and use a terminal). */
    if (upSniff.idle() && b != 0xFD && b != 0xFE && ((b >= 0x20 && b <= 0x7E) || b == '\r' || b == '\n')) { cmdFeed((char)b); continue; }
    upSniff.feed(b); lastUpSniffMs = millis();
#endif
    upFifo.push(b);                                          /* MAVLink mode: uplink */
#elif SERIAL_CMDS || FLIGHT_LOG
    cmdFeed((char)b);                                        /* text mode: commands (p / r / s / log commands) */
#else
    (void)b;
#endif
  }
  groundInject();                                            /* 3. pending STATUSTEXT */
  groundHousekeeping();                                      /* 4. LED, stats, radio re-arm */
}

#endif /* GROUND */
