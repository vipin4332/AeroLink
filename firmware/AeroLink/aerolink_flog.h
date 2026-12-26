/* aerolink_flog.h  -  FLIGHT LOG (MAVLink log in ESP32 flash)
 *
 * Hardware independent (flash read/write/erase are passed in), so it can be tested on a PC.
 *
 * How it works:
 *  - The log is a ring inside a fixed quota of flash, divided into 4 KB sectors.
 *  - Each ARM starts a new flight (file): F0007_AIR_<time>.tlog. It closes FLIGHT_LOG_TAIL_S after DISARM.
 *  - MAVLink .tlog format: [8 byte timestamp (microseconds, big-endian)][complete MAVLink frame] per record,
 *    readable by MAVExplorer, mavlogdump.py and QGC replay.
 *  - When the quota is full the oldest flight is deleted. The running flight is never deleted as a whole.
 *  - Sectors are erased in advance while disarmed (an erase stalls about 45 ms); in flight only small
 *    page writes (<=256 bytes) happen.
 *  - A record never crosses a sector boundary, so each sector can be read alone and a power cut loses
 *    only the last partial record.
 *
 * Sector layout: [32 byte header][records...][0xFF..]. Record = [u16 len][len bytes]. len 0xFFFF = end of sector. */
#ifndef AEROLINK_FLOG_H
#define AEROLINK_FLOG_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include <time.h>

#define FLOG_SECTOR     4096u
#define FLOG_HDR        32u
#define FLOG_MAGIC      0x474F4C41u    /* 'ALOG' */
#define FLOG_PAGE       256u
#define FLOG_MAX_FRAME  300u           /* MAVLink2 frame <= 280 byte */
#define FLOG_MAX_FLIGHTS 64

enum { FS_ERASED = 0, FS_USED = 1, FS_DIRTY = 2, FS_BAD = 3 };

struct FlogOps {
  int      (*read)(uint32_t off, void* buf, size_t n);          /* 0 = OK */
  int      (*write)(uint32_t off, const void* buf, size_t n);   /* only into erased bytes (or to clear bits) */
  int      (*erase)(uint32_t off, size_t n);                    /* n = multiple of FLOG_SECTOR */
  uint64_t (*nowUs)();                                          /* microseconds since boot */
  void     (*out)(const uint8_t* p, size_t n);                  /* command output (USB Serial) */
};

struct FlogCfg {
  uint32_t quotaBytes;      /* flash used by the log */
  uint32_t reserveBytes;    /* space to keep erased in advance */
  uint8_t  kind;            /* 'A' = AIR, 'G' = GROUND */
  uint32_t tailMs;          /* keep logging this long after disarm */
  uint32_t hbTimeoutMs;     /* end the flight after this long without a heartbeat */
  uint32_t eraseGapMs;      /* gap between erases while disarmed */
  uint32_t floorFlight;     /* flight counter saved in NVS (numbering never goes backwards) */
};

struct FlogHdr {            /* 32 byte */
  uint32_t magic, flight, seq, startUnix, startUpS;
  uint8_t  kind, ver, rsv0, rsv1;
  uint32_t rsv2, rsv3;
};

static inline uint32_t flogCrc32(uint32_t crc, const uint8_t* d, size_t n) {   /* matches zlib.crc32 */
  crc = ~crc;
  for (size_t i = 0; i < n; i++) {
    crc ^= d[i];
    for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

/* Is the record (8 byte ts + MAVLink frame) valid? The frame length byte must match the record length. */
static inline bool flogRecOk(const uint8_t* r, uint16_t len) {
  if (len < 16) return false;
  const uint8_t* f = r + 8;
  uint16_t fl = (uint16_t)(len - 8);
  if (f[0] == 0xFD) { if (fl < 12) return false; return (uint16_t)(12 + f[1] + ((f[2] & 1) ? 13 : 0)) == fl; }
  if (f[0] == 0xFE) { if (fl < 8) return false;  return (uint16_t)(8 + f[1]) == fl; }
  return false;
}

static inline void flogMakeName(char* out, size_t n, uint32_t id, uint8_t kind, uint32_t startUnix, uint32_t upS) {
  const char* k = (kind == 'G') ? "GND" : "AIR";
  if (startUnix) {
    time_t t = (time_t)startUnix; struct tm tv; gmtime_r(&t, &tv);
    snprintf(out, n, "F%04lu_%s_%04d%02d%02d-%02d%02d%02d.tlog", (unsigned long)id, k,
             tv.tm_year + 1900, tv.tm_mon + 1, tv.tm_mday, tv.tm_hour, tv.tm_min, tv.tm_sec);
  } else {
    snprintf(out, n, "F%04lu_%s_up%05lus.tlog", (unsigned long)id, k, (unsigned long)upS);
  }
}

template <uint32_t MAXSEC, uint32_t BUFSZ>
class FlightLog {
 public:
  /* ---------------------------------------------------------------- setup */
  bool begin(const FlogOps* ops, uint32_t partBytes, const FlogCfg& cfg) {
    o = ops; c = cfg; ready = false; active = false;
    uint32_t q = c.quotaBytes < partBytes ? c.quotaBytes : partBytes;
    nsec = q / FLOG_SECTOR;
    if (nsec > MAXSEC) nsec = MAXSEC;
    if (nsec < 8) { nsec = 0; return false; }
    reserveSec = c.reserveBytes / FLOG_SECTOR;
    if (reserveSec > nsec / 2) reserveSec = nsec / 2;
    maxId = 0;
    for (uint32_t i = 0; i < nsec; i++) classify(i);
    nextFlight = (maxId > c.floorFlight ? maxId : c.floorFlight) + 1;
    ready = true;
    return true;
  }
  bool isReady() const { return ready; }
  bool isActive() const { return active; }
  uint32_t flightId() const { return curFlight; }
  uint32_t sectors() const { return nsec; }
  uint32_t countState(uint8_t st) const { uint32_t n = 0; for (uint32_t i = 0; i < nsec; i++) if (sState[i] == st) n++; return n; }
  uint32_t drops = 0, recs = 0, ioErr = 0, erases = 0, inlineErases = 0, maxChunk = 0;

  /* true + id when a new flight has started, so the caller can save it to NVS */
  bool takeStarted(uint32_t* id) { if (!started) return false; started = false; *id = lastStartedId; return true; }

  /* ----------------------------------------------------- data in (hooks) */
  /* From the Pixhawk HEARTBEAT (armed = base_mode bit 0x80): new flight on ARM, close after the DISARM tail */
  void onHeartbeat(bool armed, uint32_t nowMs) {
    lastHbMs = nowMs;
    if (!ready) return;
    if (active && !startedAuto) return;                  /* a manual (logstart) flight ends only with logstop */
    if (armed) {
      if (!wasArmed || !active) { if (active) stopFlight(); startFlight(true); }
      tailing = false;
    } else if (active && wasArmed) {
      if (!tailing) { tailing = true; tailStartMs = nowMs; }
    }
    wasArmed = armed;
  }
  void setUnix(uint64_t unixUs) {                        /* from SYSTEM_TIME (GPS time) */
    if (!ready || unixUs < 1500000000000000ULL) return;
    uint64_t base = unixUs - o->nowUs();
    if (unixBaseUs == 0 || (base > unixBaseUs ? base - unixBaseUs : unixBaseUs - base) > 5000000ULL) unixBaseUs = base;
  }
  void record(const uint8_t* frame, uint16_t n) {
    if (!active || n == 0 || n > FLOG_MAX_FRAME) return;
    uint32_t tot = 2u + 8u + n;
    if (BUFSZ - rCnt < tot) { drops++; return; }
    uint64_t ts = o->nowUs() + unixBaseUs;
    push((uint8_t)((8 + n) & 0xFF)); push((uint8_t)((8 + n) >> 8));
    for (int i = 7; i >= 0; i--) push((uint8_t)((ts >> (8 * i)) & 0xFF));
    for (uint16_t i = 0; i < n; i++) push(frame[i]);
    recs++;
  }

  /* ----------------------------------------------------------- flights */
  uint32_t startFlight(bool autoStarted) {
    if (!ready) return 0;
    if (active) stopFlight();
    curFlight = nextFlight++;
    curSeq = 0; curSec = -1; curOff = 0; recRem = 0;
    uint64_t now = o->nowUs();
    startNowUs = now; draining = false;
    startUnix = unixBaseUs ? (uint32_t)((unixBaseUs + now) / 1000000ULL) : 0;
    startUpS = (uint32_t)(now / 1000000ULL);
    active = true; startedAuto = autoStarted; tailing = false;
    rHead = rTail = rCnt = 0;
    started = true; lastStartedId = curFlight;
    return curFlight;
  }
  void stopFlight() {
    if (!active) return;
    draining = true;                                     /* do not wait for GPS time while closing */
    while ((rCnt || recRem) && flushChunk()) {}
    draining = false;
    rHead = rTail = rCnt = 0; recRem = 0;
    active = false; tailing = false; curSec = -1;
    if (startedAuto) wasArmed = false;                   /* next ARM starts a new file */
  }

  /* Call every loop. Logging: one page write. Idle: erase/delete maintenance. */
  void service(uint32_t nowMs) {
    if (!ready) return;
    if (active && startedAuto) {
      if (tailing && (nowMs - tailStartMs) >= c.tailMs) stopFlight();
      else if (c.hbTimeoutMs && (nowMs - lastHbMs) >= c.hbTimeoutMs) stopFlight();
    }
    if (active || rCnt || recRem) flushChunk();
    else maintenance(nowMs);
  }

  /* ---------------------------------------------------------- commands */
  /* returns true if the serial line was a log command */
  bool command(const char* l) {
    char cmd[12]; unsigned a = 0;
    int n = sscanf(l, "%11s %u", cmd, &a);
    if (n < 1) return false;
    bool isCmd = !strcmp(cmd, "ls") || !strcmp(cmd, "info") || !strcmp(cmd, "get") || !strcmp(cmd, "rm") ||
                 !strcmp(cmd, "rmall") || !strcmp(cmd, "format") || !strcmp(cmd, "logstart") || !strcmp(cmd, "logstop");
    if (!isCmd) return false;
    if (!ready) { pr("AEROLOG-ERR no-log-partition (needs an ffat/spiffs partition scheme)\nAEROLOG-DONE\n"); return true; }
    if (!strcmp(cmd, "ls")) cmdLs();
    else if (!strcmp(cmd, "info")) cmdInfo();
    else if (!strcmp(cmd, "get")) { if (n < 2) pr("AEROLOG-ERR usage: get <flight>\n"); else cmdGet(a); }
    else if (!strcmp(cmd, "rm")) { if (n < 2) pr("AEROLOG-ERR usage: rm <flight>\n"); else cmdRm(a, false); }
    else if (!strcmp(cmd, "rmall")) cmdRm(0, true);
    else if (!strcmp(cmd, "format")) cmdFormat();
    else if (!strcmp(cmd, "logstart")) {
      if (active) pr("AEROLOG-ERR already-logging flight=%lu\n", (unsigned long)curFlight);
      else pr("AEROLOG-OK logstart flight=%lu\n", (unsigned long)startFlight(false));
    } else if (!strcmp(cmd, "logstop")) {
      if (!active) pr("AEROLOG-ERR not-logging\n");
      else { uint32_t f = curFlight; stopFlight(); pr("AEROLOG-OK logstop flight=%lu\n", (unsigned long)f); }
    }
    pr("AEROLOG-DONE\n");
    return true;
  }

 private:
  const FlogOps* o = 0;
  FlogCfg c = {};
  bool ready = false, active = false, startedAuto = false, tailing = false, wasArmed = false, started = false;
  uint32_t nsec = 0, reserveSec = 0, maxId = 0, nextFlight = 1, lastStartedId = 0;
  uint32_t sFlight[MAXSEC];
  uint16_t sSeq[MAXSEC];
  uint8_t  sState[MAXSEC];
  uint32_t allocCursor = 0;
  /* writer */
  uint32_t curFlight = 0, curSeq = 0, curOff = 0, recRem = 0, startUnix = 0, startUpS = 0;
  int32_t  curSec = -1;
  uint32_t tailStartMs = 0, lastHbMs = 0, lastMaintMs = 0;
  uint64_t unixBaseUs = 0, startNowUs = 0;
  bool draining = false;
  /* ram ring */
  uint8_t  ring[BUFSZ];
  uint32_t rHead = 0, rTail = 0, rCnt = 0;
  /* command scratch */
  uint8_t  sbuf[FLOG_SECTOR];
  uint16_t gOrd[MAXSEC];

  /* ------------------------------------------------------------- ring */
  void push(uint8_t v) { ring[rHead] = v; rHead = (rHead + 1) % BUFSZ; rCnt++; }
  uint8_t peekAt(uint32_t k) const { return ring[(rTail + k) % BUFSZ]; }
  void pop(uint8_t* dst, uint32_t n) { for (uint32_t i = 0; i < n; i++) { dst[i] = ring[rTail]; rTail = (rTail + 1) % BUFSZ; } rCnt -= n; }
  void drop(uint32_t n) { rTail = (rTail + n) % BUFSZ; rCnt -= n; }

  /* ----------------------------------------------------------- sectors */
  void classify(uint32_t i) {
    FlogHdr h;
    sFlight[i] = 0; sSeq[i] = 0;
    if (o->read(i * FLOG_SECTOR, &h, sizeof h) != 0) { sState[i] = FS_DIRTY; return; }
    if (h.magic == FLOG_MAGIC && h.ver == 1 && h.flight != 0 && h.flight != 0xFFFFFFFFu) {
      sState[i] = FS_USED; sFlight[i] = h.flight; sSeq[i] = (uint16_t)h.seq;
      if (h.flight > maxId) maxId = h.flight;
      return;
    }
    const uint8_t* p = (const uint8_t*)&h; bool blank = true;
    for (size_t k = 0; k < sizeof h; k++) if (p[k] != 0xFF) { blank = false; break; }
    sState[i] = blank ? FS_ERASED : FS_DIRTY;       /* an ERASED sector is fully verified before use */
  }
  int32_t findState(uint8_t st) {
    for (uint32_t k = 0; k < nsec; k++) { uint32_t i = (allocCursor + k) % nsec; if (sState[i] == st) return (int32_t)i; }
    return -1;
  }
  bool eraseSector(uint32_t i) {
    if (o->erase(i * FLOG_SECTOR, FLOG_SECTOR) != 0) { ioErr++; sState[i] = FS_BAD; return false; }
    sState[i] = FS_ERASED; sFlight[i] = 0; sSeq[i] = 0; erases++;
    return true;
  }
  void invalidate(uint32_t i) {                     /* writing 0 over the magic deletes the sector (clears bits only, no erase) */
    uint32_t z = 0;
    if (o->write(i * FLOG_SECTOR, &z, 4) != 0) ioErr++;
    sState[i] = FS_DIRTY; sFlight[i] = 0; sSeq[i] = 0;
  }
  bool verifyErased(uint32_t i) {
    uint8_t t[FLOG_PAGE];
    for (uint32_t off = 0; off < FLOG_SECTOR; off += FLOG_PAGE) {
      if (o->read(i * FLOG_SECTOR + off, t, FLOG_PAGE) != 0) return false;
      for (uint32_t k = 0; k < FLOG_PAGE; k++) if (t[k] != 0xFF) return false;
    }
    return true;
  }
  uint32_t oldestFlight(uint32_t exclude) {
    uint32_t best = 0;
    for (uint32_t i = 0; i < nsec; i++)
      if (sState[i] == FS_USED && sFlight[i] != exclude && (best == 0 || sFlight[i] < best)) best = sFlight[i];
    return best;
  }
  uint32_t flightCount() {
    uint32_t ids[FLOG_MAX_FLIGHTS]; uint32_t n = 0;
    for (uint32_t i = 0; i < nsec; i++) {
      if (sState[i] != FS_USED) continue;
      bool f = false; for (uint32_t k = 0; k < n; k++) if (ids[k] == sFlight[i]) { f = true; break; }
      if (!f && n < FLOG_MAX_FLIGHTS) ids[n++] = sFlight[i];
    }
    return n;
  }
  uint32_t evictFlight(uint32_t id) {
    uint32_t n = 0;
    for (uint32_t i = 0; i < nsec; i++) if (sState[i] == FS_USED && sFlight[i] == id) { invalidate(i); n++; }
    return n;
  }
  bool evictOldestSectorOfCurrent() {
    int32_t best = -1;
    for (uint32_t i = 0; i < nsec; i++)
      if (sState[i] == FS_USED && sFlight[i] == curFlight && (int32_t)i != curSec && (best < 0 || sSeq[i] < sSeq[best])) best = (int32_t)i;
    if (best < 0) return false;
    invalidate((uint32_t)best);
    return true;
  }
  /* Need a free sector and none is erased: erase a dirty one, else drop the oldest flight. Last resort, as it stalls ~45 ms in flight. */
  bool makeRoom() {
    int32_t d = findState(FS_DIRTY);
    if (d < 0) {
      uint32_t v = oldestFlight(curFlight);
      if (v) evictFlight(v);
      else if (!evictOldestSectorOfCurrent()) return false;
      d = findState(FS_DIRTY);
      if (d < 0) return false;
    }
    inlineErases++;
    return eraseSector((uint32_t)d);
  }
  bool openSector() {
    for (int tries = 0; tries < 8; tries++) {
      int32_t s = findState(FS_ERASED);
      if (s < 0) { if (!makeRoom()) return false; continue; }
      if (!verifyErased((uint32_t)s)) { sState[s] = FS_DIRTY; if (!eraseSector((uint32_t)s)) continue; }
      if (unixBaseUs) startUnix = (uint32_t)((unixBaseUs + startNowUs) / 1000000ULL);
      FlogHdr h; memset(&h, 0xFF, sizeof h);
      h.magic = FLOG_MAGIC; h.flight = curFlight; h.seq = curSeq; h.startUnix = startUnix; h.startUpS = startUpS;
      h.kind = c.kind; h.ver = 1;
      if (o->write((uint32_t)s * FLOG_SECTOR, &h, sizeof h) != 0) { ioErr++; sState[s] = FS_DIRTY; continue; }
      sState[s] = FS_USED; sFlight[s] = curFlight; sSeq[s] = (uint16_t)curSeq;
      curSeq++; curSec = s; curOff = FLOG_HDR; allocCursor = ((uint32_t)s + 1) % nsec;
      return true;
    }
    return false;
  }

  /* Write at most one page (<=256 bytes) so the stall stays around 1-3 ms. true = something was written. */
  bool flushChunk() {
    if (recRem == 0) {
      if (rCnt < 2) return false;
      uint32_t len = (uint32_t)peekAt(0) | ((uint32_t)peekAt(1) << 8);
      uint32_t tot = 2 + len;
      if (len < 16 || len > 8 + FLOG_MAX_FRAME || tot > rCnt) { rHead = rTail = rCnt = 0; return false; }   /* ring corrupted (should not happen) */
      if (curSec < 0 || curOff + tot > FLOG_SECTOR) {
        /* wait up to ~1.5 s for GPS time before the first sector, so the file name gets a date */
        if (curSec < 0 && !draining && unixBaseUs == 0 && (o->nowUs() - startNowUs) < 1500000ULL) return false;
        if (!openSector()) { drop(tot); drops++; return false; }
      }
      recRem = tot;
    }
    uint32_t pageLeft = FLOG_PAGE - (curOff & (FLOG_PAGE - 1));
    uint32_t n = recRem < pageLeft ? recRem : pageLeft;
    uint8_t tmp[FLOG_PAGE];
    pop(tmp, n);
    if (o->write((uint32_t)curSec * FLOG_SECTOR + curOff, tmp, n) != 0) {
      ioErr++; sState[curSec] = FS_DIRTY; sFlight[curSec] = 0;     /* abandon the bad sector */
      drop(recRem - n); recRem = 0; curSec = -1; drops++;
      return false;
    }
    if (n > maxChunk) maxChunk = n;
    curOff += n; recRem -= n;
    return true;
  }

  /* While disarmed, keep the reserve erased so no erase is needed in flight. */
  void maintenance(uint32_t nowMs) {
    if ((nowMs - lastMaintMs) < c.eraseGapMs) return;
    lastMaintMs = nowMs;
    uint32_t freeN = countState(FS_ERASED) + countState(FS_DIRTY);
    if (freeN < reserveSec && flightCount() > 1) {        /* the newest flight is always kept */
      uint32_t v = oldestFlight(0);
      if (v) evictFlight(v);
    }
    int32_t d = findState(FS_DIRTY);
    if (d >= 0) eraseSector((uint32_t)d);
  }

  /* ----------------------------------------------------------- output */
  void pr(const char* fmt, ...) {
    char b[200]; va_list ap; va_start(ap, fmt); int n = vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
    if (n > (int)sizeof b - 1) n = (int)sizeof b - 1;
    if (n > 0) o->out((const uint8_t*)b, (size_t)n);
  }
  /* read a sector into sbuf and emit/count its valid records */
  uint32_t scanSector(uint32_t sec, bool emit, uint32_t* crc) {
    if (o->read(sec * FLOG_SECTOR, sbuf, FLOG_SECTOR) != 0) return 0;
    uint32_t off = FLOG_HDR, total = 0;
    while (off + 2 <= FLOG_SECTOR) {
      uint16_t len = (uint16_t)(sbuf[off] | (sbuf[off + 1] << 8));
      if (len == 0xFFFF || len == 0) break;
      if (len > 8 + FLOG_MAX_FRAME || off + 2 + len > FLOG_SECTOR) break;
      const uint8_t* r = sbuf + off + 2;
      if (!flogRecOk(r, len)) break;                      /* partial record after a power cut */
      if (emit) { o->out(r, len); *crc = flogCrc32(*crc, r, len); }
      total += len; off += 2u + len;
    }
    return total;
  }
  uint32_t orderSectors(uint32_t id) {                    /* sectors of a flight, ordered by seq, into gOrd */
    uint32_t n = 0;
    for (uint32_t i = 0; i < nsec; i++) if (sState[i] == FS_USED && sFlight[i] == id) gOrd[n++] = (uint16_t)i;
    for (uint32_t i = 1; i < n; i++) {
      uint16_t v = gOrd[i]; uint32_t j = i;
      while (j > 0 && sSeq[gOrd[j - 1]] > sSeq[v]) { gOrd[j] = gOrd[j - 1]; j--; }
      gOrd[j] = v;
    }
    return n;
  }
  void flightInfo(uint32_t id, uint32_t* sec, uint32_t* bytes, FlogHdr* h, bool* complete) {
    uint32_t n = orderSectors(id), b = 0;
    for (uint32_t i = 0; i < n; i++) b += scanSector(gOrd[i], false, 0);
    o->read((uint32_t)gOrd[0] * FLOG_SECTOR, h, sizeof(FlogHdr));
    *sec = n; *bytes = b; *complete = (sSeq[gOrd[0]] == 0);
  }
  void cmdLs() {
    uint32_t ids[FLOG_MAX_FLIGHTS]; uint32_t n = 0;
    for (uint32_t i = 0; i < nsec; i++) {
      if (sState[i] != FS_USED) continue;
      bool f = false; for (uint32_t k = 0; k < n; k++) if (ids[k] == sFlight[i]) { f = true; break; }
      if (!f && n < FLOG_MAX_FLIGHTS) ids[n++] = sFlight[i];
    }
    for (uint32_t i = 1; i < n; i++) { uint32_t v = ids[i]; uint32_t j = i; while (j > 0 && ids[j - 1] > v) { ids[j] = ids[j - 1]; j--; } ids[j] = v; }
    pr("AEROLOG-LS flights=%lu\n", (unsigned long)n);
    for (uint32_t k = 0; k < n; k++) {
      uint32_t sec, bytes; FlogHdr h; bool comp; char nm[64];
      flightInfo(ids[k], &sec, &bytes, &h, &comp);
      flogMakeName(nm, sizeof nm, ids[k], h.kind, h.startUnix, h.startUpS);
      pr("F %lu %c %lu %lu %d %s%s\n", (unsigned long)ids[k], h.kind == 'G' ? 'G' : 'A', (unsigned long)sec, (unsigned long)bytes,
         comp ? 1 : 0, nm, (active && ids[k] == curFlight) ? " (recording)" : "");
    }
  }
  void cmdInfo() {
    pr("AEROLOG-INFO quota_kb=%lu sectors=%lu erased=%lu used=%lu dirty=%lu bad=%lu reserve_kb=%lu flights=%lu active=%d cur=%lu "
       "drops=%lu recs=%lu ioerr=%lu erases=%lu inline_erases=%lu\n",
       (unsigned long)(nsec * FLOG_SECTOR / 1024), (unsigned long)nsec, (unsigned long)countState(FS_ERASED),
       (unsigned long)countState(FS_USED), (unsigned long)countState(FS_DIRTY), (unsigned long)countState(FS_BAD),
       (unsigned long)(reserveSec * FLOG_SECTOR / 1024), (unsigned long)flightCount(), active ? 1 : 0, (unsigned long)curFlight,
       (unsigned long)drops, (unsigned long)recs, (unsigned long)ioErr, (unsigned long)erases, (unsigned long)inlineErases);
  }
  void cmdGet(uint32_t id) {
    if (active) { pr("AEROLOG-ERR busy (recording, use logstop or disarm first)\n"); return; }
    uint32_t sec, bytes; FlogHdr h; bool comp; char nm[64];
    if (id == 0 || orderSectors(id) == 0) { pr("AEROLOG-ERR no-such-flight %lu\n", (unsigned long)id); return; }
    flightInfo(id, &sec, &bytes, &h, &comp);
    flogMakeName(nm, sizeof nm, id, h.kind, h.startUnix, h.startUpS);
    pr("AEROLOG-GET %lu %lu %s\n", (unsigned long)id, (unsigned long)bytes, nm);
    uint32_t crc = 0, n = orderSectors(id);
    for (uint32_t i = 0; i < n; i++) scanSector(gOrd[i], true, &crc);
    pr("\nAEROLOG-END %08lx\n", (unsigned long)crc);
  }
  void cmdRm(uint32_t id, bool all) {
    if (active) { pr("AEROLOG-ERR busy (recording)\n"); return; }
    uint32_t n = 0;
    if (all) { for (uint32_t i = 0; i < nsec; i++) if (sState[i] == FS_USED) { invalidate(i); n++; } }
    else n = evictFlight(id);
    pr("AEROLOG-OK deleted sectors=%lu (erasing continues in the background; use 'format' to erase now)\n", (unsigned long)n);
  }
  void cmdFormat() {
    if (active) { pr("AEROLOG-ERR busy (recording)\n"); return; }
    uint32_t n = 0;
    for (uint32_t i = 0; i < nsec; i++) if (sState[i] != FS_ERASED) { if (eraseSector(i)) n++; }
    pr("AEROLOG-OK format erased=%lu\n", (unsigned long)n);
  }
};

#endif /* AEROLINK_FLOG_H */
