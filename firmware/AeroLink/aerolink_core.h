/* aerolink_core.h
 * Hardware-independent logic: CRC, AeroLink RF frame, MAVLink parser,
 * uplink safety filter and MAVLink message builders.
 * Nothing here is Arduino or ESP32 specific. */
#ifndef AEROLINK_CORE_H
#define AEROLINK_CORE_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#ifndef UPLINK_POLICY
#define UPLINK_POLICY 1
#endif
#ifndef ALLOW_REQUEST_DATA_STREAM
#define ALLOW_REQUEST_DATA_STREAM 0
#endif
#ifndef ALLOW_VEHICLE_COMMANDS
#define ALLOW_VEHICLE_COMMANDS 0   /* 1 = ARM/DISARM, mode change, RTL/LAND/TAKEOFF allowed on uplink */
#endif

/* ---------- AeroLink RF frame ----------
 *  [SYNC 0xA5][LEN][SEQ][TYPE][PAYLOAD (LEN bytes)][CRC_L][CRC_H]
 *  CRC-16/MCRF4XX (same as MAVLink X.25) over LEN,SEQ,TYPE,PAYLOAD
 *  CC1101 FIFO limit = 63 bytes  ->  max payload = 57 bytes
 */
#define AL_SYNC         0xA5
#define AL_HDR_LEN      4
#define AL_CRC_LEN      2
#define AL_MAX_FRAME    63
#define AL_MAX_PAYLOAD  (AL_MAX_FRAME - AL_HDR_LEN - AL_CRC_LEN)

#define AL_TYPE_MAV     0x01   /* MAVLink bytes (both directions) */
#define AL_TYPE_ACK     0x02   /* ground -> air, 3 byte status    */
#define AL_TYPE_BEACON  0x03   /* air -> ground, empty keep-alive */

#define AL_OK            0
#define AL_E_SHORT      -1
#define AL_E_SYNC       -2
#define AL_E_LEN        -3
#define AL_E_CRC        -4

static inline uint16_t alCrcStep(uint16_t crc, uint8_t data) {
  uint8_t tmp = data ^ (uint8_t)(crc & 0xFF);
  tmp ^= (uint8_t)(tmp << 4);
  return (uint16_t)((crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ ((uint16_t)tmp >> 4));
}

static inline uint16_t alCrc(const uint8_t* d, size_t n, uint16_t crc = 0xFFFF) {
  for (size_t i = 0; i < n; i++) crc = alCrcStep(crc, d[i]);
  return crc;
}

static inline size_t alBuild(uint8_t* out, uint8_t seq, uint8_t type,
                             const uint8_t* payload, uint8_t len) {
  out[0] = AL_SYNC;
  out[1] = len;
  out[2] = seq;
  out[3] = type;
  if (len) memcpy(out + 4, payload, len);
  uint16_t crc = alCrc(out + 1, 3 + len);
  out[4 + len] = (uint8_t)(crc & 0xFF);
  out[5 + len] = (uint8_t)(crc >> 8);
  return (size_t)(6 + len);
}

static inline int alParse(const uint8_t* b, size_t n, uint8_t* seq, uint8_t* type,
                          const uint8_t** payload, uint8_t* len) {
  if (n < (AL_HDR_LEN + AL_CRC_LEN)) return AL_E_SHORT;
  if (b[0] != AL_SYNC) return AL_E_SYNC;
  uint8_t l = b[1];
  if (l > AL_MAX_PAYLOAD || n != (size_t)(AL_HDR_LEN + AL_CRC_LEN + l)) return AL_E_LEN;
  uint16_t crc = alCrc(b + 1, 3 + l);
  if (b[4 + l] != (uint8_t)(crc & 0xFF) || b[5 + l] != (uint8_t)(crc >> 8)) return AL_E_CRC;
  *seq = b[2];
  *type = b[3];
  *payload = b + 4;
  *len = l;
  return AL_OK;
}

/* ---------- RX statistics (sequence-number based loss counting) ---------- */
struct AlRxStats {
  uint32_t good = 0, lost = 0, crcErr = 0, bad = 0;
  bool haveSeq = false;
  uint8_t lastSeq = 0;
  uint16_t winGood = 0, winLost = 0;
  uint8_t lossPct = 0;          /* loss % over the last ~100 frames */
};

/* returns true if frames were lost */
static inline bool alStatsGood(AlRxStats& s, uint8_t seq) {
  bool gap = false;
  if (s.haveSeq) {
    uint8_t d = (uint8_t)(seq - s.lastSeq - 1);
    if (d > 0 && d < 128) { s.lost += d; s.winLost += d; gap = true; }
  }
  s.haveSeq = true;
  s.lastSeq = seq;
  s.good++;
  s.winGood++;
  if ((uint32_t)s.winGood + s.winLost >= 100) {
    uint32_t pct = ((uint32_t)s.winLost * 100u) / ((uint32_t)s.winGood + s.winLost);
    s.lossPct = (uint8_t)(pct > 100 ? 100 : pct);
    s.winGood = 0;
    s.winLost = 0;
  }
  return gap;
}

/* ---------- Simple byte FIFO ---------- */
template <size_t N>
class ByteFifo {
 public:
  size_t avail() const { return cnt; }
  bool push(uint8_t v) {
    if (cnt == N) return false;
    b[tail] = v; tail = (tail + 1) % N; cnt++;
    return true;
  }
  size_t pop(uint8_t* out, size_t n) {
    if (n > cnt) n = cnt;
    for (size_t i = 0; i < n; i++) { out[i] = b[head]; head = (head + 1) % N; }
    cnt -= n;
    return n;
  }
  void discard(size_t n) {
    if (n > cnt) n = cnt;
    head = (head + n) % N; cnt -= n;
  }
  void clear() { head = tail = cnt = 0; }
 private:
  uint8_t b[N];
  size_t head = 0, tail = 0, cnt = 0;
};

/* ---------- MAVLink frame parser (v1 + v2) ---------- */
struct MavFrame {
  const uint8_t* data;
  uint16_t total;
  uint8_t sysid, compid, payloadOff, payloadLen;
  uint32_t msgid;
};

class MavParser {
 public:
  MavParser() { reset(); }
  void reset() { n = 0; need = 0; done = false; memset(&fr, 0, sizeof(fr)); }
  /* idle = not in the middle of a frame */
  bool idle() const { return n == 0 || done; }
  /* returns true when a complete frame is ready, read it with frame() */
  bool feed(uint8_t c) {
    if (done) { n = 0; need = 0; done = false; }
    if (n == 0) {
      if (c == 0xFD || c == 0xFE) buf[n++] = c;
      return false;
    }
    buf[n++] = c;
    if (buf[0] == 0xFD) {
      if (n == 3) need = (uint16_t)(10 + buf[1] + 2 + ((buf[2] & 0x01) ? 13 : 0));
    } else {
      if (n == 2) need = (uint16_t)(6 + buf[1] + 2);
    }
    if (need && n >= need) { finish(); return true; }
    if (n >= sizeof(buf)) { n = 0; need = 0; }
    return false;
  }
  const MavFrame& frame() const { return fr; }
 private:
  void finish() {
    done = true;
    fr.data = buf; fr.total = n; fr.payloadLen = buf[1];
    if (buf[0] == 0xFD) {
      fr.sysid = buf[5]; fr.compid = buf[6];
      fr.msgid = (uint32_t)buf[7] | ((uint32_t)buf[8] << 8) | ((uint32_t)buf[9] << 16);
      fr.payloadOff = 10;
    } else {
      fr.sysid = buf[3]; fr.compid = buf[4]; fr.msgid = buf[5];
      fr.payloadOff = 6;
    }
  }
  uint8_t buf[300];
  uint16_t n, need;
  bool done;
  MavFrame fr;
};

/* ---------- Uplink safety filter (ground -> Pixhawk) ----------
 * UPLINK_POLICY 1: only read-only and handshake messages pass. With ALLOW_VEHICLE_COMMANDS=1 these pass too:
 *   COMMAND_LONG: ARM_DISARM(400), DO_SET_MODE(176), NAV_RETURN_TO_LAUNCH(20), NAV_LAND(21), NAV_TAKEOFF(22)
 *   SET_MODE (msg 11, legacy mode change)
 * Under policy 1, PARAM_SET, RC override, mission upload, reboot/calibration commands and the "force"
 * values in ARM_DISARM param2 (2989 / 21196) are blocked.
 * UPLINK_POLICY 3 does NOT block these: see mavUplinkNotOverload().
 * The Pixhawk still decides whether to accept a command. */
#define MAV_MSGID_SET_MODE      11
#define MAV_MSGID_COMMAND_LONG  76
#define MAV_MSGID_COMMAND_ACK   77
#define MAV_CMD_NAV_RTL         20
#define MAV_CMD_NAV_LAND        21
#define MAV_CMD_NAV_TAKEOFF     22
#define MAV_CMD_DO_SET_MODE     176
#define MAV_CMD_ARM_DISARM      400
#define MAV_CMD_SET_MSG_INTERVAL 511
#define MAV_CMD_REQUEST_MESSAGE 512
#define MAV_CMD_REQUEST_AP_CAPS 520

#define MAV_RESULT_ACCEPTED     0
#define MAV_RESULT_TEMP_REJECTED 1
#define MAV_RESULT_DENIED       2
#define MAV_RESULT_UNSUPPORTED  3
#define MAV_RESULT_FAILED       4
#define MAV_RESULT_IN_PROGRESS  5
#define MAV_RESULT_CANCELLED    6

/* COMMAND_LONG payload is 33 bytes, but MAVLink2 drops trailing zero bytes on the wire.
 * Copy into a zero-padded buffer first so the fields can be read safely at fixed offsets. */
struct MavCmdLong {
  float p1, p2;
  uint16_t cmd;
  uint8_t targetSys, targetComp;
};
static inline bool mavParseCommandLong(const MavFrame& f, MavCmdLong* o) {
  if (f.msgid != MAV_MSGID_COMMAND_LONG) return false;
  uint8_t p[33];
  memset(p, 0, sizeof(p));
  uint8_t n = f.payloadLen < sizeof(p) ? f.payloadLen : (uint8_t)sizeof(p);
  memcpy(p, f.data + f.payloadOff, n);
  memcpy(&o->p1, p + 0, 4);
  memcpy(&o->p2, p + 4, 4);
  o->cmd = (uint16_t)(p[28] | (p[29] << 8));
  o->targetSys = p[30];
  o->targetComp = p[31];
  return true;
}

/* Command number + target of COMMAND_LONG (76) or COMMAND_INT (75): both keep command at payload offset 28,
 * target_system at 30, target_component at 31. Used to log blocked commands and to build the DENIED reply. */
static inline bool mavCommandInfo(const MavFrame& f, uint16_t* cmd, uint8_t* tsys, uint8_t* tcomp) {
  if (f.msgid != 75 && f.msgid != MAV_MSGID_COMMAND_LONG) return false;
  uint8_t p[33];
  memset(p, 0, sizeof(p));
  uint8_t n = f.payloadLen < sizeof(p) ? f.payloadLen : (uint8_t)sizeof(p);
  memcpy(p, f.data + f.payloadOff, n);
  *cmd = (uint16_t)(p[28] | (p[29] << 8));
  *tsys = p[30];
  *tcomp = p[31];
  return true;
}

static inline bool mavIsForceMagic(float v) {
  return (v > 2988.5f && v < 2989.5f) || (v > 21195.5f && v < 21196.5f);
}

/* UPLINK_POLICY 3: block only traffic that overloads the link, forward everything else to the Pixhawk.
 * Blocked: REQUEST_DATA_STREAM (66), SET_MESSAGE_INTERVAL (cmd 511, COMMAND_LONG and COMMAND_INT),
 * FILE_TRANSFER_PROTOCOL / FTP (110), LOG_REQUEST_DATA (119). */
static inline bool mavUplinkNotOverload(const MavFrame& f) {
  switch (f.msgid) {
    case 66:    /* REQUEST_DATA_STREAM        */
    case 110:   /* FILE_TRANSFER_PROTOCOL     */
    case 119:   /* LOG_REQUEST_DATA           */
      return false;
    case 75:    /* COMMAND_INT  */
    case MAV_MSGID_COMMAND_LONG: {
      uint16_t cmd; uint8_t ts, tc;
      if (mavCommandInfo(f, &cmd, &ts, &tc) && cmd == MAV_CMD_SET_MSG_INTERVAL) return false;
      return true;
    }
    default:
      return true;
  }
}

static inline bool mavUplinkWhitelisted(const MavFrame& f) {
#if UPLINK_POLICY == 3
  return mavUplinkNotOverload(f);
#endif
  switch (f.msgid) {
    case 0:   /* HEARTBEAT (GCS heartbeat)        */
    case 2:   /* SYSTEM_TIME                      */
    case 4:   /* PING                             */
    case 20:  /* PARAM_REQUEST_READ               */
    case 21:  /* PARAM_REQUEST_LIST               */
    case 40:  /* MISSION_REQUEST (download)       */
    case 43:  /* MISSION_REQUEST_LIST (download)  */
    case 47:  /* MISSION_ACK                      */
    case 51:  /* MISSION_REQUEST_INT (download)   */
    case 111: /* TIMESYNC                         */
      return true;
#if ALLOW_REQUEST_DATA_STREAM
    case 66:  /* REQUEST_DATA_STREAM              */
      return true;
#endif
#if ALLOW_VEHICLE_COMMANDS
    case MAV_MSGID_SET_MODE:  /* SET_MODE (legacy mode change) */
      return true;
#endif
    case MAV_MSGID_COMMAND_LONG: {
      MavCmdLong c;
      if (!mavParseCommandLong(f, &c)) return false;
      switch (c.cmd) {
        case MAV_CMD_REQUEST_MESSAGE:      /* info requests */
        case MAV_CMD_REQUEST_AP_CAPS:
          return true;
#if ALLOW_REQUEST_DATA_STREAM
        case MAV_CMD_SET_MSG_INTERVAL:     /* stream rates (QGC uses this) */
          return true;
#endif
#if ALLOW_VEHICLE_COMMANDS
        case MAV_CMD_ARM_DISARM:
          return !(mavIsForceMagic(c.p2));  /* never forward "force arm/disarm" */
        case MAV_CMD_DO_SET_MODE:
        case MAV_CMD_NAV_RTL:
        case MAV_CMD_NAV_LAND:
        case MAV_CMD_NAV_TAKEOFF:
          return true;
#endif
        default:
          return false;
      }
    }
    default:
      return false;
  }
}

/* ---------- MAVLink v2 builders ---------- */
static inline size_t mavPackV2(uint8_t* out, uint8_t seq, uint8_t sysid, uint8_t compid,
                               uint32_t msgid, uint8_t crcExtra,
                               const uint8_t* payload, uint8_t len) {
  while (len > 1 && payload[len - 1] == 0) len--;   /* MAVLink2 zero truncation */
  out[0] = 0xFD; out[1] = len; out[2] = 0; out[3] = 0;
  out[4] = seq; out[5] = sysid; out[6] = compid;
  out[7] = (uint8_t)(msgid & 0xFF);
  out[8] = (uint8_t)((msgid >> 8) & 0xFF);
  out[9] = (uint8_t)((msgid >> 16) & 0xFF);
  memcpy(out + 10, payload, len);
  uint16_t crc = alCrc(out + 1, 9 + len);
  crc = alCrcStep(crc, crcExtra);
  out[10 + len] = (uint8_t)(crc & 0xFF);
  out[11 + len] = (uint8_t)(crc >> 8);
  return (size_t)(12 + len);
}

/* HEARTBEAT (id 0, crc_extra 50), for the simulated vehicle */
static inline size_t mavBuildHeartbeat(uint8_t* out, uint8_t seq, uint8_t sysid, uint8_t compid) {
  uint8_t p[9] = {0, 0, 0, 0,   /* custom_mode          */
                  2,            /* type = QUADROTOR     */
                  3,            /* autopilot = ARDUPILOT*/
                  0,            /* base_mode            */
                  3,            /* system_status=STANDBY*/
                  3};           /* mavlink_version      */
  return mavPackV2(out, seq, sysid, compid, 0, 50, p, sizeof(p));
}

/* STATUSTEXT (id 253, crc_extra 83), shown in the GCS Messages panel */
static inline size_t mavBuildStatusText(uint8_t* out, uint8_t seq, uint8_t sysid, uint8_t compid,
                                        uint8_t severity, const char* text) {
  uint8_t p[54];
  memset(p, 0, sizeof(p));
  p[0] = severity;
  strncpy((char*)p + 1, text, 50);
  return mavPackV2(out, seq, sysid, compid, 253, 83, p, sizeof(p));
}

/* PARAM_REQUEST_READ (id 20, crc_extra 214), used to check the TX wire to the Pixhawk */
static inline size_t mavBuildParamRequestRead(uint8_t* out, uint8_t seq, uint8_t sysid, uint8_t compid,
                                              uint8_t targetSys, uint8_t targetComp, const char* name) {
  uint8_t p[20];
  memset(p, 0, sizeof(p));
  p[0] = 0xFF; p[1] = 0xFF;          /* param_index = -1 (look up by name) */
  p[2] = targetSys; p[3] = targetComp;
  strncpy((char*)p + 4, name, 16);   /* param_id[16] */
  return mavPackV2(out, seq, sysid, compid, 20, 214, p, sizeof(p));
}

/* COMMAND_ACK (id 77, crc_extra 143): reply to the GCS when the uplink filter blocks its COMMAND_LONG,
 * so the GCS shows "denied" immediately instead of waiting for a timeout.
 * Payload: command u16, result u8, progress u8, result_param2 i32, target_system u8, target_component u8 */
static inline size_t mavBuildCommandAck(uint8_t* out, uint8_t seq, uint8_t sysid, uint8_t compid,
                                        uint16_t command, uint8_t result,
                                        uint8_t targetSys, uint8_t targetComp) {
  uint8_t p[10];
  memset(p, 0, sizeof(p));
  p[0] = (uint8_t)(command & 0xFF); p[1] = (uint8_t)(command >> 8);
  p[2] = result;
  p[8] = targetSys; p[9] = targetComp;
  return mavPackV2(out, seq, sysid, compid, MAV_MSGID_COMMAND_ACK, 143, p, sizeof(p));
}

/* Decode a COMMAND_ACK frame (Pixhawk -> GCS) for logging. true = frame was a COMMAND_ACK. */
static inline bool mavParseCommandAck(const MavFrame& f, uint16_t* command, uint8_t* result) {
  if (f.msgid != MAV_MSGID_COMMAND_ACK) return false;
  uint8_t p[3] = {0, 0, 0};
  uint8_t n = f.payloadLen < 3 ? f.payloadLen : 3;
  memcpy(p, f.data + f.payloadOff, n);
  *command = (uint16_t)(p[0] | (p[1] << 8));
  *result = p[2];
  return true;
}

static inline const char* mavResultName(uint8_t r) {
  switch (r) {
    case MAV_RESULT_ACCEPTED:      return "ACCEPTED";
    case MAV_RESULT_TEMP_REJECTED: return "TEMPORARILY_REJECTED";
    case MAV_RESULT_DENIED:        return "DENIED";
    case MAV_RESULT_UNSUPPORTED:   return "UNSUPPORTED";
    case MAV_RESULT_FAILED:        return "FAILED";
    case MAV_RESULT_IN_PROGRESS:   return "IN_PROGRESS";
    case MAV_RESULT_CANCELLED:     return "CANCELLED";
    default:                       return "UNKNOWN";
  }
}

/* COMMAND_LONG (id 76, crc_extra 152) - for tests/tools. */
static inline size_t mavBuildCommandLong(uint8_t* out, uint8_t seq, uint8_t sysid, uint8_t compid,
                                         uint8_t targetSys, uint8_t targetComp, uint16_t command,
                                         float p1, float p2 = 0, float p3 = 0, float p4 = 0,
                                         float p5 = 0, float p6 = 0, float p7 = 0) {
  uint8_t p[33];
  memset(p, 0, sizeof(p));
  float v[7] = {p1, p2, p3, p4, p5, p6, p7};
  memcpy(p, v, 28);
  p[28] = (uint8_t)(command & 0xFF); p[29] = (uint8_t)(command >> 8);
  p[30] = targetSys; p[31] = targetComp; p[32] = 0;
  return mavPackV2(out, seq, sysid, compid, MAV_MSGID_COMMAND_LONG, 152, p, sizeof(p));
}

#endif /* AEROLINK_CORE_H */
