/* aerolink_config.h  -  AeroLink v2.5
 * All user settings live here. Normally this is the only file you need to edit. */
#ifndef AEROLINK_CONFIG_H
#define AEROLINK_CONFIG_H

/* ============ 0. PROFILE: BENCH (test) or FLIGHT (on the drone) ============
 * BUILD_FLIGHT 0 = BENCH : desk testing. Simulated Pixhawk, logs/stats on USB, RF power 0 dBm (1 mW).
 * BUILD_FLIGHT 1 = FLIGHT: real Pixhawk, MAVLink on USB, logs/diagnostics off, RF power 10 dBm (10 mW).
 * The profile sets SIMULATE_PIXHAWK, USB_TEXT_MODE, AERO_DIAG, LOG_ENABLE, SERIAL_CMDS, USB_WAIT_MS and
 * RF_TX_POWER_DBM. To change just one of them, #define it under OVERRIDES below.
 * The role (AIR/GROUND) is selected separately in section 1. */
#define BUILD_FLIGHT 0

/* ---- OVERRIDES (optional): copy the line you need below this comment ----
 * #define RF_TX_POWER_DBM   5       // different power only
 * #define LOG_ENABLE        1       // keep logs in a flight build (e.g. bench test with a real Pixhawk)
 * #define USB_TEXT_MODE     1       // show stats on the ground unit (disables MAVLink) */

#if BUILD_FLIGHT
  #ifndef SIMULATE_PIXHAWK
  #define SIMULATE_PIXHAWK  0
  #endif
  #ifndef USB_TEXT_MODE
  #define USB_TEXT_MODE     0
  #endif
  #ifndef AERO_DIAG
  #define AERO_DIAG         0
  #endif
  #ifndef LOG_ENABLE
  #define LOG_ENABLE        0
  #endif
  #ifndef SERIAL_CMDS
  #define SERIAL_CMDS       0
  #endif
  #ifndef USB_WAIT_MS
  #define USB_WAIT_MS       0
  #endif
  #ifndef RF_TX_POWER_DBM
  #define RF_TX_POWER_DBM   10
  #endif
#else
  #ifndef SIMULATE_PIXHAWK
  #define SIMULATE_PIXHAWK  1
  #endif
  #ifndef USB_TEXT_MODE
  #define USB_TEXT_MODE     1
  #endif
  #ifndef AERO_DIAG
  #define AERO_DIAG         1
  #endif
  #ifndef LOG_ENABLE
  #define LOG_ENABLE        1
  #endif
  #ifndef SERIAL_CMDS
  #define SERIAL_CMDS       1
  #endif
  #ifndef USB_WAIT_MS
  #define USB_WAIT_MS       2000
  #endif
  #ifndef RF_TX_POWER_DBM
  #define RF_TX_POWER_DBM   0
  #endif
#endif

/* ============ 1. ROLE: which board is this? ============ */
#define ROLE_AIR     1
#define ROLE_GROUND  2
#define NODE_ROLE    ROLE_AIR       /* ROLE_AIR for the drone board, ROLE_GROUND for the laptop board */

/* ============ 2. MODES ============ */
/* SIMULATE_PIXHAWK (AIR: 1 = fake HEARTBEAT, 0 = real Pixhawk) and USB_TEXT_MODE (GROUND: 1 = Serial Monitor stats,
 * 0 = MAVLink) come from the profile in section 0. */
#define UPLINK_POLICY     3   /* 0 = no uplink, 1 = safe whitelist, 2 = allow everything (BENCH ONLY; #error in a flight build),
                               * 3 = block only traffic that overloads the link (rate requests, FTP, log download) and allow the rest,
                               * including force arm/disarm and parameter writes */
#define ALLOW_REQUEST_DATA_STREAM 0   /* 1 = let the GCS change stream rates (can overload the link) */
#define ALLOW_VEHICLE_COMMANDS    1   /* Used by UPLINK_POLICY 1. 1 = allow ARM/DISARM, mode change, RTL/LAND/TAKEOFF on the uplink.
                                       * The Pixhawk still makes the decision (prearm checks and failsafes stay on), and policy 1 never
                                       * forwards the force arm/disarm magic values. 0 = read-only. */
#define UPLINK_DENY_ACK   1   /* AIR: when the filter blocks COMMAND_LONG/INT, send COMMAND_ACK(DENIED) at once so the GCS does not time out */
#define INJECT_STATUSTEXT 1   /* GROUND: report link status to the GCS as MAVLink STATUSTEXT */
/* AERO_DIAG (a [DIAG] line every second) comes from the profile. */
#define GROUND_REPLY_DELAY_US 0   /* GROUND: microseconds to wait before replying. 0 = reply immediately */
#define STATS_CSV         0   /* 0 = human-readable line, 1 = CSV (for graphs) */

/* ============ 3. RF SETTINGS (must be identical on both boards) ============ */
#define RF_FREQ_MHZ        433.500f
#define RF_BITRATE_KBPS    38.4f
#define RF_FREQDEV_KHZ     20.0f
#define RF_RXBW_KHZ        101.0f
/* RF_TX_POWER_DBM comes from the profile (BENCH 0 dBm = 1 mW, FLIGHT 10 dBm = 10 mW). Valid CC1101 values:
 * -30, -20, -15, -10, 0, 5, 7, 10 dBm. Check your country's 433 MHz rules before raising the power. */
#define RF_PREAMBLE_BITS   32
#define RF_SYNC_H          0x7A
#define RF_SYNC_L          0x5E

/* ============ 4. PINS (ESP32-S3 DevKit) ============
 * The S3 has no GPIO 22-25; 26-37 serve flash/PSRAM, 19/20 are USB and 0/3/45/46 are strapping pins,
 * so none of these are used. Both boards use the same pins. */
#define PIN_SCK    12   /* CC1101 SCK  */
#define PIN_MISO   13   /* CC1101 SO / MISO */
#define PIN_MOSI   11   /* CC1101 SI / MOSI */
#define PIN_CS     10   /* CC1101 CSN  */
#define PIN_GDO0    4   /* CC1101 GD0  (GD2 is not connected) */
#define PIN_LED     2   /* external LED + 330 ohm resistor (the S3 DevKit has no plain on-board LED) */
#define PIN_PIX_RX 16   /* AIR : ESP32 RX <- Pixhawk TELEM TX */
#define PIN_PIX_TX 17   /* AIR : ESP32 TX -> Pixhawk TELEM RX */

/* ============ 5. SERIAL BAUD ============ */
#define PIXHAWK_BAUD   57600    /* must match SERIAL2_BAUD=57 on the Pixhawk */
#define USB_BAUD       115200   /* laptop / Mission Planner COM port */

/* ============ 6. TIMING (normally left unchanged) ============ */
#define FLUSH_MS              4      /* send a partial frame after this long */
#define BEACON_MS             100    /* keep-alive interval when there is no data */
#define LINK_TIMEOUT_MS       1500   /* link is LOST after this long without a frame */
#define FIFO_HIGH_WATER       1200   /* drop old data when this many bytes are queued (latency control) */
#define FIFO_KEEP             600
#define STATUSTEXT_PERIOD_MS  10000  /* interval between link-quality messages to the GCS */
#define INJECT_COMPID         191    /* STATUSTEXT component ID (onboard computer) */
/* How long AIR waits for the GROUND reply, derived from the bit rate:
 * airtime of 71 bytes (largest frame + preamble/sync) + 10 ms turnaround */
#define REPLY_WINDOW_MS  ((uint32_t)(10.0f + 568.0f / RF_BITRATE_KBPS) + 1)

/* ============ 7. RELIABILITY ============ */
/* PQT = the receiver's Preamble Quality Threshold. 4 (16 bits) is the default, 7 (28 bits) is strict.
 * It only affects the receiver, nothing on air. Press 'p' on the serial console to switch at run time
 * (saved in NVS). USE_PQT_DEFAULT applies on first boot. */
#define RF_PQT               4
#define RF_PQT_STRICT        7
#define USE_PQT_DEFAULT      1       /* 1 = RF_PQT, 0 = RF_PQT_STRICT */
#define TX_WAIT_MS           40      /* maximum wait for TX to finish (the largest frame takes about 15 ms) */

/* Auto-recovery: a stuck radio is restored without a power cycle */
#define AUTO_RECOVER            1    /* 0 = off */
#define RECOVER_BAD_STREAK      10   /* consecutive bad packets before re-initialising the radio */
#define RECOVER_TX_FAIL_STREAK  5    /* consecutive TX errors before re-initialising the radio */
#define RECOVER_BAD_QUIET_MS    1000 /* re-initialise on a bad streak only if no good frame arrived for this long (ms). Otherwise it is a noise burst: just count [BAD-BURST] */
#define NO_RX_REARM_MS          5000 /* no good frame for this long -> re-arm RX and print the GD0 level */
#define RECOVER_LINK_DOWN_MS    10000/* link down this long -> full radio re-init (once per interval) */

/* SERIAL_CMDS (from the profile): 1 = serial console commands (newline): p = PQT 4<->7, r = radio re-init, s = stats now.
 * On GROUND they work only with USB_TEXT_MODE 1.
 * USB_WAIT_MS (wait for the serial console at boot) and LOG_ENABLE (0 = print nothing) also come from the profile. */
#define BOOT_INFO       1     /* print reset reason (detects brownout) and library versions at boot (needs LOG_ENABLE 1) */

/* ============ 8. BLOCKED UPLINK FEEDBACK (v2.2) ============ */
#define UPLINK_NOTICE       1      /* AIR: when the filter blocks a message or command, send a rate-limited STATUSTEXT to the GCS.
                                    * 0 = off. COMMAND_ACK(DENIED) is controlled separately by UPLINK_DENY_ACK. */
#define AIR_NOTICE_COMPID   192    /* component ID of AIR notices (differs from INJECT_COMPID so MAVLink sequence numbers do not clash) */
#define NOTICE_PER_KEY_MS   10000  /* minimum interval between notices about the same item */
#define NOTICE_MIN_GAP_MS   1000   /* minimum gap between any two notices */
/* ============ 9. FLIGHT LOG: MAVLink log in ESP32 flash (AIR and GROUND) ============
 * Each ARM creates a new file, F0007_AIR_<time>.tlog. When the quota is full the oldest flight is deleted.
 * Flash partition: pick a 16MB FATFS scheme in the Arduino IDE (the raw ffat partition is used, FAT is not mounted).
 * Download with tools/aerolog.py (see docs/flight_logging.md). */
#define FLIGHT_LOG               1      /* 0 = the flight log code is not compiled */
#define FLIGHT_LOG_START_MODE    1      /* 1 = start on ARM (default), 2 = start at boot (bench), 0 = only with 'logstart' */
#define FLIGHT_LOG_QUOTA_KB      6144   /* flash used by the log (KB), a multiple of 4. The ffat partition is 9.9 MB */
#define FLIGHT_LOG_RESERVE_KB    1536   /* space kept erased in advance, so that flash erases do not stall the link in flight.
                                         * Old flights are therefore removed once (QUOTA - RESERVE) is full. Keep it larger than one flight. */
#define FLIGHT_LOG_TAIL_S        5      /* keep logging this long after DISARM */
#define FLIGHT_LOG_HB_TIMEOUT_S  10     /* end the flight after this long without a Pixhawk heartbeat */
#define FLIGHT_LOG_BUF_KB        16     /* RAM buffer that holds data while flash is being written */
#define FLIGHT_LOG_ERASE_GAP_MS  1000   /* gap between erases while disarmed (each erase stalls about 45 ms) */

#endif /* AEROLINK_CONFIG_H */
