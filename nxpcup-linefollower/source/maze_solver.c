/*
 * maze_solver.c - Line maze solver for the NXP Cup line follower
 * (FRDM-MCXN947 + NXPCUP shield, sensors S10..S17 via LM339, 2x DRV8833).
 *
 * Logic follows Unibuc Robotics Lab 9 / Lab 10 (and classic Pololu 3pi
 * maze-solver architecture: follow_segment -> cross_junction -> choose -> turn):
 *   1. sensor test on the desk (mask, position, junction preview)
 *   2. follow a segment with a P(D) controller
 *   3. detect a junction over several samples, log it only once, re-arm after
 *   4. drive over the bar, remember L/R exits, then check whether the centre
 *      line returns (straight exit) or the band stays wide (finish)
 *   5. choose with the hand rule, turn until the centre sensors find the line
 *   6. confirmed dead end -> real U-turn (B)
 *   7. persistent Internal Flash Black-Box log (Bank 1, 0x001FE000) that
 *      survives full battery power-off (read back with CHECKPOINT 6).
 *
 * Everything you are expected to tune is in the CONFIG block below.
 */
#include <stdint.h>
#include <stdbool.h>
#include "maze_solver.h"
#include "fsl_common.h"          /* SDK_DelayAtLeastUs, SystemCoreClock, FMU0, SYSCON */

/* ===================================================================== */
/* PORT: these three functions live at the END of main.c in the course   */
/* project, because raw_S10..raw_S17 are static inline there.            */
/* Copy them from the comment at the bottom of maze_solver.h.            */
/* ===================================================================== */
uint8_t maze_hw_sensors(void);                    /* bit 0 = S10 ... bit 7 = S17 */
void    maze_hw_motors(int16_t right, int16_t left);
void    maze_hw_brake(void);

/* ============================== CONFIG =============================== */

/* Which checkpoint runs on boot (change, rebuild, flash):
 *   0 : desk sensor test, motors off (do this first, on USB)
 *   1 : CHECKPOINT 1 - line follower: follows the line, takes forced
 *       corners, goes straight over crossings, stops on the finish band
 *   2 : CHECKPOINT 2 - maze solver, no minimization: hand rule + U-turns
 *       in dead ends, reaches the finish, logs every move to Flash
 *   3 : CHECKPOINT 3 - maze solver with minimization: as 2, but removes
 *       dead-end detours while exploring, then replays the short route
 *   4 : motor test, WHEELS IN THE AIR: left, right, both, back, spins
 *   5 : straight test: ignores the line, drives straight ahead for
 *       STRAIGHT_TEST_MS, then stops. Use it to tune TRIM_LEFT/TRIM_RIGHT
 *   6 : dump the persistent FLASH Black-Box log of the last floor run over USB
 *       (IMPORTANT: use "Erase by sector" in MCUXpresso Launch Config, NOT Mass erase!) */
#ifndef CHECKPOINT
#define CHECKPOINT 2
#endif

/* Serial log through the SDK debug console.
 * IMPORTANT: when SDK_DEBUGCONSOLE=0 (semihosting), PRINTF executes BKPT 0xAB
 * and can stall or halt the CPU when running disconnected from the debugger!
 * Therefore logging is auto-enabled ONLY for USB desk checkpoints (0, 4, 6). */
#ifndef MAZE_USE_PRINTF
#if (CHECKPOINT == 0) || (CHECKPOINT == 4) || (CHECKPOINT == 6)
#define MAZE_USE_PRINTF 1
#else
#define MAZE_USE_PRINTF 0
#endif
#endif

/* Persistent Internal Flash Black-Box logging is DISABLED by default:
 * raw FMU0 ERSSCR without ROMAPI stalled CCIF=0 (FSTAT=0x900) on MCXN947.
 * Use the zero-latency .noinit SRAM Black-Box instead (plug USB in BEFORE
 * switching SW1 OFF, then run CHECKPOINT 6). */
#ifndef ENABLE_FLASH_LOG
#define ENABLE_FLASH_LOG      0
#endif

/* FRONT = the sensor side. LEFT/RIGHT = as seen standing BEHIND the robot,
 * sensors pointing away from you. Check with CHECKPOINT 4 (motors) and
 * CHECKPOINT 0 (tape on the left -> 11000000). */

/* Sensors. raw_S1x() should end up as 1 = black tape after this setting.
 * Check in SENSOR_TEST: tape under a sensor must print '1'. */
#define LINE_ACTIVE_HIGH      1   /* 0 if the comparators give 0 over black */
#define REVERSE_SENSOR_ORDER  1   /* 1: physical left = S17..S14, right = S13..S10 */

/* Motors. Per the repo docs speed1 = right motor, speed2 = left motor. */
#define SWAP_MOTORS           0   /* 0: speed1 = right, speed2 = left (un-mirrored) */
#define INVERT_LEFT           1   /* 1 if the left wheel runs backwards */
#define INVERT_RIGHT          0   /* 1 if the right wheel runs backwards */

/* Per-wheel trim, in percent. If the robot drifts when it should go
 * straight, lower the FASTER wheel: drifts LEFT -> right wheel is faster
 * -> lower TRIM_RIGHT (e.g. 95). Tune with CHECKPOINT 5. */
#define TRIM_LEFT             52
#define TRIM_RIGHT            100

/* Minimum PWM magnitude after trim:
 *   MIN_MOVING_PWM   : for forward/straight (raw >= 35). BASE_SPEED=45 * 52% = 23,
 *                      so straight-drive calibration stays identical.
 *   MIN_REV_TURN_PWM : for reverse wheel during turns (raw <= -25). Guarantees the
 *                      trimmed wheel actually spins backwards instead of stalling. */
#define MIN_MOVING_PWM        21
#define MIN_REV_TURN_PWM      23

/* Hand rule: 1 = left hand (L > S > R > B), 0 = right hand (R > S > L > B). */
#ifndef USE_LEFT_HAND
#define USE_LEFT_HAND         1
#endif

/* Speeds, in HbridgeSpeed units (-100..100). Baseline values preserved. */
#define BASE_SPEED            40  /* cruise on a segment (explore) */
#define REPLAY_SPEED          50  /* cruise on a segment (replay) */
#define SLOW_SPEED            40  /* crossing a junction bar (= calibrated 21/40 straight ratio) */
#define TURN_FWD_SPEED        50  /* 90° smart turn: outer wheel forward (+50 Fast / -26 Slow) */
#define TURN_REV_SPEED        50  /* 90° smart turn: inner wheel backward (symmetric torque L & R) */
#define TURN_SPEED            50  /* 180° 'B' dead-end pivot (symmetric) */
#define SEARCH_SPEED          50  /* start: pivot while looking for the line */
#define MAX_SPEED             85

/* Controller. Error is in sensor units: -3.5 (line far left) .. +3.5. */
#ifndef SMOOTH_FOLLOW
#define SMOOTH_FOLLOW         0     /* 0 = classic PD controller (no filter) */
#endif
#if SMOOTH_FOLLOW
#define KP                    8.0f
#define KD                    10.0f
#else
#define KP                    8.5f
#define KD                    18.0f
#endif
#define CORNER_MIN_SPEED      33
#define POS_FILTER            0.35f
#define SLEW_PER_TICK         6
#define MIN_INNER_SPEED       0
#define RECOVER_INNER_SPEED   0

/* Timing. Loop period is fixed; all times are in ms. Baseline values preserved. */
#define LOOP_MS               5
#define START_DELAY_MS        2000  /* after power-on: hands off, then search */
#define SEARCH_SPIN_MS        6000  /* start: pivot this long (~1 turn) per try */
#define SEARCH_FWD_MS         400   /* start: no line in a full turn, creep forward */
#define SEARCH_TIMEOUT_MS     20000 /* start: give up after this */
#define JUNCTION_SAMPLES      3     /* consecutive wide samples (15 ms) = junction */
#define JUNCTION_MIN_BITS     5     /* >= 5 bits rejects 4-bit tilted straight lines (0x0F/0xF0); all real bars are 5-8 bits */
#define EDGE_CONFIRM_HITS     6     /* min hits (30 ms) on both edge sensors to latch a side exit; real bars are 13-28 */
#define REARM_SAMPLES         4     /* clean single-line samples (20 ms) before next junction */
#define BAR_TIMEOUT_MS        700   /* max time to get across a junction bar */
#define INCH_MS               145   /* extra forward so the axle (~14 cm behind QTR) sits on the junction */
#define FINISH_MS             190   /* wide band (>= FINISH_MIN_BITS) this long (~6.5 cm) = finish; rejects crooked T-bars */
#define FINISH_MIN_BITS       6
#define LOST_CONFIRM_MS       65    /* no tape this long, centred = dead end */
#define DEAD_END_ADVANCE_MS   100   /* extra creep (~3.5 cm) past tip: clears short dead ends without falling off board edge */
#define RECOVER_TIMEOUT_MS    500   /* line escaped sideways: pivot back, else dead end */
#define TURN_MIN_MS           95    /* Phase 1 min time before confirming old line is cleared (90°) */
#define TURN_B_MIN_MS         380   /* Phase 1 min time for 180° 'B' (~105-120°, skips neighboring lines) */
#define TURN_TIMEOUT_MS       2500  /* turn could not find the line -> stop */

#define MAX_PATH              128

#if defined(__GNUC__)
#define MAYBE_UNUSED __attribute__((unused))
#define RAMFUNC      __attribute__((noinline, section(".ramfunc")))
#else
#define MAYBE_UNUSED
#define RAMFUNC
#endif

/* ============================ END CONFIG ============================= */

#if MAZE_USE_PRINTF
#include "fsl_debug_console.h"
#define LOG(...) PRINTF(__VA_ARGS__)
#else
#define LOG(...) do { } while (0)
#endif

/* Bit 0 = leftmost sensor (S10) ... bit 7 = rightmost (S17). */
#define M_LEFT_EDGE   0x03u   /* S10, S11 */
#define M_RIGHT_EDGE  0xC0u   /* S16, S17 */
#define M_EDGES       (M_LEFT_EDGE | M_RIGHT_EDGE)
#define M_CENTER      0x18u   /* S13, S14 */
#define M_CENTER_WIDE 0x3Cu   /* S12..S15 */

typedef struct { bool left, straight, right; } exits_t;

typedef enum {
    SEG_JUNCTION,   /* wide pattern confirmed */
    SEG_DEAD_END,   /* line ended while centred */
    SEG_ERROR       /* lost the line and could not recover */
} seg_result_t;

typedef enum {
    JX_EXITS,       /* normal junction, exits filled in */
    JX_FINISH,      /* finish band */
    JX_ERROR
} jx_result_t;

static uint32_t s_ms;              /* software clock, advanced by tick() */
static float    s_lastErr;         /* last valid line position */
static uint8_t  s_wideMask;        /* OR of sensor masks seen during junction detection */
static uint8_t  s_postInchMask;    /* last sensor mask sampled after INCH_MS */
static int      s_leftHits;        /* confirmed left-edge hits entering a junction */
static int      s_rightHits;       /* confirmed right-edge hits entering a junction */
static int      s_lastLeftHits;    /* hits recorded by cross_junction for Flash telemetry */
static int      s_lastRightHits;   /* hits recorded by cross_junction for Flash telemetry */
static int      s_lastStraightV;   /* straight votes (0..5) for Flash telemetry */
static uint16_t s_lastTurnMs;      /* duration of the most recent turn() in ms */
static char     s_path[MAX_PATH];
static int      s_pathLen;

/* ===================================================================== */
/* PERSISTENT FLASH BLACK-BOX FLIGHT RECORDER (MCXN947 Bank 1)           */
/*                                                                       */
/* Stored in PROGRAM_FLASH1 last sector: 0x001FE000 .. 0x001FFFFF (8 KB) */
/* Firmware lives in PROGRAM_FLASH0 (0x00000000), so Bank 1 is 100% free.*/
/* Layout (each record = 16 bytes = 1 MCXN947 Flash phrase):             */
/*   Phrase 0      : bb_flash_header_t (runId, config snapshot)          */
/*   Phrases 1..511: bb_event_t (append-only, <50 us per event, NO erase */
/*                   mid-run! Survives sudden battery switch-off!)       */
/* ===================================================================== */
#define BB_FLASH_SECTOR_ADDR  0x001FE000u
#define BB_FLASH_SECTOR_SIZE  0x2000u       /* 8 KB */
#define BB_FLASH_PHRASE_SIZE  16u
#define BB_FLASH_MAX_EVENTS   ((BB_FLASH_SECTOR_SIZE / BB_FLASH_PHRASE_SIZE) - 1u) /* 511 */
#define BB_HDR_MAGIC          0x4D415A45u   /* "MAZE" */
#define BB_EVT_MAGIC          0x45564E54u   /* "EVNT" */

/* Event exit bits */
#define BB_EX_LEFT            (1u << 0)
#define BB_EX_STRAIGHT        (1u << 1)
#define BB_EX_RIGHT           (1u << 2)
#define BB_EX_DEAD_END        (1u << 3)

/* Status reason codes */
#define BB_CODE_OK            0u
#define BB_CODE_FINISH        1u
#define BB_CODE_LINE_LOST     2u
#define BB_CODE_JX_TIMEOUT    3u
#define BB_CODE_TURN_TIMEOUT  4u
#define BB_CODE_NO_LINE       5u

typedef struct {
    uint32_t magic;         /* BB_HDR_MAGIC */
    uint32_t runId;         /* monotonically incremented across runs */
    uint8_t  checkpoint;    /* CHECKPOINT value */
    uint8_t  useLeftHand;   /* USE_LEFT_HAND */
    uint8_t  baseSpeed;     /* BASE_SPEED */
    uint8_t  trimL;         /* TRIM_LEFT */
    uint8_t  trimR;         /* TRIM_RIGHT */
    uint8_t  inchMs;        /* INCH_MS */
    uint8_t  turnBMinMs10;  /* TURN_B_MIN_MS / 10 */
    uint8_t  reserved;
} bb_flash_header_t;        /* 16 bytes exact */

typedef struct {
    uint32_t magic;         /* BB_EVT_MAGIC (0xFFFFFFFF when unwritten) */
    uint16_t ms10;          /* s_ms / 10 */
    uint8_t  wideMask;      /* OR mask at junction */
    uint8_t  postMask;      /* mask after INCH_MS */
    uint8_t  exits;         /* BB_EX_* flags */
    char     action;        /* 'L','S','R','B','F','!' */
    int8_t   err10;         /* s_lastErr * 10 (-35..+35) */
    uint8_t  turnMs10;      /* turn duration / 10 ms (0..255 -> up to 2550 ms) */
    uint8_t  leftHits;      /* left edge hits */
    uint8_t  rightHits;     /* right edge hits */
    uint8_t  straightVotes; /* straight votes out of 5 */
    uint8_t  code;          /* BB_CODE_* */
} bb_event_t;               /* 16 bytes exact = 1 MCXN947 Flash phrase */

typedef char bb_hdr_size_check[(sizeof(bb_flash_header_t) == 16u) ? 1 : -1];
typedef char bb_evt_size_check[(sizeof(bb_event_t)        == 16u) ? 1 : -1];

/* Mirror in .noinit SRAM (holds up to 128 events; survives RESET and
 * battery OFF as long as USB stays plugged in). */
#define BB_RAM_MAX_EVENTS 128u
typedef struct {
    uint32_t   magic;
    uint32_t   runId;
    uint32_t   flashOk;
    uint32_t   flashErrFstat;
    char       status[24];
    uint16_t   eventCount;
    uint16_t   pathLen;
    char       path[MAX_PATH];
    bb_event_t events[BB_RAM_MAX_EVENTS];
} maze_blackbox_t;

#if defined(__GNUC__)
__attribute__((section(".noinit")))
#endif
volatile maze_blackbox_t g_blackbox;

#if ENABLE_FLASH_LOG
static uint32_t s_flashNextSlot;  /* next event index in Flash (0..510) */
static bool     s_flashReady;
#endif

/* Low-level MCXN947 FMU0 flash commands (per NXP AN14178).
 * Placed in .ramfunc so execution never stalls even if Bank 0 prefetch runs. */
#if ENABLE_FLASH_LOG
#define FMU_CMD_ERSSCR   0x42u    /* Erase Sector (8 KB) */
#define FMU_CMD_PGMPHR   0x24u    /* Program Phrase (16 bytes = 4 words) */
#define FMU_ERR_MASK     (FMU_FSTAT_FAIL_MASK | FMU_FSTAT_CMDABT_MASK | \
                          FMU_FSTAT_PVIOL_MASK | FMU_FSTAT_ACCERR_MASK | \
                          FMU_FSTAT_CWSABT_MASK)

RAMFUNC static void fmu_clear_cache(void)
{
    SYSCON->LPCAC_CTRL |= SYSCON_LPCAC_CTRL_CLR_LPCAC_MASK;
    __DSB();
    SYSCON->LPCAC_CTRL &= ~SYSCON_LPCAC_CTRL_CLR_LPCAC_MASK;
    __DSB();
    __ISB();
}

RAMFUNC static bool fmu_erase_sector(uint32_t sectorAddr, uint32_t *outFstat)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint32_t guard = 2000000u;
    while (((FMU0->FSTAT & FMU_FSTAT_CCIF_MASK) == 0u) && (--guard > 0u)) { }
    if (guard == 0u) { *outFstat = FMU0->FSTAT; __set_PRIMASK(primask); return false; }

    /* Clear sticky error flags */
    FMU0->FSTAT = FMU_FSTAT_ACCERR_MASK | FMU_FSTAT_PVIOL_MASK | FMU_FSTAT_CMDABT_MASK;

    /* Load ERSSCR command and launch */
    FMU0->FCCOB[0] = FMU_CMD_ERSSCR;
    FMU0->FSTAT    = FMU_FSTAT_CCIF_MASK;

    /* Wait for PEWEN == 1 (phrase write enabled for sector erase) */
    guard = 2000000u;
    while ((((FMU0->FSTAT & FMU_FSTAT_PEWEN_MASK) >> FMU_FSTAT_PEWEN_SHIFT) != 1u) &&
           ((FMU0->FSTAT & FMU_FSTAT_CCIF_MASK) == 0u) && (--guard > 0u)) { }
    if (guard == 0u || (FMU0->FSTAT & FMU_ERR_MASK) != 0u) {
        *outFstat = FMU0->FSTAT;
        __set_PRIMASK(primask);
        return false;
    }

    /* 4 consecutive 32-bit writes to the sector-aligned address */
    volatile uint32_t *dst = (volatile uint32_t *)sectorAddr;
    dst[0] = 0xFFFFFFFFu;
    dst[1] = 0xFFFFFFFFu;
    dst[2] = 0xFFFFFFFFu;
    dst[3] = 0xFFFFFFFFu;
    __DSB();

    /* Wait for PERDY == 1, then clear PERDY to start high-voltage erase */
    guard = 2000000u;
    while (((FMU0->FSTAT & FMU_FSTAT_PERDY_MASK) == 0u) &&
           ((FMU0->FSTAT & FMU_FSTAT_CCIF_MASK) == 0u) && (--guard > 0u)) { }
    FMU0->FSTAT = FMU_FSTAT_PERDY_MASK;

    /* Wait for CCIF == 1 */
    guard = 10000000u;
    while (((FMU0->FSTAT & FMU_FSTAT_CCIF_MASK) == 0u) && (--guard > 0u)) { }

    uint32_t st = FMU0->FSTAT;
    fmu_clear_cache();
    __set_PRIMASK(primask);
    *outFstat = st;
    return (guard > 0u) && ((st & FMU_ERR_MASK) == 0u);
}

RAMFUNC static bool fmu_program_phrase(uint32_t phraseAddr, const uint32_t words[4], uint32_t *outFstat)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint32_t guard = 2000000u;
    while (((FMU0->FSTAT & FMU_FSTAT_CCIF_MASK) == 0u) && (--guard > 0u)) { }
    if (guard == 0u) { *outFstat = FMU0->FSTAT; __set_PRIMASK(primask); return false; }

    FMU0->FSTAT = FMU_FSTAT_ACCERR_MASK | FMU_FSTAT_PVIOL_MASK | FMU_FSTAT_CMDABT_MASK;

    /* Load PGMPHR command and launch */
    FMU0->FCCOB[0] = FMU_CMD_PGMPHR;
    FMU0->FSTAT    = FMU_FSTAT_CCIF_MASK;

    /* Wait for PEWEN == 1 */
    guard = 2000000u;
    while ((((FMU0->FSTAT & FMU_FSTAT_PEWEN_MASK) >> FMU_FSTAT_PEWEN_SHIFT) != 1u) &&
           ((FMU0->FSTAT & FMU_FSTAT_CCIF_MASK) == 0u) && (--guard > 0u)) { }
    if (guard == 0u || (FMU0->FSTAT & FMU_ERR_MASK) != 0u) {
        *outFstat = FMU0->FSTAT;
        __set_PRIMASK(primask);
        return false;
    }

    /* Write the 4 words (16-byte phrase) */
    volatile uint32_t *dst = (volatile uint32_t *)phraseAddr;
    dst[0] = words[0];
    dst[1] = words[1];
    dst[2] = words[2];
    dst[3] = words[3];
    __DSB();

    /* Wait for PERDY == 1, then clear PERDY to start programming */
    guard = 2000000u;
    while (((FMU0->FSTAT & FMU_FSTAT_PERDY_MASK) == 0u) &&
           ((FMU0->FSTAT & FMU_FSTAT_CCIF_MASK) == 0u) && (--guard > 0u)) { }
    FMU0->FSTAT = FMU_FSTAT_PERDY_MASK;

    /* Wait for CCIF == 1 */
    guard = 4000000u;
    while (((FMU0->FSTAT & FMU_FSTAT_CCIF_MASK) == 0u) && (--guard > 0u)) { }

    uint32_t st = FMU0->FSTAT;
    fmu_clear_cache();
    __set_PRIMASK(primask);
    *outFstat = st;
    return (guard > 0u) && ((st & FMU_ERR_MASK) == 0u);
}
#endif /* ENABLE_FLASH_LOG */

static void bb_set_status(const char *s)
{
    uint32_t i = 0;
    while (s[i] != '\0' && i < sizeof(g_blackbox.status) - 1u) {
        g_blackbox.status[i] = s[i];
        ++i;
    }
    g_blackbox.status[i] = '\0';
}

static void bb_sync_path(void)
{
    int n = (s_pathLen < MAX_PATH - 1) ? s_pathLen : (MAX_PATH - 1);
    for (int i = 0; i < n; ++i) g_blackbox.path[i] = s_path[i];
    g_blackbox.path[n] = '\0';
    g_blackbox.pathLen = (uint16_t)n;
}

static void bb_begin_run(void)
{
    uint32_t prevRunId = 0u;
#if ENABLE_FLASH_LOG
    const volatile bb_flash_header_t *fh = (const volatile bb_flash_header_t *)BB_FLASH_SECTOR_ADDR;
    if (fh->magic == BB_HDR_MAGIC && fh->runId < 0xFFFFFF00u) {
        prevRunId = fh->runId;
    }
#endif
    if (g_blackbox.magic == BB_HDR_MAGIC && g_blackbox.runId > prevRunId && g_blackbox.runId < 0xFFFFFF00u) {
        prevRunId = g_blackbox.runId;
    }

    uint32_t newRunId = prevRunId + 1u;
    g_blackbox.magic = BB_HDR_MAGIC;
    g_blackbox.runId = newRunId;
    g_blackbox.eventCount = 0u;
    g_blackbox.pathLen = 0u;
    g_blackbox.path[0] = '\0';
    g_blackbox.flashOk = 0u;
    g_blackbox.flashErrFstat = 0u;
    bb_set_status("running");

#if ENABLE_FLASH_LOG
    s_flashNextSlot = 0u;
    s_flashReady = false;

    uint32_t fstat = 0u;
    if (fmu_erase_sector(BB_FLASH_SECTOR_ADDR, &fstat)) {
        union {
            bb_flash_header_t h;
            uint32_t          w[4];
        } u;
        u.h.magic        = BB_HDR_MAGIC;
        u.h.runId        = newRunId;
        u.h.checkpoint   = (uint8_t)CHECKPOINT;
        u.h.useLeftHand  = (uint8_t)USE_LEFT_HAND;
        u.h.baseSpeed    = (uint8_t)BASE_SPEED;
        u.h.trimL        = (uint8_t)TRIM_LEFT;
        u.h.trimR        = (uint8_t)TRIM_RIGHT;
        u.h.inchMs       = (uint8_t)INCH_MS;
        u.h.turnBMinMs10 = (uint8_t)(TURN_B_MIN_MS / 10u);
        u.h.reserved     = 0u;
        if (fmu_program_phrase(BB_FLASH_SECTOR_ADDR, u.w, &fstat)) {
            s_flashReady = true;
            g_blackbox.flashOk = 1u;
        } else {
            g_blackbox.flashErrFstat = fstat;
        }
    } else {
        g_blackbox.flashErrFstat = fstat;
    }
#endif
}

static int8_t err_to_i8(float err)
{
    int v = (int)(err * 10.0f);
    if (v >  127) v =  127;
    if (v < -127) v = -127;
    return (int8_t)v;
}

static void bb_log_event(uint8_t wideMask, uint8_t postMask, exits_t ex,
                         bool deadEnd, char action, uint16_t turnMs, uint8_t code)
{
    union {
        bb_event_t e;
        uint32_t   w[4];
    } u;
    u.e.magic         = BB_EVT_MAGIC;
    u.e.ms10          = (uint16_t)(s_ms / 10u);
    u.e.wideMask      = wideMask;
    u.e.postMask      = postMask;
    u.e.exits         = (uint8_t)((ex.left     ? BB_EX_LEFT     : 0u) |
                                  (ex.straight ? BB_EX_STRAIGHT : 0u) |
                                  (ex.right    ? BB_EX_RIGHT    : 0u) |
                                  (deadEnd     ? BB_EX_DEAD_END : 0u));
    u.e.action        = action;
    u.e.err10         = err_to_i8(s_lastErr);
    u.e.turnMs10      = (uint8_t)((turnMs / 10u) > 255u ? 255u : (turnMs / 10u));
    u.e.leftHits      = (uint8_t)(s_lastLeftHits  > 255 ? 255 : s_lastLeftHits);
    u.e.rightHits     = (uint8_t)(s_lastRightHits > 255 ? 255 : s_lastRightHits);
    u.e.straightVotes = (uint8_t)(s_lastStraightV > 255 ? 255 : s_lastStraightV);
    u.e.code          = code;

    /* Mirror to SRAM blackbox */
    if (g_blackbox.magic == BB_HDR_MAGIC && g_blackbox.eventCount < BB_RAM_MAX_EVENTS) {
        uint16_t idx = g_blackbox.eventCount++;
        g_blackbox.events[idx] = u.e;
    }

    /* Append immediately as a single 16-byte phrase to Flash Bank 1 (<50 us) */
#if ENABLE_FLASH_LOG
    if (s_flashReady && s_flashNextSlot < BB_FLASH_MAX_EVENTS) {
        uint32_t addr = BB_FLASH_SECTOR_ADDR + (1u + s_flashNextSlot) * BB_FLASH_PHRASE_SIZE;
        uint32_t fstat = 0u;
        if (fmu_program_phrase(addr, u.w, &fstat)) {
            ++s_flashNextSlot;
        } else {
            g_blackbox.flashErrFstat = fstat;
            s_flashReady = false;
        }
    }
#endif
}

/* ----------------------------- hardware ------------------------------ */

static void tick(void)
{
    SDK_DelayAtLeastUs(LOOP_MS * 1000U, SystemCoreClock);
    s_ms += LOOP_MS;
}

static void wait_ms(uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += LOOP_MS) tick();
}

static uint8_t reverse8(uint8_t b)
{
    b = (uint8_t)((b & 0xF0u) >> 4 | (b & 0x0Fu) << 4);
    b = (uint8_t)((b & 0xCCu) >> 2 | (b & 0x33u) << 2);
    b = (uint8_t)((b & 0xAAu) >> 1 | (b & 0x55u) << 1);
    return b;
}

/* 1 = tape, bit 0 = leftmost. 2-of-3 majority vote rejects LM339 noise spikes. */
static uint8_t read_mask(void)
{
    uint8_t a = maze_hw_sensors();
    SDK_DelayAtLeastUs(40U, SystemCoreClock);
    uint8_t b = maze_hw_sensors();
    SDK_DelayAtLeastUs(40U, SystemCoreClock);
    uint8_t c = maze_hw_sensors();
    uint8_t m = (uint8_t)((a & b) | (a & c) | (b & c));
#if !LINE_ACTIVE_HIGH
    m = (uint8_t)~m;
#endif
#if REVERSE_SENSOR_ORDER
    m = reverse8(m);
#else
    (void)reverse8;
#endif
    return m;
}

static int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

static int s_cmdL, s_cmdR;      /* last commanded speeds (before trim) */

static void drive(int left, int right)
{
    s_cmdL = left;
    s_cmdR = right;
    int rawL = left;
    int rawR = right;
#if INVERT_LEFT
    int hwL = -left;
#else
    int hwL = left;
#endif
#if INVERT_RIGHT
    int hwR = -right;
#else
    int hwR = right;
#endif
    /* HbridgeSpeed() uses Slow Decay (DIR=1, ~2x stronger) when hw < 0
     * and Fast Decay (DIR=0) when hw >= 0. Apply TRIM_LEFT (52%) for
     * Slow Decay and TRIM_RIGHT (100%) for Fast Decay on BOTH motors. */
    hwL = (hwL < 0) ? (hwL * TRIM_LEFT / 100) : (hwL * TRIM_RIGHT / 100);
    hwR = (hwR < 0) ? (hwR * TRIM_LEFT / 100) : (hwR * TRIM_RIGHT / 100);

    if (rawL >=  35 && hwL < 0 && hwL > -MIN_MOVING_PWM)   hwL = -MIN_MOVING_PWM;
    if (rawL >=  35 && hwL > 0 && hwL <  MIN_MOVING_PWM)   hwL =  MIN_MOVING_PWM;
    if (rawL <= -25 && hwL < 0 && hwL > -MIN_REV_TURN_PWM) hwL = -MIN_REV_TURN_PWM;
    if (rawL <= -25 && hwL > 0 && hwL <  MIN_REV_TURN_PWM) hwL =  MIN_REV_TURN_PWM;
    if (rawR >=  35 && hwR < 0 && hwR > -MIN_MOVING_PWM)   hwR = -MIN_MOVING_PWM;
    if (rawR >=  35 && hwR > 0 && hwR <  MIN_MOVING_PWM)   hwR =  MIN_MOVING_PWM;
    if (rawR <= -25 && hwR < 0 && hwR > -MIN_REV_TURN_PWM) hwR = -MIN_REV_TURN_PWM;
    if (rawR <= -25 && hwR > 0 && hwR <  MIN_REV_TURN_PWM) hwR =  MIN_REV_TURN_PWM;

    hwL = clampi(hwL, -MAX_SPEED, MAX_SPEED);
    hwR = clampi(hwR, -MAX_SPEED, MAX_SPEED);
#if SWAP_MOTORS
    maze_hw_motors((int16_t)hwL, (int16_t)hwR);
#else
    maze_hw_motors((int16_t)hwR, (int16_t)hwL);  /* speed1 = right */
#endif
}

static void brake(void)
{
    s_cmdL = s_cmdR = 0;
    maze_hw_brake();
}

/* Like drive(), but each wheel may change by at most SLEW_PER_TICK per
 * loop, so corrections ramp in instead of jumping. */
MAYBE_UNUSED static void drive_smooth(int left, int right)
{
    int l = clampi(left,  s_cmdL - SLEW_PER_TICK, s_cmdL + SLEW_PER_TICK);
    int r = clampi(right, s_cmdR - SLEW_PER_TICK, s_cmdR + SLEW_PER_TICK);
    drive(l, r);
}

static void coast(void)
{
    s_cmdL = s_cmdR = 0;
    maze_hw_motors(0, 0);
}

/* Short hard brake to kill the wheels' momentum, then release the bridge.
 * Use this wherever the robot stays stopped for a while. */
static void brake_stop(void)
{
    brake();
    wait_ms(45);
    coast();
}

/* ----------------------------- sensing ------------------------------- */

static int popcount8(uint8_t m)
{
    int n = 0;
    while (m) { n += (int)(m & 1u); m >>= 1; }
    return n;
}

/* Weighted mean of active sensors: -3.5 .. +3.5, negative = line on the left. */
static bool line_position(uint8_t m, float *pos)
{
    int n = 0;
    float sum = 0.0f;
    for (int i = 0; i < 8; ++i) {
        if (m & (1u << i)) { sum += (float)i - 3.5f; ++n; }
    }
    if (n == 0) return false;
    *pos = sum / (float)n;
    return true;
}

/* An outer sensor and the centre see tape together -> junction candidate.
 * A centred line is 2 bits wide; a bar reaching an edge is at least 4. */
static bool is_wide(uint8_t m)
{
    if (popcount8(m) < JUNCTION_MIN_BITS || (m & M_CENTER) == 0) return false;
    return ((m & 0x01u) != 0) || ((m & 0x80u) != 0);
}

static bool is_clean_line(uint8_t m)
{
    return m != 0 && (m & M_EDGES) == 0;
}

static bool is_single_line_ahead(uint8_t m)
{
    int n = popcount8(m);
    return (m & 0x7Eu) != 0 && n >= 1 && n <= 4 &&
           !((m & M_LEFT_EDGE) && (m & M_RIGHT_EDGE));
}

/* ---------------------------- decisions ------------------------------ */

static char choose(exits_t e)
{
#if USE_LEFT_HAND
    if (e.left)     return 'L';
    if (e.straight) return 'S';
    if (e.right)    return 'R';
#else
    if (e.right)    return 'R';
    if (e.straight) return 'S';
    if (e.left)     return 'L';
#endif
    return 'B';
}

/* Route simplification by angles: L=270, S=0, R=90, B=180.
 * Any "x B y" is replaced by the single turn with the same total angle,
 * e.g. L B L -> S, L B S -> R, S B L -> R (works for both hand rules). */
static int turn_angle(char c)
{
    switch (c) {
    case 'R': return 90;
    case 'B': return 180;
    case 'L': return 270;
    default:  return 0;
    }
}

static char angle_turn(int a)
{
    switch (a % 360) {
    case 90:  return 'R';
    case 180: return 'B';
    case 270: return 'L';
    default:  return 'S';
    }
}

static void path_push(char c, bool simplify)
{
    if (s_pathLen < MAX_PATH) s_path[s_pathLen++] = c;
    while (simplify && s_pathLen >= 3 && s_path[s_pathLen - 2] == 'B') {
        int a = turn_angle(s_path[s_pathLen - 3]) + 180 + turn_angle(s_path[s_pathLen - 1]);
        s_pathLen -= 3;
        s_path[s_pathLen++] = angle_turn(a);
    }
}

static void print_path(const char *label)
{
    (void)label;
    LOG("%s (%d): ", label, s_pathLen);
    for (int i = 0; i < s_pathLen; ++i) LOG("%c", s_path[i]);
    LOG("\r\n");
}

/* ----------------------------- motion -------------------------------- */

/* Follow the line until a junction or a dead end.
 * The junction we just left must clear first (re-arm), so one junction
 * is never counted twice. Baseline motion logic preserved identically. */
static seg_result_t follow_segment(int base, bool startArmed)
{
    int wideCount = 0;
    int cleanCount = 0;
    bool armed = startArmed;
    uint32_t lostSince = 0;
    bool lost = false;
    uint32_t lastEdgeMs = 0;
    int recentLeftHits = 0;
    int recentRightHits = 0;
    uint8_t recentEdgeMask = 0;
    uint32_t segStartMs = s_ms;
    float fpos = s_lastErr;     /* filtered line position */
    s_wideMask = 0;
    s_leftHits = 0;
    s_rightHits = 0;

    for (;;) {
        uint8_t m = read_mask();
        float pos;

        if (!line_position(m, &pos)) {
            /* 90° corner / T-junction safety net: never mistake a fast turn for a dead end. */
            if (armed && (s_ms - lastEdgeMs <= 90u) &&
                popcount8(recentEdgeMask) >= 4 &&
                (recentEdgeMask & M_CENTER) &&
                ((recentEdgeMask & 0x01u) || (recentEdgeMask & 0x80u)) &&
                (recentLeftHits >= 3 || recentRightHits >= 3)) {
                s_wideMask |= recentEdgeMask;
                s_leftHits = recentLeftHits;
                s_rightHits = recentRightHits;
                return SEG_JUNCTION;
            }
            if (!lost) { lost = true; lostSince = s_ms; }
            if (s_lastErr > -1.6f && s_lastErr < 1.6f) {
                /* Line ended under the centre: creep a bit, then call dead end. */
                drive(SLOW_SPEED, SLOW_SPEED);
                if (s_ms - lostSince >= LOST_CONFIRM_MS) {
                    /* Advance rear axle closer to tip so 180° spin keeps the
                     * 14 cm sensor bar inside a short dead end before the junction. */
                    for (uint32_t t = 0; t < DEAD_END_ADVANCE_MS; t += LOOP_MS) {
                        if (read_mask() != 0u) break;
                        drive(SLOW_SPEED, SLOW_SPEED);
                        tick();
                    }
                    brake_stop();
                    return SEG_DEAD_END;
                }
            } else {
                /* Line escaped sideways: counter-rotate back toward it, else treat as dead end. */
                if (s_lastErr < 0) drive(-TURN_REV_SPEED, TURN_FWD_SPEED);
                else               drive(TURN_FWD_SPEED, -TURN_REV_SPEED);
                if (s_ms - lostSince >= RECOVER_TIMEOUT_MS) {
                    brake_stop();
                    return SEG_DEAD_END;
                }
            }
            tick();
            continue;
        }
        lost = false;

        if (!armed) {
            cleanCount = is_clean_line(m) ? (cleanCount + 1) : 0;
            if (cleanCount >= REARM_SAMPLES) armed = true;
        } else {
            if (s_ms - lastEdgeMs > 90u) {
                recentLeftHits = 0;
                recentRightHits = 0;
                recentEdgeMask = 0;
            }
            if ((m & M_LEFT_EDGE) == M_LEFT_EDGE || (m & M_RIGHT_EDGE) == M_RIGHT_EDGE) {
                lastEdgeMs = s_ms;
                recentEdgeMask |= m;
                if ((m & M_LEFT_EDGE) == M_LEFT_EDGE)   ++recentLeftHits;
                if ((m & M_RIGHT_EDGE) == M_RIGHT_EDGE) ++recentRightHits;
            }
            if (is_wide(m)) {
                s_wideMask |= m;
                if ((m & M_LEFT_EDGE) == M_LEFT_EDGE)   ++s_leftHits;
                if ((m & M_RIGHT_EDGE) == M_RIGHT_EDGE) ++s_rightHits;
                ++wideCount;
            } else {
                wideCount = 0;
                s_wideMask = 0;
                s_leftHits = 0;
                s_rightHits = 0;
            }
            if (wideCount >= JUNCTION_SAMPLES) {
                s_wideMask |= recentEdgeMask;
                if (recentLeftHits  > s_leftHits)  s_leftHits  = recentLeftHits;
                if (recentRightHits > s_rightHits) s_rightHits = recentRightHits;
                return SEG_JUNCTION;
            }
        }

#if SMOOTH_FOLLOW
        float prev = fpos;
        fpos += POS_FILTER * (pos - fpos);
        s_lastErr = pos;
        float d = fpos - prev;
        int c = (int)(KP * fpos + KD * d);
        int l = clampi(base + c, MIN_INNER_SPEED, MAX_SPEED);
        int r = clampi(base - c, MIN_INNER_SPEED, MAX_SPEED);
        drive_smooth(l, r);
#else
        (void)fpos;
        int effBase = (s_ms - segStartMs < 60u && base > SLOW_SPEED) ? SLOW_SPEED : base;
        float absPos = (pos < 0.0f) ? -pos : pos;
        if (absPos > 1.0f) {
            effBase -= (int)(3.5f * (absPos - 1.0f));
            if (effBase < CORNER_MIN_SPEED) effBase = CORNER_MIN_SPEED;
        }
        float d = pos - s_lastErr;
        s_lastErr = pos;
        int c = (int)(KP * pos + KD * d);
        drive(effBase + c, effBase - c);
#endif
        tick();
    }
}

/* Called right after a junction is confirmed. Crawl across the bar while
 * counting L/R side hits, inch forward so the axle is on the junction, then
 * look ahead for a straight exit. A band that never ends is the finish. */
static jx_result_t cross_junction(exits_t *ex)
{
    int leftHits = s_leftHits;
    int rightHits = s_rightHits;
    uint8_t wMask = s_wideMask;
    s_leftHits = 0;
    s_rightHits = 0;
    s_wideMask = 0;
    s_postInchMask = 0;
    ex->left = false;
    ex->right = false;
    ex->straight = false;

    uint32_t start = s_ms;
    uint32_t wideSince = s_ms;
    bool wide = false;
    int clearCount = 0;

    for (;;) {
        uint8_t m = read_mask();
        if ((m & M_LEFT_EDGE) == M_LEFT_EDGE)   { ++leftHits;  wMask |= m; }
        if ((m & M_RIGHT_EDGE) == M_RIGHT_EDGE) { ++rightHits; wMask |= m; }

        if (popcount8(m) >= FINISH_MIN_BITS) {
            if (!wide) { wide = true; wideSince = s_ms; }
            if (s_ms - wideSince >= FINISH_MS) {
                brake_stop();
                s_wideMask = wMask;
                s_postInchMask = m;
                s_lastLeftHits = leftHits;
                s_lastRightHits = rightHits;
                s_lastStraightV = 0;
                return JX_FINISH;
            }
        } else {
            wide = false;
        }

        clearCount = (m & M_EDGES) ? 0 : (clearCount + 1);
        if (clearCount >= 3) break;

        if (s_ms - start >= 140u && popcount8(m) < FINISH_MIN_BITS) break;
        if (s_ms - start >= BAR_TIMEOUT_MS) {
            brake_stop();
            s_wideMask = wMask;
            s_postInchMask = m;
            s_lastLeftHits = leftHits;
            s_lastRightHits = rightHits;
            s_lastStraightV = 0;
            return JX_ERROR;
        }
        drive(SLOW_SPEED, SLOW_SPEED);
        tick();
    }

    /* Inch forward so the axle sits on the junction. During the first half
     * keep collecting side exits; during the second half gently centre if a
     * single straight line is visible ahead. */
    for (uint32_t t = 0; t < INCH_MS; t += LOOP_MS) {
        uint8_t m = read_mask();
        if (popcount8(m) >= FINISH_MIN_BITS) {
            if (!wide) { wide = true; wideSince = s_ms; }
            if (s_ms - wideSince >= FINISH_MS) {
                brake_stop();
                s_wideMask = wMask;
                s_postInchMask = m;
                s_lastLeftHits = leftHits;
                s_lastRightHits = rightHits;
                s_lastStraightV = 0;
                return JX_FINISH;
            }
        } else {
            wide = false;
        }
        if (t < INCH_MS / 2) {
            if ((m & M_LEFT_EDGE) == M_LEFT_EDGE)   { ++leftHits;  wMask |= m; }
            if ((m & M_RIGHT_EDGE) == M_RIGHT_EDGE) { ++rightHits; wMask |= m; }
            drive(SLOW_SPEED, SLOW_SPEED);
        } else if (is_single_line_ahead(m)) {
            float p = 0.0f;
            line_position(m, &p);
            int c = clampi((int)(3.5f * p), -6, 6);
            drive(SLOW_SPEED + c, SLOW_SPEED - c);
        } else {
            drive(SLOW_SPEED, SLOW_SPEED);
        }
        tick();
    }
    brake_stop();
    wait_ms(15);

    /* Vote over 5 readings for straight and finish. */
    int straightVotes = 0, finishVotes = 0;
    uint8_t lastMask = 0;
    for (int i = 0; i < 5; ++i) {
        uint8_t m = read_mask();
        lastMask = m;
        if (popcount8(m) >= FINISH_MIN_BITS) ++finishVotes;
        if (is_single_line_ahead(m))         ++straightVotes;
        tick();
    }

    ex->left  = (leftHits  >= EDGE_CONFIRM_HITS);
    ex->right = (rightHits >= EDGE_CONFIRM_HITS);
    s_wideMask = wMask;
    s_postInchMask = lastMask;
    s_lastLeftHits = leftHits;
    s_lastRightHits = rightHits;
    s_lastStraightV = straightVotes;

    if (finishVotes >= 3) {
        return JX_FINISH;
    }
    ex->straight = (straightVotes >= 3);
    return JX_EXITS;
}

/* Two-phase sensor-guided smart turn (baseline logic preserved + turnMs measurement). */
static bool turn(char dir)
{
    s_lastTurnMs = 0u;
    if (dir == 'S') {
        float pos;
        s_lastErr = line_position(read_mask(), &pos) ? pos : 0.0f;
        return true;
    }

    bool spinRight = (dir == 'R') || (dir == 'B' && s_lastErr > 0.4f);
    uint8_t stopMask;
    if (dir == 'B') stopMask = spinRight ? 0x70u : 0x0Eu; /* 180° spin has more inertia: stop 1 sensor earlier */
    else            stopMask = spinRight ? 0x38u : 0x1Cu; /* 90° spin: 1 sensor early on approach side + M_CENTER */
    uint32_t minMs = (dir == 'B') ? TURN_B_MIN_MS : TURN_MIN_MS;
    uint32_t maxPhase1Ms = (dir == 'B') ? 520u : 360u;
    uint32_t start = s_ms;
    uint32_t phase2Start = 0;
    bool leftOldLine = false;
    int whiteCount = 0;

    for (;;) {
        uint32_t elapsed = s_ms - start;
        if (elapsed >= TURN_TIMEOUT_MS) {
            brake_stop();
            s_lastTurnMs = (uint16_t)elapsed;
            return false;
        }

        if (!leftOldLine) {
            if (elapsed >= minMs) {
                uint8_t m = read_mask();
                whiteCount = ((m & M_CENTER_WIDE) == 0) ? (whiteCount + 1) : 0;
                if (whiteCount >= 2 || elapsed >= maxPhase1Ms) {
                    leftOldLine = true;
                    phase2Start = s_ms;
                }
            }
        } else {
            uint8_t m = read_mask();
            if (m & stopMask) break;
            if ((s_ms - phase2Start >= 260u) && (m & M_CENTER_WIDE) != 0) break;
        }

        int boost = (elapsed >= 1450u) ? 16 : ((elapsed >= 950u) ? 8 : 0);
        int l, r;
        if (dir == 'B') {
            int mag = TURN_SPEED + boost;
            l = spinRight ?  mag : -mag;
            r = spinRight ? -mag :  mag;
        } else if (dir == 'R') {
            l = +(TURN_FWD_SPEED + boost);
            r = -(TURN_REV_SPEED + boost);
        } else {
            l = -(TURN_REV_SPEED + boost);
            r = +(TURN_FWD_SPEED + boost);
        }
        drive(l, r);
        tick();
    }
    s_lastTurnMs = (uint16_t)(s_ms - start);
    brake_stop();
    wait_ms(20);
    float pos;
    s_lastErr = line_position(read_mask(), &pos) ? pos : 0.0f;
    return true;
}

static void stop_forever(const char *why)
{
    brake_stop();
    bb_set_status(why);
    bb_sync_path();
    LOG("STOP: %s\r\n", why);
    for (;;) wait_ms(1000);
}

/* Start: find the line by itself, turn onto it, centre on it.
 * If placed directly on a wide start bar (>= 5 dark bits), creeps gently
 * forward onto the line instead of spinning in circles. */
static bool find_line(void)
{
    LOG("Searching for the line...\r\n");
    uint32_t start = s_ms;
    uint32_t phaseStart = s_ms;
    bool spinning = true;
    int centred = 0;

    while (s_ms - start < SEARCH_TIMEOUT_MS) {
        uint8_t m = read_mask();
        int bits = popcount8(m);
        float pos;
        bool line = line_position(m, &pos) && bits <= 4;

        if (bits >= 5) {
            centred = 0;                           /* wide start bar: step forward */
            drive(SLOW_SPEED, SLOW_SPEED);
            phaseStart = s_ms;
            spinning = true;
        } else if (line && (m & M_CENTER) && pos > -1.0f && pos < 1.0f) {
            if (centred == 0) brake_stop();        /* on the line, centred */
            else coast();
            if (++centred >= 40 / LOOP_MS) {
                LOG("Line found.\r\n");
                s_lastErr = 0.0f;
                return true;
            }
        } else if (line) {
            centred = 0;                           /* seen, turn toward it */
            if (pos < 0) drive(-SEARCH_SPEED, SEARCH_SPEED);
            else         drive(SEARCH_SPEED, -SEARCH_SPEED);
            phaseStart = s_ms;
            spinning = true;
        } else {
            centred = 0;                           /* nothing: search pattern */
            if (spinning) {
                drive(-SEARCH_SPEED, SEARCH_SPEED);
                if (s_ms - phaseStart >= SEARCH_SPIN_MS) { spinning = false; phaseStart = s_ms; }
            } else {
                drive(SLOW_SPEED, SLOW_SPEED);
                if (s_ms - phaseStart >= SEARCH_FWD_MS) { spinning = true; phaseStart = s_ms; }
            }
        }
        tick();
    }
    brake_stop();
    return false;
}

static void wait_for_start(void)
{
    LOG("Starting in %d ms. Hands clear.\r\n", START_DELAY_MS);
    wait_ms(START_DELAY_MS);
    if (!find_line()) {
        s_lastLeftHits = s_lastRightHits = s_lastStraightV = 0;
        bb_log_event(0, 0, (exits_t){false, false, false}, false, '!', 0u, BB_CODE_NO_LINE);
        stop_forever("no line found");
    }
}

/* Replay: wait until the robot has been put back down on a line
 * (lifted or on the finish band the sensors read all-black), then start. */
static void wait_for_put_back(void)
{
    LOG("Put the robot back near the start line.\r\n");
    int ok = 0;
    while (ok < 1000 / LOOP_MS) {
        uint8_t m = read_mask();
        ok = (m != 0 && popcount8(m) <= 4) ? (ok + 1) : 0;
        tick();
    }
    wait_for_start();
}

/* ------------------------------ modes -------------------------------- */

static void print_mask(uint8_t m)
{
    (void)m;
    for (int i = 0; i < 8; ++i) LOG("%c", (m & (1u << i)) ? '1' : '0');
}

/* Desk test (like Lab 10 Appendix A in USB mode): motors stay off. */
MAYBE_UNUSED static void mode_sensor_test(void)
{
    brake_stop();
    LOG("\r\nDecision preview (%s hand):\r\n", USE_LEFT_HAND ? "left" : "right");
    static const exits_t tests[] = {
        {1, 0, 1}, {1, 1, 1}, {0, 1, 1}, {1, 1, 0},
        {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, {0, 0, 0}
    };
    for (unsigned i = 0; i < sizeof tests / sizeof tests[0]; ++i)
        LOG("L/S/R=%d/%d/%d -> %c\r\n", tests[i].left, tests[i].straight,
            tests[i].right, choose(tests[i]));

    LOG("Simplify check: LBL->");
    s_pathLen = 0; path_push('L', true); path_push('B', true); path_push('L', true);
    print_path("");
    s_pathLen = 0;

    int wide = 0;
    for (;;) {
        uint8_t m = read_mask();
        float pos = 0.0f;
        bool found = line_position(m, &pos);
        wide = is_wide(m) ? (wide + 1) : 0;
        LOG("mask=");
        print_mask(m);
        int p100 = (int)(pos * 100.0f);
        int a100 = p100 < 0 ? -p100 : p100;
        (void)found;
        (void)a100;
        LOG(" found=%d pos=%c%d.%02d%s\r\n", found, p100 < 0 ? '-' : '+',
            a100 / 100, a100 % 100,
            wide >= JUNCTION_SAMPLES ? " JUNCTION" : "");
        wait_ms(100);
    }
}

/* CHECKPOINT 1: line follower (Lab 10 TODO 1-4). */
MAYBE_UNUSED static void checkpoint1_line_follower(void)
{
    bb_begin_run();
    wait_for_start();
    for (;;) {
        seg_result_t r = follow_segment(BASE_SPEED, false);
        if (r != SEG_JUNCTION) stop_forever("line lost");

        exits_t ex;
        jx_result_t j = cross_junction(&ex);
        if (j == JX_FINISH) stop_forever("finish");
        if (j == JX_ERROR)  stop_forever("junction timeout");

        if (ex.straight) continue;                       /* crossing: keep going */
        if (!ex.left && !ex.right) stop_forever("line ended");
        /* Corner: the only side exit. T: pick a side with the hand rule. */
        if (!turn(choose(ex))) stop_forever("turn timeout");
    }
}

/* Explore with the hand rule until the finish. Every decision + turn duration
 * is persisted immediately to Flash Bank 1 (0x001FE000). */
static bool run_explore(bool simplify)
{
    s_pathLen = 0;
    bool prevWasDeadEnd = false;
    for (;;) {
        seg_result_t r = follow_segment(BASE_SPEED, prevWasDeadEnd);
        if (r == SEG_ERROR) {
            s_lastLeftHits = s_lastRightHits = s_lastStraightV = 0;
            bb_log_event(0, 0, (exits_t){false, false, false}, false, '!', 0u, BB_CODE_LINE_LOST);
            bb_set_status("line lost");
            LOG("line lost\r\n");
            return false;
        }

        exits_t ex = {false, false, false};
        uint8_t evWide = s_wideMask;
        uint8_t evPost = 0u;
        bool isDead = (r == SEG_DEAD_END);
        char c;

        if (isDead) {
            c = 'B';
            s_lastLeftHits = s_lastRightHits = s_lastStraightV = 0;
            LOG("dead end -> B\r\n");
        } else {
            jx_result_t j = cross_junction(&ex);
            evWide = s_wideMask;
            evPost = s_postInchMask;
            if (j == JX_FINISH) {
                brake_stop();
                bb_log_event(evWide, evPost, ex, false, 'F', 0u, BB_CODE_FINISH);
                bb_sync_path();
                return true;
            }
            if (j == JX_ERROR) {
                bb_log_event(evWide, evPost, ex, false, '!', 0u, BB_CODE_JX_TIMEOUT);
                bb_set_status("junction timeout");
                LOG("junction timeout\r\n");
                return false;
            }
            c = choose(ex);
            LOG("L/S/R=%d/%d/%d -> %c\r\n", ex.left, ex.straight, ex.right, c);
        }

        path_push(c, simplify);
        bb_sync_path();

        bool turnOk = turn(c);
        /* Persist event to Flash AFTER turn(c) while robot is stopped,
         * so we also capture the exact turn duration (turnMs)! */
        bb_log_event(evWide, evPost, ex, isDead, turnOk ? c : '!', s_lastTurnMs,
                     turnOk ? BB_CODE_OK : BB_CODE_TURN_TIMEOUT);
        if (!turnOk) {
            bb_set_status("turn timeout");
            LOG("turn timeout\r\n");
            return false;
        }
        prevWasDeadEnd = isDead;
    }
}

static bool run_replay(void)
{
    int i = 0;
    for (;;) {
        seg_result_t r = follow_segment(REPLAY_SPEED, false);
        if (r != SEG_JUNCTION) { LOG("replay: unexpected dead end/loss\r\n"); return false; }

        exits_t ex;
        jx_result_t j = cross_junction(&ex);
        if (j == JX_FINISH) { brake_stop(); return i == s_pathLen; }
        if (j == JX_ERROR)  return false;
        if (i >= s_pathLen) { LOG("replay: route ran out\r\n"); return false; }

        char c = s_path[i++];
        bool possible = (c == 'L' && ex.left) || (c == 'R' && ex.right) ||
                        (c == 'S' && ex.straight);
        if (!possible)   /* sensor glitch at speed: trust the stored route */
            LOG("replay WARNING: %c not confirmed at step %d, doing it anyway\r\n", c, i);
        if (!turn(c)) return false;
    }
}

/* CHECKPOINT 2: maze solver without minimization (Lab 10 TODO 6). */
MAYBE_UNUSED static void checkpoint2_maze_solver(void)
{
    bb_begin_run();
    wait_for_start();
    if (!run_explore(false)) stop_forever("explore failed");
    print_path("Finish. Full route");
    stop_forever("finish");
}

/* CHECKPOINT 3: maze solver with minimization + replay (Lab 10 TODO 7). */
MAYBE_UNUSED static void checkpoint3_maze_minimized(void)
{
    bb_begin_run();
    wait_for_start();
    if (!run_explore(true)) stop_forever("explore failed");
    print_path("Finish. Short route");

    /* Lift the robot, put it back on the start. Being on the finish band
     * does not count as "centred clean line", so this waits for you. */
    for (;;) {
        wait_ms(3000);
        wait_for_put_back();
        bool ok = run_replay();
        (void)ok;
        brake_stop();
        LOG(ok ? "Replay reached the finish.\r\n" : "Replay failed.\r\n");
    }
}

/* CHECKPOINT 4: motor test. Lift the robot so the wheels spin freely. */
#define MOTOR_TEST_SPEED 25
MAYBE_UNUSED static void checkpoint4_motor_test(void)
{
    static const struct { int l, r; const char *what; } steps[] = {
        {  MOTOR_TEST_SPEED, 0,                 "LEFT wheel only, FORWARD"  },
        {  0,                MOTOR_TEST_SPEED,  "RIGHT wheel only, FORWARD" },
        {  MOTOR_TEST_SPEED, MOTOR_TEST_SPEED,  "BOTH forward"              },
        { -MOTOR_TEST_SPEED, -MOTOR_TEST_SPEED, "BOTH backward"             },
        { -MOTOR_TEST_SPEED, MOTOR_TEST_SPEED,  "spin LEFT (left back, right forward)"  },
        {  MOTOR_TEST_SPEED, -MOTOR_TEST_SPEED, "spin RIGHT (left forward, right back)" },
    };
    LOG("\r\nMotor test - wheels in the air!\r\n");
    wait_ms(2000);
    for (;;) {
        for (unsigned i = 0; i < sizeof steps / sizeof steps[0]; ++i) {
            LOG("%u: %s\r\n", i + 1, steps[i].what);
            drive(steps[i].l, steps[i].r);
            wait_ms(2000);
            brake_stop();
            wait_ms(1000);
        }
        LOG("--- repeat ---\r\n");
    }
}

/* CHECKPOINT 5: drive straight, no sensors. */
#define STRAIGHT_TEST_SPEED   BASE_SPEED
#define STRAIGHT_TEST_MS      4000
MAYBE_UNUSED static void checkpoint5_straight_test(void)
{
    LOG("Straight test in %d ms. Hands clear.\r\n", START_DELAY_MS);
    wait_ms(START_DELAY_MS);
    LOG("Driving straight at %d (trim L=%d%% R=%d%%)\r\n",
        STRAIGHT_TEST_SPEED, TRIM_LEFT, TRIM_RIGHT);
    for (uint32_t t = 0; t < STRAIGHT_TEST_MS; t += LOOP_MS) {
        drive(STRAIGHT_TEST_SPEED, STRAIGHT_TEST_SPEED);
        tick();
    }
    stop_forever("straight test done");
}

MAYBE_UNUSED static const char *bb_code_str(uint8_t code)
{
    switch (code) {
    case BB_CODE_OK:           return "OK";
    case BB_CODE_FINISH:       return "FINISH";
    case BB_CODE_LINE_LOST:    return "LINE_LOST";
    case BB_CODE_JX_TIMEOUT:   return "JX_TIMEOUT";
    case BB_CODE_TURN_TIMEOUT: return "TURN_TIMEOUT";
    case BB_CODE_NO_LINE:      return "NO_LINE";
    default:                   return "?";
    }
}

static void dump_event_line(unsigned idx, const bb_event_t *ev)
{
    int e10 = (int)ev->err10;
    int ae10 = (e10 < 0) ? -e10 : e10;
    (void)idx;
    (void)ae10;
    LOG("#%02u t=%5ums wide=", idx, (unsigned)ev->ms10 * 10u);
    print_mask(ev->wideMask);
    LOG(" post=");
    print_mask(ev->postMask);
    LOG(" L/S/R/D=%d/%d/%d/%d hits=%u/%u sv=%u err=%c%d.%d -> %c (turn=%ums %s)\r\n",
        (ev->exits & BB_EX_LEFT)     ? 1 : 0,
        (ev->exits & BB_EX_STRAIGHT) ? 1 : 0,
        (ev->exits & BB_EX_RIGHT)    ? 1 : 0,
        (ev->exits & BB_EX_DEAD_END) ? 1 : 0,
        (unsigned)ev->leftHits,
        (unsigned)ev->rightHits,
        (unsigned)ev->straightVotes,
        (e10 < 0) ? '-' : '+', ae10 / 10, ae10 % 10,
        ev->action,
        (unsigned)ev->turnMs10 * 10u,
        bb_code_str(ev->code));
}

/* CHECKPOINT 6: dump the Black-Box log over USB.
 * With ENABLE_FLASH_LOG == 0, dumps the .noinit SRAM Black-Box (g_blackbox).
 * To keep SRAM after a floor run: plug USB-C in FIRST, THEN switch SW1 OFF! */
MAYBE_UNUSED static void checkpoint6_dump_blackbox(void)
{
    brake_stop();
    for (;;) {
#if ENABLE_FLASH_LOG
        LOG("\r\n================ FLASH BLACKBOX (0x%08X) ================\r\n",
            (unsigned)BB_FLASH_SECTOR_ADDR);
        const volatile bb_flash_header_t *fh =
            (const volatile bb_flash_header_t *)BB_FLASH_SECTOR_ADDR;
        if (fh->magic != BB_HDR_MAGIC) {
            LOG("No valid run found in Flash (magic=0x%08X).\r\n", (unsigned)fh->magic);
            LOG("Check that Launch Config uses 'Erase by sector' (not Mass erase).\r\n");
        } else {
            LOG("run=%lu CP=%u hand=%s base=%u trim=%u/%u inch=%ums turnB=%ums\r\n",
                (unsigned long)fh->runId,
                (unsigned)fh->checkpoint,
                fh->useLeftHand ? "L" : "R",
                (unsigned)fh->baseSpeed,
                (unsigned)fh->trimL,
                (unsigned)fh->trimR,
                (unsigned)fh->inchMs,
                (unsigned)fh->turnBMinMs10 * 10u);

            char pathBuf[MAX_PATH];
            int pathLen = 0;
            unsigned count = 0;
            for (unsigned i = 0; i < BB_FLASH_MAX_EVENTS; ++i) {
                const volatile bb_event_t *fe =
                    (const volatile bb_event_t *)(BB_FLASH_SECTOR_ADDR + (1u + i) * BB_FLASH_PHRASE_SIZE);
                if (fe->magic != BB_EVT_MAGIC) break;
                bb_event_t ev = *fe;
                dump_event_line(i, &ev);
                if ((ev.action == 'L' || ev.action == 'S' || ev.action == 'R' || ev.action == 'B') &&
                    pathLen < MAX_PATH - 1) {
                    pathBuf[pathLen++] = ev.action;
                }
                ++count;
            }
            pathBuf[pathLen] = '\0';
            (void)pathBuf;
            LOG("Total events=%u | Path(%d): %s\r\n", count, pathLen, pathBuf);
        }
#endif

        LOG("\r\n================ SRAM .noinit BLACKBOX ================\r\n");
        if (g_blackbox.magic != BB_HDR_MAGIC) {
            LOG("No valid run found in .noinit SRAM. Plug USB in BEFORE switching SW1 OFF!\r\n");
        } else {
            char st[sizeof(g_blackbox.status)];
            for (unsigned i = 0; i < sizeof(st) - 1u; ++i) st[i] = g_blackbox.status[i];
            st[sizeof(st) - 1u] = '\0';
            LOG("run=%lu status=%s events=%u flashOk=%lu fstat=0x%08X\r\n",
                (unsigned long)g_blackbox.runId,
                st,
                (unsigned)g_blackbox.eventCount,
                (unsigned long)g_blackbox.flashOk,
                (unsigned)g_blackbox.flashErrFstat);

            char pathBuf[MAX_PATH];
            int pathLen = 0;
            unsigned count = 0;
            for (unsigned i = 0; i < g_blackbox.eventCount && i < BB_RAM_MAX_EVENTS; ++i) {
                bb_event_t ev = g_blackbox.events[i];
                dump_event_line(i, &ev);
                if ((ev.action == 'L' || ev.action == 'S' || ev.action == 'R' || ev.action == 'B') &&
                    pathLen < MAX_PATH - 1) {
                    pathBuf[pathLen++] = ev.action;
                }
                ++count;
            }
            pathBuf[pathLen] = '\0';
            (void)st;
            (void)pathBuf;
            LOG("Total events=%u | Path(%d): %s\r\n", count, pathLen, pathBuf);
        }
        wait_ms(4000);
    }
}

void maze_main(void)
{
    brake_stop();
#if CHECKPOINT == 0
    mode_sensor_test();
#elif CHECKPOINT == 1
    checkpoint1_line_follower();
#elif CHECKPOINT == 2
    checkpoint2_maze_solver();
#elif CHECKPOINT == 4
    checkpoint4_motor_test();
#elif CHECKPOINT == 5
    checkpoint5_straight_test();
#elif CHECKPOINT == 6
    checkpoint6_dump_blackbox();
#else
    checkpoint3_maze_minimized();
#endif
}
