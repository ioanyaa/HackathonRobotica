/*
 * maze_solver.c - Line maze solver for the NXP Cup line follower
 * (FRDM-MCXN947 + NXPCUP shield, sensors S10..S17 via LM339, 2x DRV8833).
 *
 * Logic follows Unibuc Robotics Lab 9 / Lab 10:
 *   1. sensor test on the desk (mask, position, junction preview)
 *   2. follow a segment with a P(D) controller
 *   3. detect a junction over several samples, log it only once, re-arm after
 *   4. drive over the bar, remember L/R exits, then check whether the centre
 *      line returns (straight exit) or the band stays wide (finish)
 *   5. choose with the hand rule, turn until the centre sensors find the line
 *   6. confirmed dead end -> real U-turn (B)
 *   7. log L/S/R/B, simplify dead-end detours, replay the short route
 *
 * Everything you are expected to tune is in the CONFIG block below.
 */
#include <stdint.h>
#include <stdbool.h>
#include "maze_solver.h"
#include "fsl_common.h"          /* SDK_DelayAtLeastUs, SystemCoreClock */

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
 *       in dead ends, reaches the finish, prints the full route
 *   3 : CHECKPOINT 3 - maze solver with minimization: as 2, but removes
 *       dead-end detours while exploring, then replays the short route
 *   4 : motor test, WHEELS IN THE AIR: left, right, both, back, spins
 *   5 : straight test: ignores the line, drives straight ahead for
 *       STRAIGHT_TEST_MS, then stops. Use it to tune TRIM_LEFT/TRIM_RIGHT */
#ifndef CHECKPOINT
#define CHECKPOINT 5
#endif

/* Serial log through the SDK debug console (MCU-Link USB VCOM). */
#ifndef MAZE_USE_PRINTF
#define MAZE_USE_PRINTF 1
#endif

/* FRONT = the sensor side. LEFT/RIGHT = as seen standing BEHIND the robot,
 * sensors pointing away from you. Check with CHECKPOINT 4 (motors) and
 * CHECKPOINT 0 (tape on the left -> 11000000). */

/* Sensors. raw_S1x() should end up as 1 = black tape after this setting.
 * Check in SENSOR_TEST: tape under a sensor must print '1'. */
#define LINE_ACTIVE_HIGH      1   /* 0 if the comparators give 0 over black */
#define REVERSE_SENSOR_ORDER  0   /* 1 if a left-to-right sweep prints right-to-left */

/* Motors. Per the repo docs speed1 = right motor, speed2 = left motor. */
#define SWAP_MOTORS           1   /* 1 if left/right are swapped */
#define INVERT_LEFT           0   /* 1 if the left wheel runs backwards */
#define INVERT_RIGHT          1   /* 1 if the right wheel runs backwards */

/* Per-wheel trim, in percent. If the robot drifts when it should go
 * straight, lower the FASTER wheel: drifts LEFT -> right wheel is faster
 * -> lower TRIM_RIGHT (e.g. 95). Tune with CHECKPOINT 5. */
#define TRIM_LEFT             100
#define TRIM_RIGHT            52

/* Hand rule: 1 = left hand (L > S > R > B), 0 = right hand (R > S > L > B). */
#ifndef USE_LEFT_HAND
#define USE_LEFT_HAND         1
#endif

/* Speeds, in HbridgeSpeed units (-100..100). Start low, raise later. */
#define BASE_SPEED            45  /* cruise on a segment (explore) */
#define REPLAY_SPEED          55  /* cruise on a segment (replay) */
#define SLOW_SPEED            35  /* crossing a junction bar */
#define TURN_SPEED            40  /* pivot turns */
#define SEARCH_SPEED          35  /* start: pivot while looking for the line */
#define MAX_SPEED             85

/* Controller. Error is in sensor units: -3.5 (line far left) .. +3.5. */
#define KP                    9.0f
#define KD                    25.0f

/* Timing. Loop period is fixed; all times are in ms. */
#define LOOP_MS               5
#define START_DELAY_MS        2000  /* after power-on: hands off, then search */
#define SEARCH_SPIN_MS        6000  /* start: pivot this long (~1 turn) per try */
#define SEARCH_FWD_MS         400   /* start: no line in a full turn, creep forward */
#define SEARCH_TIMEOUT_MS     20000 /* start: give up after this */
#define JUNCTION_SAMPLES      3     /* consecutive wide samples = junction */
#define JUNCTION_MIN_BITS     3     /* tape bits (incl. an edge one) = junction.
                                       Raise to 4 if curves are taken as junctions */
#define REARM_SAMPLES         6     /* clean single-line samples before next junction */
#define BAR_TIMEOUT_MS        700   /* max time to get across a junction bar */
#define INCH_MS               110   /* extra forward so the axle sits on the junction */
#define FINISH_MS             160   /* wide band (>= FINISH_MIN_BITS) this long = finish */
#define FINISH_MIN_BITS       7
#define LOST_CONFIRM_MS       60    /* no tape this long, centred = dead end */
#define RECOVER_TIMEOUT_MS    800   /* line escaped sideways: search this long */
#define TURN_MIN_MS           140   /* leave the old line before searching */
#define TURN_TIMEOUT_MS       2500  /* turn could not find the line -> stop */

#define MAX_PATH              128

#if defined(__GNUC__)
#define MAYBE_UNUSED __attribute__((unused))
#else
#define MAYBE_UNUSED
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

static uint32_t s_ms;           /* software clock, advanced by tick() */
static float    s_lastErr;      /* last valid line position */
static char     s_path[MAX_PATH];
static int      s_pathLen;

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

/* 1 = tape, bit 0 = leftmost. */
static uint8_t read_mask(void)
{
    uint8_t m = maze_hw_sensors();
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

static void drive(int left, int right)
{
    left  = left  * TRIM_LEFT  / 100;
    right = right * TRIM_RIGHT / 100;
    left  = clampi(left,  -MAX_SPEED, MAX_SPEED);
    right = clampi(right, -MAX_SPEED, MAX_SPEED);
#if INVERT_LEFT
    left = -left;
#endif
#if INVERT_RIGHT
    right = -right;
#endif
#if SWAP_MOTORS
    maze_hw_motors((int16_t)left, (int16_t)right);
#else
    maze_hw_motors((int16_t)right, (int16_t)left);  /* speed1 = right */
#endif
}

static void brake(void)
{
    maze_hw_brake();
}

static void coast(void)
{
    maze_hw_motors(0, 0);
}

/* Short hard brake to kill the wheels' momentum, then release the bridge.
 * Use this wherever the robot stays stopped for a while. */
static void brake_stop(void)
{
    brake();
    wait_ms(35);
    coast();
}

/* ----------------------------- sensing ------------------------------- */

static int popcount8(uint8_t m)
{
    int n = 0;
    while (m) { n += m & 1u; m >>= 1; }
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
    return (m & M_EDGES) && (m & M_CENTER_WIDE) && popcount8(m) >= JUNCTION_MIN_BITS;
}

static bool is_clean_line(uint8_t m)
{
    return m != 0 && (m & M_EDGES) == 0;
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
    LOG("%s (%d): ", label, s_pathLen);
    for (int i = 0; i < s_pathLen; ++i) LOG("%c", s_path[i]);
    LOG("\r\n");
}

/* ----------------------------- motion -------------------------------- */

/* Follow the line until a junction or a dead end.
 * The junction we just left must clear first (re-arm), so one junction
 * is never counted twice. */
static seg_result_t follow_segment(int base)
{
    int wideCount = 0;
    int cleanCount = 0;
    bool armed = false;
    uint32_t lostSince = 0;
    bool lost = false;

    for (;;) {
        uint8_t m = read_mask();
        float pos;

        if (!line_position(m, &pos)) {
            if (!lost) { lost = true; lostSince = s_ms; }
            if (s_lastErr > -1.5f && s_lastErr < 1.5f) {
                /* Line ended under the centre: creep a bit, then call it. */
                drive(SLOW_SPEED, SLOW_SPEED);
                if (s_ms - lostSince >= LOST_CONFIRM_MS) {
                    brake();
                    return SEG_DEAD_END;
                }
            } else {
                /* Line escaped sideways in a curve: pivot back toward it. */
                if (s_lastErr < 0) drive(-TURN_SPEED, TURN_SPEED);
                else               drive(TURN_SPEED, -TURN_SPEED);
                if (s_ms - lostSince >= RECOVER_TIMEOUT_MS) {
                    brake();
                    return SEG_ERROR;
                }
            }
            tick();
            continue;
        }
        lost = false;

        if (!armed) {
            cleanCount = is_clean_line(m) ? cleanCount + 1 : 0;
            if (cleanCount >= REARM_SAMPLES) armed = true;
        } else {
            wideCount = is_wide(m) ? wideCount + 1 : 0;
            if (wideCount >= JUNCTION_SAMPLES) return SEG_JUNCTION;
        }

        float d = pos - s_lastErr;
        s_lastErr = pos;
        int c = (int)(KP * pos + KD * d);
        drive(base + c, base - c);
        tick();
    }
}

/* Called right after a junction is confirmed. Crawl across the bar while
 * OR-ing the side exits, inch forward so the axle is on the junction, then
 * look ahead for a straight exit. A band that never ends is the finish. */
static jx_result_t cross_junction(exits_t *ex)
{
    ex->left = ex->right = ex->straight = false;
    uint32_t start = s_ms;
    uint32_t wideSince = s_ms;
    bool wide = true;
    int clearCount = 0;

    for (;;) {
        uint8_t m = read_mask();
        if (m & M_LEFT_EDGE)  ex->left = true;
        if (m & M_RIGHT_EDGE) ex->right = true;

        if (popcount8(m) >= FINISH_MIN_BITS) {
            if (!wide) { wide = true; wideSince = s_ms; }
            if (s_ms - wideSince >= FINISH_MS) { brake(); return JX_FINISH; }
        } else {
            wide = false;
        }

        clearCount = (m & M_EDGES) ? 0 : clearCount + 1;
        if (clearCount >= 2) break;

        if (s_ms - start >= BAR_TIMEOUT_MS) { brake(); return JX_ERROR; }
        drive(SLOW_SPEED, SLOW_SPEED);
        tick();
    }

    /* Inch forward so the axle sits on the junction. During the first half
     * keep collecting side exits (entering a crossing at a slight angle). */
    for (uint32_t t = 0; t < INCH_MS; t += LOOP_MS) {
        if (t < INCH_MS / 2) {
            uint8_t m = read_mask();
            if (m & M_LEFT_EDGE)  ex->left = true;
            if (m & M_RIGHT_EDGE) ex->right = true;
        }
        drive(SLOW_SPEED, SLOW_SPEED);
        tick();
    }
    brake();
    wait_ms(30);

    /* Vote over 3 readings for straight and finish. */
    int straightVotes = 0, finishVotes = 0;
    for (int i = 0; i < 3; ++i) {
        uint8_t m = read_mask();
        if (popcount8(m) >= FINISH_MIN_BITS) ++finishVotes;
        if (m & M_CENTER_WIDE)               ++straightVotes;
        tick();
    }
    if (finishVotes >= 2) return JX_FINISH;
    ex->straight = straightVotes >= 2;
    return JX_EXITS;
}

/* Pivot in place until the centre sensors find a line.
 * TURN_MIN_MS first, so we leave the line we are standing on. */
static bool turn(char dir)
{
    if (dir == 'S') return true;

    int l = (dir == 'R') ? TURN_SPEED : -TURN_SPEED;   /* 'L' and 'B' pivot left */
    uint32_t start = s_ms;

    while (s_ms - start < TURN_MIN_MS) { drive(l, -l); tick(); }
    for (;;) {
        uint8_t m = read_mask();
        if (m & M_CENTER) break;
        if (s_ms - start >= TURN_TIMEOUT_MS) { brake(); return false; }
        drive(l, -l);
        tick();
    }
    brake();
    wait_ms(30);
    s_lastErr = 0.0f;
    return true;
}

static void stop_forever(const char *why)
{
    brake_stop();
    LOG("STOP: %s\r\n", why);
    for (;;) wait_ms(1000);
}

/* Start: find the line by itself, turn onto it, centre on it.
 * Put the robot anywhere near the line and switch on. It pivots on the spot
 * looking for the tape; if a full turn finds nothing it creeps forward and
 * tries again. Once any sensor sees tape it turns toward it until the tape
 * is under the centre sensors. */
static bool find_line(void)
{
    LOG("Searching for the line...\r\n");
    uint32_t start = s_ms;
    uint32_t phaseStart = s_ms;
    bool spinning = true;
    int centred = 0;

    while (s_ms - start < SEARCH_TIMEOUT_MS) {
        uint8_t m = read_mask();
        float pos;
        bool line = line_position(m, &pos) && popcount8(m) <= 4;

        if (line && (m & M_CENTER) && pos > -1.0f && pos < 1.0f) {
            brake();                               /* on the line, centred */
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
    if (!find_line()) stop_forever("no line found");
}

/* Replay: wait until the robot has been put back down on a line
 * (lifted or on the finish band the sensors read all-black), then start. */
static void wait_for_put_back(void)
{
    LOG("Put the robot back near the start line.\r\n");
    int ok = 0;
    while (ok < 1000 / LOOP_MS) {
        uint8_t m = read_mask();
        ok = (m != 0 && popcount8(m) <= 4) ? ok + 1 : 0;
        tick();
    }
    wait_for_start();
}

/* ------------------------------ modes -------------------------------- */

static void print_mask(uint8_t m)
{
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
        wide = is_wide(m) ? wide + 1 : 0;
        LOG("mask=");
        print_mask(m);
        int p100 = (int)(pos * 100.0f);
        int a100 = p100 < 0 ? -p100 : p100;
        LOG(" found=%d pos=%c%d.%02d%s\r\n", found, p100 < 0 ? '-' : '+',
            a100 / 100, a100 % 100,
            wide >= JUNCTION_SAMPLES ? " JUNCTION" : "");
        wait_ms(100);
    }
}

/* CHECKPOINT 1: line follower (Lab 10 TODO 1-4).
 * Any track: straight lines, curves, circle. Straight over crossings, the only
 * way at a corner, hand rule at a T, stop on the finish band or if the line
 * really ends. On a closed loop it never stops by itself (stop it by hand). */
MAYBE_UNUSED static void checkpoint1_line_follower(void)
{
    wait_for_start();
    for (;;) {
        seg_result_t r = follow_segment(BASE_SPEED);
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

/* Explore with the hand rule until the finish. Every decision is logged;
 * with simplify=true dead-end detours are removed as they happen. */
static bool run_explore(bool simplify)
{
    s_pathLen = 0;
    for (;;) {
        seg_result_t r = follow_segment(BASE_SPEED);
        if (r == SEG_ERROR) { LOG("line lost\r\n"); return false; }

        char c;
        if (r == SEG_DEAD_END) {
            c = 'B';
            LOG("dead end -> B\r\n");
        } else {
            exits_t ex;
            jx_result_t j = cross_junction(&ex);
            if (j == JX_FINISH) { brake_stop(); return true; }
            if (j == JX_ERROR)  { LOG("junction timeout\r\n"); return false; }
            c = choose(ex);
            LOG("L/S/R=%d/%d/%d -> %c\r\n", ex.left, ex.straight, ex.right, c);
        }
        path_push(c, simplify);
        if (!turn(c)) { LOG("turn timeout\r\n"); return false; }
    }
}

static bool run_replay(void)
{
    int i = 0;
    for (;;) {
        seg_result_t r = follow_segment(REPLAY_SPEED);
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
    wait_for_start();
    if (!run_explore(false)) stop_forever("explore failed");
    print_path("Finish. Full route");
    stop_forever("finish");
}

/* CHECKPOINT 3: maze solver with minimization + replay (Lab 10 TODO 7). */
MAYBE_UNUSED static void checkpoint3_maze_minimized(void)
{
    wait_for_start();
    if (!run_explore(true)) stop_forever("explore failed");
    print_path("Finish. Short route");

    /* Lift the robot, put it back on the start. Being on the finish band
     * does not count as "centred clean line", so this waits for you. */
    for (;;) {
        wait_ms(3000);
        wait_for_put_back();
        bool ok = run_replay();
        brake_stop();
        LOG(ok ? "Replay reached the finish.\r\n" : "Replay failed.\r\n");
    }
}

/* CHECKPOINT 4: motor test. Lift the robot so the wheels spin freely.
 * Each step runs 2 s, then 1 s pause. Watch that each step matches its text;
 * fix with SWAP_MOTORS / INVERT_LEFT / INVERT_RIGHT, never in main.c. */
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

/* CHECKPOINT 5: drive straight, no sensors. Put a strip of tape on the
 * floor as a reference, start behind it and watch where the robot ends up.
 * Switch S1 off and on to run it again. */
#define STRAIGHT_TEST_SPEED   BASE_SPEED
#define STRAIGHT_TEST_MS      500000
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
#else
    checkpoint3_maze_minimized();
#endif
}
