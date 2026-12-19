/*
 * maze_solver.h - Line maze solver for the NXP Cup line follower
 * (FRDM-MCXN947 + NXPCUP shield, 8 digital IR sensors S10..S17, 2x DRV8833).
 *
 * Same logic as Unibuc Robotics Lab 9/10 (junction detection from the sensor
 * mask, hand rule, L/S/R/B log, route simplification and replay), ported from
 * ESP32/ESP-IDF to MCUXpresso SDK.
 *
 * Usage in main.c of the course project:
 *
 *   1. Near the other #include lines at the top:
 *          #include "maze_solver.h"
 *
 *   2. In main(), after all the existing init code, before the main loop:
 *          maze_main();          // never returns
 *
 *   3. At the very END of main.c (after main), paste these three functions.
 *      They connect the solver to raw_S10..raw_S17 and g_hbridge, which are
 *      only visible inside main.c:
 *
 *      uint8_t maze_hw_sensors(void)
 *      {
 *          return (uint8_t)(raw_S10()       | raw_S11() << 1 |
 *                           raw_S12() << 2  | raw_S13() << 3 |
 *                           raw_S14() << 4  | raw_S15() << 5 |
 *                           raw_S16() << 6  | raw_S17() << 7);
 *      }
 *
 *      void maze_hw_motors(int16_t right, int16_t left)
 *      {
 *          HbridgeSpeed(&g_hbridge, right, left);
 *      }
 *
 *      void maze_hw_brake(void)
 *      {
 *          HbridgeBrake(&g_hbridge);
 *      }
 */
#ifndef MAZE_SOLVER_H
#define MAZE_SOLVER_H

#ifdef __cplusplus
extern "C" {
#endif

/* Entry point. Runs the checkpoint selected by CHECKPOINT in maze_solver.c. */
void maze_main(void);

#ifdef __cplusplus
}
#endif

#endif /* MAZE_SOLVER_H */
