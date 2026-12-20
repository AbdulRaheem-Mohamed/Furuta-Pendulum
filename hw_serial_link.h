#ifndef HW_SERIAL_LINK_H
#define HW_SERIAL_LINK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Direct COM-port telemetry & command link for standalone Arduino Mega 2560
 * deployment ("Build, Deploy & Start" — no Monitor & Tune needed).
 * Automatically disabled when EXT_MODE is active so Monitor & Tune still works.
 *
 * Commands from MATLAB dashboard (1 ASCII byte):
 *   'R' = Run (enable = 1)     'S' = Stop (enable = 0)
 *   'L' = LQR (ctrl = 2)       'P' = PP   (ctrl = 0)     'I' = PID (ctrl = 1)
 *
 * Telemetry to MATLAB dashboard (20 Hz CSV line):
 *   $F,<th0>,<alpha>,<u>,<pwm>,<state>,<ctrl>,<missed>\n
 */
void    hwser_init(void);
void    hwser_poll(int32_t *en_out, int32_t *ctrl_out, int32_t *active_out);
void    hwser_send(double th0, double alpha, double u, int32_t pwm,
                   int32_t st, int32_t ct, int32_t missed);

#ifdef __cplusplus
}
#endif

#endif /* HW_SERIAL_LINK_H */
