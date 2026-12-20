#include "hw_serial_link.h"

#if !(defined(MATLAB_MEX_FILE) || defined(RSIM_PARAMETER_LOADING) || defined(RSIM_WITH_SL_SOLVER)) && !defined(EXT_MODE)
#include <Arduino.h>

static uint8_t g_ser_inited = 0;
static int32_t g_en         = 0;   /* Safe default: STOP on boot */
static int32_t g_ctrl       = 2;   /* Default: LQR (2=LQR, 0=PP, 1=PID) */
static uint8_t g_tx_div     = 0;

void hwser_init(void)
{
    if (g_ser_inited) return;
    Serial.begin(115200);
    g_ser_inited = 1;
}

void hwser_poll(int32_t *en_out, int32_t *ctrl_out, int32_t *active_out)
{
    if (!g_ser_inited) hwser_init();
    while (Serial.available() > 0) {
        int c = Serial.read();
        if      (c == 'R' || c == 'r') { g_en   = 1; }
        else if (c == 'S' || c == 's') { g_en   = 0; }
        else if (c == 'L' || c == 'l') { g_ctrl = 2; }
        else if (c == 'P' || c == 'p') { g_ctrl = 0; }
        else if (c == 'I' || c == 'i') { g_ctrl = 1; }
    }
    *en_out     = g_en;
    *ctrl_out   = g_ctrl;
    *active_out = 1;
}

void hwser_send(double th0, double alpha, double u, int32_t pwm,
                int32_t st, int32_t ct, int32_t missed)
{
    if (!g_ser_inited) return;
    /* Transmit at 20 Hz (every 10 steps of 200 Hz loop) so Serial never slows control */
    g_tx_div++;
    if (g_tx_div < 10) return;
    g_tx_div = 0;

    if (Serial.availableForWrite() < 40) return;

    Serial.print(F("$F,"));
    Serial.print(th0, 3);    Serial.print(',');
    Serial.print(alpha, 3);  Serial.print(',');
    Serial.print(u, 4);      Serial.print(',');
    Serial.print(pwm);       Serial.print(',');
    Serial.print(st);        Serial.print(',');
    Serial.print(ct);        Serial.print(',');
    Serial.println(missed);
}

#else
/* Host simulation or Simulink External Mode (Monitor & Tune): pass through Simulink switches */
void hwser_init(void) {}
void hwser_poll(int32_t *en_out, int32_t *ctrl_out, int32_t *active_out)
{
    *en_out     = 0;
    *ctrl_out   = 2;
    *active_out = 0;
}
void hwser_send(double th0, double alpha, double u, int32_t pwm,
                int32_t st, int32_t ct, int32_t missed)
{
    (void)th0; (void)alpha; (void)u; (void)pwm; (void)st; (void)ct; (void)missed;
}
#endif
