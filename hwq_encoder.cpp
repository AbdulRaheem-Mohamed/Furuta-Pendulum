#include "hwq_encoder.h"

#if !(defined(MATLAB_MEX_FILE) || defined(RSIM_PARAMETER_LOADING) || defined(RSIM_WITH_SL_SOLVER))
#include <Arduino.h>

#define HWQ_MAX_CH 2

/* Standard 4x quadrature transition table indexed by (prev_ab << 2) | curr_ab.
 * +1 / -1 = valid 1-step transition, 0 = no change or illegal 2-bit jump. */
static const int8_t HWQ_LUT[16] = {
     0, -1, +1,  0,
    +1,  0,  0, -1,
    -1,  0,  0, +1,
     0, +1, -1,  0
};

/* Illegal 2-bit jump mask (00<->11 or 01<->10) indicates a missed edge or noise spike */
static const uint8_t HWQ_BAD[16] = {
    0, 0, 0, 1,
    0, 0, 1, 0,
    0, 1, 0, 0,
    1, 0, 0, 0
};

static volatile int32_t g_cnt[HWQ_MAX_CH]    = {0, 0};
static volatile int32_t g_missed[HWQ_MAX_CH] = {0, 0};
static volatile uint8_t g_prev[HWQ_MAX_CH]   = {0, 0};
static uint8_t          g_pinA[HWQ_MAX_CH]   = {2, 18};
static uint8_t          g_pinB[HWQ_MAX_CH]   = {3, 19};
static uint8_t          g_inited[HWQ_MAX_CH] = {0, 0};

static inline uint8_t hwq_sample_ab(int idx)
{
#if defined(__AVR_ATmega2560__)
    /* Fast direct port read for Mega 2560 hardware interrupt pins:
     *   D18 = PD3, D19 = PD2  -> PIND bits 3 & 2
     *   D2  = PE4, D3  = PE5  -> PINE bits 4 & 5 */
    uint8_t pA = g_pinA[idx];
    uint8_t pB = g_pinB[idx];
    if (pA == 18 && pB == 19) {
        uint8_t d = PIND;
        return (uint8_t)(((d >> 2) & 0x02) | ((d >> 2) & 0x01)); /* bit1=PD3(18), bit0=PD2(19) */
    }
    if (pA == 2 && pB == 3) {
        uint8_t e = PINE;
        return (uint8_t)(((e >> 3) & 0x02) | ((e >> 5) & 0x01)); /* bit1=PE4(2), bit0=PE5(3) */
    }
#endif
    return (uint8_t)(((uint8_t)digitalRead(g_pinA[idx]) << 1) | (uint8_t)digitalRead(g_pinB[idx]));
}

static inline void hwq_step(int idx)
{
    uint8_t curr = hwq_sample_ab(idx);
    uint8_t trans = (uint8_t)((g_prev[idx] << 2) | curr);
    g_prev[idx] = curr;
    g_cnt[idx] += (int32_t)HWQ_LUT[trans];
    if (HWQ_BAD[trans]) {
        g_missed[idx]++;
    }
}

static void hwq_isr_0(void) { hwq_step(0); }
static void hwq_isr_1(void) { hwq_step(1); }

void hwq_init(int32_t ch, int32_t pinA, int32_t pinB)
{
    int idx = (ch == 1) ? 1 : 0;
    if (g_inited[idx]) return;

    g_pinA[idx] = (uint8_t)pinA;
    g_pinB[idx] = (uint8_t)pinB;

    pinMode(g_pinA[idx], INPUT_PULLUP);
    pinMode(g_pinB[idx], INPUT_PULLUP);

    g_cnt[idx]    = 0;
    g_missed[idx] = 0;
    g_prev[idx]   = hwq_sample_ab(idx);
    g_inited[idx] = 1;

    int intA = digitalPinToInterrupt(g_pinA[idx]);
    int intB = digitalPinToInterrupt(g_pinB[idx]);
    void (*isr)(void) = (idx == 1) ? hwq_isr_1 : hwq_isr_0;

    if (intA != NOT_AN_INTERRUPT) attachInterrupt(intA, isr, CHANGE);
    if (intB != NOT_AN_INTERRUPT) attachInterrupt(intB, isr, CHANGE);
}

int32_t hwq_read(int32_t ch)
{
    int idx = (ch == 1) ? 1 : 0;
    int32_t val;
    noInterrupts();
    val = g_cnt[idx];
    interrupts();
    return val;
}

int32_t hwq_missed(int32_t ch)
{
    int idx = (ch == 1) ? 1 : 0;
    int32_t val;
    noInterrupts();
    val = g_missed[idx];
    interrupts();
    return val;
}

#else
/* Host simulation stubs */
void    hwq_init(int32_t ch, int32_t pinA, int32_t pinB) { (void)ch; (void)pinA; (void)pinB; }
int32_t hwq_read(int32_t ch)   { (void)ch; return 0; }
int32_t hwq_missed(int32_t ch) { (void)ch; return 0; }
#endif
