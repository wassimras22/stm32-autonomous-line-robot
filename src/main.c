/**
 * @file    main.c
 * @brief   Bare-metal STM32F4 autonomous line-following and reverse-parking robot.
 *
 * Architecture Overview:
 *   - Bare-metal CMSIS register-level firmware running at 180 MHz SYSCLK.
 *   - 100 Hz deterministic control loop driven by SysTick (1 ms tick).
 *   - Split-gain PD line tracker with normalized 5-channel analog IR array (ADC3).
 *   - Closed-loop wheel RPM matching and differential shaft-angle synchronization
 *     via Parallax Feedback 360° high-speed servos (TIM1 input capture + DWT->CYCCNT).
 *   - Closed-loop gap alignment: reverses onto the trailing line segment, estimates
 *     chassis heading error using fixed-point geometry, and pivots parallel before crossing.
 *   - End T-bar edge squaring, 2-angle symmetric ultrasonic corridor selection (TIM2/TIM3),
 *     and encoder-measured 180° turnaround + reverse parking into the target bay.
 *   - Real-time 4-digit 7-segment stopwatch multiplexed at 1 kHz (TIM5).
 */

#include "stm32f4xx.h"
#include "SysClock180MHz.h"
#include "servo.h"
#include "ssd.h"
#include "robot_hw.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * CONFIGURATION & TUNING CONSTANTS
 * ============================================================================ */

// 1. IR Sensor Calibration (12-bit ADC3; readings above threshold = black tape)
//    Physical order: { IR1 (far right), IR2, IR3 (center), IR4, IR5 (far left) }
static const uint16_t IR_THRESH[5] = { 1856U, 1825U, 1824U, 1831U, 1856U };

//    Analog normalization bounds (typical tile floor ~180–243, black tape ~3467–3526)
#define IR_FLOOR_CUT         500     // Readings <= 500 clamp to 0% (rejects floor noise)
#define IR_TAPE_FULL         3300    // Readings >= 3300 clamp to 100% solid tape

// 2. Closed-Loop RPM Control & Wheel-Angle Synchronization (Parallax Feedback 360°)
#define TARGET_CRUISE_RPM    26      // Nominal line-tracking wheel speed
#define PARK_DRIVE_RPM       38      // Straight transit speed through the end corridor
#define INIT_LEFT_US         60      // Initial left-servo forward offset (us from 1500 us neutral)
#define INIT_RIGHT_US        34      // Initial right-servo forward offset (compensates deadband asymmetry)
#define INIT_REV_US          55      // Initial reverse offset before closed-loop adaptation
#define RPM_CTRL_MS          100U    // Closed-loop RPM adaptation interval
#define SYNC_DIVISOR         3       // Proportional stiffness for left/right shaft-angle lock
#define SYNC_MAX_CORR        50      // Max +-us differential correction during locked straight/pivot moves

// 3. Split-Gain PD Line Tracker (gains scaled x10, output divided by 100)
#define CTRL_LOOP_MS         10U     // 100 Hz control loop period
#define MAX_DERIV_X10        100     // Clamps derivative spikes on sharp sensor transitions

//    Inner sensors (IR2/IR3/IR4): low proportional gain + high damping for smooth straights
#define KP_MID_X10           7       // Effective Kp = 0.7
#define KD_MID_X10           85      // Effective Kd = 8.5
#define MAX_MID_CORR         14      // Limits steering authority on straights to prevent deadband stalls

//    Outer sensors (IR1/IR5): higher authority for acute bends and diamond intersections
#define KP_OUTER_X10         10      // Effective Kp = 1.0
#define KD_OUTER_X10         65      // Effective Kd = 6.5
#define MAX_OUTER_CORR       34      // Max steering offset when outer sensors are active

//    90-degree corner pivot & line-loss recovery parameters
#define CORNER_FWD_BOOST     18      // Outer-wheel boost above calibrated cruise offset
#define CORNER_REV_TRIM      6       // Inner-wheel trim below calibrated reverse offset
#define LOST_FWD_BOOST       12      // Forward-wheel boost during corner-overshoot recovery spin
#define CORNER_LOCKOUT_MS    350U    // Ignores opposite-side stem grazes mid-90° pivot
#define SAME_CORNER_MS       450U    // Window identifying a 5-sensor bar hit as the active 90° corner
#define OUTER_RECOVER_MS     220U    // Max age of outer-sensor contact that triggers spin recovery on white
#define GAP_MIN_MS           450U    // Minimum white-space glide duration required to arm End T-bar mode

// 4. Closed-Loop Gap Alignment Geometry
#define IR_PITCH_TENTHS_MM         150   // Adjacent IR sensor spacing (15.0 mm)
#define WHEEL_DEG_PER_CHASSIS_X100 220   // Empirical wheel-to-chassis turn ratio (~2.20 wheel deg / chassis deg)
#define GAP_CONFIRM_TICKS          3U    // 30 ms continuous white debounce before starting alignment
#define GAP_ALIGN_PAUSE_MS         70U   // Short brake dwell to eliminate chassis inertia
#define GAP_SEARCH_BACK_TENTHS     1000  // Max ~58 mm reverse search for the trailing tape edge
#define GAP_EDGE_CLEAR_TENTHS      180   // Back ~10 mm onto solid tape before recording first sample (x1)
#define GAP_SCAN_BACK_TENTHS       1050  // Up to ~60 mm reverse scan baseline for heading estimation (x2)
#define GAP_LAUNCH_PAST_TENTHS     220   // Clear cut edge by ~13 mm into the gap after squaring up
#define GAP_ALIGN_MIN_DEG          2     // Deadband: skip pivot if heading error is within +-2°
#define GAP_ALIGN_MAX_DEG          35    // Clamp maximum alignment pivot angle
#define GAP_ALIGN_COOLDOWN_MS      3000U // Prevents re-triggering alignment within the same gap

// 5. Intersection Classification & End T-Bar Squaring
#define CROSS_CHECK_PRE_MS     360U  // Roll-past duration to distinguish a '+' cross from a dead-end bar
#define CROSS_CHECK_END_MS     460U  // Roll-past duration after crossing the gap to clear the End T-bar
#define TBAR_SQUARE_MAX_MS     450U  // Max forward creep time to square lagging outer sensor onto T-bar
#define TBAR_BACK_FIND_MS      1000U // Max reverse time to re-contact the back edge of the End T-bar
#define TBAR_BACK_SQUARE_MS    850U  // Max single-wheel reverse time to square both outer sensors on edge
#define CROSS_COOLDOWN_MS      1000U // Cooldown preventing double-triggers on start/cross/gap exit
#define END_FALLBACK_WINDOW_MS 4500U // Window allowing ultrasonic End T-bar confirmation for short bench tests
#define END_BARRIER_MIN_CM     5U    // Minimum valid echo distance (rejects spurious near-field readings)
#define END_BARRIER_MAX_CM     45U   // Maximum front-barrier distance for fallback End T-bar detection

// 6. Ultrasonic Corridor Sweep (centered at RADAR_CENTER_US)
#define RADAR_SWAP_LR        0       // 0: +us sweeps LEFT, -us sweeps RIGHT; 1: inverted servo horn
#define RADAR_OFFSET_NEAR    230U    // Inner sweep angle (~25° off-axis)
#define RADAR_OFFSET_FAR     400U    // Outer sweep angle (~45° off-axis)

// 7. Encoder-Measured Corridor Entry & Reverse Parking
//    Left/right 45° targets are tuned independently to compensate for asymmetric servo coasting.
#define TURN_45_LEFT_WHEEL_DEG   84      // Counter-clockwise pivot into open left corridor
#define TURN_45_RIGHT_WHEEL_DEG  108     // Clockwise pivot into open right corridor
#define PARK_IGNORE_LINE_MS      600U    // Blanks IR detection while departing the End T-bar
#define PARK_MAX_DRIVE_MS        30000U  // Safety timeout while searching for the parking bay border
#define PAST_LINE_WHEEL_DEG      0       // Optional forward creep past border tape before turnaround
#define TURN_180_WHEEL_DEG       430     // In-place 180° turnaround (empirical ~2.39 wheel deg / deg)
#define PARK_REVERSE_WHEEL_DEG   260     // Reverse travel (~15 cm) to center chassis inside parking bay

/* ============================================================================
 * TYPES & GLOBAL STATE
 * ============================================================================ */
typedef enum {
    STATE_IDLE = 0,
    STATE_LINE_FOLLOW,
    STATE_ULTRASONIC_DECIDE,
    STATE_PARK_REVERSE,
    STATE_DONE_CELEBRATE
} RobotState;

typedef struct {
    uint16_t lastRise;
    uint16_t cycle;
    bool     haveRise;
    bool     haveAngle;
    volatile int32_t  angle;     // Wrapped shaft angle in tenths of a degree (0..3599)
    volatile int32_t  pos;       // Continuous unwrapped shaft position (tenths of a degree)
    volatile uint32_t stamp;     // 180 MHz DWT->CYCCNT timestamp of latest valid capture
    volatile uint32_t count;     // Monotonic counter incremented on every valid feedback packet
} Feedback_t;

typedef struct {
    int32_t  pos;
    uint32_t stamp;
    uint32_t count;
    bool     valid;
} RpmSample_t;

static volatile uint32_t g_ms_ticks          = 0;
static volatile uint16_t g_stopwatch_tenths  = 0;
static volatile bool     g_stopwatch_running = false;
static volatile uint32_t g_run_start_ms      = 0;

static Feedback_t fbLeft, fbRight;

// Adaptive PWM offsets (us from 1500 us neutral), updated dynamically by the RPM loop
static int16_t g_fwd_left_us  = INIT_LEFT_US;
static int16_t g_fwd_right_us = INIT_RIGHT_US;
static int16_t g_rev_left_us  = INIT_REV_US;
static int16_t g_rev_right_us = INIT_REV_US;

/* ============================================================================
 * TIMERS & PARALLAX FEEDBACK 360° ENCODER HELPERS
 * ============================================================================ */

/** Configures TIM5 for a 1 kHz interrupt (250 Hz refresh per 7-segment digit). */
static void TIM5_SSD_Init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM5EN;
    TIM5->PSC  = 89U;            // 90 MHz APB1 timer clock / 90 = 1 MHz
    TIM5->ARR  = 999U;           // 1 MHz / 1000 = 1 kHz
    TIM5->DIER = TIM_DIER_UIE;
    TIM5->EGR  = TIM_EGR_UG;
    TIM5->SR   = 0;
    TIM5->CR1  = TIM_CR1_CEN;

    NVIC_SetPriority(TIM5_IRQn, 2);
    NVIC_EnableIRQ(TIM5_IRQn);
}

/** Enables the ARM Cortex-M4 DWT cycle counter for sub-microsecond RPM delta timing. */
static void CycleCounter_Init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/** Records rising-edge capture time and updates the measured feedback PWM period. */
static inline void Fb_Rising(Feedback_t *f, uint16_t t) {
    if (f->haveRise) f->cycle = (uint16_t)(t - f->lastRise);
    f->lastRise = t;
    f->haveRise = true;
}

/**
 * Decodes Parallax Feedback 360° duty cycle on the falling edge and unwraps shaft angle.
 * Feedback signal is ~910 Hz (~1099 us period); duty cycles 2.9%..97.1% map linearly to 0..359.9°.
 */
static inline void Fb_Falling(Feedback_t *f, uint16_t t) {
    if (!f->haveRise) return;
    uint16_t high  = (uint16_t)(t - f->lastRise);
    uint16_t cycle = f->cycle;
    if (cycle < 1000U || cycle > 1200U) return; // Reject out-of-spec period glitches

    int32_t duty  = ((int32_t)high * 1000) / (int32_t)cycle;
    int32_t angle = ((duty - 29) * 3600) / 942; // Tenths of a degree (0..3599)
    if (angle < 0)    angle = 0;
    if (angle > 3599) angle = 3599;

    if (f->haveAngle) {
        int32_t delta = angle - f->angle;
        if (delta >  1800) delta -= 3600;       // Unwrap across 360° -> 0° transition
        if (delta < -1800) delta += 3600;       // Unwrap across 0° -> 360° transition
        f->pos += delta;
    } else {
        f->haveAngle = true;
    }

    f->angle = angle;
    f->stamp = DWT->CYCCNT;
    f->count++;
}

/** Atomically reads both unwrapped encoder positions (tenths of a degree). */
static void Fb_GetPositions(int32_t *pos_l, int32_t *pos_r) {
    __disable_irq();
    *pos_l = fbLeft.pos;
    *pos_r = fbRight.pos;
    __enable_irq();
}

/** Snapshots current encoder state as the baseline for the next RPM window. */
static void Fb_ResetRpm(const Feedback_t *f, RpmSample_t *st) {
    __disable_irq();
    st->pos   = f->pos;
    st->stamp = f->stamp;
    st->count = f->count;
    __enable_irq();
    st->valid = true;
}

/**
 * Computes wheel speed in RPM since the previous sample.
 * Conversion: (delta_tenths_deg / 3600 rev) / (dt_us / 60e6 min) = (delta * 100000) / (6 * dt_us).
 */
static int32_t Fb_MeasureRpm(const Feedback_t *f, RpmSample_t *st) {
    __disable_irq();
    int32_t  pos   = f->pos;
    uint32_t stamp = f->stamp;
    uint32_t count = f->count;
    __enable_irq();

    int32_t rpm = -1;
    if (st->valid && (count != st->count)) {
        uint32_t dt_us = (stamp - st->stamp) / 180U; // 180 ticks/us at 180 MHz SYSCLK
        if (dt_us > 1000U) {
            int32_t delta = pos - st->pos;
            if (delta < 0) delta = -delta;
            rpm = (int32_t)(((int64_t)delta * 100000) / (6 * (int64_t)dt_us));
        }
    }
    if ((count != st->count) || !st->valid) {
        st->pos   = pos;
        st->stamp = stamp;
        st->count = count;
        st->valid = true;
    }
    return rpm;
}

/** Proportional integral-like update to steer a servo PWM offset toward target_rpm. */
static void Rpm_AdaptBase(int16_t *base_us, int32_t measured_rpm, int32_t target_rpm) {
    if (measured_rpm < 0) return;
    int32_t err = target_rpm - measured_rpm;
    if (err > 1 || err < -1) {
        int32_t step = (err * 3) / 5;
        if (step == 0) step = (err > 0) ? 1 : -1;
        if (step >  10) step =  10;
        if (step < -10) step = -10;

        int32_t next = (int32_t)(*base_us) + step;
        if (next < 22)  next = 22;
        if (next > 130) next = 130;
        *base_us = (int16_t)next;
    }
}

/**
 * Computes differential PWM trim to keep both wheels locked to identical shaft travel
 * since (start_l, start_r), compensating for load and servo-gain mismatch.
 */
static int16_t Compute_Sync_Corr(int32_t start_l, int32_t start_r) {
    __disable_irq();
    int32_t  pos_l = fbLeft.pos;
    int32_t  pos_r = fbRight.pos;
    uint32_t cnt_l = fbLeft.count;
    uint32_t cnt_r = fbRight.count;
    __enable_irq();

    if ((cnt_l == 0U) || (cnt_r == 0U)) return 0;

    int32_t dist_l = pos_l - start_l;
    if (dist_l < 0) dist_l = -dist_l;
    int32_t dist_r = pos_r - start_r;
    if (dist_r < 0) dist_r = -dist_r;

    int32_t sync_corr = (dist_l - dist_r) / SYNC_DIVISOR;
    if (sync_corr >  SYNC_MAX_CORR) sync_corr =  SYNC_MAX_CORR;
    if (sync_corr < -SYNC_MAX_CORR) sync_corr = -SYNC_MAX_CORR;
    return (int16_t)sync_corr;
}

/** Returns mean absolute wheel rotation (tenths of a degree) since (start_l, start_r). */
static int32_t Fb_AvgTravelTenths(int32_t start_l, int32_t start_r) {
    int32_t pos_l = 0, pos_r = 0;
    Fb_GetPositions(&pos_l, &pos_r);
    int32_t dl = pos_l - start_l;
    if (dl < 0) dl = -dl;
    int32_t dr = pos_r - start_r;
    if (dr < 0) dr = -dr;
    return (dl + dr) / 2;
}

/* ============================================================================
 * IR SENSING & MOTION PRIMITIVES
 * ============================================================================ */

/** Normalizes a raw 12-bit IR ADC sample into 0..100% reflectance darkness. */
static int32_t Normalize_IR(uint16_t raw) {
    int32_t v = (int32_t)raw;
    if (v <= IR_FLOOR_CUT) return 0;
    if (v >= IR_TAPE_FULL) return 100;
    return ((v - IR_FLOOR_CUT) * 100) / (IR_TAPE_FULL - IR_FLOOR_CUT);
}

/**
 * Estimates lateral tape centroid in tenths of a millimeter (+ = right/IR1, - = left/IR5).
 * Returns the sum of normalized sensor weights (0..500).
 */
static int32_t IR_Measure_Line_Pos(int32_t *pos_out, uint8_t *count_out, bool seen_out[5]) {
    static const int32_t pitch_mult[5] = { 2, 1, 0, -1, -2 };
    uint16_t raw[5];
    IR_ReadAll(raw);

    int32_t weighted = 0;
    int32_t norm_sum = 0;
    uint8_t count    = 0;

    for (int i = 0; i < 5; i++) {
        bool s = (raw[i] > IR_THRESH[i]);
        seen_out[i] = s;
        if (s) count++;

        int32_t n = Normalize_IR(raw[i]);
        weighted += n * (pitch_mult[i] * IR_PITCH_TENTHS_MM);
        norm_sum += n;
    }

    *count_out = count;
    *pos_out   = (norm_sum > 0) ? (weighted / norm_sum) : 0;
    return norm_sum;
}

/** Commands an in-place pivot scaled around each wheel's calibrated forward/reverse baseline. */
static void Drive_Matched_Pivot(bool turn_right, int16_t fwd_boost, int16_t rev_trim) {
    int16_t fwd_spd = turn_right ? (int16_t)(g_fwd_left_us  + fwd_boost)
                                 : (int16_t)(g_fwd_right_us + fwd_boost);
    int16_t rev_spd = turn_right ? (int16_t)(g_rev_right_us - rev_trim)
                                 : (int16_t)(g_rev_left_us  - rev_trim);
    if (fwd_spd < 28)  fwd_spd = 28;
    if (fwd_spd > 140) fwd_spd = 140;
    if (rev_spd < 28)  rev_spd = 28;
    if (rev_spd > 140) rev_spd = 140;

    if (turn_right) Drive_Wheels(fwd_spd, (int16_t)(-rev_spd));
    else            Drive_Wheels((int16_t)(-rev_spd), fwd_spd);
}

/** Halts actuators, freezes stopwatch, centers radar, and clears status LEDs. */
static void Abort_Cleanup(void) {
    Drive_Wheels(0, 0);
    g_stopwatch_running = false;
    Radar_SetUs(RADAR_CENTER_US);
    LEDs_SetShieldMask(0x00U);
    LEDs_SetNucleo(false, false, false);
}

/** Blocking delay that immediately aborts to IDLE if the CENTER button is pressed. */
static bool Wait_Ms_Abortable(uint32_t ms) {
    uint32_t start = g_ms_ticks;
    while ((g_ms_ticks - start) < ms) {
        if (Btn_CenterPressed()) { Abort_Cleanup(); return false; }
    }
    return true;
}

/** Sweeps two angles on one side and returns the minimum valid echo distance (cm). */
static uint16_t Scan_Side_MinCm(uint16_t us_near, uint16_t us_far, bool *aborted) {
    *aborted = false;

    Radar_SetUs(us_near);
    if (!Wait_Ms_Abortable(420U)) { *aborted = true; return 400U; }
    uint16_t d1 = Ultrasonic_ReadMedianCm();
    if (d1 < 4U) d1 = 400U;

    Radar_SetUs(us_far);
    if (!Wait_Ms_Abortable(320U)) { *aborted = true; return 400U; }
    uint16_t d2 = Ultrasonic_ReadMedianCm();
    if (d2 < 4U) d2 = 400U;

    return (d1 < d2) ? d1 : d2;
}

/** Drives encoder-synchronized straight (forward or reverse) for a fixed duration. */
static bool Drive_Straight_Ms_Abortable(uint32_t ms, bool reverse) {
    int32_t start_l = 0, start_r = 0;
    Fb_GetPositions(&start_l, &start_r);

    RpmSample_t rpm_l, rpm_r;
    Fb_ResetRpm(&fbLeft,  &rpm_l);
    Fb_ResetRpm(&fbRight, &rpm_r);

    uint32_t start     = g_ms_ticks;
    uint32_t last_loop = start - CTRL_LOOP_MS;
    uint32_t last_rpm  = start;

    while ((g_ms_ticks - start) < ms) {
        if (Btn_CenterPressed()) { Abort_Cleanup(); return false; }

        if ((g_ms_ticks - last_loop) >= CTRL_LOOP_MS) {
            last_loop = g_ms_ticks;

            if (((g_ms_ticks - last_rpm) >= RPM_CTRL_MS) && ((g_ms_ticks - start) >= 150U)) {
                last_rpm = g_ms_ticks;
                int32_t cur_rpm_l = Fb_MeasureRpm(&fbLeft,  &rpm_l);
                int32_t cur_rpm_r = Fb_MeasureRpm(&fbRight, &rpm_r);
                if (!reverse) {
                    Rpm_AdaptBase(&g_fwd_left_us,  cur_rpm_l, TARGET_CRUISE_RPM);
                    Rpm_AdaptBase(&g_fwd_right_us, cur_rpm_r, TARGET_CRUISE_RPM);
                } else {
                    Rpm_AdaptBase(&g_rev_left_us,  cur_rpm_l, TARGET_CRUISE_RPM);
                    Rpm_AdaptBase(&g_rev_right_us, cur_rpm_r, TARGET_CRUISE_RPM);
                }
            }

            int16_t base_l    = reverse ? g_rev_left_us  : g_fwd_left_us;
            int16_t base_r    = reverse ? g_rev_right_us : g_fwd_right_us;
            int16_t sync_corr = Compute_Sync_Corr(start_l, start_r);

            int16_t cmd_l = (int16_t)(base_l - sync_corr);
            int16_t cmd_r = (int16_t)(base_r + sync_corr);
            if (cmd_l < 12)  cmd_l = 12;
            if (cmd_r < 12)  cmd_r = 12;
            if (cmd_l > 160) cmd_l = 160;
            if (cmd_r > 160) cmd_r = 160;

            if (reverse) Drive_Wheels((int16_t)(-cmd_l), (int16_t)(-cmd_r));
            else         Drive_Wheels(cmd_l, cmd_r);
        }
    }
    return true;
}

/**
 * Executes an encoder-measured in-place pivot of target_deg wheel degrees.
 * Uses fixed INIT baselines plus live shaft synchronization for consistent coasting.
 */
static bool Turn_WheelDeg_Abortable(int32_t target_deg, bool turn_right) {
    if (target_deg <= 0) return true;
    int32_t target_tenths = target_deg * 10;

    int32_t start_l = 0, start_r = 0;
    Fb_GetPositions(&start_l, &start_r);

    int16_t base_l = turn_right ? (int16_t)(INIT_LEFT_US  + 12) : (int16_t)(INIT_REV_US   + 12);
    int16_t base_r = turn_right ? (int16_t)(INIT_REV_US   + 12) : (int16_t)(INIT_RIGHT_US + 12);

    uint32_t start     = g_ms_ticks;
    uint32_t last_loop = start - CTRL_LOOP_MS;
    const uint32_t timeout_ms = 6000U;

    while ((g_ms_ticks - start) < timeout_ms) {
        if (Btn_CenterPressed()) { Abort_Cleanup(); return false; }

        if ((g_ms_ticks - last_loop) >= CTRL_LOOP_MS) {
            last_loop = g_ms_ticks;

            if (Fb_AvgTravelTenths(start_l, start_r) >= target_tenths) {
                break;
            }

            int16_t sync_corr = Compute_Sync_Corr(start_l, start_r);
            int16_t cmd_l = (int16_t)(base_l - sync_corr);
            int16_t cmd_r = (int16_t)(base_r + sync_corr);
            if (cmd_l < 12)  cmd_l = 12;
            if (cmd_r < 12)  cmd_r = 12;
            if (cmd_l > 150) cmd_l = 150;
            if (cmd_r > 150) cmd_r = 150;

            if (turn_right) Drive_Wheels(cmd_l, (int16_t)(-cmd_r));
            else            Drive_Wheels((int16_t)(-cmd_l), cmd_r);
        }
    }

    Drive_Wheels(0, 0);
    return true;
}

/** Drives encoder-synchronized straight travel for target_tenths (0.1° wheel units). */
static bool Drive_WheelTenths_Abortable(int32_t target_tenths, bool reverse) {
    if (target_tenths <= 0) return true;

    int32_t start_l = 0, start_r = 0;
    Fb_GetPositions(&start_l, &start_r);

    RpmSample_t rpm_l, rpm_r;
    Fb_ResetRpm(&fbLeft,  &rpm_l);
    Fb_ResetRpm(&fbRight, &rpm_r);

    uint32_t start     = g_ms_ticks;
    uint32_t last_loop = start - CTRL_LOOP_MS;
    uint32_t last_rpm  = start;
    const uint32_t timeout_ms = 5000U;

    while ((g_ms_ticks - start) < timeout_ms) {
        if (Btn_CenterPressed()) { Abort_Cleanup(); return false; }

        if ((g_ms_ticks - last_loop) >= CTRL_LOOP_MS) {
            last_loop = g_ms_ticks;

            if (Fb_AvgTravelTenths(start_l, start_r) >= target_tenths) {
                break;
            }

            if (((g_ms_ticks - last_rpm) >= RPM_CTRL_MS) && ((g_ms_ticks - start) >= 150U)) {
                last_rpm = g_ms_ticks;
                int32_t cur_rpm_l = Fb_MeasureRpm(&fbLeft,  &rpm_l);
                int32_t cur_rpm_r = Fb_MeasureRpm(&fbRight, &rpm_r);
                if (!reverse) {
                    Rpm_AdaptBase(&g_fwd_left_us,  cur_rpm_l, TARGET_CRUISE_RPM);
                    Rpm_AdaptBase(&g_fwd_right_us, cur_rpm_r, TARGET_CRUISE_RPM);
                } else {
                    Rpm_AdaptBase(&g_rev_left_us,  cur_rpm_l, TARGET_CRUISE_RPM);
                    Rpm_AdaptBase(&g_rev_right_us, cur_rpm_r, TARGET_CRUISE_RPM);
                }
            }

            int16_t base_l    = reverse ? g_rev_left_us  : g_fwd_left_us;
            int16_t base_r    = reverse ? g_rev_right_us : g_fwd_right_us;
            int16_t sync_corr = Compute_Sync_Corr(start_l, start_r);

            int16_t cmd_l = (int16_t)(base_l - sync_corr);
            int16_t cmd_r = (int16_t)(base_r + sync_corr);
            if (cmd_l < 12)  cmd_l = 12;
            if (cmd_r < 12)  cmd_r = 12;
            if (cmd_l > 160) cmd_l = 160;
            if (cmd_r > 160) cmd_r = 160;

            if (reverse) Drive_Wheels((int16_t)(-cmd_l), (int16_t)(-cmd_r));
            else         Drive_Wheels(cmd_l, cmd_r);
        }
    }

    Drive_Wheels(0, 0);
    return true;
}

/** Convenience wrapper for Drive_WheelTenths_Abortable() in whole wheel degrees. */
static bool Drive_WheelDeg_Abortable(int32_t target_deg, bool reverse) {
    return Drive_WheelTenths_Abortable(target_deg * 10, reverse);
}

/**
 * Closed-loop gap alignment routine:
 *   1. Brakes at gap entry to eliminate forward/rotational momentum.
 *   2. Reverses encoder-locked straight onto the trailing tape segment, sampling
 *      lateral tape positions (x1, x2) across linear distance dd (~60 mm).
 *   3. Drives straight back to the cut edge to minimize lateral offset.
 *   4. Estimates heading error theta = atan((x1 - x2) / dd) in fixed-point math
 *      and pivots parallel before launching cleanly into the gap.
 */
static bool Gap_Align_To_Line_Abortable(void) {
    Drive_Wheels(0, 0);
    LEDs_SetShieldMask(0x81U); // Outer two shield LEDs indicate active gap alignment
    if (!Wait_Ms_Abortable(GAP_ALIGN_PAUSE_MS)) return false;

    int32_t start_l = 0, start_r = 0;
    Fb_GetPositions(&start_l, &start_r);

    RpmSample_t rpm_l, rpm_r;
    Fb_ResetRpm(&fbLeft,  &rpm_l);
    Fb_ResetRpm(&fbRight, &rpm_r);

    bool    found_tape   = false;
    int32_t found_travel = 0;
    bool    have_p1      = false;
    int32_t x1 = 0, d1 = 0;
    bool    have_p2      = false;
    int32_t x2 = 0, d2 = 0;

    uint32_t start     = g_ms_ticks;
    uint32_t last_loop = start - CTRL_LOOP_MS;
    uint32_t last_rpm  = start;

    while ((g_ms_ticks - start) < 2200U) {
        if (Btn_CenterPressed()) { Abort_Cleanup(); return false; }

        if ((g_ms_ticks - last_loop) >= CTRL_LOOP_MS) {
            last_loop = g_ms_ticks;

            int32_t travel   = Fb_AvgTravelTenths(start_l, start_r);
            int32_t x_now    = 0;
            uint8_t cnt      = 0;
            bool    seen[5];
            int32_t norm_sum = IR_Measure_Line_Pos(&x_now, &cnt, seen);
            IR_ShowOnLEDs(seen);

            if (!found_tape) {
                if ((cnt >= 1U) && (norm_sum >= 85)) {
                    found_tape   = true;
                    found_travel = travel;
                } else if (travel >= GAP_SEARCH_BACK_TENTHS) {
                    break; // No trailing tape found within search range
                }
            } else if (!have_p1) {
                if (cnt == 0U) {
                    break;
                }
                if ((travel - found_travel) >= GAP_EDGE_CLEAR_TENTHS) {
                    x1      = x_now;
                    d1      = travel;
                    have_p1 = true;
                }
            } else {
                if ((cnt == 0U) || (cnt >= 5U)) {
                    break;
                }
                x2      = x_now;
                d2      = travel;
                have_p2 = true;

                bool edge_saturated = (seen[0] && !seen[1]) || (seen[4] && !seen[3]);
                if (edge_saturated || ((travel - d1) >= GAP_SCAN_BACK_TENTHS)) {
                    break;
                }
            }

            if (((g_ms_ticks - last_rpm) >= RPM_CTRL_MS) && ((g_ms_ticks - start) >= 120U)) {
                last_rpm = g_ms_ticks;
                int32_t cur_rpm_l = Fb_MeasureRpm(&fbLeft,  &rpm_l);
                int32_t cur_rpm_r = Fb_MeasureRpm(&fbRight, &rpm_r);
                Rpm_AdaptBase(&g_rev_left_us,  cur_rpm_l, TARGET_CRUISE_RPM);
                Rpm_AdaptBase(&g_rev_right_us, cur_rpm_r, TARGET_CRUISE_RPM);
            }

            int16_t sync_corr = Compute_Sync_Corr(start_l, start_r);
            int16_t cmd_l = (int16_t)(g_rev_left_us  - sync_corr);
            int16_t cmd_r = (int16_t)(g_rev_right_us + sync_corr);
            if (cmd_l < 12)  cmd_l = 12;
            if (cmd_r < 12)  cmd_r = 12;
            if (cmd_l > 160) cmd_l = 160;
            if (cmd_r > 160) cmd_r = 160;

            Drive_Wheels((int16_t)(-cmd_l), (int16_t)(-cmd_r));
        }
    }

    Drive_Wheels(0, 0);
    int32_t backed_tenths = Fb_AvgTravelTenths(start_l, start_r);
    if (!Wait_Ms_Abortable(GAP_ALIGN_PAUSE_MS)) return false;

    if (!found_tape) {
        return true;
    }

    // Return to the cut edge before applying angular correction
    if (!Drive_WheelTenths_Abortable(backed_tenths, false)) return false;
    if (!Wait_Ms_Abortable(GAP_ALIGN_PAUSE_MS)) return false;

    if (have_p1 && have_p2) {
        int32_t delta_wheel = d2 - d1;
        // Convert wheel tenths-of-degree to linear tenths-of-mm: pi * 66 mm / 360° ~= 0.576 mm/deg
        int32_t dd_10       = (delta_wheel * 576) / 1000;

        if (dd_10 >= 150) { // Require >= 15 mm scan baseline for stable slope estimation
            int32_t dx_10  = x1 - x2; // Positive dx means nose was angled left -> pivot right
            int32_t r_1000 = (dx_10 * 1000) / dd_10;
            if (r_1000 >  1000) r_1000 =  1000;
            if (r_1000 < -1000) r_1000 = -1000;

            // Fixed-point arctangent approximation for |r| <= 1: atan(r) ~= r / (1 + 0.28 * r^2)
            int32_t denom       = 1000 + ((28 * r_1000 * r_1000) / 100000);
            int32_t rad_1000    = (r_1000 * 1000) / denom;
            int32_t chassis_deg = (rad_1000 * 573) / 10000; // rad * (180 / pi)

            if (chassis_deg >  GAP_ALIGN_MAX_DEG) chassis_deg =  GAP_ALIGN_MAX_DEG;
            if (chassis_deg < -GAP_ALIGN_MAX_DEG) chassis_deg = -GAP_ALIGN_MAX_DEG;

            if ((chassis_deg >= GAP_ALIGN_MIN_DEG) || (chassis_deg <= -GAP_ALIGN_MIN_DEG)) {
                bool    pivot_right = (chassis_deg > 0);
                int32_t abs_deg     = pivot_right ? chassis_deg : -chassis_deg;
                int32_t wheel_deg   = (abs_deg * WHEEL_DEG_PER_CHASSIS_X100) / 100;

                LEDs_SetShieldMask(pivot_right ? 0x0FU : 0xF0U);
                if (!Turn_WheelDeg_Abortable(wheel_deg, pivot_right)) return false;
                if (!Wait_Ms_Abortable(GAP_ALIGN_PAUSE_MS)) return false;
            }
        }
    }

    LEDs_SetShieldMask(0x3CU); // Middle 4 LEDs indicate encoder-locked straight gap glide
    if (!Drive_WheelTenths_Abortable(GAP_LAUNCH_PAST_TENTHS, false)) return false;
    return true;
}

/** Drives encoder-synchronized straight until debounced IR contact (20 ms) detects tape. */
static bool Drive_Until_Line_Abortable(uint32_t ignore_ms, uint32_t max_ms, bool *found_line) {
    *found_line = false;

    int32_t start_l = 0, start_r = 0;
    Fb_GetPositions(&start_l, &start_r);

    RpmSample_t rpm_l, rpm_r;
    Fb_ResetRpm(&fbLeft,  &rpm_l);
    Fb_ResetRpm(&fbRight, &rpm_r);

    int16_t park_l_us  = (int16_t)(g_fwd_left_us  + 10);
    int16_t park_r_us  = (int16_t)(g_fwd_right_us + 10);
    uint8_t line_hits  = 0;
    uint32_t start     = g_ms_ticks;
    uint32_t last_loop = start - CTRL_LOOP_MS;
    uint32_t last_rpm  = start;

    while ((g_ms_ticks - start) < max_ms) {
        if (Btn_CenterPressed()) { Abort_Cleanup(); return false; }

        if ((g_ms_ticks - last_loop) >= CTRL_LOOP_MS) {
            last_loop = g_ms_ticks;

            uint16_t raw[5];
            bool seen[5];
            uint8_t count = 0;
            IR_ReadAll(raw);
            for (int i = 0; i < 5; i++) {
                seen[i] = (raw[i] > IR_THRESH[i]);
                if (seen[i]) count++;
            }
            IR_ShowOnLEDs(seen);

            if ((g_ms_ticks - start) >= ignore_ms) {
                if (count >= 1U) {
                    if (++line_hits >= 2U) {
                        *found_line = true;
                        break;
                    }
                } else {
                    line_hits = 0;
                }
            }

            if (((g_ms_ticks - last_rpm) >= RPM_CTRL_MS) && ((g_ms_ticks - start) >= 150U)) {
                last_rpm = g_ms_ticks;
                int32_t cur_rpm_l = Fb_MeasureRpm(&fbLeft,  &rpm_l);
                int32_t cur_rpm_r = Fb_MeasureRpm(&fbRight, &rpm_r);
                Rpm_AdaptBase(&park_l_us, cur_rpm_l, PARK_DRIVE_RPM);
                Rpm_AdaptBase(&park_r_us, cur_rpm_r, PARK_DRIVE_RPM);
            }

            int16_t sync_corr = Compute_Sync_Corr(start_l, start_r);
            int16_t cmd_l = (int16_t)(park_l_us - sync_corr);
            int16_t cmd_r = (int16_t)(park_r_us + sync_corr);
            if (cmd_l < 12)  cmd_l = 12;
            if (cmd_r < 12)  cmd_r = 12;
            if (cmd_l > 160) cmd_l = 160;
            if (cmd_r > 160) cmd_r = 160;

            Drive_Wheels(cmd_l, cmd_r);
        }
    }

    Drive_Wheels(0, 0);
    return true;
}

/** Creeps the lagging wheel forward when one outer sensor contacts the End T-bar first. */
static bool Square_On_TBar_Abortable(bool *squared_ok) {
    *squared_ok = false;
    uint32_t start = g_ms_ticks;

    while ((g_ms_ticks - start) < TBAR_SQUARE_MAX_MS) {
        if (Btn_CenterPressed()) { Abort_Cleanup(); return false; }

        uint16_t raw[5];
        bool seen[5];
        IR_ReadAll(raw);
        for (int i = 0; i < 5; i++) seen[i] = (raw[i] > IR_THRESH[i]);
        IR_ShowOnLEDs(seen);

        if (seen[0] && seen[4]) {
            Drive_Wheels(0, 0);
            *squared_ok = true;
            return true;
        } else if (seen[0] && !seen[4]) {
            Drive_Wheels(g_fwd_left_us, 0);
        } else if (seen[4] && !seen[0]) {
            Drive_Wheels(0, g_fwd_right_us);
        } else {
            break;
        }
    }

    Drive_Wheels(0, 0);
    return true;
}

/**
 * Reverses onto the trailing edge of the confirmed End T-bar and anchors the first
 * contacting outer sensor while backing the opposite wheel into perpendicular alignment.
 */
static bool Back_And_Square_On_TBar_Abortable(void) {
    Drive_Wheels(0, 0);
    if (!Wait_Ms_Abortable(80U)) return false;

    int32_t start_l = 0, start_r = 0;
    Fb_GetPositions(&start_l, &start_r);

    bool hit_right = false;
    bool hit_left  = false;
    uint32_t start     = g_ms_ticks;
    uint32_t last_loop = start - CTRL_LOOP_MS;

    // 1. Reverse straight until either outer sensor detects the T-bar back edge
    while ((g_ms_ticks - start) < TBAR_BACK_FIND_MS) {
        if (Btn_CenterPressed()) { Abort_Cleanup(); return false; }

        if ((g_ms_ticks - last_loop) >= CTRL_LOOP_MS) {
            last_loop = g_ms_ticks;

            uint16_t raw[5];
            bool seen[5];
            IR_ReadAll(raw);
            for (int i = 0; i < 5; i++) seen[i] = (raw[i] > IR_THRESH[i]);
            IR_ShowOnLEDs(seen);

            if (seen[0] || seen[4]) {
                hit_right = seen[0];
                hit_left  = seen[4];
                break;
            }

            int16_t sync_corr = Compute_Sync_Corr(start_l, start_r);
            int16_t cmd_l = (int16_t)(g_rev_left_us  - sync_corr);
            int16_t cmd_r = (int16_t)(g_rev_right_us + sync_corr);
            if (cmd_l < 28)  cmd_l = 28;
            if (cmd_r < 28)  cmd_r = 28;
            if (cmd_l > 140) cmd_l = 140;
            if (cmd_r > 140) cmd_r = 140;

            Drive_Wheels((int16_t)(-cmd_l), (int16_t)(-cmd_r));
        }
    }

    Drive_Wheels(0, 0);
    if (!(hit_right || hit_left)) return true;
    if (hit_right && hit_left)    return true; // Both outer sensors hit simultaneously

    if (!Wait_Ms_Abortable(50U)) return false;

    // 2. Anchor the contacting side and reverse only the opposite wheel onto the edge
    int16_t sq_l = (int16_t)(g_rev_left_us  + 6);
    int16_t sq_r = (int16_t)(g_rev_right_us + 6);
    if (sq_l < 38)  sq_l = 38;
    if (sq_r < 38)  sq_r = 38;
    if (sq_l > 120) sq_l = 120;
    if (sq_r > 120) sq_r = 120;

    start = g_ms_ticks;
    while ((g_ms_ticks - start) < TBAR_BACK_SQUARE_MS) {
        if (Btn_CenterPressed()) { Abort_Cleanup(); return false; }

        uint16_t raw[5];
        bool seen[5];
        IR_ReadAll(raw);
        for (int i = 0; i < 5; i++) seen[i] = (raw[i] > IR_THRESH[i]);
        IR_ShowOnLEDs(seen);

        if (hit_right) {
            if (seen[4]) break;
            Drive_Wheels((int16_t)(-sq_l), 0);
        } else {
            if (seen[0]) break;
            Drive_Wheels(0, (int16_t)(-sq_r));
        }
    }

    Drive_Wheels(0, 0);
    return true;
}

/* ============================================================================
 * MAIN FINITE STATE MACHINE
 * ============================================================================ */
int main(void) {
    SystemClock_Config();         // 180 MHz SYSCLK, 90 MHz APB1/APB2 timers
    SysTick_Config(180000U);      // 1 ms system tick interrupt
    NVIC_SetPriority(SysTick_IRQn, 1);

    SSD_Init();
    TIM5_SSD_Init();              // 1 kHz 7-segment display multiplex timer
    Servo_Init();                 // TIM4 continuous-rotation drive servos (neutral 1500 us)
    HW_Init();                    // ADC3 IR array, TIM3 radar servo, TIM2 ultrasonic, LEDs, buttons
    CycleCounter_Init();          // 180 MHz DWT cycle counter for RPM measurement
    Feedback_Init();              // TIM1 input capture on PE13 (left) and PE9 (right)

    RobotState state = STATE_IDLE;

    // Control loop and course-progress state
    int32_t  last_error_x10           = 0;
    int32_t  prev_error_x10           = 0;
    int32_t  prev2_error_x10          = 0;
    int8_t   last_outer_dir           = 0;   // -1 = far left (IR5), +1 = far right (IR1), 0 = centered
    uint32_t last_outer_ms            = 0;   // Timestamp for outer-sensor corner recovery expiration
    int8_t   latched_spin             = 0;   // Latched recovery spin direction on white floor
    int8_t   last_90_dir              = 0;
    uint32_t last_90_ms               = 0;
    bool     in_gap                   = false;
    bool     gap_aligned              = false;
    uint8_t  gap_white_ticks          = 0;
    uint32_t gap_start_ms             = 0;
    uint32_t gap_rpm_ms               = 0;
    uint32_t gap_align_cooldown_until = 0;
    int32_t  gap_start_l              = 0;
    int32_t  gap_start_r              = 0;
    bool     passed_gap               = false; // Armed once the full line-break gap is traversed
    bool     was_recovering           = false;
    uint8_t  straight_streak          = 0;
    uint32_t line_rpm_ms              = 0;
    uint32_t last_ctrl_ms             = 0;
    uint32_t last_cross_ms            = 0;
    bool     open_is_right            = false;

    RpmSample_t rpm_line_l = {0}, rpm_line_r = {0};
    RpmSample_t rpm_gap_l  = {0}, rpm_gap_r  = {0};

    while (1) {
        // Global emergency stop / reset via CENTER button
        if (Btn_CenterPressed() && state != STATE_IDLE) {
            Abort_Cleanup();
            state = STATE_IDLE;
            while (Btn_CenterPressed()) { __NOP(); }
        }

        switch (state) {
        /* --------------------------------------------------------------------
         * STATE 0: IDLE (Actuators halted; live IR sensor readout on shield LEDs)
         * -------------------------------------------------------------------- */
        case STATE_IDLE: {
            Drive_Wheels(0, 0);
            uint16_t raw[5];
            bool seen[5];
            IR_ReadAll(raw);
            for (int i = 0; i < 5; i++) seen[i] = (raw[i] > IR_THRESH[i]);
            IR_ShowOnLEDs(seen);

            // UP button: Launch full autonomous course run and start stopwatch
            if (Btn_UpPressed()) {
                while (Btn_UpPressed()) { __NOP(); }
                g_fwd_left_us            = INIT_LEFT_US;
                g_fwd_right_us           = INIT_RIGHT_US;
                g_rev_left_us            = INIT_REV_US;
                g_rev_right_us           = INIT_REV_US;
                last_error_x10           = 0;
                prev_error_x10           = 0;
                prev2_error_x10          = 0;
                last_outer_dir           = 0;
                last_outer_ms            = 0;
                latched_spin             = 0;
                last_90_dir              = 0;
                last_90_ms               = 0;
                in_gap                   = false;
                gap_aligned              = false;
                gap_white_ticks          = 0;
                gap_start_ms             = 0;
                gap_align_cooldown_until = g_ms_ticks;
                passed_gap               = false;
                was_recovering           = true;
                straight_streak          = 0;
                last_ctrl_ms             = g_ms_ticks;
                last_cross_ms            = g_ms_ticks;
                line_rpm_ms              = g_ms_ticks;
                g_stopwatch_tenths       = 0;
                g_run_start_ms           = g_ms_ticks;
                g_stopwatch_running      = true;
                Fb_ResetRpm(&fbLeft,  &rpm_line_l);
                Fb_ResetRpm(&fbRight, &rpm_line_r);
                Radar_SetUs(RADAR_CENTER_US);
                LEDs_SetNucleo(false, false, false);
                state = STATE_LINE_FOLLOW;
            }
            // DOWN button: Direct entry into ultrasonic corridor & parking test mode
            else if (Btn_DownPressed()) {
                while (Btn_DownPressed()) { __NOP(); }
                g_fwd_left_us       = INIT_LEFT_US;
                g_fwd_right_us      = INIT_RIGHT_US;
                g_rev_left_us       = INIT_REV_US;
                g_rev_right_us      = INIT_REV_US;
                g_stopwatch_running = false;
                Radar_SetUs(RADAR_CENTER_US);
                state = STATE_ULTRASONIC_DECIDE;
            }
            break;
        }

        /* --------------------------------------------------------------------
         * STATE 1: LINE FOLLOWING (Split-Gain PD, 90° Pivots, Gap Alignment, T-Bar)
         * -------------------------------------------------------------------- */
        case STATE_LINE_FOLLOW: {
            if ((g_ms_ticks - last_ctrl_ms) < CTRL_LOOP_MS) {
                break;
            }
            last_ctrl_ms = g_ms_ticks;

            uint16_t raw[5];
            bool seen[5];
            IR_ReadAll(raw);

            uint8_t count = 0;
            for (int i = 0; i < 5; i++) {
                seen[i] = (raw[i] > IR_THRESH[i]);
                if (seen[i]) count++;
            }
            IR_ShowOnLEDs(seen);

            // A) Perpendicular Cross-Intersection, Skewed 90° Corner, or End T-Bar
            bool hit_bar = (count == 5U) ||
                           (passed_gap && (count >= 3U) && (seen[0] || seen[4]));

            if (hit_bar && ((g_ms_ticks - last_cross_ms) > CROSS_COOLDOWN_MS)) {
                gap_white_ticks = 0;
                gap_aligned     = false;
                uint16_t hit_raw_l   = raw[4];
                uint16_t hit_raw_r   = raw[0];
                uint32_t since_90_ms = (last_90_dir != 0) ? (g_ms_ticks - last_90_ms) : 99999U;

                if (passed_gap && !(seen[0] && seen[4])) {
                    bool squared_ok = false;
                    if (!Square_On_TBar_Abortable(&squared_ok)) { state = STATE_IDLE; break; }
                    if (!squared_ok) {
                        last_ctrl_ms   = g_ms_ticks;
                        was_recovering = true;
                        break;
                    }
                }

                uint32_t check_ms = passed_gap ? CROSS_CHECK_END_MS : CROSS_CHECK_PRE_MS;
                if (!Drive_Straight_Ms_Abortable(check_ms, false)) { state = STATE_IDLE; break; }

                IR_ReadAll(raw);
                uint8_t after_count = 0;
                for (int i = 0; i < 5; i++) {
                    seen[i] = (raw[i] > IR_THRESH[i]);
                    if (seen[i]) after_count++;
                }

                if (after_count == 0U) {
                    Drive_Wheels(0, 0);
                    g_stopwatch_running = false;

                    // Require gap traversal before confirming End T-bar on full runs;
                    // allow ultrasonic barrier check only during short standalone tests (<4.5 s).
                    bool confirmed_end = passed_gap;
                    if (!confirmed_end && ((g_ms_ticks - g_run_start_ms) < END_FALLBACK_WINDOW_MS)) {
                        uint16_t front_cm = Ultrasonic_ReadMedianCm();
                        if ((front_cm >= END_BARRIER_MIN_CM) && (front_cm <= END_BARRIER_MAX_CM)) {
                            confirmed_end = true;
                        }
                    }

                    if (confirmed_end) {
                        if (!Back_And_Square_On_TBar_Abortable()) { state = STATE_IDLE; break; }
                        LEDs_SetShieldMask(0xFFU); // All 8 shield LEDs ON = End T-bar confirmed & squared
                        LEDs_SetNucleo(false, false, true);
                        state = STATE_ULTRASONIC_DECIDE;
                        break;
                    } else {
                        // Dead-end bar prior to gap: recover as a skewed 90° corner
                        g_stopwatch_running = true;
                        LEDs_SetNucleo(false, true, false);

                        if (!Drive_Straight_Ms_Abortable(check_ms, true)) { state = STATE_IDLE; break; }
                        Drive_Wheels(0, 0);

                        IR_ReadAll(raw);
                        int32_t score_l = (int32_t)hit_raw_l + (int32_t)raw[4];
                        int32_t score_r = (int32_t)hit_raw_r + (int32_t)raw[0];

                        int8_t pivot_dir = 0;
                        if ((last_90_dir != 0) && (since_90_ms <= SAME_CORNER_MS)) {
                            pivot_dir = last_90_dir;
                        } else if ((score_l - score_r) > 400) {
                            pivot_dir = -1;
                        } else if ((score_r - score_l) > 400) {
                            pivot_dir = 1;
                        } else if ((last_90_dir != 0) && (since_90_ms < 5000U)) {
                            pivot_dir = (int8_t)(-last_90_dir);
                        } else {
                            pivot_dir = (score_l >= score_r) ? -1 : 1;
                        }

                        Drive_Matched_Pivot(pivot_dir > 0, CORNER_FWD_BOOST, CORNER_REV_TRIM);
                        if (!Wait_Ms_Abortable(260U)) { state = STATE_IDLE; break; }

                        uint32_t spin_start = g_ms_ticks;
                        while ((g_ms_ticks - spin_start) < 1200U) {
                            if (Btn_CenterPressed()) { Abort_Cleanup(); state = STATE_IDLE; break; }
                            IR_ReadAll(raw);
                            for (int i = 0; i < 5; i++) seen[i] = (raw[i] > IR_THRESH[i]);
                            IR_ShowOnLEDs(seen);
                            if (seen[2] && !seen[0] && !seen[4]) {
                                break;
                            }
                        }
                        if (state == STATE_IDLE) { break; }

                        last_90_dir     = pivot_dir;
                        last_90_ms      = g_ms_ticks;
                        last_cross_ms   = g_ms_ticks;
                        last_ctrl_ms    = g_ms_ticks;
                        last_error_x10  = 0;
                        prev_error_x10  = 0;
                        prev2_error_x10 = 0;
                        last_outer_dir  = 0;
                        latched_spin    = 0;
                        straight_streak = 0;
                        was_recovering  = true;
                        LEDs_SetNucleo(passed_gap, false, false);
                        break;
                    }
                } else {
                    // Tape continues past bar -> perpendicular cross-intersection; continue straight
                    last_cross_ms   = g_ms_ticks;
                    last_ctrl_ms    = g_ms_ticks;
                    last_error_x10  = 0;
                    prev_error_x10  = 0;
                    prev2_error_x10 = 0;
                    last_outer_dir  = 0;
                    latched_spin    = 0;
                    straight_streak = 0;
                    was_recovering  = true;
                    break;
                }
            }

            // B) All Sensors White: Corner-Overshoot Recovery vs. Closed-Loop Gap Crossing
            if (count == 0U) {
                was_recovering  = true;
                straight_streak = 0;

                if (latched_spin == 0) {
                    if ((last_outer_dir != 0) && ((g_ms_ticks - last_outer_ms) <= OUTER_RECOVER_MS)) {
                        latched_spin = last_outer_dir;
                    }
                }

                if (latched_spin < 0) {
                    in_gap          = false;
                    gap_aligned     = false;
                    gap_white_ticks = 0;
                    Drive_Matched_Pivot(false, LOST_FWD_BOOST, 0);
                } else if (latched_spin > 0) {
                    in_gap          = false;
                    gap_aligned     = false;
                    gap_white_ticks = 0;
                    Drive_Matched_Pivot(true, LOST_FWD_BOOST, 0);
                } else {
                    if (gap_white_ticks < 255U) gap_white_ticks++;

                    // Debounced white with no recent outer-edge loss -> execute closed-loop gap alignment
                    if (!gap_aligned && !passed_gap &&
                        (gap_white_ticks >= GAP_CONFIRM_TICKS) &&
                        ((int32_t)(g_ms_ticks - gap_align_cooldown_until) >= 0)) {

                        if (!Gap_Align_To_Line_Abortable()) {
                            state = STATE_IDLE;
                            break;
                        }

                        gap_aligned              = true;
                        gap_align_cooldown_until = g_ms_ticks + GAP_ALIGN_COOLDOWN_MS;
                        in_gap                   = true;
                        gap_start_ms             = g_ms_ticks;
                        gap_rpm_ms               = g_ms_ticks;
                        last_ctrl_ms             = g_ms_ticks;
                        Fb_GetPositions(&gap_start_l, &gap_start_r);
                        Fb_ResetRpm(&fbLeft,  &rpm_gap_l);
                        Fb_ResetRpm(&fbRight, &rpm_gap_r);
                        break;
                    }

                    if (!in_gap) {
                        in_gap       = true;
                        gap_start_ms = g_ms_ticks;
                        gap_rpm_ms   = g_ms_ticks;
                        Fb_GetPositions(&gap_start_l, &gap_start_r);
                        Fb_ResetRpm(&fbLeft,  &rpm_gap_l);
                        Fb_ResetRpm(&fbRight, &rpm_gap_r);
                    }

                    if (((g_ms_ticks - gap_rpm_ms) >= RPM_CTRL_MS) && ((g_ms_ticks - gap_start_ms) >= 150U)) {
                        gap_rpm_ms = g_ms_ticks;
                        int32_t cur_rpm_l = Fb_MeasureRpm(&fbLeft,  &rpm_gap_l);
                        int32_t cur_rpm_r = Fb_MeasureRpm(&fbRight, &rpm_gap_r);
                        Rpm_AdaptBase(&g_fwd_left_us,  cur_rpm_l, TARGET_CRUISE_RPM);
                        Rpm_AdaptBase(&g_fwd_right_us, cur_rpm_r, TARGET_CRUISE_RPM);
                    }

                    int16_t sync_corr = Compute_Sync_Corr(gap_start_l, gap_start_r);
                    int16_t l_cmd = (int16_t)(g_fwd_left_us  - sync_corr);
                    int16_t r_cmd = (int16_t)(g_fwd_right_us + sync_corr);
                    if (l_cmd < 12)  l_cmd = 12;
                    if (r_cmd < 12)  r_cmd = 12;
                    if (l_cmd > 160) l_cmd = 160;
                    if (r_cmd > 160) r_cmd = 160;

                    LEDs_SetShieldMask(0x3CU); // Middle 4 shield LEDs = encoder-locked straight glide
                    LEDs_SetNucleo(true, false, false);
                    Drive_Wheels(l_cmd, r_cmd);
                }
                break;
            }

            // Tape re-acquired: clear recovery state and arm End T-bar mode if gap was crossed
            latched_spin    = 0;
            gap_white_ticks = 0;
            gap_aligned     = false;
            if (in_gap) {
                if ((g_ms_ticks - gap_start_ms) >= GAP_MIN_MS) {
                    passed_gap    = true;
                    last_cross_ms = g_ms_ticks;
                }
                in_gap = false;
            }
            LEDs_SetNucleo(passed_gap, false, false);

            // C) Outer-Sensor Memory (ignores opposite-side stem grazes during active 90° pivots)
            bool active_90 = (last_90_dir != 0) && ((g_ms_ticks - last_90_ms) <= CORNER_LOCKOUT_MS);
            if (seen[4] && !seen[0]) {
                if (!active_90 || (last_90_dir < 0)) {
                    last_outer_dir = -1;
                    last_outer_ms  = g_ms_ticks;
                }
            } else if (seen[0] && !seen[4]) {
                if (!active_90 || (last_90_dir > 0)) {
                    last_outer_dir = 1;
                    last_outer_ms  = g_ms_ticks;
                }
            } else if (seen[2] && !seen[0] && !seen[4]) {
                last_outer_dir = 0;
            }

            // D) 90-Degree Corner Detection (3 contiguous sensors on one side, pre-gap only)
            if (!passed_gap) {
                if (seen[4] && seen[3] && seen[2] && !seen[0]) {
                    was_recovering  = true;
                    straight_streak = 0;
                    last_error_x10  = -250;
                    last_outer_dir  = -1;
                    last_outer_ms   = g_ms_ticks;
                    last_90_dir     = -1;
                    last_90_ms      = g_ms_ticks;
                    Drive_Matched_Pivot(false, CORNER_FWD_BOOST, CORNER_REV_TRIM); // Pivot LEFT
                    break;
                }
                if (seen[0] && seen[1] && seen[2] && !seen[4]) {
                    was_recovering  = true;
                    straight_streak = 0;
                    last_error_x10  = 250;
                    last_outer_dir  = 1;
                    last_outer_ms   = g_ms_ticks;
                    last_90_dir     = 1;
                    last_90_ms      = g_ms_ticks;
                    Drive_Matched_Pivot(true, CORNER_FWD_BOOST, CORNER_REV_TRIM); // Pivot RIGHT
                    break;
                }
            }

            // E) Split-Gain PD Line Tracking with 20 ms Smoothed Derivative
            static const int32_t weights_x10[5] = { 300, 100, 0, -100, -300 };
            int32_t weighted_sum = 0;
            int32_t norm_sum     = 0;
            for (int i = 0; i < 5; i++) {
                int32_t n = Normalize_IR(raw[i]);
                weighted_sum += n * weights_x10[i];
                norm_sum     += n;
            }

            int32_t error_x10 = (norm_sum > 0) ? (weighted_sum / norm_sum) : last_error_x10;

            // Continuously match left and right servo RPM offsets during centered straightaways
            if (seen[2] && !seen[0] && !seen[4] && (error_x10 >= -40) && (error_x10 <= 40)) {
                if (straight_streak < 255U) straight_streak++;
                if (straight_streak == 5U) {
                    line_rpm_ms = g_ms_ticks;
                    Fb_ResetRpm(&fbLeft,  &rpm_line_l);
                    Fb_ResetRpm(&fbRight, &rpm_line_r);
                } else if ((straight_streak >= 15U) && ((g_ms_ticks - line_rpm_ms) >= RPM_CTRL_MS)) {
                    line_rpm_ms = g_ms_ticks;
                    int32_t cur_rpm_l = Fb_MeasureRpm(&fbLeft,  &rpm_line_l);
                    int32_t cur_rpm_r = Fb_MeasureRpm(&fbRight, &rpm_line_r);
                    Rpm_AdaptBase(&g_fwd_left_us,  cur_rpm_l, TARGET_CRUISE_RPM);
                    Rpm_AdaptBase(&g_fwd_right_us, cur_rpm_r, TARGET_CRUISE_RPM);
                }
            } else {
                straight_streak = 0;
            }

            if (was_recovering) {
                prev_error_x10  = error_x10;
                prev2_error_x10 = error_x10;
                was_recovering  = false;
            }

            int32_t deriv_x10 = (error_x10 - prev2_error_x10) / 2;
            if (deriv_x10 >  MAX_DERIV_X10) deriv_x10 =  MAX_DERIV_X10;
            if (deriv_x10 < -MAX_DERIV_X10) deriv_x10 = -MAX_DERIV_X10;
            prev2_error_x10 = prev_error_x10;
            prev_error_x10  = error_x10;
            last_error_x10  = error_x10;

            bool outer_seen  = (seen[0] || seen[4]);
            int32_t kp       = outer_seen ? KP_OUTER_X10   : KP_MID_X10;
            int32_t kd       = outer_seen ? KD_OUTER_X10   : KD_MID_X10;
            int32_t max_corr = outer_seen ? MAX_OUTER_CORR : MAX_MID_CORR;

            int32_t correction = ((kp * error_x10) + (kd * deriv_x10)) / 100;
            if (correction >  max_corr) correction =  max_corr;
            if (correction < -max_corr) correction = -max_corr;

            int16_t left_spd  = (int16_t)(g_fwd_left_us  + correction);
            int16_t right_spd = (int16_t)(g_fwd_right_us - correction);

            // Enforce minimum wheel drive on straights to avoid entering servo stop deadband
            if (!outer_seen) {
                int16_t min_l = (int16_t)(g_fwd_left_us  / 2);
                int16_t min_r = (int16_t)(g_fwd_right_us / 2);
                if (min_l < 18) min_l = 18;
                if (min_r < 18) min_r = 18;
                if (left_spd  < min_l) left_spd  = min_l;
                if (right_spd < min_r) right_spd = min_r;
            }

            Drive_Wheels(left_spd, right_spd);
            break;
        }

        /* --------------------------------------------------------------------
         * STATE 2: ULTRASONIC CORRIDOR SELECTION (2-Angle Symmetric Sweep)
         * -------------------------------------------------------------------- */
        case STATE_ULTRASONIC_DECIDE: {
            Drive_Wheels(0, 0);
            if (!Wait_Ms_Abortable(250U)) { state = STATE_IDLE; break; }

#if RADAR_SWAP_LR
            uint16_t left_near  = (uint16_t)(RADAR_CENTER_US - RADAR_OFFSET_NEAR);
            uint16_t left_far   = (uint16_t)(RADAR_CENTER_US - RADAR_OFFSET_FAR);
            uint16_t right_near = (uint16_t)(RADAR_CENTER_US + RADAR_OFFSET_NEAR);
            uint16_t right_far  = (uint16_t)(RADAR_CENTER_US + RADAR_OFFSET_FAR);
#else
            uint16_t left_near  = (uint16_t)(RADAR_CENTER_US + RADAR_OFFSET_NEAR);
            uint16_t left_far   = (uint16_t)(RADAR_CENTER_US + RADAR_OFFSET_FAR);
            uint16_t right_near = (uint16_t)(RADAR_CENTER_US - RADAR_OFFSET_NEAR);
            uint16_t right_far  = (uint16_t)(RADAR_CENTER_US - RADAR_OFFSET_FAR);
#endif
            bool aborted = false;

            // Sweep LEFT corridor (left 4 shield LEDs active)
            LEDs_SetShieldMask(0xF0U);
            uint16_t dist_left = Scan_Side_MinCm(left_near, left_far, &aborted);
            if (aborted) { state = STATE_IDLE; break; }

            // Sweep RIGHT corridor (right 4 shield LEDs active)
            LEDs_SetShieldMask(0x0FU);
            uint16_t dist_right = Scan_Side_MinCm(right_near, right_far, &aborted);
            if (aborted) { state = STATE_IDLE; break; }

            // Re-center ultrasonic servo
            Radar_SetUs(RADAR_CENTER_US);
            if (!Wait_Ms_Abortable(300U)) { state = STATE_IDLE; break; }

            // Select the open corridor (greater measured clearance) and pivot ~45°
            open_is_right = (dist_right > dist_left);
            LEDs_SetShieldMask(open_is_right ? 0x0FU : 0xF0U);

            int32_t turn45_deg = open_is_right ? TURN_45_RIGHT_WHEEL_DEG : TURN_45_LEFT_WHEEL_DEG;
            if (!Turn_WheelDeg_Abortable(turn45_deg, open_is_right)) {
                state = STATE_IDLE;
                break;
            }
            if (!Wait_Ms_Abortable(150U)) { state = STATE_IDLE; break; }

            state = STATE_PARK_REVERSE;
            break;
        }

        /* --------------------------------------------------------------------
         * STATE 3: CORRIDOR TRANSIT -> BORDER DETECTION -> 180° -> REVERSE PARK
         * -------------------------------------------------------------------- */
        case STATE_PARK_REVERSE: {
            bool found_line = false;
            if (!Drive_Until_Line_Abortable(PARK_IGNORE_LINE_MS, PARK_MAX_DRIVE_MS, &found_line)) {
                state = STATE_IDLE;
                break;
            }

            if (found_line) {
                LEDs_SetShieldMask(0xAAU); // Alternating LEDs confirm parking-bay border hit
                if (!Wait_Ms_Abortable(150U)) { state = STATE_IDLE; break; }

                if (PAST_LINE_WHEEL_DEG > 0) {
                    if (!Drive_WheelDeg_Abortable(PAST_LINE_WHEEL_DEG, false)) {
                        state = STATE_IDLE;
                        break;
                    }
                    if (!Wait_Ms_Abortable(150U)) { state = STATE_IDLE; break; }
                }

                // Encoder-measured 180° in-place turnaround
                if (!Turn_WheelDeg_Abortable(TURN_180_WHEEL_DEG, open_is_right)) {
                    state = STATE_IDLE;
                    break;
                }
                if (!Wait_Ms_Abortable(150U)) { state = STATE_IDLE; break; }

                // Encoder-measured reverse entry into the parking triangle
                if (!Drive_WheelDeg_Abortable(PARK_REVERSE_WHEEL_DEG, true)) {
                    state = STATE_IDLE;
                    break;
                }
            }

            state = STATE_DONE_CELEBRATE;
            break;
        }

        /* --------------------------------------------------------------------
         * STATE 4: COMPLETION LED SEQUENCE
         * -------------------------------------------------------------------- */
        case STATE_DONE_CELEBRATE: {
            Drive_Wheels(0, 0);
            uint8_t step = (uint8_t)((g_ms_ticks / 80U) % 14U);
            uint8_t pos  = (step < 8U) ? step : (uint8_t)(14U - step);
            LEDs_SetShieldMask((uint8_t)(1U << pos));

            bool blink = ((g_ms_ticks / 200U) & 1U) != 0U;
            LEDs_SetNucleo(blink, !blink, blink);
            break;
        }
        }
    }
}

/* ============================================================================
 * INTERRUPT SERVICE ROUTINES
 * ============================================================================ */

/** TIM1 capture ISR: decodes Parallax Feedback 360° PWM edges for both wheels. */
void TIM1_CC_IRQHandler(void) {
    uint32_t sr = TIM1->SR;
    if (sr & TIM_SR_CC3IF) Fb_Rising (&fbLeft,  (uint16_t)TIM1->CCR3);
    if (sr & TIM_SR_CC4IF) Fb_Falling(&fbLeft,  (uint16_t)TIM1->CCR4);
    if (sr & TIM_SR_CC1IF) Fb_Rising (&fbRight, (uint16_t)TIM1->CCR1);
    if (sr & TIM_SR_CC2IF) Fb_Falling(&fbRight, (uint16_t)TIM1->CCR2);
    TIM1->SR = ~(TIM_SR_CC1OF | TIM_SR_CC2OF | TIM_SR_CC3OF | TIM_SR_CC4OF);
}

/** SysTick ISR (1 kHz): drives millisecond timing and 0.1 s stopwatch updates. */
void SysTick_Handler(void) {
    g_ms_ticks++;
    if (g_stopwatch_running) {
        uint32_t elapsed_tenths = (g_ms_ticks - g_run_start_ms) / 100U;
        if (elapsed_tenths > 9999U) elapsed_tenths = 9999U;
        g_stopwatch_tenths = (uint16_t)elapsed_tenths;
    }
}

/** TIM5 ISR (1 kHz): multiplexes the 4-digit 7-segment stopwatch display. */
void TIM5_IRQHandler(void) {
    if (TIM5->SR & TIM_SR_UIF) {
        TIM5->SR &= ~TIM_SR_UIF;
        SSD_UpdateDigit(g_stopwatch_tenths);
    }
}