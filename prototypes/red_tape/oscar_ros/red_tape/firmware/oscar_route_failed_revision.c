// OSCAR_V1 autonomous prototype for Ethan's Nov 16 pin map.
// Build with Ethan's diag.c + quadrature_encoder.pio.
// OUTPUTS DISABLED BY DEFAULT. Enable only after wheels-off-ground checks.
#include "oscar_hw.h"
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

#ifndef OSCAR_ENABLE_MOTOR_OUTPUT
#define OSCAR_ENABLE_MOTOR_OUTPUT 0
#endif
#define PWM_FREQ_HZ 20000u
#define CMD_TIMEOUT_MS 250u
#define TELEMETRY_PERIOD_MS 100u
#define HELLO_PERIOD_MS 500u
#define WHEEL_SPEED_LIMIT_M_S 0.50f // prototype, not measured
#define ROTATION_ARM_M 0.20f // (wheelbase+track)/2, provisional
#define MAX_VX 0.15f
#define MAX_VY 0.00f // rear-only encoder localization: no strafe
#define MAX_WZ 0.40f
#define MOTOR_V_RATED_LOCAL 12.0f

#define CONTROL_PERIOD_MS 25u
#define CONTROL_TRACK_M 0.20f
#define VELOCITY_DEADBAND 0.005f
#define MIN_MOTOR_COMMAND 0.16f
#define MAX_MOTOR_COMMAND 0.40f
#define VELOCITY_KP 0.80f
#define VELOCITY_KI 0.50f
#define VELOCITY_STALL_MS 2000u


//Route calibration
#define COUNTS_PER_REV 2464.0f
#define WHEEL_DIAMETER_M 0.080f
#define TRACK_WIDTH_M 0.40f
#define PI_VALUE 3.14159265359f

#define FIRST_DISTANCE_M 1.8288f
#define SECOND_DISTANCE_M 3.6576f

#define DRIVE_DUTY 0.30f
#define TURN_DUTY 0.16f

#define ROUTE_STALL_MS 2000u
#define ROUTE_SETTLE_MS 500u

typedef struct { uint in1, in2; bool invert; } motor_t;
static const motor_t motors[4] = {
    {FL_IN1, FL_IN2, true},
    {FR_IN1, FR_IN2, false},
    {RL_IN1, RL_IN2, true}, // requires Ethan's physical validation
    {RR_IN1, RR_IN2, false}
};
static uint16_t pwm_full;
static bool armed = false;
static uint32_t last_vel_ms;

static float targetSpeed[2] = {0.0f, 0.0f};
static float measuredSpeed[2] = {0.0f, 0.0f};
static float integralError[2] = {0.0f, 0.0f};

static int32_t previousCount[2];
static uint32_t lastControlTime;
static uint32_t lastProgressTime[2];
static bool velocityRunning = false;

static uint32_t reversalTime[2] = {0, 0};
#define REVERSAL_SETTLE_MS 300u


void diag_init(void);
void diag_poll(void);
int32_t diag_count(int index);
float diag_pack_v(void);

static void all_idle(void) {
    for (int i = 0; i < 4; i++) {
        gpio_init(motors[i].in1);
        gpio_put(motors[i].in1, 0);
        gpio_set_dir(motors[i].in1, GPIO_OUT);
        gpio_init(motors[i].in2);
        gpio_put(motors[i].in2, 0);
        gpio_set_dir(motors[i].in2, GPIO_OUT);
    }
}
static void pwm_init_motors(void) {
#if OSCAR_ENABLE_MOTOR_OUTPUT
    for (int i = 0; i < 4; i++) {
        uint slice = pwm_gpio_to_slice_num(motors[i].in1);
        pwm_set_clkdiv(slice, 1.0f);
        pwm_set_wrap(slice, pwm_full - 1);
        pwm_set_both_levels(slice, 0, 0);
        pwm_set_enabled(slice, true);
        gpio_set_function(motors[i].in1, GPIO_FUNC_PWM);
        gpio_set_function(motors[i].in2, GPIO_FUNC_PWM);
    }
#endif
}
static void motor_write(int index, float command) {
#if OSCAR_ENABLE_MOTOR_OUTPUT
    const motor_t *m = &motors[index];
    command = fmaxf(-1.0f, fminf(1.0f, command));
    if (m->invert) command = -command;
    float battery = diag_pack_v();
    float cap = (battery >= 9.0f && battery <= 17.5f) ? fminf(1.0f, MOTOR_V_RATED_LOCAL/battery) : 0.70f;
    uint16_t duty = (uint16_t)(fabsf(command) * cap * pwm_full + 0.5f);
    uint drive = command >= 0 ? m->in1 : m->in2;
    uint other = command >= 0 ? m->in2 : m->in1;
    if (!duty) {
        pwm_set_chan_level(pwm_gpio_to_slice_num(m->in1), pwm_gpio_to_channel(m->in1), 0);
        pwm_set_chan_level(pwm_gpio_to_slice_num(m->in2), pwm_gpio_to_channel(m->in2), 0);
    } else { // Ethan's slow-decay PWM mode
        pwm_set_chan_level(pwm_gpio_to_slice_num(drive), pwm_gpio_to_channel(drive), pwm_full);
        pwm_set_chan_level(pwm_gpio_to_slice_num(other), pwm_gpio_to_channel(other), pwm_full-duty);
    }
#else
    (void)index; (void)command;
#endif
}
static void stop(void) {
    for (int i = 0; i < 4; i++)
        motor_write(i, 0.0f);

    for (int i = 0; i < 2; i++) {
        targetSpeed[i] = 0.0f;
        measuredSpeed[i] = 0.0f;
        integralError[i] = 0.0f;
    }

    velocityRunning = false;
}

static bool valid_velocity(float vx, float vy, float wz) {
    return isfinite(vx) && isfinite(vy) && isfinite(wz) &&
           fabsf(vx) <= MAX_VX && fabsf(vy) <= MAX_VY && fabsf(wz) <= MAX_WZ;
}
//Convert body velocity to rear-wheel velocity targets
static void apply_velocity(float vx, float vy, float wz) {
    (void)vy;

    if (fabsf(vx) < VELOCITY_DEADBAND &&
        fabsf(wz) < VELOCITY_DEADBAND) {
        stop();
        return;
    }

    float requested[2] = {
        vx + CONTROL_TRACK_M * wz / 2.0f,
        vx - CONTROL_TRACK_M * wz / 2.0f
    };

    uint32_t now = to_ms_since_boot(get_absolute_time());

    if (!velocityRunning) {
        lastControlTime = now;

        for (int i = 0; i < 2; i++) {
            previousCount[i] = diag_count(i);
            lastProgressTime[i] = now;
            integralError[i] = 0.0f;
            measuredSpeed[i] = 0.0f;
        }

        velocityRunning = true;
    }

    for (int i = 0; i < 2; i++) {
        if (requested[i] * targetSpeed[i] < 0.0f ||
            fabsf(targetSpeed[i]) < VELOCITY_DEADBAND) {
            integralError[i] = 0.0f;
            lastProgressTime[i] = now;
        }

        if (requested[i] * targetSpeed[i] < 0.0f) {
            reversalTime[i] = now;
            measuredSpeed[i] = 0.0f;
            integralError[i] = 0.0f;
        }

        targetSpeed[i] = requested[i];
    }

    motor_write(0, 0.0f);
    motor_write(1, 0.0f);
}

//Closed-loop rear-wheel speed control
static void updateVelocity(uint32_t now) {
    if (!armed || !velocityRunning)
        return;

    uint32_t elapsed = now - lastControlTime;

    if (elapsed < CONTROL_PERIOD_MS)
        return;

    float dt = elapsed / 1000.0f;
    lastControlTime = now;

    const float metersPerCount =
        PI_VALUE * WHEEL_DIAMETER_M / COUNTS_PER_REV;

    //Encoder 0 corresponds to motor 2
    //Encoder 1 corresponds to motor 3
    const int motorIndex[2] = {2, 3};

    for (int i = 0; i < 2; i++) {
        int32_t count = diag_count(i);
        int32_t delta = count - previousCount[i];
        previousCount[i] = count;

        float rawSpeed = delta * metersPerCount / dt;

        measuredSpeed[i] =
            0.65f * measuredSpeed[i] + 0.35f * rawSpeed;

        float target = targetSpeed[i];

        if (reversalTime[i] != 0 &&
            now - reversalTime[i] < REVERSAL_SETTLE_MS) {
            motor_write(motorIndex[i], 0.0f);
            integralError[i] = 0.0f;
            lastProgressTime[i] = now;
            continue;
        }

        reversalTime[i] = 0;


        if (fabsf(target) < VELOCITY_DEADBAND) {
            motor_write(motorIndex[i], 0.0f);
            integralError[i] = 0.0f;
            lastProgressTime[i] = now;
            continue;
        }

        float direction = target > 0.0f ? 1.0f : -1.0f;

        if (delta * direction > 0)
            lastProgressTime[i] = now;

        //Disarm if encoder movement opposes commanded movement
        if (measuredSpeed[i] * direction < -0.04f) {
            stop();
            armed = false;
            puts("ERR ENCODER_DIRECTION");
            return;
        }

        //Disarm if a commanded wheel remains stationary
        if (fabsf(target) >= 0.03f &&
            now - lastProgressTime[i] > VELOCITY_STALL_MS) {
            stop();
            armed = false;
            puts("ERR ENCODER_STALL");
            return;
        }

        float error =
            fabsf(target) - measuredSpeed[i] * direction;

        float feedforward =
            MIN_MOTOR_COMMAND +
            0.14f * fabsf(target) / MAX_VX;

        float candidate =
            integralError[i] + error * dt;

        candidate = fmaxf(-0.25f, fminf(0.25f, candidate));

        float output =
            feedforward +
            VELOCITY_KP * error +
            VELOCITY_KI * candidate;

        //Prevent integral windup
        if ((output >= 0.0f && output <= MAX_MOTOR_COMMAND) ||
            (output > MAX_MOTOR_COMMAND && error < 0.0f) ||
            (output < 0.0f && error > 0.0f)) {
            integralError[i] = candidate;
        }

        output =
            feedforward +
            VELOCITY_KP * error +
            VELOCITY_KI * integralError[i];

        output = fmaxf(
            0.0f,
            fminf(MAX_MOTOR_COMMAND, output)
        );

        motor_write(motorIndex[i], output * direction);
    }
}

//Predefined route states
typedef enum {
    ROUTE_IDLE,
    ROUTE_FORWARD_1,
    ROUTE_RIGHT,
    ROUTE_FORWARD_2,
    ROUTE_COMPLETE,
    ROUTE_ABORTED
} route_state_t;

static route_state_t routeState = ROUTE_IDLE;
static int32_t startLeft, startRight;
static int32_t previousLeft, previousRight;
static int32_t targetLeft, targetRight;
static uint32_t stageStart;
static uint32_t leftProgressTime, rightProgressTime;
static uint32_t settleStart;
static bool settling = false;

static bool routeActive(void) {
    return routeState == ROUTE_FORWARD_1 ||
           routeState == ROUTE_RIGHT ||
           routeState == ROUTE_FORWARD_2;
}

//Convert distance into encoder counts
static int32_t distanceCounts(float distance) {
    return (int32_t)lroundf(
        distance * COUNTS_PER_REV /
        (PI_VALUE * WHEEL_DIAMETER_M)
    );
}

static void abortRoute(const char *reason) {
    stop();
    armed = false;
    settling = false;
    routeState = ROUTE_ABORTED;
    printf("ROUTE_ABORTED %s\n", reason);
}

static void beginStage(route_state_t state, uint32_t now) {
    stop();
    routeState = state;

    startLeft = diag_count(0);
    startRight = diag_count(1);

    previousLeft = 0;
    previousRight = 0;

    stageStart = now;
    leftProgressTime = now;
    rightProgressTime = now;
    settling = false;

    switch (state) {
        case ROUTE_FORWARD_1:
            targetLeft = distanceCounts(FIRST_DISTANCE_M);
            targetRight = targetLeft;
            puts("ROUTE_STAGE FORWARD_1");
            break;

        case ROUTE_RIGHT:
            targetLeft = distanceCounts(
                PI_VALUE * TRACK_WIDTH_M / 8.0f
            );
            targetRight = -targetLeft;
            puts("ROUTE_STAGE RIGHT");
            break;

        case ROUTE_FORWARD_2:
            targetLeft = distanceCounts(SECOND_DISTANCE_M);
            targetRight = targetLeft;
            puts("ROUTE_STAGE FORWARD_2");
            break;

        default:
            break;
    }
}

//Execute route using rear encoder feedback
static void updateRoute(uint32_t now) {
    if (!routeActive()) return;

    if (!armed) {
        abortRoute("DISARMED");
        return;
    }

    if (settling) {
        if ((uint32_t)(now - settleStart) < ROUTE_SETTLE_MS)
            return;

        if (routeState == ROUTE_FORWARD_1) {
            beginStage(ROUTE_RIGHT, now);
        } else if (routeState == ROUTE_RIGHT) {
            beginStage(ROUTE_FORWARD_2, now);
        } else {
            stop();
            armed = false;
            routeState = ROUTE_COMPLETE;
            settling = false;
            puts("ROUTE_COMPLETE");
        }
        return;
    }

    uint32_t stageLimit =
        routeState == ROUTE_RIGHT ? 25000u : 120000u;

    if ((uint32_t)(now - stageStart) > stageLimit) {
        abortRoute("STAGE_TIMEOUT");
        return;
    }

    int32_t directionLeft = targetLeft >= 0 ? 1 : -1;
    int32_t directionRight = targetRight >= 0 ? 1 : -1;

    int32_t left = (diag_count(0) - startLeft)
                   * directionLeft;

    int32_t right = (diag_count(1) - startRight)
                    * directionRight;

    bool leftDone = left >= abs(targetLeft);
    bool rightDone = right >= abs(targetRight);

    //Stop if an encoder moves in the wrong direction
    if (left < -100 || right < -100) {
        abortRoute("ENCODER_DIRECTION");
        return;
    }

    if (left > previousLeft + 2) {
        previousLeft = left;
        leftProgressTime = now;
    }

    if (right > previousRight + 2) {
        previousRight = right;
        rightProgressTime = now;
    }

    //Stop if either commanded wheel fails to move
    if ((!leftDone &&
         (uint32_t)(now-leftProgressTime) > ROUTE_STALL_MS) ||
        (!rightDone &&
         (uint32_t)(now-rightProgressTime) > ROUTE_STALL_MS)) {
        abortRoute("ENCODER_STALL");
        return;
    }

    if (leftDone && rightDone) {
        stop();
        settling = true;
        settleStart = now;
        return;
    }

    float duty = routeState == ROUTE_RIGHT
                 ? TURN_DUTY : DRIVE_DUTY;

    //Keep front motors inactive
    motor_write(0, 0.0f);
    motor_write(1, 0.0f);

    //Drive each rear wheel until its target is reached
    //Match the observed motor-to-encoder channel association
    //Encoder synchronization
    float error = (float)left - (float)right;
    //Stronger encoder synchronization on second forward drive
    float gain = (routeState == ROUTE_FORWARD_2) ? 0.00075f : 0.0005f;
    float correction = error * gain;

    correction = fmaxf(-0.10f, fminf(0.10f, correction));

    float leftDuty = duty - correction;
    float rightDuty = duty + correction;

    leftDuty = fmaxf(0.0f, fminf(0.40f, leftDuty));
    rightDuty = fmaxf(0.0f, fminf(0.40f, rightDuty));

    motor_write(2, rightDone ? 0.0f : rightDuty * directionRight);
    motor_write(3, leftDone ? 0.0f : leftDuty * directionLeft);
}

static void handle_line(char *line) {
    uint32_t now = to_ms_since_boot(get_absolute_time());


    if (!strcmp(line, "ROUTE_CHECK")) {
#if OSCAR_ENABLE_MOTOR_OUTPUT
        if (!armed && !routeActive()) {
            puts("ROUTE_READY V1");
        } else {
            puts("ERR ROUTE_BUSY");
        }
#else
        puts("ERR MOTOR_OUTPUT_DISABLED");
#endif
        return;
    }

    if (!strcmp(line, "KEEPALIVE")) {
        if (routeActive() && armed)
            last_vel_ms = now;
        return;
    }

    if (!strcmp(line, "ROUTE_START")) {
#if OSCAR_ENABLE_MOTOR_OUTPUT
        if (armed || routeActive()) {
            puts("ERR ROUTE_BUSY");
            return;
        }

        armed = true;
        last_vel_ms = now;
        beginStage(ROUTE_FORWARD_1, now);
#else
        puts("ERR MOTOR_OUTPUT_DISABLED");
#endif
        return;
    }

    if (routeActive()) {
        if (!strcmp(line, "STOP") ||
            !strcmp(line, "DISARM")) {
            abortRoute("HOST_STOP");
        } else if (!strcmp(line, "PING")) {
            puts("HELLO OSCAR_V1");
        } else {
            abortRoute("UNEXPECTED_COMMAND");
        }
        return;
    }

    if (!strcmp(line, "DISARM")) {
        stop(); armed = false; puts("OK DISARM"); return;
    }
    if (!strcmp(line, "STOP")) { stop(); puts("OK STOP"); return; }
    if (!strcmp(line, "ARM")) {
        stop(); armed = true; last_vel_ms = to_ms_since_boot(get_absolute_time());
        puts("OK ARM"); return;
    }
    if (!strncmp(line, "VEL ", 4)) {
        float vx, vy, wz;
        char extra;
        if (sscanf(line + 4, "%f %f %f %c", &vx, &vy, &wz, &extra) != 3 ||
            !valid_velocity(vx, vy, wz) || !armed) {
            stop(); armed = false; puts("ERR VEL"); return;
        }
        last_vel_ms = to_ms_since_boot(get_absolute_time());
        apply_velocity(vx, vy, wz);
        return;
    }
    if (!strcmp(line, "PING")) { puts("HELLO OSCAR_V1"); return; }
    stop(); armed = false; puts("ERR UNKNOWN");
}
int main(void) {
    all_idle(); // both inputs low before UART or ADC
    pwm_full = (uint16_t)(clock_get_hz(clk_sys)/PWM_FREQ_HZ);
    stdio_init_all(); // CMake target enables UART stdio and disables USB stdio
    diag_init(); // Ethan's existing PIO encoder/ADC logic
    pwm_init_motors();
    last_vel_ms = to_ms_since_boot(get_absolute_time());
    uint32_t last_enc = last_vel_ms, last_hello = last_vel_ms;
    char line[96]; size_t len = 0;
    puts("HELLO OSCAR_V1");
    while (1) {
        diag_poll();
        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (armed && (uint32_t)(now - last_vel_ms) > CMD_TIMEOUT_MS) {
            if (routeActive()) {
                abortRoute("WATCHDOG");
            } else {
                stop();
                armed = false;
                puts("ERR TIMEOUT");
            }
        }
        if ((uint32_t)(now-last_hello) >= HELLO_PERIOD_MS) {
            last_hello = now; puts("HELLO OSCAR_V1");
        }
        if ((uint32_t)(now-last_enc) >= TELEMETRY_PERIOD_MS) {
            last_enc = now;
            printf("ENC %ld %ld\n", (long)diag_count(0), (long)diag_count(1));
        }
        updateRoute(now);

        if (!routeActive())
            updateVelocity(now);


        int c = getchar_timeout_us(0);
        if (c == PICO_ERROR_TIMEOUT) { sleep_ms(1); continue; }
        if (c == '\n' || c == '\r') {
            if (len) { line[len] = '\0'; handle_line(line); len = 0; }
        } else if (c >= 32 && c <= 126 && len + 1 < sizeof(line)) {
            line[len++] = (char)c;
        } else { len = 0; stop(); armed = false; }
    }
}
