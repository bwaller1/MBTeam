#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "ch.h"
#include "hal.h"
#include "memory_protection.h"
#include <main.h>
#include "leds.h"
#include "spi_comm.h"
#include "sensors/proximity.h"
#include "motors.h"

messagebus_t bus;
MUTEX_DECL(bus_lock);
CONDVAR_DECL(bus_condvar);

// Increased thresholds to prevent "grazing" the wall
#define WALL_THRESHOLD 500
#define FRONT_THRESHOLD 600
#define MAX_SPEED 500

int main(void) {
    halInit();
    chSysInit();
    messagebus_init(&bus, &bus_lock, &bus_condvar);

    motors_init();
    proximity_start(0);
    calibrate_ir();
    spi_comm_start();
    clear_leds();

    int prox[8];

    while(1) {
        // 1. Read sensors
        for(int i = 0; i < 8; i++) {
            prox[i] = get_calibrated_prox(i);
        }

        // Logic Groups: 0/7 are front, 1/2 are front-right, 5/6 are front-left
        int front = (prox[0] + prox[7]) / 2;
        int left_side = (prox[5] + prox[6]);
        int right_side = (prox[1] + prox[2]);

        // 2. DEFAULT STATE: Move Forward (Exploration)
        int left_speed = MAX_SPEED;
        int right_speed = MAX_SPEED;
        set_rgb_led(LED2, 0, 10, 0); // Green for "Searching"
        set_led(LED1, 0);

        // 3. COLLISION AVOIDANCE & ESCAPE
        if(front > FRONT_THRESHOLD || left_side > WALL_THRESHOLD || right_side > WALL_THRESHOLD) {

            set_rgb_led(LED2, 10, 0, 0); // Red for "Action"
            set_led(LED1, 1);

            if (front > FRONT_THRESHOLD) {
                // HARD SPIN: Robot is facing a wall.
                // We must turn and SLEEP so it actually completes the turn.
                if (left_side > right_side) {
                    left_motor_set_speed(MAX_SPEED/2);
                    right_motor_set_speed(-MAX_SPEED/2);
                } else {
                    left_motor_set_speed(-MAX_SPEED/2);
                    right_motor_set_speed(MAX_SPEED/2);
                }
                // Random duration (300-700ms) breaks the "looping" behavior
                chThdSleepMilliseconds(300 + (rand() % 400));
                continue; // Skip the rest of the loop to re-read sensors after turn
            }
            else if (left_side > WALL_THRESHOLD) {
                // VEER RIGHT: Avoid left wall
                left_speed = MAX_SPEED;
                right_speed = -MAX_SPEED / 2;
            }
            else if (right_side > WALL_THRESHOLD) {
                // VEER LEFT: Avoid right wall
                left_speed = -MAX_SPEED / 2;
                right_speed = MAX_SPEED;
            }
        } else {
            // 4. SMART EXPLORATION (Avoid Wall Following)
            // Every so often, apply a tiny speed difference to "drift" toward the center
            if (rand() % 100 < 5) {
                left_speed -= (rand() % 200);
            }
        }

        // 5. Apply speeds and wait
        left_motor_set_speed(left_speed);
        right_motor_set_speed(right_speed);
        chThdSleepMilliseconds(20);
    }
}
