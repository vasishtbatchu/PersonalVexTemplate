// ============================================================================
// vex.h -- master include. Every .cpp includes just this.
// ============================================================================
#pragma once

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <deque>
#include <chrono>
#include <vector>
#include <cmath>
#include <algorithm>
#include <functional>

#include "v5.h"
#include "v5_vcs.h"

using namespace vex;

// Project modules (dependency order)
#include "util.h"

#include "PID.h"

#include "robot-config.h"
#include "tracking.h"
#include "motion.h"
#include "controls.h"
#include "manipulator.h"
#include "autons.h"
#include "ui.h"

// ----------------------------------------------------------------------------
// rotation_V2: rotation sensor wrapper with a background task that caches the
// angle at a configurable refresh rate.
// ----------------------------------------------------------------------------
class rotation_V2 {
private:
    const int port_index;
    const int update_interval_ms;

    // Volatile variable for thread-safe caching
    volatile double current_angle_cache;

    // The internal sensor instance that is accessed by the task
    rotation sensor_ref;

    // The separate task handle
    task update_task_handle;

    static int update_task_callback(void* context) {
        rotation_V2* instance = static_cast<rotation_V2*>(context);
        while (true) {
            double new_angle = instance->sensor_ref.angle(rotationUnits::deg);
            instance->current_angle_cache = new_angle;
            task::sleep(instance->update_interval_ms);
        }
        return 0;
    }

public:
    /**
     * @brief Constructor for the custom rate-controlled rotation sensor.
     * @param index The VEX V5 smart port (1-21).
     * @param update_ms The desired refresh rate (e.g., 5 or 10 milliseconds).
     */
    rotation_V2(int32_t index, int32_t update_ms)
        : port_index(index), update_interval_ms(update_ms), current_angle_cache(0.0),
          sensor_ref(index) {
        current_angle_cache = sensor_ref.angle(rotationUnits::deg);
        update_task_handle = task(update_task_callback, this);
    }

    ~rotation_V2() {
        update_task_handle.stop();
    }

    /** @brief Returns the most recently cached angle value. */
    double angle(rotationUnits units = rotationUnits::deg) const {
        if (units == rotationUnits::deg) {
            return current_angle_cache;
        } else if (units == rotationUnits::rev) {
            return current_angle_cache / 360.0;
        } else if (units == rotationUnits::raw) {
            return current_angle_cache * (4096.0 / 360.0);
        }
        return current_angle_cache;
    }

    /** @brief Resets the sensor's current position to 0.0 (atomic). */
    void resetPosition() {
        update_task_handle.suspend();
        sensor_ref.resetPosition();
        current_angle_cache = 0.0;
        update_task_handle.resume();
    }

    /** @brief Sets the sensor's current position to a specific value (atomic). */
    void setPosition(double value, rotationUnits units = rotationUnits::deg) {
        update_task_handle.suspend();
        sensor_ref.setPosition(value, units);
        current_angle_cache = sensor_ref.angle(rotationUnits::deg);
        update_task_handle.resume();
    }
};

#define waitUntil(condition)                                                   \
  do {                                                                         \
    wait(5, msec);                                                             \
  } while (!(condition))

#define repeat(iterations)                                                     \
  for (int iterator = 0; iterator < iterations; iterator++)


#define waitUntilTimeout(condition, timeout_ms)                                \
  do {                                                                         \
    int _t0 = (int)Brain.timer(msec);                                          \
    do {                                                                       \
      wait(5, msec);                                                           \
    } while (!(condition) && ((int)Brain.timer(msec) - _t0) < (timeout_ms));   \
  } while (0)