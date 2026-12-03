#pragma once

// Thread-safe task-context API. Initializes inactive outputs and the background
// service. Returns false until both axes have a valid commissioned configuration.
bool motors_init(void);

// Explicitly start sequential AZ/ALT referencing from a safe starting corridor.
void motors_home(void);
bool motors_is_homed(void);

// AZ [0, 360], with 360 equivalent to 0. Uses the nearest allowed equivalent
// within the unwrapped mechanical window. ALT 0 = down, 90 = horizon,
// 180 = zenith. Both angles must be valid for the command to take effect.
bool motors_set_target(double az, double alt);

// True once both commanded positions are reached and STEP is low.
bool motors_is_target_reached(void);

// Estimated mount angles in degrees. Both return NaN without a reference.
double motors_get_current_az(void);
double motors_get_current_alt(void);

// Immediate stop. Holding preserves a completed reference. Releasing the
// drivers or interrupting homing invalidates both position estimates.
void motors_stop(bool hold);
