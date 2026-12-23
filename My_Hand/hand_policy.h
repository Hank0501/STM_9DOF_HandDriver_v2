#ifndef HAND_POLICY_H
#define HAND_POLICY_H

/* Build the entire target with the same overrides. Bench only until qualified.
 * 0 = stop on first failure, 1 = idle, 3 = idle + position, 7 = all modes.
 * All fingers must be allowed, including on the preceding output cycle. */
#ifndef HAND_COMM_MODE_MASK
#define HAND_COMM_MODE_MASK 7u
#endif
/* Largest absolute previously commanded current allowed on any single axis.
 * Set only after measuring with the intended load. Zero allows idle testing. */
#ifndef HAND_COMM_MAX_HOLD_MA
#define HAND_COMM_MAX_HOLD_MA 500.0f
#endif
#ifndef HAND_COMM_MAX_CONSECUTIVE_ERRORS
#define HAND_COMM_MAX_CONSECUTIVE_ERRORS 2u
#endif
#ifndef HAND_COMM_MAX_WINDOW_ERRORS
#define HAND_COMM_MAX_WINDOW_ERRORS 4u
#endif
#ifndef HAND_COMM_WINDOW_MS
#define HAND_COMM_WINDOW_MS 1000u
#endif
/* Experimental timing bounds, in microseconds. Measure before enabling. */
#ifndef HAND_COMM_QUIET_US
#define HAND_COMM_QUIET_US 300u
#endif
#ifndef HAND_COMM_MAX_STALE_US
#define HAND_COMM_MAX_STALE_US 4300u
#endif
#ifndef HAND_COMM_ALLOW_TIMEOUT
#define HAND_COMM_ALLOW_TIMEOUT 0
#endif

#if HAND_COMM_MODE_MASK < 0 || HAND_COMM_MODE_MASK > 7 ||                             \
    (HAND_COMM_ALLOW_TIMEOUT != 0 && HAND_COMM_ALLOW_TIMEOUT != 1) ||                 \
    HAND_COMM_MAX_CONSECUTIVE_ERRORS < 0 || HAND_COMM_MAX_CONSECUTIVE_ERRORS > 255 || \
    HAND_COMM_MAX_WINDOW_ERRORS < 0 || HAND_COMM_MAX_WINDOW_ERRORS > 63 ||            \
    HAND_COMM_WINDOW_MS <= 0 || HAND_COMM_WINDOW_MS > 2147483 ||                      \
    HAND_COMM_QUIET_US <= 0 ||                                                        \
    HAND_COMM_MAX_STALE_US <= 0 || HAND_COMM_MAX_STALE_US > 2147483647
#error Invalid hand communication policy
#endif
#endif
