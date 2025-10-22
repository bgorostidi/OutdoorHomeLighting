#ifndef COMMON_H
#define COMMON_H

#include "esp_err.h"
#include <stdbool.h>


#ifndef UNUSED
/**
 * @brief Prevent "Unused parameter" warning
 */
#define UNUSED(x) ((void)(x))
#endif

#ifndef ARRAY_SIZE
/**
 * @brief Get the number of element of an array
 *
 * @warning This can have side effects
 */
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#endif

/* number of nsec per usec */
#define NSEC_PER_USEC   1000

/* number of microseconds per millisecond */
#define USEC_PER_MSEC   1000

/* number of milliseconds per second */
#define MSEC_PER_SEC    1000

/* number of microseconds per second */
#define USEC_PER_SEC    ((USEC_PER_MSEC) * (MSEC_PER_SEC))

/* number of nanoseconds per second */
#define NSEC_PER_SEC    ((NSEC_PER_USEC) * (USEC_PER_MSEC) * (MSEC_PER_SEC))

/* timeout is not in use */
#define _INACTIVE       (-1)

/**
 * @brief Generate null timeout delay.
 *
 * This macro generates a timeout delay that that instructs a kernel API
 * not to wait if the requested operation cannot be performed immediately.
 *
 * @return Timeout delay value.
 */
#define K_NO_WAIT       0

/**
 * @brief Generate timeout delay from milliseconds.
 *
 * This macro generates a timeout delay that that instructs a kernel API
 * to wait up to @a ms milliseconds to perform the requested operation.
 *
 * @param ms Duration in milliseconds.
 *
 * @return Timeout delay value.
 */
#define K_MSEC(ms)      (ms) / ( ( TickType_t ) 1000 / configTICK_RATE_HZ )

/**
 * @brief Generate timeout delay from seconds.
 *
 * This macro generates a timeout delay that that instructs a kernel API
 * to wait up to @a s seconds to perform the requested operation.
 *
 * @param s Duration in seconds.
 *
 * @return Timeout delay value.
 */
#define K_SECONDS(s)    K_MSEC((s) * MSEC_PER_SEC)

/**
 * @brief Generate timeout delay from minutes.
 *
 * This macro generates a timeout delay that that instructs a kernel API
 * to wait up to @a m minutes to perform the requested operation.
 *
 * @param m Duration in minutes.
 *
 * @return Timeout delay value.
 */
#define K_MINUTES(m)    K_SECONDS((m) * 60)

/**
 * @brief Generate timeout delay from hours.
 *
 * This macro generates a timeout delay that that instructs a kernel API
 * to wait up to @a h hours to perform the requested operation.
 *
 * @param h Duration in hours.
 *
 * @return Timeout delay value.
 */
#define K_HOURS(h)      K_MINUTES((h) * 60)

/**
 * @brief Generate timeout delay from days.
 *
 * This macro generates a timeout delay that that instructs a kernel API
 * to wait up to @a d days to perform the requested operation.
 *
 * @param d Duration in days.
 *
 * @return Timeout delay value.
 */
#define K_DAYS(d)       K_HOURS((d) * 24)

/**
 * @brief Generate infinite timeout delay.
 *
 * This macro generates a timeout delay that that instructs a kernel API
 * to wait as long as necessary to perform the requested operation.
 *
 * @return Timeout delay value.
 */
#define K_FOREVER       (-1)

/**
 * @brief Get the minimum of two values
 *
 * @warning This can have side effects
 */
#define MIN(a, b) ((a) < (b) ? (a) : (b))

/**
 * @brief Get the maximum of two values
 *
 * @warning This can have side effects
 */
#define MAX(a, b) ((a) > (b) ? (a) : (b))

/**
 * @brief Swap the two bytes of a 16 bits word
 *
 * @warning This can have side effects
 */
#define SWAP16(val) ((((val)&0xFF) << 8) | (((val) >> 8) & 0xFF))

#define STRING_CONCATENATE_IMPL(lhs, rhs) lhs##rhs
#define STRING_CONCATENATE(lhs, rhs) STRING_CONCATENATE_IMPL(lhs, rhs)
#define STATIC_ASSERT_MSG(EXPR, MSG)                       \
    ;                                                      \
    enum                                                   \
    {                                                      \
        STRING_CONCATENATE(MSG, __LINE__) = 1 / (!!(EXPR)) \
    }
/**
 * @brief Assert that a condition is true at compile time
 */
#define STATIC_ASSERT(EXPR) STATIC_ASSERT_MSG((EXPR), static_assert_)


#endif // COMMON_H
