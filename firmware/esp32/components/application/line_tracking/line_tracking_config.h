#ifndef LINE_TRACKING_CONFIG_H
#define LINE_TRACKING_CONFIG_H

// Bound the use of cached camera data: the previous grace was 8 x 20 ms.
#define LINE_SAMPLE_MAX_AGE_US 160000LL
#define LINE_LOST_FRAME_LIMIT 8U

// EMA time constants. At a 20 ms frame interval, 20 ms gives alpha = 0.5.
// Larger values smooth more but add steering delay; zero bypasses smoothing.
#define LINE_LATERAL_ERROR_EMA_TAU_US 10000LL
#define LINE_HEADING_ERROR_EMA_TAU_US 10000LL

#endif
