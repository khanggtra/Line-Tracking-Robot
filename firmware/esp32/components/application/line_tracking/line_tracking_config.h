#ifndef LINE_TRACKING_CONFIG_H
#define LINE_TRACKING_CONFIG_H

// Bound the use of cached camera data: the previous grace was 8 x 20 ms.
#define LINE_SAMPLE_MAX_AGE_US 160000LL
#define LINE_LOST_FRAME_LIMIT 8U

#endif
