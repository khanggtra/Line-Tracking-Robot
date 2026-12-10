#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "camera_service.h"
#include "line_tracking.h"
#include "line_tracking_config.h"

static int64_t now_us;
static CameraServiceSnapshot_t camera;
static const Vector_t straight = {
    .m_x0 = 39, .m_y0 = 50, .m_x1 = 39, .m_y1 = 0, .m_index = 7
};
static const Vector_t shifted = {
    .m_x0 = 41, .m_y0 = 50, .m_x1 = 45, .m_y1 = 0, .m_index = 7
};

int64_t esp_timer_get_time(void) { return now_us; }
void CameraService_GetSnapshot(CameraServiceSnapshot_t *out) { *out = camera; }
void CameraService_SetIntersectionTracking(bool enabled) { (void)enabled; }

static void Close(float actual, float expected)
{
    assert(isfinite(actual) && fabsf(actual - expected) < 0.00001f);
}

static void SameError(Error_t actual, Error_t expected)
{
    Close(actual.delta_x, expected.delta_x);
    Close(actual.delta_angle, expected.delta_angle);
}

static void Initialize(void)
{
    now_us = 1000000;
    camera = (CameraServiceSnapshot_t){0};
    Line_Init();
}

static LineObservation_t Sample(void)
{
    LineObservation_t line;
    Line_Update(true);
    Line_GetObservation(&line);
    return line;
}

static LineObservation_t Frame(Vector_t vector, int64_t elapsed_us)
{
    now_us += elapsed_us;
    camera.main_features = (CamFeature_t){.numVectors = 1};
    camera.main_features.vectors[0] = vector;
    camera.frame_time_us = now_us;
    camera.frame_sequence++;
    return Sample();
}

static Error_t RawError(Vector_t vector)
{
    // A first frame has no history. Use the production geometry conversion.
    Initialize();
    const LineObservation_t line = Frame(vector, 20000);
    assert(line.vector_valid && line.frame_new && line.line_detected);
    return line.error;
}

static void Blended(Error_t actual, Error_t initial, Error_t target, int64_t dt_us)
{
    const float wx = (float)dt_us / (dt_us + LINE_LATERAL_ERROR_EMA_TAU_US);
    const float wa = (float)dt_us / (dt_us + LINE_HEADING_ERROR_EMA_TAU_US);
    Close(actual.delta_x, initial.delta_x + wx * (target.delta_x - initial.delta_x));
    Close(actual.delta_angle, initial.delta_angle + wa * (target.delta_angle - initial.delta_angle));
}

static void TestStepAndCachedReads(void)
{
    const Error_t initial = RawError(straight);
    const Error_t target = RawError(shifted);
    Initialize();
    SameError(Frame(straight, 20000).error, initial);
    const LineObservation_t stepped = Frame(shifted, 20000);
    Blended(stepped.error, initial, target, 20000);
    assert(fabsf(stepped.error.delta_x - initial.delta_x) <
           fabsf(target.delta_x - initial.delta_x));
    // Only errors are filtered; geometry and event coordinates stay current.
    Close(stepped.vector.x1_mm, (2.8039f * 45 + 0.0034f * 0 - 105.0639f));
    for (int i = 0; i < 10; i++) {
        now_us += 1000;
        const LineObservation_t cached = Sample();
        assert(!cached.frame_new && cached.vector_time_us == stepped.vector_time_us);
        SameError(cached.error, stepped.error);
    }
    Blended(Frame(shifted, 10000).error, stepped.error, target, 20000);
    puts("PASS: both errors are smoothed once per fresh frame; cached reads and raw geometry are preserved");
}

static void TestFrameTimingAndBriefDropout(void)
{
    const Error_t initial = RawError(straight);
    const Error_t target = RawError(shifted);
    Initialize();
    (void)Frame(straight, 20000);
    Blended(Frame(shifted, 40000).error, initial, target, 40000);
    Initialize();
    (void)Frame(straight, 20000);
    now_us += 20000;
    camera.frame_time_us = now_us;
    camera.frame_sequence++;
    camera.main_features.numVectors = 0;
    const LineObservation_t missing = Sample();
    assert(missing.line_detected && !missing.vector_valid);
    SameError(missing.error, initial);
    Blended(Frame(shifted, 20000).error, initial, target, 40000);
    puts("PASS: irregular frame timing and a brief missing vector use elapsed camera time");
}

static void TestBranchResetAndExpiry(void)
{
    const Error_t target = RawError(shifted);
    Initialize();
    (void)Frame(straight, 20000);
    Vector_t other_branch = shifted;
    other_branch.m_index++;
    SameError(Frame(other_branch, 20000).error, target);

    Initialize();
    (void)Frame(straight, 20000);
    SameError(Frame(shifted, LINE_SAMPLE_MAX_AGE_US + 1).error, target);

    Initialize();
    (void)Frame(straight, 20000);
    now_us += LINE_SAMPLE_MAX_AGE_US + 1;
    assert(!Sample().line_detected);
    SameError(Frame(shifted, 20000).error, target);

    Initialize();
    (void)Frame(straight, 20000);
    (void)Frame(shifted, 20000);
    Line_Reset();
    const LineObservation_t reset = Sample();
    assert(reset.line_detected && !reset.frame_new);
    SameError(reset.error, target);
    puts("PASS: branch changes, expiry and mission reset discard the previous filter history");
}

static void TestInvalidVectorsAndReacquisition(void)
{
    const Error_t target = RawError(shifted);
    Initialize();
    (void)Frame(straight, 20000);
    Vector_t degenerate = straight;
    degenerate.m_x1 = degenerate.m_x0;
    degenerate.m_y1 = degenerate.m_y0;
    for (unsigned int i = 1; i <= LINE_LOST_FRAME_LIMIT; i++) {
        const LineObservation_t invalid = Frame(degenerate, 10000);
        assert(!invalid.vector_valid);
        assert(invalid.line_detected == (i < LINE_LOST_FRAME_LIMIT));
    }
    SameError(Frame(shifted, 20000).error, target);
    puts("PASS: invalid vectors cannot refresh steering or poison the filter; reacquisition seeds a new measurement");
}

static void TestHeadingWrap(void)
{
    const Vector_t positive = {
        .m_x0 = 39, .m_y0 = 0, .m_x1 = 40, .m_y1 = 50, .m_index = 7
    };
    Vector_t negative = positive;
    negative.m_x1 = 38;
    assert(RawError(positive).delta_angle > 3.0f);
    assert(RawError(negative).delta_angle < -3.0f);
    Initialize();
    (void)Frame(positive, 20000);
    const LineObservation_t wrapped = Frame(negative, 20000);
    assert(fabsf(wrapped.error.delta_angle) > 3.0f);
    puts("PASS: headings near +/- pi follow the short arc instead of averaging toward zero");
}

int main(void)
{
    TestStepAndCachedReads();
    TestFrameTimingAndBriefDropout();
    TestBranchResetAndExpiry();
    TestInvalidVectorsAndReacquisition();
    TestHeadingWrap();
    puts("All line error EMA tests passed.");
    return 0;
}
