#ifndef WORMFACING_H
#define WORMFACING_H

#include <QVector>
#include <cstdint>

#include "../data/trackingcommon.h"

/**
 * Per-frame "which way is this worm facing" classification.
 *
 * The point of this is head/tail *validation*, not locomotion analysis. Head and
 * tail are assigned by heuristics that can put them on the wrong ends — most
 * often coming out of an omega turn, where the two ends briefly coincide. When
 * that happens the worm carries on crawling forward but, measured against its
 * recorded head, reads as sustained reverse. So a long run of Reverse is the
 * signature of a bad assignment over that stretch, and a mostly-Reverse worm is
 * one whose head and tail are swapped outright.
 */
namespace WormFacing {

enum class Facing : std::uint8_t {
    Unassigned = 0,  // No head/tail this frame (merged, lost, or ambiguous topology)
    Forward,         // Moving in the direction the recorded head points
    Reverse          // Moving away from the recorded head
};

struct Sample {
    int    frame      = 0;
    Facing facing     = Facing::Unassigned;
    float  speed      = 0.f;  // Signed progress along the body axis, px/frame
};

struct Series {
    int             wormId = -1;
    QVector<Sample> samples;          // One per track point, ascending by frame

    int forwardCount    = 0;
    int reverseCount    = 0;
    int unassignedCount = 0;

    bool isEmpty() const { return samples.isEmpty(); }

    /** Fraction of head/tail-assigned frames classified as Reverse (0 when none). */
    double reverseFraction() const {
        const int assigned = forwardCount + reverseCount;
        return assigned > 0 ? static_cast<double>(reverseCount) / assigned : 0.0;
    }
};

struct Params {
    /**
     * Half-width, in track points, of the window the body-axis projection is
     * summed over. Raw frame-to-frame centroid motion is dominated by the
     * worm's own lateral swing, so an unsmoothed sign flips constantly.
     */
    int smoothingHalfWindow = 5;

    /**
     * Speed below which the worm counts as stationary, as a fraction of body
     * length per frame. A stationary worm holds the facing it already had —
     * it is still pointing somewhere, so this is not a third state.
     */
    float stationaryFraction = 0.004f;

    /** Fallback stationary threshold in px/frame when body length is unknown. */
    float stationaryFallbackPx = 0.15f;
};

/**
 * @brief Classify a worm's per-frame facing from its track.
 *
 * Requires the track points to carry head/tail tips, which
 * TrackingDataStorage::refreshDerivedTrackData() populates from the blob store.
 *
 * @param track  Track points for one worm, ascending by frame.
 * @param wormId ID recorded on the returned series.
 * @param params Smoothing and stationary-threshold settings.
 */
Series computeSeries(const Tracking::Track& track,
                     int wormId,
                     const Params& params = Params{});

} // namespace WormFacing

#endif // WORMFACING_H
