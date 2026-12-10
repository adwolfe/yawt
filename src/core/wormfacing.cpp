#include "wormfacing.h"

#include <algorithm>
#include <cmath>

namespace WormFacing {

namespace {

/** Unit vector from tail to head, or (0,0) when the tips are unusable. */
cv::Point2f bodyAxis(const Tracking::TrackPoint& p)
{
    if (!p.hasTips || p.quality == Tracking::TrackPointQuality::Lost) {
        return cv::Point2f(0.f, 0.f);
    }
    const cv::Point2f axis = p.headTip - p.tailTip;
    const float len = std::sqrt(axis.x * axis.x + axis.y * axis.y);
    if (len < 1e-3f) return cv::Point2f(0.f, 0.f);
    return cv::Point2f(axis.x / len, axis.y / len);
}

float medianOf(QVector<float> values)
{
    if (values.isEmpty()) return 0.f;
    const int mid = values.size() / 2;
    std::nth_element(values.begin(), values.begin() + mid, values.end());
    return values[mid];
}

} // namespace

Series computeSeries(const Tracking::Track& track,
                     int wormId,
                     const Params& params)
{
    Series series;
    series.wormId = wormId;
    if (track.empty()) return series;

    const int n = static_cast<int>(track.size());

    // Per-step progress along the body axis: how far the centroid moved in the
    // direction the head points, per frame. Computed at each step from that
    // step's own axis so a turning worm is still measured against its current
    // heading rather than a stale one.
    QVector<float> stepProgress(n, 0.f);
    QVector<bool>  stepValid(n, false);
    QVector<float> bodyLengths;
    bodyLengths.reserve(n);

    for (int i = 0; i < n; ++i) {
        if (track[i].bodyLength > 0.f) bodyLengths.append(track[i].bodyLength);

        if (i + 1 >= n) continue;
        if (track[i].quality == Tracking::TrackPointQuality::Lost ||
            track[i + 1].quality == Tracking::TrackPointQuality::Lost) {
            continue;
        }
        const cv::Point2f axis = bodyAxis(track[i]);
        if (axis.x == 0.f && axis.y == 0.f) continue;

        const int frameSpan = track[i + 1].frameNumber - track[i].frameNumber;
        if (frameSpan <= 0) continue;

        const cv::Point2f delta = track[i + 1].position - track[i].position;
        stepProgress[i] = (delta.x * axis.x + delta.y * axis.y) / static_cast<float>(frameSpan);
        stepValid[i]    = true;
    }

    const float medianLength = medianOf(bodyLengths);
    const float threshold = medianLength > 0.f
        ? medianLength * params.stationaryFraction
        : params.stationaryFallbackPx;

    const int halfWindow = std::max(1, params.smoothingHalfWindow);

    // Smoothed signed speed, then a first pass that leaves stationary stretches
    // undecided so the hold-previous rule below can fill them in.
    QVector<float>  speed(n, 0.f);
    QVector<Facing> facing(n, Facing::Unassigned);
    QVector<bool>   decided(n, false);

    for (int i = 0; i < n; ++i) {
        if (!track[i].hasTips || track[i].quality == Tracking::TrackPointQuality::Lost) {
            continue;
        }

        const int lo = std::max(0, i - halfWindow);
        const int hi = std::min(n - 1, i + halfWindow);

        float sum = 0.f;
        int   count = 0;
        for (int j = lo; j <= hi; ++j) {
            if (!stepValid[j]) continue;
            sum += stepProgress[j];
            ++count;
        }
        if (count == 0) continue;

        speed[i] = sum / static_cast<float>(count);
        if (std::abs(speed[i]) >= threshold) {
            facing[i]  = speed[i] > 0.f ? Facing::Forward : Facing::Reverse;
            decided[i] = true;
        }
    }

    // A stationary worm keeps facing whichever way it last moved. Carry the
    // previous decided value forward; for a run at the very start of the track
    // there is nothing behind it, so borrow the first decided value ahead.
    Facing carried = Facing::Unassigned;
    for (int i = 0; i < n; ++i) {
        if (decided[i]) {
            carried = facing[i];
        } else if (track[i].hasTips &&
                   track[i].quality != Tracking::TrackPointQuality::Lost &&
                   carried != Facing::Unassigned) {
            facing[i] = carried;
        }
    }

    Facing lookBack = Facing::Unassigned;
    for (int i = n - 1; i >= 0; --i) {
        if (facing[i] != Facing::Unassigned) {
            lookBack = facing[i];
        } else if (track[i].hasTips &&
                   track[i].quality != Tracking::TrackPointQuality::Lost &&
                   lookBack != Facing::Unassigned) {
            facing[i] = lookBack;
        }
    }

    series.samples.reserve(n);
    for (int i = 0; i < n; ++i) {
        Sample s;
        s.frame  = track[i].frameNumber;
        s.facing = facing[i];
        s.speed  = speed[i];
        series.samples.append(s);

        switch (s.facing) {
        case Facing::Forward:    ++series.forwardCount;    break;
        case Facing::Reverse:    ++series.reverseCount;    break;
        case Facing::Unassigned: ++series.unassignedCount; break;
        }
    }

    return series;
}

} // namespace WormFacing
