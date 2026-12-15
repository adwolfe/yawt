#ifndef CENTERLINEMERGE_H
#define CENTERLINEMERGE_H

#include "centerlinetrack.h"
#include "centerlinetypes.h"

#include <QString>
#include <QStringList>

#include <map>
#include <utility>
#include <vector>

namespace Centerline {

struct MergePassConfig {
    int nPts = 50;
    double fps = 25.0;
    // Minimum ratio of merged blob area to sum of participating worms' clean
    // median areas. Guards against ROI-clipped single-worm false merges.
    float minAreaRatio = 0.65f;
    // Maximum consecutive frames a span DP may skip before breaking.
    int maxSkipFrames = 3;
};

struct MergeWormInfo {
    int wormId = -1;
    const Tracking::Track* sortedPoints = nullptr;
    float refLength = 0.f;   // clean median resampled arc length (px)
    float refArea = 0.f;     // clean median blob area (px^2)
    float halfWidth = 2.2f;  // self-calibrated body half-width r (px)
};

struct SuspectedIdSwap {
    int wormA = -1;
    int wormB = -1;
    int fStart = -1;
    int fEnd = -1;
    float normalCost = 0.f;
    float swappedCost = 0.f;
};

struct MergePassResult {
    int spansProcessed = 0;
    int spansResolved = 0;
    int spansResolvedMultiWorm = 0;
    int spansSkippedDegenerate = 0;
    int spansSkippedUnsupported = 0;
    int framesResolved = 0;
    std::vector<SuspectedIdSwap> suspectedIdSwaps;
    std::map<int, std::vector<std::pair<int, QString>>> reviewByWorm;
    QStringList log;
};

/**
 * @brief Pass 4 (opt-in): estimate centerlines across multi-worm merge spans
 *        after Passes 1-3 have settled single-worm oriented centerlines for
 *        all worms.
 *
 * Groups worms strictly by TrackPointQuality::Merged + shared blob contour so
 * already-split boundary frames are never misclassified as merged. Every
 * written merged centerline preserves TopologyState::Merged and leaves
 * TrackPointQuality untouched so estimates remain cleanly separable from
 * single-worm metrics.
 */
MergePassResult resolveMergedCenterlines(
    const std::vector<MergeWormInfo>& worms,
    CenterlineFrameIo& io,
    const MergePassConfig& config);

} // namespace Centerline

#endif // CENTERLINEMERGE_H
