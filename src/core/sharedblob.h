#pragma once

#include <QRectF>
#include <QSet>
#include <opencv2/core.hpp>
#include <vector>

// One physical blob shared by multiple conceptual worms on a frame.
struct SharedBlob {
    int uniqueId = -1;
    QRectF currentBoundingBox;
    cv::Point2f currentCentroid;
    double currentArea = 0.0;
    double currentConvexHullArea = 0.0;
    std::vector<cv::Point> contourPoints;
    std::vector<std::vector<cv::Point>> holeContourPoints;
    QSet<int> participatingWormTrackerIDs;
    int frameNumber = -1;
    // 0 = unclaimed; valid signed tracker IDs are always non-zero (+id forward, -id backward).
    static constexpr int kUnclaimedTrackerId = 0;
    int selectedByWormTrackerId = kUnclaimedTrackerId;
    // All trackers that have claimed this SharedBlob on this frame (1 for a single-worm blob;
    // may be >= 2 when a 3+ worm cluster splits partially into a still-merged sub-cluster).
    QSet<int> claimedByWormTrackerIds;

    bool isClaimed() const {
        return selectedByWormTrackerId != kUnclaimedTrackerId || !claimedByWormTrackerIds.isEmpty();
    }
    int claimCount() const {
        if (!claimedByWormTrackerIds.isEmpty()) return claimedByWormTrackerIds.size();
        return (selectedByWormTrackerId != kUnclaimedTrackerId) ? 1 : 0;
    }
    void addClaim(int signedTrackerId) {
        if (selectedByWormTrackerId == kUnclaimedTrackerId) {
            selectedByWormTrackerId = signedTrackerId;
        }
        claimedByWormTrackerIds.insert(signedTrackerId);
    }
};
