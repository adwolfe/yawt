#include "core/wormtracker.h"
#include "core/trackingmanager.h"
#include "data/trackingcommon.h"

#include <QCoreApplication>
#include <QEventLoop>
#include <QTimer>
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void require(bool cond, const std::string& msg)
{
    if (!cond) throw std::runtime_error("FAILED: " + msg);
}

// Draw a capsule-shaped worm onto a binary CV_8UC1 frame.
void drawWorm(cv::Mat& frame, cv::Point p1, cv::Point p2, int thickness = 7)
{
    cv::line(frame, p1, p2, cv::Scalar(255), thickness, cv::LINE_8);
}

struct RecordedFrame {
    int frame = -1;
    Tracking::TrackerState state = Tracking::TrackerState::Idle;
    Tracking::DetectedBlob primary;
    Tracking::DetectedBlob full;
    QList<Tracking::DetectedBlob> splitCandidates;
};

// Drive a single WormTracker synchronously over synthetic frames, resolving any
// PausedForSplit by picking the candidate closest to a supplied target point.
std::vector<RecordedFrame> runSingleTracker(
    int wormId,
    const std::vector<cv::Mat>& frames,
    const QRectF& initialWindow,
    std::function<Tracking::DetectedBlob(int, const QList<Tracking::DetectedBlob>&)> splitResolver = nullptr)
{
    std::vector<RecordedFrame> log;
    WormTracker tracker(wormId, initialWindow, WormTracker::TrackingDirection::Forward, 0);
    tracker.setFrames(&frames);

    QEventLoop loop;
    QObject::connect(&tracker, &WormTracker::positionUpdated,
                     [&](int, int fn, const Tracking::DetectedBlob& primary,
                         const Tracking::DetectedBlob& full, QRectF,
                         Tracking::TrackerState st, const QList<Tracking::DetectedBlob>& cands) {
        log.push_back({fn, st, primary, full, cands});
        if (st == Tracking::TrackerState::PausedForSplit) {
            Tracking::DetectedBlob chosen = primary;
            if (splitResolver) {
                chosen = splitResolver(fn, cands);
            } else if (!cands.isEmpty()) {
                chosen = cands.first();
            }
            QMetaObject::invokeMethod(&tracker, "resumeTrackingWithAssignedTarget",
                                      Qt::QueuedConnection, Q_ARG(Tracking::DetectedBlob, chosen));
        }
    });
    QObject::connect(&tracker, &WormTracker::finished, &loop, &QEventLoop::quit);

    tracker.startTracking();
    QTimer::singleShot(10000, &loop, &QEventLoop::quit);
    loop.exec();
    return log;
}

// Scenario 1: Body-on-body low-area overlap (merged area drops to ~1.15x before separating,
// so single-frame area ratio on separation is > 0.80 — previously latched in TrackingMerged forever).
void testBodyOnBodyOverlapSplit()
{
    const cv::Size sz(300, 300);
    std::vector<cv::Mat> frames;
    for (int f = 0; f < 30; ++f) {
        cv::Mat img = cv::Mat::zeros(sz, CV_8UC1);
        if (f < 8) {
            // Separated: Worm 1 at y=130, Worm 2 at y=170 (each ~22x7 capsule, area ~180)
            drawWorm(img, {140, 130}, {162, 130}, 7);
            drawWorm(img, {140, 170}, {162, 170}, 7);
        } else if (f < 12) {
            // Merged side-by-side (~320 px², triggers >1.3x merge)
            drawWorm(img, {136, 147}, {166, 147}, 7);
            drawWorm(img, {140, 154}, {168, 154}, 7);
        } else if (f < 15) {
            // Heavy body-on-body overlap (~215 px², only ~1.18x single worm area!)
            drawWorm(img, {140, 149}, {162, 149}, 7);
            drawWorm(img, {141, 152}, {163, 152}, 7);
        } else {
            // Clean separation! Both worms drift apart vertically by 2 px/frame.
            const int sep = 10 + (f - 15) * 2;
            drawWorm(img, {140, 150 - sep}, {162, 150 - sep}, 7);
            drawWorm(img, {140, 150 + sep}, {162, 150 + sep}, 7);
        }
        frames.push_back(img);
    }

    const QRectF initWindow(151 - 28, 130 - 28, 56, 56);
    bool sawMerged = false;
    bool sawSplit = false;
    int splitFrame = -1;

    // Don't throw from inside a Qt slot; capture failures and check after loop.exec().
    std::string callbackError;
    auto log = runSingleTracker(1, frames, initWindow,
        [&](int fn, const QList<Tracking::DetectedBlob>& cands) {
            sawSplit = true;
            splitFrame = fn;
            if (cands.size() < 2) {
                callbackError = "body-on-body split must surface both separated blobs (got " +
                                std::to_string(cands.size()) + " at frame " + std::to_string(fn) + ")";
                return cands.isEmpty() ? Tracking::DetectedBlob{} : cands.first();
            }
            // Pick upper worm (smaller y)
            Tracking::DetectedBlob upper = cands.first();
            for (const auto& c : cands) {
                if (c.centroid.y() < upper.centroid.y()) upper = c;
            }
            return upper;
        });
    if (!callbackError.empty()) throw std::runtime_error("FAILED: " + callbackError);

    for (const auto& rec : log) {
        if (rec.state == Tracking::TrackerState::TrackingMerged) sawMerged = true;
    }

    require(sawMerged, "tracker entered TrackingMerged during overlap");
    require(sawSplit, "tracker exited TrackingMerged via PausedForSplit after body-on-body overlap");
    require(splitFrame >= 15 && splitFrame <= 17, "split detected promptly at separation (frame " + std::to_string(splitFrame) + ")");
    require(!log.empty() && log.back().state == Tracking::TrackerState::TrackingSingle,
            "tracker finished in TrackingSingle (not latched in TrackingMerged)");
    require(log.back().primary.isValid && log.back().primary.centroid.y() < 120.0,
            "tracker followed upper worm cleanly after split");
}

// Scenario 2: Single worm coiling tightly (both area and convex hull drop >25%).
// Must stay TrackingSingle and never trigger a spurious PausedForSplit.
void testSingleWormCoilDoesNotSplit()
{
    const cv::Size sz(200, 200);
    std::vector<cv::Mat> frames;
    for (int f = 0; f < 15; ++f) {
        cv::Mat img = cv::Mat::zeros(sz, CV_8UC1);
        if (f < 7) {
            // Extended worm: large convex hull & area
            drawWorm(img, {80, 100}, {120, 100}, 7);
        } else {
            // Tightly coiled worm: much smaller convex hull and area (>30% drop in both)
            cv::circle(img, {100, 100}, 9, cv::Scalar(255), cv::FILLED);
            cv::circle(img, {100, 100}, 4, cv::Scalar(0), cv::FILLED);
        }
        frames.push_back(img);
    }

    const QRectF initWindow(100 - 30, 100 - 30, 60, 60);
    auto log = runSingleTracker(1, frames, initWindow);

    for (const auto& rec : log) {
        require(rec.state != Tracking::TrackerState::PausedForSplit,
                "single coiled worm must never trigger PausedForSplit");
        require(rec.state == Tracking::TrackerState::TrackingSingle,
                "single coiled worm stays TrackingSingle");
    }
}

// Scenario 3: Still-merged cluster (~2.0x area) with an unrelated Worm C passing through
// the edge of the search window. Must NOT false-split while merged blob is still 2x size.
void testMergedClusterIgnoresPasserby()
{
    const cv::Size sz(300, 300);
    std::vector<cv::Mat> frames;
    for (int f = 0; f < 20; ++f) {
        cv::Mat img = cv::Mat::zeros(sz, CV_8UC1);
        if (f < 6) {
            // Single worm baseline (~180 px²)
            drawWorm(img, {140, 150}, {162, 150}, 7);
        } else {
            // Merged pair (~360 px²) stays merged at center
            drawWorm(img, {136, 146}, {166, 146}, 7);
            drawWorm(img, {136, 154}, {166, 154}, 7);
            if (f >= 10 && f <= 15) {
                // Unrelated passerby Worm C inside search window corner
                drawWorm(img, {128, 125}, {148, 125}, 6);
            }
        }
        frames.push_back(img);
    }

    const QRectF initWindow(151 - 35, 150 - 35, 70, 70);
    auto log = runSingleTracker(1, frames, initWindow);

    bool sawMergedDuringPasserby = false;
    for (const auto& rec : log) {
        if (rec.frame >= 10 && rec.frame <= 15) {
            require(rec.state != Tracking::TrackerState::PausedForSplit,
                    "still-merged 2x cluster must not false-split when passerby enters ROI");
            if (rec.state == Tracking::TrackerState::TrackingMerged) {
                sawMergedDuringPasserby = true;
            }
        }
    }
    require(sawMergedDuringPasserby, "remained in TrackingMerged while passerby passed");
}

// Scenario 4: Gradual / low-contrast separation where single-frame area ratio on the
// exact split frame is > 0.80 (so detectSplitByAreaReduction() returns false).
// Verifies that baseline-return / merge-peak recovery catches the split instead of
// latching TrackingMerged onto a single worm forever.
void testLowContrastSeparationDoesNotLatch()
{
    const cv::Size sz(300, 300);
    std::vector<cv::Mat> frames;
    for (int f = 0; f < 28; ++f) {
        cv::Mat img = cv::Mat::zeros(sz, CV_8UC1);
        if (f < 8) {
            // Single worm baseline (~214 px²)
            drawWorm(img, {140, 130}, {162, 130}, 7);
            drawWorm(img, {140, 170}, {162, 170}, 7);
        } else if (f < 11) {
            // Merged (~514 px² -> enters TrackingMerged, peak = 514)
            drawWorm(img, {136, 147}, {166, 147}, 7);
            drawWorm(img, {140, 154}, {168, 154}, 7);
        } else if (f < 15) {
            // Almost complete 100% body-on-body stack (offset by just 1 px -> area ~235 px²,
            // ~1.10x single worm! Single blob only, so must stay merged rather than splitting into 1 blob).
            // Wait: transition gradually on f=11..14: 380 -> 310 -> 265 -> 240 so no single-frame
            // step hits < 0.80 while stacked!
            const int offset = std::max(1, 5 - (f - 11)); // 5, 4, 3, 2, 1
            drawWorm(img, {140, 150}, {162, 150}, 7);
            drawWorm(img, {140, 150 + offset}, {162, 150 + offset}, 7);
        } else {
            // Separates on frame 15 from ~240 px² to two ~214 px² blobs!
            // Single-frame area ratio is 214/240 = 0.89 (>= 0.80 -> detectSplitByAreaReduction == false!).
            const int sep = 10 + (f - 15) * 2;
            drawWorm(img, {140, 150 - sep}, {162, 150 - sep}, 7);
            drawWorm(img, {140, 150 + sep}, {162, 150 + sep}, 7);
        }
        frames.push_back(img);
    }

    const QRectF initWindow(151 - 28, 130 - 28, 56, 56);
    bool sawMerged = false;
    bool sawSplit = false;
    int splitFrame = -1;
    std::string callbackError;

    auto log = runSingleTracker(1, frames, initWindow,
        [&](int fn, const QList<Tracking::DetectedBlob>& cands) {
            sawSplit = true;
            splitFrame = fn;
            if (cands.size() < 2) {
                callbackError = "low-contrast split must surface >=2 blobs (got " +
                                std::to_string(cands.size()) + " at frame " + std::to_string(fn) + ")";
                return cands.isEmpty() ? Tracking::DetectedBlob{} : cands.first();
            }
            Tracking::DetectedBlob lower = cands.first();
            for (const auto& c : cands) {
                if (c.centroid.y() > lower.centroid.y()) lower = c;
            }
            return lower;
        });
    if (!callbackError.empty()) throw std::runtime_error("FAILED: " + callbackError);

    for (const auto& rec : log) {
        if (rec.state == Tracking::TrackerState::TrackingMerged) sawMerged = true;
    }
    require(sawMerged, "entered TrackingMerged in low-contrast scenario");
    require(sawSplit, "exited TrackingMerged even when single-frame area ratio >= 0.80");
    require(splitFrame >= 15 && splitFrame <= 16,
            "detected low-contrast separation promptly (frame " + std::to_string(splitFrame) + ")");
    require(!log.empty() && log.back().state == Tracking::TrackerState::TrackingSingle,
            "finished in TrackingSingle after low-contrast split");
    require(log.back().primary.isValid && log.back().primary.centroid.y() > 170.0,
            "followed lower worm cleanly after split");
}

// Scenario 5: Video-boundary exit must NOT jump onto a nearby interior worm inside the
// clamped search window, nor falsely re-acquire that second worm when it later brushes and
// exits the same video border.
void testBoundaryExitDoesNotJumpToNearbyWorm()
{
    const cv::Size sz(220, 200);
    std::vector<cv::Mat> frames;
    for (int f = 0; f < 28; ++f) {
        cv::Mat img = cv::Mat::zeros(sz, CV_8UC1);
        // Worm 1 starts inside near right edge and exits completely through x = 220 by f = 10
        const int w1x1 = 186 + f * 4;
        const int w1x2 = w1x1 + 22;
        if (w1x1 < sz.width) {
            drawWorm(img, {w1x1, 100}, {std::min(w1x2, sz.width + 10), 100}, 7);
        }
        // Worm 2 sits inside the clamped 80x80 ROI (x in [140, 220]), then walks out the
        // same right edge from f = 13..27 (shrinking as it leaves).
        const int w2x1 = (f < 13) ? 152 : (152 + (f - 13) * 5);
        const int w2x2 = w2x1 + 22;
        if (w2x1 < sz.width) {
            drawWorm(img, {w2x1, 100}, {std::min(w2x2, sz.width + 10), 100}, 7);
        }
        frames.push_back(img);
    }

    const QRectF initWindow(197 - 40, 100 - 40, 80, 80);
    auto log = runSingleTracker(1, frames, initWindow);

    bool sawSingleBeforeExit = false;
    bool sawLostAfterExit = false;
    for (const auto& rec : log) {
        if (rec.frame < 5) {
            require(rec.state == Tracking::TrackerState::TrackingSingle,
                    "worm 1 must track as Single before exiting right border (frame " +
                        std::to_string(rec.frame) + ")");
            sawSingleBeforeExit = true;
        }
        if (rec.frame >= 11) {
            require(rec.state == Tracking::TrackerState::TrackingLost,
                    "exited worm 1 must stay TrackingLost and not jump onto Worm 2 (frame " +
                        std::to_string(rec.frame) + ", state=" + std::to_string(static_cast<int>(rec.state)) + ")");
            sawLostAfterExit = true;
        }
    }
    require(sawSingleBeforeExit, "tracked worm 1 before video-border exit");
    require(sawLostAfterExit, "marked worm 1 TrackingLost after video-border exit");
}

// Scenario 6: Worm exits through right video border, stays off-screen while an unrelated
// interior worm sits inside the clamped ROI, then re-enters tip-first near its remembered
// exit point. Must stay Lost off-screen, re-acquire cleanly as TrackingSingle (never false-
// merging as its visible area grows back to full size), and follow the re-entered worm.
void testBoundaryExitAndReentryAtSameEdge()
{
    const cv::Size sz(220, 200);
    std::vector<cv::Mat> frames;
    for (int f = 0; f < 34; ++f) {
        cv::Mat img = cv::Mat::zeros(sz, CV_8UC1);
        // Unrelated Worm 2 inside the clamped search window (x in [140, 220]) the whole time
        const int w2y = 132 - std::min(f, 10);
        drawWorm(img, {150, w2y}, {172, w2y}, 7);

        // Worm 1 exits right border during f = 0..10, stays off-screen f = 11..19,
        // and re-enters tip-first at y = 104 during f = 20..33.
        if (f <= 10) {
            const int x1 = 184 + f * 4;
            if (x1 < sz.width) {
                drawWorm(img, {x1, 100}, {x1 + 22, 100}, 7);
            }
        } else if (f >= 20) {
            const int x1 = 216 - (f - 20) * 4;
            drawWorm(img, {x1, 104}, {x1 + 22, 104}, 7);
        }
        frames.push_back(img);
    }

    const QRectF initWindow(195 - 40, 100 - 40, 80, 80);
    auto log = runSingleTracker(1, frames, initWindow);

    bool sawLostOffscreen = false;
    bool reacquiredSingle = false;
    for (const auto& rec : log) {
        require(rec.state != Tracking::TrackerState::TrackingMerged,
                "re-entering single worm must not falsely trigger TrackingMerged (frame " +
                    std::to_string(rec.frame) + ")");
        if (rec.frame >= 11 && rec.frame <= 19) {
            require(rec.state == Tracking::TrackerState::TrackingLost,
                    "worm 1 must stay TrackingLost while off-screen (frame " +
                        std::to_string(rec.frame) + ")");
            sawLostOffscreen = true;
        }
        if (rec.frame >= 24) {
            require(rec.state == Tracking::TrackerState::TrackingSingle,
                    "worm 1 must re-acquire as TrackingSingle after re-entering (frame " +
                        std::to_string(rec.frame) + ")");
            require(rec.primary.isValid && std::abs(rec.primary.centroid.y() - 104.0) < 6.0,
                    "re-acquired worm 1 must track the re-entering worm at y=104 (got y=" +
                        std::to_string(rec.primary.centroid.y()) + " at frame " +
                        std::to_string(rec.frame) + ")");
            reacquiredSingle = true;
        }
    }
    require(sawLostOffscreen, "marked worm 1 TrackingLost while off-screen");
    require(reacquiredSingle, "cleanly re-acquired worm 1 upon re-entry");
    require(!log.empty() && log.back().primary.isValid && log.back().primary.centroid.x() < 185.0,
            "followed re-entered worm back into the interior");
}

// Scenario 7: Immediate re-merge on the very next frame after resuming from a split
// (when m_skipMergeDetectionNextFrame == true). Must still enter TrackingMerged when the
// blob area is clearly multi-worm (> 1.50x single-worm baseline), instead of sitting in
// TrackingSingle on a multi-worm blob.
void testImmediateRemergeAfterSplitEntersMerged()
{
    const cv::Size sz(300, 300);
    std::vector<cv::Mat> frames;
    for (int f = 0; f < 22; ++f) {
        cv::Mat img = cv::Mat::zeros(sz, CV_8UC1);
        if (f < 8) {
            // Single worm baseline (~214 px²)
            drawWorm(img, {140, 130}, {162, 130}, 7);
            drawWorm(img, {140, 175}, {162, 175}, 7);
        } else if (f < 12) {
            // Merged (~430 px²)
            drawWorm(img, {136, 146}, {166, 146}, 7);
            drawWorm(img, {136, 154}, {166, 154}, 7);
        } else if (f == 12) {
            // Brief 1-frame split into two single worms (~214 px² each)
            drawWorm(img, {140, 136}, {162, 136}, 7);
            drawWorm(img, {140, 164}, {162, 164}, 7);
        } else if (f < 17) {
            // Immediate re-merge on f=13 (right when m_skipMergeDetectionNextFrame == true!)
            drawWorm(img, {136, 146}, {166, 146}, 7);
            drawWorm(img, {136, 154}, {166, 154}, 7);
        } else {
            // Final clean separation
            const int sep = 14 + (f - 17) * 3;
            drawWorm(img, {140, 150 - sep}, {162, 150 - sep}, 7);
            drawWorm(img, {140, 150 + sep}, {162, 150 + sep}, 7);
        }
        frames.push_back(img);
    }

    const QRectF initWindow(151 - 30, 130 - 30, 60, 60);
    int splitCount = 0;
    auto log = runSingleTracker(1, frames, initWindow,
        [&](int, const QList<Tracking::DetectedBlob>& cands) {
            ++splitCount;
            Tracking::DetectedBlob upper = cands.first();
            for (const auto& c : cands) {
                if (c.centroid.y() < upper.centroid.y()) upper = c;
            }
            return upper;
        });

    bool sawRemergedAt13 = false;
    for (const auto& rec : log) {
        if (rec.frame == 13 && rec.state == Tracking::TrackerState::TrackingMerged) {
            sawRemergedAt13 = true;
        }
    }
    require(sawRemergedAt13, "immediately re-entered TrackingMerged at frame 13 despite post-split skip flag");
    require(splitCount >= 2, "detected both the frame-12 split and the final frame-17 split (got " +
                                 std::to_string(splitCount) + ")");
    require(!log.empty() && log.back().state == Tracking::TrackerState::TrackingSingle,
            "finished in TrackingSingle after second split");
}

// Scenario 8: Two worms touch briefly and separate where one worm has a noticeably larger
// bounding-box overlap with the previous merged bounding box than the other (e.g., diagonal
// right worm vs compact left worm, as in S4_N2-0_0001_cropped frames 934->933).
// Each tracker must choose its own nearest child via m_lastPrimaryBlob at PausedForSplit
// instead of both preferring the child with larger m_lastFullBlob bbox overlap.
void testSplitPreservesPerWormAnchorOverLargerBboxOverlap()
{
    const cv::Size sz(300, 300);
    std::vector<cv::Mat> frames;
    for (int f = 0; f < 16; ++f) {
        cv::Mat img = cv::Mat::zeros(sz, CV_8UC1);
        // Left worm: compact horizontal body around (142, 162), bbox ~23x7 (small bbox overlap)
        drawWorm(img, {134, 162}, {150, 162}, 7);
        // Right worm: diagonal body around (171, 147), bbox ~29x21 (much larger bbox overlap
        // with the merged bounding box, even when clipped to the left tracker's 64x64 ROI)
        drawWorm(img, {160, 154}, {182, 140}, 7);
        if (f >= 6 && f <= 9) {
            // Brief contact bridge connecting the two worms into one merged blob
            drawWorm(img, {149, 161}, {161, 153}, 5);
        }
        frames.push_back(img);
    }

    // 64x64 ROI matches the typical worm search window where the 2-worm merged cluster touches
    // the far edge while each tracker keeps its persisting anchor on its own worm.
    const QRectF leftInit(142 - 32, 162 - 32, 64, 64);
    const QRectF rightInit(171 - 32, 147 - 32, 64, 64);

    auto runAndCapturePreferred = [&](int wormId, const QRectF& initWin) {
        Tracking::DetectedBlob chosenAtSplit;
        chosenAtSplit.isValid = false;
        int splitFrame = -1;
        auto log = runSingleTracker(wormId, frames, initWin,
            [&](int fn, const QList<Tracking::DetectedBlob>& cands) {
                splitFrame = fn;
                return cands.isEmpty() ? Tracking::DetectedBlob{} : cands.first();
            });
        for (const auto& rec : log) {
            if (rec.state == Tracking::TrackerState::PausedForSplit) {
                chosenAtSplit = rec.primary;
                splitFrame = rec.frame;
                break;
            }
        }
        return std::make_pair(splitFrame, chosenAtSplit);
    };

    const auto [leftSplitFrame, leftChosen] = runAndCapturePreferred(1, leftInit);
    const auto [rightSplitFrame, rightChosen] = runAndCapturePreferred(2, rightInit);

    require(leftSplitFrame == 10,
            "left worm should detect split at frame 10 (got " + std::to_string(leftSplitFrame) + ")");
    require(rightSplitFrame == 10,
            "right worm should detect split at frame 10 (got " + std::to_string(rightSplitFrame) + ")");
    require(leftChosen.isValid && leftChosen.centroid.x() < 154.0,
            "left tracker must prefer left child at split, not larger-overlap right child (got x=" +
                std::to_string(leftChosen.centroid.x()) + ")");
    require(rightChosen.isValid && rightChosen.centroid.x() > 160.0,
            "right tracker must prefer right child at split (got x=" +
                std::to_string(rightChosen.centroid.x()) + ")");
}

} // namespace

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    try {
        testBodyOnBodyOverlapSplit();
        testSingleWormCoilDoesNotSplit();
        testMergedClusterIgnoresPasserby();
        testLowContrastSeparationDoesNotLatch();
        testBoundaryExitDoesNotJumpToNearbyWorm();
        testBoundaryExitAndReentryAtSameEdge();
        testImmediateRemergeAfterSplitEntersMerged();
        testSplitPreservesPerWormAnchorOverLargerBboxOverlap();
    } catch (const std::exception& ex) {
        std::cerr << ex.what() << std::endl;
        return 1;
    }
    std::cout << "merge_split_regression: all checks passed" << std::endl;
    return 0;
}
