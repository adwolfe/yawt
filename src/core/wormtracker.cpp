// wormtracker.cpp
#include "wormtracker.h" // Lowercase include
#include "../utils/debugutils.h"
#include "../data/trackingcommon.h"
#include "../utils/loggingcategories.h"
#include <QDebug>
#include <QtMath>       // For qSqrt, qPow, qAbs
#include <algorithm>    // For std::sort, std::min_element etc. if needed
#include <limits>       // For std::numeric_limits
#include <QLineF>

// Route legacy TRACKING_DEBUG() to new category-based logger for this module
#ifdef TRACKING_DEBUG
#undef TRACKING_DEBUG
#endif
#define TRACKING_DEBUG() YAWT_DEBUG(lcCoreWormTracker)


// Constants for boundary expansion logic
const int MAX_EXPANSION_ITERATIONS_BOUNDARY = 5;  // Increased from 3 for more complete expansion
const double BOUNDARY_ROI_EXPANSION_FACTOR = 1.4; // Increased from 1.25 for larger expansion steps
const double MERGE_CONFIRM_RELATIVE_AREA_FACTOR = 1.3; // For confirming merge after expansion
const double MERGE_CONFIRM_ABSOLUTE_AREA_FACTOR = 1.3; // For confirming merge against max typical area
// Split recovery thresholds while in TrackingMerged:
// If the tracked blob shrinks back to <= 1.25x this worm's single-worm baseline area
// (or drops below 0.72x the peak area seen during this merge episode while near single-worm size),
// probe for a separated partner blob so TrackingMerged cannot latch onto a single worm forever.
const double MERGE_RETURN_TO_SINGLE_AREA_FACTOR = 1.25;
const double MERGE_PEAK_AREA_DROP_FACTOR = 0.72;
const double MERGE_PEAK_NEAR_SINGLE_FACTOR = 1.35;
const double SPLIT_PARTNER_MAX_DIST_ROI_MULT = 2.0;


WormTracker::WormTracker(int wormId,
                         QRectF initialSearchWindow, // This is the fixed-size search window
                         TrackingDirection direction,
                         int videoKeyFrameNum,
                         QObject *parent)
    : QObject(parent),
    m_wormId(wormId),
    m_direction(direction),
    m_framesToProcess(nullptr),
    m_searchWindowEdge(initialSearchWindow.isValid() ? initialSearchWindow.width() : 20.0), // Default if invalid
    m_minBlobArea(TrackingConstants::DEFAULT_MIN_WORM_AREA),
    m_maxBlobArea(TrackingConstants::DEFAULT_MAX_WORM_AREA),
    m_currentSearchWindow(initialSearchWindow),
    m_lastKnownPosition(initialSearchWindow.center().x(), initialSearchWindow.center().y()),
    m_videoKeyFrameNum(videoKeyFrameNum),
    m_sequenceIndex(0), // Initialize m_sequenceIndex
    m_trackingActive(false),
    m_skipMergeDetectionNextFrame(false),
    m_currentState(Tracking::TrackerState::Idle)
{
    // Constructor debug removed
    m_lastPrimaryBlob.isValid = false; // Ensure lastPrimaryBlob starts as invalid
    m_lastFullBlob.isValid = false;    // Initialize new member
}

WormTracker::~WormTracker() {
    // Destructor debug removed
}

void WormTracker::setFrames(const std::vector<cv::Mat>* frames) {
    m_framesToProcess = frames;
}

/**
 * @brief Begin per-worm tracking on the worker thread.
 * Initializes state and schedules loop progression via continueTracking().
 */
void WormTracker::startTracking() {
    TRACKING_DEBUG().noquote() << getDebugLabel("startTracking") << "startTracking - STARTING TRACKING";
    if (!m_framesToProcess || m_framesToProcess->empty()) {
        qWarning().noquote() << getDebugLabel("startTracking") << "No frames";
        emit errorOccurred(m_wormId, "No frames provided to tracker.");
        emit finished();
        return;
    }

    m_trackingActive = true;
    m_currentState = Tracking::TrackerState::TrackingSingle; // Initial state when tracking starts
    m_lastPrimaryBlob.isValid = false; // Reset for a new tracking session
    m_lastFullBlob.isValid = false;    // Reset for a new tracking session
    m_baselineSingleWormArea = 0.0;
    m_baselineAreaSamples = 0;
    m_peakMergedArea = 0.0;
    m_peakMergedHullArea = 0.0;
    m_lastBlobVideoEdges = EdgeNone;
    m_exitedAtVideoBorder = false;
    m_videoBorderExitPoint = cv::Point2f(0.f, 0.f);
    m_videoBorderExitEdges = EdgeNone;
    m_ignoredBorderBlobs.clear();
    m_sequenceIndex = 0; // Reset frame counter for new tracking session

    // Start tracking debug removed

    // Start the processing loop
    QMetaObject::invokeMethod(this, &WormTracker::continueTracking, Qt::QueuedConnection);
}

/**
 * @brief Internal loop progression invoked on the worker thread.
 * Advances frame-by-frame, emitting progress and positionUpdated/stateChanged as appropriate.
 */
void WormTracker::continueTracking() {
    TRACKING_DEBUG().noquote() << getDebugLabel("continueTracking") << "continueTracking - CALLED for frame:" << m_sequenceIndex;

    if (QThread::currentThread()->isInterruptionRequested())
    {
        m_trackingActive = false; // Stop active tracking without debug message
    }

    if (m_trackingActive && m_sequenceIndex < static_cast<int>(m_framesToProcess->size()))
    {
        const cv::Mat& currentFrame = (*m_framesToProcess)[m_sequenceIndex];
        QRectF searchRoiForThisFrame = m_currentSearchWindow; // Capture the ROI used for *this* frame's search

        if (currentFrame.empty())
        {
            qWarning().noquote() << getDebugLabel("continueTracking") << "Empty frame";
        }
        else
        {
            bool foundTargetThisFrame = false;
            if (!m_currentSearchWindow.isValid() || m_currentSearchWindow.isEmpty()) {
                qWarning().noquote() << getDebugLabel("continueTracking") << "Invalid ROI, resetting";
                m_currentSearchWindow = adjustSearchWindowPos(m_lastKnownPosition, currentFrame.size());
                searchRoiForThisFrame = m_currentSearchWindow; // Update captured ROI if it was reset
            }

            // Use the unified processFrame function with appropriate mode
            bool asMerged = (m_currentState == Tracking::TrackerState::TrackingMerged);
            foundTargetThisFrame = processFrame(asMerged, currentFrame, m_sequenceIndex, m_currentSearchWindow);

            if (!foundTargetThisFrame && m_currentState != Tracking::TrackerState::PausedForSplit) {
                // qDebug().noquote()<< "WormTracker ID" << m_wormId << ": Target search at sequence index" << m_sequenceIndex << "was skipped or unsuccessful; ROI for next frame remains" << m_currentSearchWindow;
            }
        }

        if (m_currentState != Tracking::TrackerState::PausedForSplit)
        {
            if (m_sequenceIndex % 10 == 0 || m_sequenceIndex == static_cast<int>(m_framesToProcess->size()) - 1) {
                emit progress(m_wormId, static_cast<int>((static_cast<double>(m_sequenceIndex + 1) / m_framesToProcess->size()) * 100.0));
            }
            m_sequenceIndex++;
        }

        if (m_trackingActive && (m_currentState != Tracking::TrackerState::PausedForSplit || m_sequenceIndex >= static_cast<int>(m_framesToProcess->size())) ) {
            QMetaObject::invokeMethod(this, &WormTracker::continueTracking, Qt::QueuedConnection);
        } else if (!m_trackingActive) {
            emit progress(m_wormId, 100);
            emit finished();
        }

    } else {
        if (m_trackingActive) {
            emit progress(m_wormId, 100);
            m_trackingActive = false;
        }
        // Finished debug removed
        emit finished();
    }
}

/**
 * @brief Request a cooperative stop of the tracking loop.
 * Sets the internal flag so the worker loop exits and a finished() signal follows.
 */
void WormTracker::stopTracking() {
    m_trackingActive = false;
    QMetaObject::invokeMethod(this, &WormTracker::continueTracking, Qt::QueuedConnection);
}

Tracking::DetectedBlob WormTracker::findPersistingComponent(
    const Tracking::DetectedBlob& previousFrameAnchorBlob, // Renamed for clarity
    const Tracking::DetectedBlob& currentFrameFullBlob,    // Renamed for clarity
    const cv::Size& frameSize,
    int frameNumberForDebug)
{
    Tracking::DetectedBlob persistingComponent;
    persistingComponent.isValid = false;

    if (!previousFrameAnchorBlob.isValid || previousFrameAnchorBlob.contourPoints.empty() ||
        !currentFrameFullBlob.isValid || currentFrameFullBlob.contourPoints.empty()) {
        // if (frameNumberForDebug != -1) {
        //     qDebug().noquote()<< "WormTracker ID" << m_wormId << "Frame" << frameNumberForDebug
        //              << ": findPersistingComponent called with invalid input blobs.";
        // }
        return persistingComponent;
    }

    cv::Mat prevBlobMask = cv::Mat::zeros(frameSize, CV_8UC1);
    cv::Mat currBlobMask = cv::Mat::zeros(frameSize, CV_8UC1);

    std::vector<std::vector<cv::Point>> prevContoursVec = {previousFrameAnchorBlob.contourPoints};
    cv::drawContours(prevBlobMask, prevContoursVec, 0, cv::Scalar(255), cv::FILLED);
    for (const auto& hole : previousFrameAnchorBlob.holeContourPoints) {
        std::vector<std::vector<cv::Point>> holeVec = {hole};
        cv::drawContours(prevBlobMask, holeVec, 0, cv::Scalar(0), cv::FILLED);
    }

    std::vector<std::vector<cv::Point>> currContoursVec = {currentFrameFullBlob.contourPoints};
    cv::drawContours(currBlobMask, currContoursVec, 0, cv::Scalar(255), cv::FILLED);
    for (const auto& hole : currentFrameFullBlob.holeContourPoints) {
        std::vector<std::vector<cv::Point>> holeVec = {hole};
        cv::drawContours(currBlobMask, holeVec, 0, cv::Scalar(0), cv::FILLED);
    }

    cv::Mat newGrowthMask, oldOverlapMask, prevBlobMaskNot;
    cv::bitwise_not(prevBlobMask, prevBlobMaskNot);
    cv::bitwise_and(currBlobMask, prevBlobMaskNot, newGrowthMask); // Part of current not in previous
    cv::bitwise_and(currBlobMask, prevBlobMask, oldOverlapMask);   // Part of current that IS in previous

    Tracking::DetectedBlob oldOverlapComponentDetails = findLargestBlobComponentInMask(oldOverlapMask, "OldOverlapAnalysis");
    Tracking::DetectedBlob newGrowthComponentDetails = findLargestBlobComponentInMask(newGrowthMask, "NewGrowthAnalysis");

    const double significanceThresholdFactor = 0.3; // Relative to min single worm area

    // Prioritize the overlapping part if it's significant
    if (oldOverlapComponentDetails.isValid && oldOverlapComponentDetails.area > (m_minBlobArea * significanceThresholdFactor)) {
        // Debug message removed - findPersistingComponent internal details
        persistingComponent = oldOverlapComponentDetails;
    }
    // If old overlap is not good, check if the new growth part is significant
    // This could happen if the worm moved quickly, and the "new growth" is actually the worm in a new spot.
    else if (newGrowthComponentDetails.isValid && newGrowthComponentDetails.area > (m_minBlobArea * significanceThresholdFactor)) {
        // Debug message removed - findPersistingComponent internal details
        persistingComponent = newGrowthComponentDetails;
    } else {
        // If neither is conclusive, it's hard to define a "persisting" part.
        // Fallback: if the currentFullBlob itself is plausibly a single worm, use that.
        // Otherwise, this function returns an invalid blob, and the caller might use the full current blob.
        if (currentFrameFullBlob.area >= m_minBlobArea && currentFrameFullBlob.area <= m_maxBlobArea * 1.2) { // Allow slightly larger for persistence
            // Debug message removed - findPersistingComponent internal details
            persistingComponent = currentFrameFullBlob;
        } else {
            // Debug message removed - findPersistingComponent internal details
            // persistingComponent remains invalid
        }
    }
    return persistingComponent;
}


WormTracker::FrameProcessingContext WormTracker::initializeFrameProcessing(const cv::Mat& frame, int sequenceIndex, const QRectF& searchRoi)
{
    FrameProcessingContext context;

    if (m_direction == TrackingDirection::Forward) {
        context.frameNumber = m_videoKeyFrameNum + sequenceIndex;
    } else {
        context.frameNumber = m_videoKeyFrameNum - 1 - sequenceIndex;
    }

    // debugMessage field has been removed - using getDebugLabel directly in debug statements
    context.searchWindowUsedForThisFrame = searchRoi;
    context.blobsInFixedRoi = findPlausibleBlobsInRoi(frame, searchRoi);
    context.plausibleBlobsInFixedRoi = context.blobsInFixedRoi.count();

    // Processing state debug removed

    return context;
}

// Unified frame processing - handles both single and merged tracking modes
bool WormTracker::processFrame(bool asMerged, const cv::Mat& frame, int sequenceIndex, QRectF& currentSearchWindow)
{
    TRACKING_DEBUG().noquote() << getDebugLabel("processFrame") << "processFrame - CALLED asMerged:" << asMerged;

    // 1. Initialize processing context
    FrameProcessingContext context = initializeFrameProcessing(frame, sequenceIndex, currentSearchWindow);

    // Guard video-boundary exits and re-entries so an off-screen worm cannot jump onto
    // an unrelated nearby worm inside the clamped search window.
    filterBlobsForVideoBoundaryState(context.blobsInFixedRoi, frame.size());
    context.plausibleBlobsInFixedRoi = context.blobsInFixedRoi.count();

    // 2. Process based on blob count
    if (context.plausibleBlobsInFixedRoi == 0) {
        return handleLostTracking(context, currentSearchWindow);
    } else if (context.plausibleBlobsInFixedRoi == 1) {
        return handleSingleBlobCase(asMerged, context.blobsInFixedRoi.first(), frame, context, currentSearchWindow);
    } else {
        return handleMultipleBlobsCase(asMerged, context.blobsInFixedRoi, frame, context, currentSearchWindow);
    }
}

// Handle case when no blobs are found
bool WormTracker::handleLostTracking(const FrameProcessingContext& context, QRectF& currentSearchWindow)
{
    // No debug needed for common case of no blobs found

    // Remember the video border exit point if the worm was touching the frame edge right before disappearing.
    if (!m_exitedAtVideoBorder && m_lastPrimaryBlob.isValid && m_lastBlobVideoEdges != EdgeNone) {
        m_exitedAtVideoBorder = true;
        m_videoBorderExitPoint = m_lastKnownPosition;
        m_videoBorderExitEdges = m_lastBlobVideoEdges;
        TRACKING_DEBUG().noquote() << getDebugLabel("handleLostTracking")
                                   << "Worm exited video boundary at"
                                   << m_videoBorderExitPoint.x << "," << m_videoBorderExitPoint.y
                                   << "edges:" << static_cast<int>(m_videoBorderExitEdges);
    }

    m_lastPrimaryBlob.isValid = false;
    m_lastFullBlob.isValid = false;
    m_lastBlobVideoEdges = EdgeNone;
    m_peakMergedArea = 0.0;
    m_peakMergedHullArea = 0.0;

    if (m_currentState != Tracking::TrackerState::TrackingLost &&
        m_currentState != Tracking::TrackerState::PausedForSplit) {
        m_currentState = Tracking::TrackerState::TrackingLost;
        emit stateChanged(m_wormId, m_currentState);
    } else if (m_currentState == Tracking::TrackerState::PausedForSplit &&
               !m_lastPrimaryBlob.isValid) {
        // If it was PausedForSplit but then we determined no valid blob to report
        // then it's effectively lost from that paused state.
        m_currentState = Tracking::TrackerState::TrackingLost;
        emit stateChanged(m_wormId, m_currentState);
    }

    Tracking::DetectedBlob invalidBlobForSignal; // Default invalid
    QList<Tracking::DetectedBlob> emptySplitCandidates;

    emit positionUpdated(m_wormId, context.frameNumber, invalidBlobForSignal,
                         invalidBlobForSignal, context.searchWindowUsedForThisFrame,
                         m_currentState, emptySplitCandidates);

    // Reset merge detection skip flag
    m_skipMergeDetectionNextFrame = false;

    // Debug: Verify ROI isn't changing unexpectedly
    // Debug message removed - redundant ROI update info

    return false;
}

// Check if blob touches an *interior* edge of the search window (ignoring edges flush with the video border,
// since expanding past the video frame can never uncover more of the worm).
bool WormTracker::isBlobTouchingBoundary(const Tracking::DetectedBlob& blob,
                                         const QRectF& roi,
                                         const cv::Size& frameSize) const
{
    const QRectF& b = blob.boundingBox;
    constexpr double kTol = 1.5;
    const bool leftInterior   = (roi.left() > kTol) && (b.left() <= roi.left() + kTol);
    const bool topInterior    = (roi.top() > kTol) && (b.top() <= roi.top() + kTol);
    const bool rightInterior  = (roi.right() < frameSize.width - kTol) && (b.right() >= roi.right() - kTol);
    const bool bottomInterior = (roi.bottom() < frameSize.height - kTol) && (b.bottom() >= roi.bottom() - kTol);
    return leftInterior || topInterior || rightInterior || bottomInterior;
}

uint8_t WormTracker::videoEdgesTouched(const QRectF& bbox, const cv::Size& frameSize, double marginPx) const
{
    if (frameSize.width <= 0 || frameSize.height <= 0 || !bbox.isValid()) return EdgeNone;
    uint8_t edges = EdgeNone;
    if (bbox.left() <= marginPx) edges |= EdgeLeft;
    if (bbox.top() <= marginPx) edges |= EdgeTop;
    if (bbox.right() >= frameSize.width - marginPx) edges |= EdgeRight;
    if (bbox.bottom() >= frameSize.height - marginPx) edges |= EdgeBottom;
    return edges;
}

double WormTracker::bboxGapDistance(const QRectF& a, const QRectF& b)
{
    double dx = 0.0;
    if (a.right() < b.left()) dx = b.left() - a.right();
    else if (b.right() < a.left()) dx = a.left() - b.right();

    double dy = 0.0;
    if (a.bottom() < b.top()) dy = b.top() - a.bottom();
    else if (b.bottom() < a.top()) dy = a.top() - b.bottom();

    return std::sqrt(dx * dx + dy * dy);
}

void WormTracker::filterBlobsForVideoBoundaryState(QList<Tracking::DetectedBlob>& blobs,
                                                   const cv::Size& frameSize)
{
    if (blobs.isEmpty()) {
        if (m_exitedAtVideoBorder) {
            m_ignoredBorderBlobs.clear();
        }
        return;
    }

    // 1. Worm previously exited through a video border: only allow re-entry along the same
    //    video border near the remembered exit point. Interior worms (including interior worms
    //    that later move onto the border and shrink as they exit) are tracked in
    //    m_ignoredBorderBlobs and ignored.
    if (m_exitedAtVideoBorder) {
        const double maxReentryDist = std::max(25.0, static_cast<double>(m_searchWindowEdge) * 0.75);
        const QPointF exitPt(m_videoBorderExitPoint.x, m_videoBorderExitPoint.y);
        QList<Tracking::DetectedBlob> reentryBlobs;
        QList<QRectF> nextIgnored;
        for (const auto& b : blobs) {
            if (!b.isValid) continue;

            // If this blob continues an already-ignored interior or border worm from the
            // previous frame, keep ignoring it even if it touches the border or shrinks while exiting.
            bool continuesIgnored = false;
            for (const QRectF& prevIgnored : m_ignoredBorderBlobs) {
                if (bboxGapDistance(prevIgnored, b.boundingBox) <= 10.0) {
                    continuesIgnored = true;
                    break;
                }
            }
            if (continuesIgnored) {
                nextIgnored.append(b.boundingBox);
                continue;
            }

            const uint8_t edges = videoEdgesTouched(b.boundingBox, frameSize, 4.0);
            if ((edges & m_videoBorderExitEdges) == 0) {
                // Interior worm inside the search window: remember it so if it later moves onto
                // the exit border and leaves, it won't be mistaken for a fresh re-entry.
                nextIgnored.append(b.boundingBox);
                continue;
            }

            // A worm truly re-entering from outside the FOV enters tip-first with partial body area;
            // reject full-size worms that merely brush the video border while already inside.
            if (m_baselineSingleWormArea > 0.0 && b.area > m_baselineSingleWormArea * 0.75) {
                nextIgnored.append(b.boundingBox);
                continue;
            }

            // Measure distance from exit point to candidate bounding box
            const QRectF exitBox(exitPt.x(), exitPt.y(), 0.0, 0.0);
            if (bboxGapDistance(exitBox, b.boundingBox) <= maxReentryDist) {
                reentryBlobs.append(b);
            } else {
                nextIgnored.append(b.boundingBox);
            }
        }
        blobs = std::move(reentryBlobs);
        if (!blobs.isEmpty()) {
            TRACKING_DEBUG().noquote() << getDebugLabel("filterBlobsForVideoBoundaryState")
                                       << "Worm re-entered video boundary near exit point"
                                       << m_videoBorderExitPoint.x << "," << m_videoBorderExitPoint.y;
            m_exitedAtVideoBorder = false;
            m_videoBorderExitEdges = EdgeNone;
            m_ignoredBorderBlobs.clear();
            m_skipMergeDetectionNextFrame = true;
        } else {
            m_ignoredBorderBlobs = std::move(nextIgnored);
        }
        return;
    }

    // 2. Worm was touching the video border on the previous frame: reject far-away interior blobs
    //    so that when the worm slips off-screen (dropping below minBlobArea), the tracker enters
    //    TrackingLost and remembers the exit point instead of jumping onto another worm.
    if (m_lastPrimaryBlob.isValid && m_lastBlobVideoEdges != EdgeNone) {
        const double maxEdgeBboxGap = std::max(14.0, static_cast<double>(m_searchWindowEdge) * 0.28);
        const double maxEdgeCentroidDist = std::max(20.0, static_cast<double>(m_searchWindowEdge) * 0.40);
        const double maxEdgeCentroidDistSq = maxEdgeCentroidDist * maxEdgeCentroidDist;
        const QPointF lastPos(m_lastKnownPosition.x, m_lastKnownPosition.y);

        QList<Tracking::DetectedBlob> continuousBlobs;
        QList<QRectF> rejectedBoxes;
        for (const auto& b : blobs) {
            if (!b.isValid) continue;
            const double gap = bboxGapDistance(m_lastPrimaryBlob.boundingBox, b.boundingBox);
            const double cDistSq = Tracking::sqDistance(lastPos, b.centroid);
            if (gap <= maxEdgeBboxGap || cDistSq <= maxEdgeCentroidDistSq) {
                continuousBlobs.append(b);
            } else {
                rejectedBoxes.append(b.boundingBox);
            }
        }
        if (continuousBlobs.isEmpty()) {
            // Seed ignored blobs for the Lost state that handleLostTracking() is about to enter.
            m_ignoredBorderBlobs = std::move(rejectedBoxes);
        }
        blobs = std::move(continuousBlobs);
    }
}

// Handle a single blob case
bool WormTracker::handleSingleBlobCase(bool asMerged, const Tracking::DetectedBlob& blob,
                                      const cv::Mat& frame, const FrameProcessingContext& context,
                                      QRectF& currentSearchWindow)
{
    TRACKING_DEBUG().noquote() << getDebugLabel("handleSingleBlobCase") << "handleSingleBlobCase - CALLED asMerged:" << asMerged << "area:" << blob.area;

    // Debug removed - found single blob

    bool touchesBoundary = isBlobTouchingBoundary(blob, context.searchWindowUsedForThisFrame, frame.size());

    if (!touchesBoundary) {
        return handleNonBoundaryBlob(asMerged, blob, context, frame, currentSearchWindow);
    } else {
        return handleBoundaryTouchingBlob(asMerged, blob, frame, context, currentSearchWindow);
    }
}

// Handle a blob that's fully contained in the ROI
bool WormTracker::handleNonBoundaryBlob(bool asMerged, const Tracking::DetectedBlob& blob,
                                       const FrameProcessingContext& context, const cv::Mat& frame, QRectF& currentSearchWindow)
{
    TRACKING_DEBUG().noquote() << getDebugLabel("handleNonBoundaryBlob") << "handleNonBoundaryBlob - CALLED asMerged:" << asMerged << "area:" << blob.area;

    // Split detection only applies while in TrackingMerged (a single worm cannot split from itself).
    if (asMerged) {
        const bool sharpSplit = detectSplitByAreaReduction(blob);
        const bool baselineOrPeakDrop = !sharpSplit && isMergedAreaBackToSingle(blob);

        if (sharpSplit || baselineOrPeakDrop) {
            // Proactively expand ROI to look for the separated partner, even though this blob doesn't touch the boundary
            QRectF expandedRoi = context.searchWindowUsedForThisFrame;

            for (int i = 0; i < MAX_EXPANSION_ITERATIONS_BOUNDARY; ++i) {
                qreal newWidth = expandedRoi.width() * BOUNDARY_ROI_EXPANSION_FACTOR;
                qreal newHeight = expandedRoi.height() * BOUNDARY_ROI_EXPANSION_FACTOR;
                expandedRoi.setSize(QSizeF(newWidth, newHeight));
                expandedRoi.moveCenter(blob.centroid);

                expandedRoi.setX(qMax(0.0, expandedRoi.x()));
                expandedRoi.setY(qMax(0.0, expandedRoi.y()));
                if (expandedRoi.right() > frame.cols) expandedRoi.setRight(frame.cols);
                if (expandedRoi.bottom() > frame.rows) expandedRoi.setBottom(frame.rows);
                expandedRoi.setWidth(qMin(expandedRoi.width(), static_cast<qreal>(frame.cols)));
                expandedRoi.setHeight(qMin(expandedRoi.height(), static_cast<qreal>(frame.rows)));
            }

            QList<Tracking::DetectedBlob> splitCandidates;
            QList<Tracking::DetectedBlob> blobsInExpandedRoi = findPlausibleBlobsInRoi(frame, expandedRoi);

            double minSplitBlobArea = m_minBlobArea * 0.5;
            for (const auto& b : blobsInExpandedRoi) {
                if (b.isValid && b.area >= minSplitBlobArea) {
                    splitCandidates.append(b);
                }
            }

            if (sharpSplit) {
                // If only one blob exists in the expanded region and it is still noticeably larger
                // than a single worm, the merged worms likely coiled/overlapped tighter rather than
                // separating — stay TrackingMerged until two distinct blobs actually appear.
                const bool stillMultiWormSingleBlob =
                    (splitCandidates.size() < 2) &&
                    (m_baselineSingleWormArea > 0.0) &&
                    (blob.area > m_baselineSingleWormArea * MERGE_RETURN_TO_SINGLE_AREA_FACTOR);
                if (!stillMultiWormSingleBlob) {
                    if (splitCandidates.isEmpty()) {
                        splitCandidates.append(blob);
                    }
                    return updateTrackingState(blob, blob, splitCandidates,
                                              Tracking::TrackerState::PausedForSplit,
                                              context, frame.size(), currentSearchWindow);
                }
            }

            // For baseline-return / cumulative-peak recovery, only trigger a split once at least
            // two distinct nearby blobs exist — preventing false splits when two worms are still
            // stacked 100% body-on-body (1 blob) or when an unrelated worm is far away.
            QList<Tracking::DetectedBlob> nearbyCandidates =
                filterNearbySplitCandidates(splitCandidates, blob.centroid);
            if (nearbyCandidates.size() >= 2) {
                TRACKING_DEBUG().noquote() << getDebugLabel("handleNonBoundaryBlob")
                                           << "Merged blob returned to single-worm size with"
                                           << nearbyCandidates.size() << "nearby candidates — triggering split"
                                           << "(Area:" << blob.area << "Baseline:" << m_baselineSingleWormArea
                                           << "Peak:" << m_peakMergedArea << ")";
                return updateTrackingState(blob, blob, nearbyCandidates,
                                          Tracking::TrackerState::PausedForSplit,
                                          context, frame.size(), currentSearchWindow);
            }
        }

        // Still merged (no split confirmed)
        return updateTrackingState(blob, blob, QList<Tracking::DetectedBlob>(),
                                  Tracking::TrackerState::TrackingMerged,
                                  context, frame.size(), currentSearchWindow);
    }

    // In single mode, check for merge
    bool confirmedMerge = detectMergeByAreaIncrease(blob);

    if (confirmedMerge) {
        TRACKING_DEBUG().noquote() << getDebugLabel("handleNonBoundaryBlob") << "handleNonBoundaryBlob - MERGE confirmed - Area:" << blob.area;
        return updateTrackingState(blob, blob, QList<Tracking::DetectedBlob>(),
                                  Tracking::TrackerState::TrackingMerged,
                                  context, frame.size(), currentSearchWindow);
    } else {
        // Continue normal single tracking
        return updateTrackingState(blob, blob, QList<Tracking::DetectedBlob>(),
                                  Tracking::TrackerState::TrackingSingle,
                                  context, frame.size(), currentSearchWindow);
    }
}

// Expand a blob that touches the boundary
Tracking::DetectedBlob WormTracker::expandBlobTouchingBoundary(const Tracking::DetectedBlob& initialBlob,
                                                             QRectF& expandedRoi, const cv::Mat& frame)
{
    // Debug removed - boundary expansion routine
    Tracking::DetectedBlob expandedBlob = initialBlob;

    // Declare blobsInExpanded outside the loop so it's accessible after the loop completes
    QList<Tracking::DetectedBlob> blobsInExpanded;

    for (int i = 0; i < MAX_EXPANSION_ITERATIONS_BOUNDARY; ++i) {
        qreal newWidth = expandedRoi.width() * BOUNDARY_ROI_EXPANSION_FACTOR;
        qreal newHeight = expandedRoi.height() * BOUNDARY_ROI_EXPANSION_FACTOR;
        QPointF center = expandedBlob.isValid ? expandedBlob.centroid : expandedRoi.center();

        expandedRoi.setSize(QSizeF(newWidth, newHeight));
        expandedRoi.moveCenter(center);

        // Ensure ROI stays within frame bounds
        expandedRoi.setX(qMax(0.0, expandedRoi.x()));
        expandedRoi.setY(qMax(0.0, expandedRoi.y()));
        if (expandedRoi.right() > frame.cols) expandedRoi.setRight(frame.cols);
        if (expandedRoi.bottom() > frame.rows) expandedRoi.setBottom(frame.rows);
        expandedRoi.setWidth(qMin(expandedRoi.width(), static_cast<qreal>(frame.cols)));
        expandedRoi.setHeight(qMin(expandedRoi.height(), static_cast<qreal>(frame.rows)));

        // Debug message removed - expansion iteration details

        blobsInExpanded = findPlausibleBlobsInRoi(frame, expandedRoi);
        // Debug message removed - expanded ROI blob count

        if (blobsInExpanded.isEmpty()) {
            // Debug message removed - empty expanded ROI info
            break;
        }

        // Prefer the expanded blob that overlaps initialBlob (largest bbox intersection)
        // so a stray nearby worm cannot hijack boundary expansion of a large merged cluster.
        Tracking::DetectedBlob bestOverlapBlob;
        bestOverlapBlob.isValid = false;
        double maxOverlapArea = 0.0;

        Tracking::DetectedBlob closestInExpansion;
        closestInExpansion.isValid = false;
        double minDistToOriginal = std::numeric_limits<double>::max();

        for (const auto& b : blobsInExpanded) {
            if (!b.isValid) continue;
            const QRectF inter = initialBlob.boundingBox.intersected(b.boundingBox);
            const double overlapArea = (inter.width() > 0.0 && inter.height() > 0.0)
                                           ? (inter.width() * inter.height())
                                           : 0.0;
            if (overlapArea > maxOverlapArea) {
                maxOverlapArea = overlapArea;
                bestOverlapBlob = b;
            }
            double d = Tracking::sqDistance(initialBlob.centroid, b.centroid);
            if (d < minDistToOriginal) {
                minDistToOriginal = d;
                closestInExpansion = b;
            }
        }

        expandedBlob = bestOverlapBlob.isValid
                           ? bestOverlapBlob
                           : (closestInExpansion.isValid ? closestInExpansion : blobsInExpanded.first());

        // Debug message removed - selected blob details

        // Check if ANY blob in the expanded ROI touches an interior edge of expandedRoi
        bool anyBlobTouchesBoundary = false;
        for (const auto& b : blobsInExpanded) {
            if (b.isValid && isBlobTouchingBoundary(b, expandedRoi, frame.size())) {
                anyBlobTouchesBoundary = true;
            }
        }

        // Only stop expansion if NO blobs touch boundary or we've reached max iterations
        bool allBlobsFullyContained = !anyBlobTouchesBoundary;
        if (allBlobsFullyContained || i == MAX_EXPANSION_ITERATIONS_BOUNDARY - 1) {
            // Debug message removed - expansion completion details
            break;
        }
    }

    // Expanded blob details debug removed

    // Log information about all blobs in the final expanded ROI
    if (blobsInExpanded.size() > 1) {
        // Debug message removed - expanded ROI blob details
    }

    return expandedBlob;
}
// Handle a blob that touches the boundary
bool WormTracker::handleBoundaryTouchingBlob(bool asMerged, const Tracking::DetectedBlob& blob,
                                            const cv::Mat& frame, const FrameProcessingContext& context,
                                            QRectF& currentSearchWindow)
{
    TRACKING_DEBUG().noquote() << getDebugLabel("handleBoundaryTouchingBlob") << "handleBoundaryTouchingBlob - CALLED asMerged:" << asMerged << "area:" << blob.area;

    // Try to expand the blob by growing the ROI and re-thresholding
    // Expand ROI to get full blob
    QRectF expandedRoi = context.searchWindowUsedForThisFrame;
    Tracking::DetectedBlob expandedBlob = expandBlobTouchingBoundary(blob, expandedRoi, frame);

    // After expansion, expandedBlob is our best guess for the full entity
    Tracking::DetectedBlob blobToReport = expandedBlob;
    Tracking::DetectedBlob blobForAnchor;

    // Debug message removed - expanded blob measurements

    // Log previous blob info for comparison
    if (m_lastPrimaryBlob.isValid) {
        // Debug message removed - previous primary blob details
    }

    if (m_lastFullBlob.isValid) {
        // Debug message removed - previous full blob details
    }

    // Determine anchor: if previously tracked, find persisting part. Otherwise, anchor is the full blob.
    if (m_lastPrimaryBlob.isValid) {
        Tracking::DetectedBlob persisted = findPersistingComponent(m_lastPrimaryBlob, blobToReport, frame.size(), context.frameNumber);
        // While merged, don't let a tiny shrinking rear-tail overlap sliver drag the search
        // window far behind the moving merged cluster (which lets a passing worm hijack selection).
        const bool persistedTooSmall =
            asMerged && persisted.isValid &&
            (persisted.area < m_minBlobArea || persisted.area < blobToReport.area * 0.25);
        blobForAnchor = (persisted.isValid && !persistedTooSmall) ? persisted : blobToReport;
    } else {
        blobForAnchor = blobToReport;
    }

    // Split detection only applies while in TrackingMerged.
    if (asMerged) {
        const bool sharpSplit = detectSplitByAreaReduction(expandedBlob);
        const bool baselineOrPeakDrop = !sharpSplit && isMergedAreaBackToSingle(expandedBlob);

        if (sharpSplit || baselineOrPeakDrop) {
            QList<Tracking::DetectedBlob> splitCandidates;
            QList<Tracking::DetectedBlob> blobsInExpandedRoi = findPlausibleBlobsInRoi(frame, expandedRoi);

            double minSplitBlobArea = m_minBlobArea * 0.5;
            for (const auto& b : blobsInExpandedRoi) {
                if (b.isValid && b.area >= minSplitBlobArea) {
                    splitCandidates.append(b);
                }
            }

            if (sharpSplit) {
                const bool stillMultiWormSingleBlob =
                    (splitCandidates.size() < 2) &&
                    (m_baselineSingleWormArea > 0.0) &&
                    (expandedBlob.area > m_baselineSingleWormArea * MERGE_RETURN_TO_SINGLE_AREA_FACTOR);
                if (!stillMultiWormSingleBlob) {
                    TRACKING_DEBUG().noquote() << getDebugLabel("handleBoundaryTouchingBlob")
                                               << "handleBoundaryTouchingBlob - SPLIT detected with"
                                               << splitCandidates.size() << "candidates";
                    return updateTrackingState(blobForAnchor, blobToReport, splitCandidates,
                                             Tracking::TrackerState::PausedForSplit, context, frame.size(), currentSearchWindow);
                }
            }

            QList<Tracking::DetectedBlob> nearbyCandidates =
                filterNearbySplitCandidates(splitCandidates, expandedBlob.centroid);
            if (nearbyCandidates.size() >= 2) {
                TRACKING_DEBUG().noquote() << getDebugLabel("handleBoundaryTouchingBlob")
                                           << "Boundary merged blob returned to single-worm size with"
                                           << nearbyCandidates.size() << "nearby candidates — triggering split"
                                           << "(Area:" << expandedBlob.area << "Baseline:" << m_baselineSingleWormArea
                                           << "Peak:" << m_peakMergedArea << ")";
                return updateTrackingState(blobForAnchor, blobToReport, nearbyCandidates,
                                         Tracking::TrackerState::PausedForSplit, context, frame.size(), currentSearchWindow);
            }
        }

        // In merged mode, continue as merged
        return updateTrackingState(blobForAnchor, blobToReport, QList<Tracking::DetectedBlob>(),
                                 Tracking::TrackerState::TrackingMerged, context, frame.size(), currentSearchWindow);
    }

    // Check for merge if in single mode
    bool confirmedMerge = detectMergeByAreaIncrease(blobToReport);

    if (confirmedMerge) {
        TRACKING_DEBUG().noquote() << getDebugLabel("handleBoundaryTouchingBlob") << "handleBoundaryTouchingBlob - MERGE confirmed - Area:" << blobToReport.area;
        return updateTrackingState(blobForAnchor, blobToReport, QList<Tracking::DetectedBlob>(),
                                 Tracking::TrackerState::TrackingMerged, context, frame.size(), currentSearchWindow);
    } else {
        // If it wasn't a merge, it's a single worm. Anchor and report should ideally be the same.
        blobForAnchor = blobToReport;
        return updateTrackingState(blobForAnchor, blobToReport, QList<Tracking::DetectedBlob>(),
                                 Tracking::TrackerState::TrackingSingle, context, frame.size(), currentSearchWindow);
    }
}

// Handle multiple blobs case
bool WormTracker::handleMultipleBlobsCase(bool asMerged, const QList<Tracking::DetectedBlob>& blobs,
                                         const cv::Mat& frame, const FrameProcessingContext& context,
                                         QRectF& currentSearchWindow)
{
    TRACKING_DEBUG().noquote() << getDebugLabel("handleMultipleBlobsCase") << "handleMultipleBlobsCase - CALLED asMerged:" << asMerged << "blobCount:" << blobs.size();
    if (asMerged) {
        // For merged mode, multiple blobs might indicate a split
        // Multiple blobs debug removed
        
        // If any blob touches an interior ROI boundary, expand to capture the full merged entity.
        bool anyBlobTouchesBoundary = false;
        for (const auto& blob : blobs) {
            if (isBlobTouchingBoundary(blob, context.searchWindowUsedForThisFrame, frame.size())) {
                anyBlobTouchesBoundary = true;
                break;
            }
        }
        if (anyBlobTouchesBoundary) {
            // Use the blob closest to the last primary blob as the expansion anchor.
            Tracking::DetectedBlob boundaryAnchor = selectBestBlobCandidate(blobs);
            return handleBoundaryTouchingBlob(asMerged, boundaryAnchor, frame, context, currentSearchWindow);
        }

        // Select best candidate
        Tracking::DetectedBlob bestCandidate = selectBestBlobCandidate(blobs);

        if (!bestCandidate.isValid) {
            return handleLostTracking(context, currentSearchWindow);
        }

        // Check if this is a split: multiple distinct blobs are already inside the fixed search
        // window, so trigger split if area dropped sharply OR returned to single-worm size / dropped from merge peak.
        bool isSplit = detectSplitByAreaReduction(bestCandidate) || isMergedAreaBackToSingle(bestCandidate);

        if (isSplit) {
            // Report all blobs as split candidates
            return updateTrackingState(bestCandidate, bestCandidate, blobs,
                                     Tracking::TrackerState::PausedForSplit, context, frame.size(), currentSearchWindow);
        } else {
            // Find persisting component for anchor
            Tracking::DetectedBlob anchor;
            if (m_lastPrimaryBlob.isValid) {
                Tracking::DetectedBlob persisted = findPersistingComponent(m_lastPrimaryBlob, bestCandidate, frame.size(), context.frameNumber);
                anchor = persisted.isValid ? persisted : bestCandidate;
            } else {
                anchor = bestCandidate;
            }
            
            return updateTrackingState(anchor, bestCandidate, QList<Tracking::DetectedBlob>(), 
                                     Tracking::TrackerState::TrackingMerged, context, frame.size(), currentSearchWindow);
        }
    } else {
        // For single mode, multiple blobs might still indicate a merge if 3+ worms are in view
        // Multiple blobs debug removed

        // Select the blob closest to the previous primary blob
        Tracking::DetectedBlob searchCandidate = selectBestBlobCandidate(blobs);

        if (!searchCandidate.isValid) {
            return handleLostTracking(context, currentSearchWindow);
        }

        bool touchesBoundary = isBlobTouchingBoundary(searchCandidate, context.searchWindowUsedForThisFrame, frame.size());

        if (!touchesBoundary) {
            // Non-boundary case: still allow merge detection based on area jump
            bool confirmedMerge = detectMergeByAreaIncrease(searchCandidate);
            if (confirmedMerge) {
                TRACKING_DEBUG().noquote() << getDebugLabel("handleMultipleBlobsCase")
                                           << "handleMultipleBlobsCase - MERGE confirmed (multi-blob, non-boundary) - Area:"
                                           << searchCandidate.area;
                return updateTrackingState(searchCandidate, searchCandidate, QList<Tracking::DetectedBlob>(),
                                         Tracking::TrackerState::TrackingMerged, context, frame.size(), currentSearchWindow);
            }
            return updateTrackingState(searchCandidate, searchCandidate, QList<Tracking::DetectedBlob>(),
                                     Tracking::TrackerState::TrackingSingle, context, frame.size(), currentSearchWindow);
        } else {
            // Boundary case, need to expand
            return handleBoundaryTouchingBlob(asMerged, searchCandidate, frame, context, currentSearchWindow);
        }
    }
}

// Find persisting anchor using existing findPersistingComponent
Tracking::DetectedBlob WormTracker::findPersistingAnchor(const Tracking::DetectedBlob& currentBlob,
                                                      const cv::Size& frameSize,
                                                      const FrameProcessingContext& context)
{
    if (!m_lastPrimaryBlob.isValid) {
        return currentBlob;
    }

    Tracking::DetectedBlob persisted = findPersistingComponent(m_lastPrimaryBlob, currentBlob, frameSize, context.frameNumber);
    return persisted.isValid ? persisted : currentBlob;
}

// Select best blob from multiple candidates
Tracking::DetectedBlob WormTracker::selectBestBlobCandidate(const QList<Tracking::DetectedBlob>& blobs)
{
    if (blobs.isEmpty()) {
        Tracking::DetectedBlob invalidBlob;
        invalidBlob.isValid = false;
        return invalidBlob;
    }

    // While TrackingMerged, restrict candidates to blobs that overlap m_lastFullBlob
    // (if any exist) so an unrelated non-overlapping passerby worm cannot steal focus if
    // the anchor drifted, without bypassing the per-worm m_lastPrimaryBlob distance check
    // when the merged blob splits into multiple overlapping children.
    const QList<Tracking::DetectedBlob>* candidatePool = &blobs;
    QList<Tracking::DetectedBlob> overlappingFullBlobs;
    QList<Tracking::DetectedBlob> overlappingPrimaryBlobs;
    if (m_currentState == Tracking::TrackerState::TrackingMerged && m_lastFullBlob.isValid) {
        for (const Tracking::DetectedBlob& currentBlob : blobs) {
            if (!currentBlob.isValid) continue;
            const QRectF inter = m_lastFullBlob.boundingBox.intersected(currentBlob.boundingBox);
            if (inter.width() > 0.0 && inter.height() > 0.0) {
                overlappingFullBlobs.append(currentBlob);
            }
        }
        if (!overlappingFullBlobs.isEmpty()) {
            candidatePool = &overlappingFullBlobs;
            if (m_lastPrimaryBlob.isValid) {
                for (const Tracking::DetectedBlob& currentBlob : overlappingFullBlobs) {
                    const QRectF inter = m_lastPrimaryBlob.boundingBox.intersected(currentBlob.boundingBox);
                    if (inter.width() > 0.0 && inter.height() > 0.0) {
                        overlappingPrimaryBlobs.append(currentBlob);
                    }
                }
                if (!overlappingPrimaryBlobs.isEmpty()) {
                    candidatePool = &overlappingPrimaryBlobs;
                }
            }
        }
    }

    // Default to largest blob in the candidate pool (blobs are sorted by area in findPlausibleBlobsInRoi)
    Tracking::DetectedBlob bestCandidate = candidatePool->first();

    // If we have previous tracking info, refine selection
    if (m_lastPrimaryBlob.isValid) {
        double minSqDist = std::numeric_limits<double>::max();
        Tracking::DetectedBlob closestBlob;
        closestBlob.isValid = false;

        for (const Tracking::DetectedBlob& currentBlob : *candidatePool) {
            if (currentBlob.isValid) {
                double sqDist = Tracking::sqDistance(m_lastPrimaryBlob.centroid, currentBlob.centroid);
                if (sqDist < minSqDist) {
                    minSqDist = sqDist;
                    closestBlob = currentBlob;
                }
            }
        }

        if (closestBlob.isValid) {
            bestCandidate = closestBlob;
        }
    }

    return bestCandidate;
}

// Detect split by area reduction
bool WormTracker::detectSplitByAreaReduction(const Tracking::DetectedBlob& currentBlob)
{
    TRACKING_DEBUG().noquote() << getDebugLabel("detectSplitByAreaReduction") << "detectSplitByAreaReduction - CALLED with currentArea:" << currentBlob.area;

    if (!m_lastFullBlob.isValid || m_lastFullBlob.area <= 0.0 || m_lastFullBlob.convexHullArea <= 0.0) {
        TRACKING_DEBUG().noquote() << getDebugLabel("detectSplitByAreaReduction") << "detectSplitByAreaReduction - No valid lastFullBlob area/hull, returning false";
        return false;
    }

    // Calculate both area metrics
    double hullAreaRatio = currentBlob.convexHullArea / m_lastFullBlob.convexHullArea;
    double regularAreaRatio = currentBlob.area / m_lastFullBlob.area;

    // Split threshold: Both hull area AND regular area must show significant reduction
    // Both metrics must be less than 80% of previous frame's values
    bool isSplit = (hullAreaRatio < 0.80) && (regularAreaRatio < 0.80);

    TRACKING_DEBUG().noquote() << getDebugLabel("detectSplitByAreaReduction")
                      << "detectSplitByAreaReduction - CurrentArea:" << currentBlob.area
                      << "LastArea:" << m_lastFullBlob.area
                      << "HullRatio:" << QString::number(hullAreaRatio, 'f', 3)
                      << "RegularRatio:" << QString::number(regularAreaRatio, 'f', 3)
                      << "IsSplit:" << isSplit;

    return isSplit;
}

bool WormTracker::isMergedAreaBackToSingle(const Tracking::DetectedBlob& currentBlob) const
{
    if (!currentBlob.isValid || currentBlob.area <= 0.0) {
        return false;
    }

    // 1. Blob area has returned to this worm's single-worm baseline (catches low-area body-on-body
    //    overlaps where merged area never exceeded ~1.2x and thus couldn't drop >20% in one frame).
    if (m_baselineSingleWormArea > 0.0 &&
        currentBlob.area <= m_baselineSingleWormArea * MERGE_RETURN_TO_SINGLE_AREA_FACTOR) {
        return true;
    }

    // 2. Cumulative area drop from the peak area seen during this merge episode (catches gradual
    //    multi-frame peel-apart or splits where the remaining worm straightened and kept its hull
    //    large), guarded so two worms simply coiling tightly on top of each other don't false-split.
    if (m_peakMergedArea > 0.0 &&
        currentBlob.area < m_peakMergedArea * MERGE_PEAK_AREA_DROP_FACTOR &&
        (m_baselineSingleWormArea <= 0.0 ||
         currentBlob.area <= m_baselineSingleWormArea * MERGE_PEAK_NEAR_SINGLE_FACTOR)) {
        return true;
    }

    return false;
}

QList<Tracking::DetectedBlob> WormTracker::filterNearbySplitCandidates(
    const QList<Tracking::DetectedBlob>& candidates,
    const QPointF& anchorCenter) const
{
    const double maxDist = std::max(20.0, static_cast<double>(m_searchWindowEdge) * SPLIT_PARTNER_MAX_DIST_ROI_MULT);
    const double maxDistSq = maxDist * maxDist;

    QList<Tracking::DetectedBlob> nearby;
    for (const auto& b : candidates) {
        if (!b.isValid) continue;
        if (Tracking::sqDistance(anchorCenter, b.centroid) <= maxDistSq) {
            nearby.append(b);
        }
    }
    return nearby;
}

void WormTracker::updateSingleWormAreaBaseline(const Tracking::DetectedBlob& blob)
{
    if (!blob.isValid || blob.area < m_minBlobArea) return;
    // Allow seeding on the first valid single frame; thereafter skip boundary-clipped blobs
    // so partial views don't pull the baseline down.
    if (m_baselineAreaSamples > 0 && blob.touchesSearchWindow) return;

    if (m_baselineAreaSamples == 0) {
        m_baselineSingleWormArea = blob.area;
        m_baselineAreaSamples = 1;
        return;
    }

    // Ignore extreme outliers once warmed up so transient threshold glitches or missed merges
    // cannot corrupt the single-worm reference.
    if (m_baselineAreaSamples >= 5 &&
        (blob.area < m_baselineSingleWormArea * 0.5 || blob.area > m_baselineSingleWormArea * 1.5)) {
        return;
    }

    if (m_baselineAreaSamples < 10) {
        m_baselineSingleWormArea =
            (m_baselineSingleWormArea * m_baselineAreaSamples + blob.area) / (m_baselineAreaSamples + 1);
    } else {
        constexpr double alpha = 0.05;
        m_baselineSingleWormArea = (1.0 - alpha) * m_baselineSingleWormArea + alpha * blob.area;
    }
    ++m_baselineAreaSamples;
}

// Detect merge by area increase
bool WormTracker::detectMergeByAreaIncrease(const Tracking::DetectedBlob& currentBlob)
{
    TRACKING_DEBUG().noquote() << getDebugLabel("detectMergeByAreaIncrease") << "detectMergeByAreaIncrease - CALLED with currentArea:" << currentBlob.area;

    // Even immediately after resuming from a split or recovering from TrackingLost, a blob that
    // is unmistakably multi-worm relative to this worm's single-worm baseline MUST enter
    // TrackingMerged (otherwise two trackers can sit in TrackingSingle on the same multi-worm
    // blob and collapse onto one worm when it later separates).
    if (m_baselineAreaSamples >= 5 && m_baselineSingleWormArea > 0.0) {
        const double baselineFactor =
            (m_skipMergeDetectionNextFrame || !m_lastPrimaryBlob.isValid) ? 1.50 : 1.65;
        if (currentBlob.area > m_baselineSingleWormArea * baselineFactor) {
            TRACKING_DEBUG().noquote() << getDebugLabel("detectMergeByAreaIncrease")
                              << "detectMergeByAreaIncrease - MERGE by baseline area - Current:" << currentBlob.area
                              << "Baseline:" << m_baselineSingleWormArea
                              << "Factor:" << baselineFactor;
            return true;
        }
    }

    if (m_skipMergeDetectionNextFrame) {
        TRACKING_DEBUG().noquote() << getDebugLabel("detectMergeByAreaIncrease") << "detectMergeByAreaIncrease - Skipping merge detection this frame";
        return false;
    }

    bool isMerge = false;
    if (m_lastPrimaryBlob.isValid) {
        // When the previous frame was clipped by the video border, its visible area is
        // artificially small. Use at least the worm's single-worm baseline as reference so
        // sliding/re-entering back into the frame doesn't falsely trigger TrackingMerged.
        const double referenceArea =
            (m_lastBlobVideoEdges != EdgeNone && m_baselineSingleWormArea > 0.0)
                ? std::max(m_lastPrimaryBlob.area, m_baselineSingleWormArea)
                : m_lastPrimaryBlob.area;
        if (currentBlob.area > referenceArea * MERGE_CONFIRM_RELATIVE_AREA_FACTOR) {
            isMerge = true;
            TRACKING_DEBUG().noquote() << getDebugLabel("detectMergeByAreaIncrease")
                              << "detectMergeByAreaIncrease - MERGE by relative area - Current:" << currentBlob.area
                              << "Ref:" << referenceArea
                              << "Last:" << m_lastPrimaryBlob.area
                              << "Factor:" << MERGE_CONFIRM_RELATIVE_AREA_FACTOR;
        }
    }

    if (currentBlob.area > m_maxBlobArea * MERGE_CONFIRM_ABSOLUTE_AREA_FACTOR) {
        isMerge = true;
        TRACKING_DEBUG().noquote() << getDebugLabel("detectMergeByAreaIncrease")
                          << "detectMergeByAreaIncrease - MERGE by absolute area - Current:" << currentBlob.area
                          << "Max:" << m_maxBlobArea
                          << "Factor:" << MERGE_CONFIRM_ABSOLUTE_AREA_FACTOR;
    }

    TRACKING_DEBUG().noquote() << getDebugLabel("detectMergeByAreaIncrease") << "detectMergeByAreaIncrease - Result isMerge:" << isMerge;

    return isMerge;
}

// Update tracking state and emit signals
bool WormTracker::updateTrackingState(const Tracking::DetectedBlob& blobForAnchor,
                                    const Tracking::DetectedBlob& blobToReport,
                                    const QList<Tracking::DetectedBlob>& splitCandidates,
                                    Tracking::TrackerState nextState,
                                    const FrameProcessingContext& context,
                                    const cv::Size& frameSize,
                                    QRectF& currentSearchWindow)
{
    if (!blobToReport.isValid || !blobForAnchor.isValid) {
        // Debug removed - invalid blobs case
        return handleLostTracking(context, currentSearchWindow);
    }

    // Update state if changed
    const Tracking::TrackerState prevState = m_currentState;
    if (m_currentState != nextState) {
        m_currentState = nextState;
        emit stateChanged(m_wormId, m_currentState);
    }

    // Maintain single-worm area baseline and non-shrinking merge-episode peak area.
    const uint8_t currentVideoEdges =
        videoEdgesTouched(blobForAnchor.boundingBox, frameSize) |
        videoEdgesTouched(blobToReport.boundingBox, frameSize);
    if (nextState == Tracking::TrackerState::TrackingSingle) {
        // Avoid letting border-clipped partial bodies drag down the single-worm area baseline.
        if (currentVideoEdges == EdgeNone || m_baselineAreaSamples == 0) {
            updateSingleWormAreaBaseline(blobToReport);
        }
        m_peakMergedArea = 0.0;
        m_peakMergedHullArea = 0.0;
    } else if (nextState == Tracking::TrackerState::TrackingMerged) {
        if (prevState != Tracking::TrackerState::TrackingMerged) {
            m_peakMergedArea = blobToReport.area;
            m_peakMergedHullArea = blobToReport.convexHullArea;
        } else {
            m_peakMergedArea = std::max(m_peakMergedArea, blobToReport.area);
            m_peakMergedHullArea = std::max(m_peakMergedHullArea, blobToReport.convexHullArea);
        }
    } else {
        m_peakMergedArea = 0.0;
        m_peakMergedHullArea = 0.0;
    }

    // Update position tracking — for ring-shaped (coiled) blobs, snap to the nearest
    // outer contour point rather than the geometric centroid, which falls in the hole.
    cv::Point2f newPosition(static_cast<float>(blobForAnchor.centroid.x()),
                            static_cast<float>(blobForAnchor.centroid.y()));
    if (!blobForAnchor.holeContourPoints.empty() && !blobForAnchor.contourPoints.empty()) {
        double minDistSq = std::numeric_limits<double>::max();
        for (const cv::Point& pt : blobForAnchor.contourPoints) {
            double dx = pt.x - m_lastKnownPosition.x;
            double dy = pt.y - m_lastKnownPosition.y;
            double dSq = dx*dx + dy*dy;
            if (dSq < minDistSq) {
                minDistSq = dSq;
                newPosition = cv::Point2f(static_cast<float>(pt.x), static_cast<float>(pt.y));
            }
        }
    }
    m_lastKnownPosition = newPosition;

    // Verify frame size is valid
    if (frameSize.width <= 0 || frameSize.height <= 0) {
        qWarning().noquote() << getDebugLabel("updateTrackingState") << "Invalid frame size";
        // Use a fallback size to prevent ROI calculation errors
        cv::Size fallbackSize(1280, 720);
        QRectF nextFrameSearchRoi = adjustSearchWindowPos(m_lastKnownPosition, fallbackSize);
        // Debug removed - fallback frame size message
        currentSearchWindow = nextFrameSearchRoi;
    } else {
        QRectF nextFrameSearchRoi = adjustSearchWindowPos(m_lastKnownPosition, frameSize);
        // Debug messages removed - ROI adjustment details
        currentSearchWindow = nextFrameSearchRoi;
    }

    // Store blob information
    m_lastPrimaryBlob = blobForAnchor;
    m_lastFullBlob = blobToReport;
    m_lastBlobVideoEdges = currentVideoEdges;
    m_exitedAtVideoBorder = false;
    m_videoBorderExitEdges = EdgeNone;
    m_ignoredBorderBlobs.clear();

    // Emit position update
    emit positionUpdated(m_wormId, context.frameNumber,
                        m_lastPrimaryBlob, m_lastFullBlob,
                        context.searchWindowUsedForThisFrame,
                        m_currentState, splitCandidates);

    // ROI has already been updated above, verify it's valid
    // Debug message removed - final ROI details

    if (!currentSearchWindow.isValid() || currentSearchWindow.isEmpty()) {
        qWarning().noquote() << getDebugLabel("updateTrackingState") << "Invalid ROI";
        // Create emergency fallback ROI centered on the worm with the initial ROI size
        currentSearchWindow = QRectF(
            m_lastKnownPosition.x - m_searchWindowEdge/2,
            m_lastKnownPosition.y - m_searchWindowEdge/2,
            m_searchWindowEdge,
            m_searchWindowEdge
        );
        // Debug removed - emergency fallback ROI message
    }

    // Reset merge detection skip flag
    m_skipMergeDetectionNextFrame = false;

    return true;
}

// Legacy method implementations for backward compatibility
bool WormTracker::processFrameAsSingle(const cv::Mat& frame, int sequenceIndex, QRectF& currentSearchWindowInOut)
{
    return processFrame(false, frame, sequenceIndex, currentSearchWindowInOut);
}

bool WormTracker::processFrameAsMerged(const cv::Mat& frame, int sequenceIndex, QRectF& currentSearchWindowInOut)
{
    return processFrame(true, frame, sequenceIndex, currentSearchWindowInOut);
}


void WormTracker::resumeTrackingWithAssignedTarget(const Tracking::DetectedBlob& targetBlob)
{
    if (m_currentState != Tracking::TrackerState::PausedForSplit) {
        qWarning().noquote() << getDebugLabel("resumeTrackingWithAssignedTarget") << "Not in PausedForSplit state";
        return;
    }

    int frameNumber = (m_direction == TrackingDirection::Forward) ?
                                  m_videoKeyFrameNum + m_sequenceIndex :
                                  m_videoKeyFrameNum - 1 - m_sequenceIndex;

    TRACKING_DEBUG().noquote() << getDebugLabel("resumeTrackingWithAssignedTarget")
                      << "resumeTrackingWithAssignedTarget - Resuming with target - Valid:" << targetBlob.isValid
                      << (targetBlob.isValid ? QString(" Area:%1 Pos:%2,%3").arg(targetBlob.area).arg(targetBlob.centroid.x()).arg(targetBlob.centroid.y()) : QString());

    if (!targetBlob.isValid) {
        qWarning().noquote() << getDebugLabel("resumeTrackingWithAssignedTarget") << "Invalid blob";
        m_currentState = Tracking::TrackerState::TrackingLost;
        m_lastPrimaryBlob.isValid = false;
        m_lastFullBlob.isValid = false;
        // m_trackingActive = false; // Don't stop the loop, let it try to recover or finish
        emit stateChanged(m_wormId, m_currentState);
        // Emit a lost position update for this frame
        if (m_framesToProcess && m_sequenceIndex < static_cast<int>(m_framesToProcess->size()) && m_sequenceIndex >=0) {
            Tracking::DetectedBlob invalidBlob;
            QList<Tracking::DetectedBlob> emptySplitCandidates;
            emit positionUpdated(m_wormId, frameNumber, invalidBlob, invalidBlob, m_currentSearchWindow, m_currentState, emptySplitCandidates);
        }
        m_sequenceIndex++; // Advance frame, even if lost, to continue processing sequence
        if (m_trackingActive) {
            QMetaObject::invokeMethod(this, &WormTracker::continueTracking, Qt::QueuedConnection);
        } else {
            emit finished();
        }
        return;
    }

    m_lastKnownPosition = cv::Point2f(static_cast<float>(targetBlob.centroid.x()), static_cast<float>(targetBlob.centroid.y()));

    cv::Size currentFrameCvSize = cv::Size(640,480); // Fallback
    if (m_framesToProcess && m_sequenceIndex < static_cast<int>(m_framesToProcess->size()) && m_sequenceIndex >= 0) {
        if (!m_framesToProcess->at(m_sequenceIndex).empty()) {
            currentFrameCvSize = m_framesToProcess->at(m_sequenceIndex).size();
        }
    } else if (m_framesToProcess && !m_framesToProcess->empty()) {
        if (!m_framesToProcess->at(0).empty()) {
            currentFrameCvSize = m_framesToProcess->at(0).size();
        }
    }

    m_currentSearchWindow = adjustSearchWindowPos(m_lastKnownPosition, currentFrameCvSize);
    m_lastPrimaryBlob = targetBlob; // This is the anchor
    m_lastFullBlob = targetBlob;    // And also what's reported
    m_lastBlobVideoEdges = videoEdgesTouched(targetBlob.boundingBox, currentFrameCvSize);
    m_exitedAtVideoBorder = false;
    m_videoBorderExitEdges = EdgeNone;
    m_ignoredBorderBlobs.clear();
    // If a 3+ worm cluster split partially (e.g. into a 2-worm blob + 1 single worm),
    // keep the tracker on the multi-worm blob in TrackingMerged so it detects the next split.
    const bool stillMergedTarget =
        (m_baselineSingleWormArea > 0.0) &&
        (targetBlob.area > m_baselineSingleWormArea * 1.45);
    if (stillMergedTarget) {
        m_peakMergedArea = targetBlob.area;
        m_peakMergedHullArea = targetBlob.convexHullArea;
        m_currentState = Tracking::TrackerState::TrackingMerged;
    } else {
        m_peakMergedArea = 0.0;
        m_peakMergedHullArea = 0.0;
        m_currentState = Tracking::TrackerState::TrackingSingle; // Resumed as single
    }
    m_skipMergeDetectionNextFrame = true; // Skip merge detection for one frame after resuming from split
    // emit stateChanged(m_wormId, m_currentState); // State change will be implicit in next positionUpdate

    TRACKING_DEBUG().noquote() << getDebugLabel("resumeTrackingWithAssignedTarget") << "resumeTrackingWithAssignedTarget - Resumed tracking as single worm";

    // Emit position update for the *current* frame where it was paused, now with the assigned target
    if (m_framesToProcess && m_sequenceIndex < static_cast<int>(m_framesToProcess->size()) && m_sequenceIndex >=0) {
        int frameNumber = (m_direction == TrackingDirection::Forward) ?
                                      m_videoKeyFrameNum + m_sequenceIndex :
                                      m_videoKeyFrameNum - 1 - m_sequenceIndex;
        // searchWindowUsedForThisFrame would be the ROI when it paused. We might not have it easily here.
        // Using m_currentSearchWindow (which is now for the *next* frame) is not ideal for this specific emit.
        // For simplicity, we can pass the new m_currentSearchWindow or the old one if stored.
        // Let's assume the ROI that *led* to pause is what TM cares about, but we don't have it.
        // So, we pass the ROI that will be used *next*.
        QList<Tracking::DetectedBlob> emptySplitCandidates;
        emit positionUpdated(m_wormId, frameNumber, m_lastPrimaryBlob, m_lastFullBlob, m_currentSearchWindow, m_currentState, emptySplitCandidates);
    }


    m_sequenceIndex++; // Advance to process the *next* frame

    if (m_trackingActive) {
        QMetaObject::invokeMethod(this, &WormTracker::continueTracking, Qt::QueuedConnection);
    } else { // Should not happen if resume is called correctly
        emit finished();
    }
}


Tracking::DetectedBlob WormTracker::findLargestBlobComponentInMask(const cv::Mat& mask, const QString& /*debugContextName*/) {
    Tracking::DetectedBlob resultBlob;
    resultBlob.isValid = false;
    if (mask.empty() || cv::countNonZero(mask) == 0) {
        return resultBlob;
    }

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask.clone(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    if (contours.empty()) {
        return resultBlob;
    }

    double maxArea = 0;
    int largestContourIdx = -1;
    for (size_t i = 0; i < contours.size(); i++) {
        double area = cv::contourArea(contours[i]);
        if (area > maxArea) {
            maxArea = area;
            largestContourIdx = static_cast<int>(i);
        }
    }

    if (largestContourIdx != -1 && maxArea > (m_minBlobArea * 0.1)) {
        const auto& largestContour = contours[largestContourIdx];
        cv::Moments mu = cv::moments(largestContour);
        if (mu.m00 > std::numeric_limits<double>::epsilon()) {
            resultBlob.centroid = QPointF(static_cast<qreal>(mu.m10 / mu.m00), static_cast<qreal>(mu.m01 / mu.m00));
            cv::Rect cvBox = cv::boundingRect(largestContour);
            resultBlob.boundingBox = QRectF(cvBox.x, cvBox.y, cvBox.width, cvBox.height);
            resultBlob.area = maxArea;
            resultBlob.contourPoints = largestContour;
            resultBlob.isValid = true;
        }
    }
    return resultBlob;
}


QList<Tracking::DetectedBlob> WormTracker::findPlausibleBlobsInRoi(const cv::Mat& fullFrame, const QRectF& roi) {
    return Tracking::findAllPlausibleBlobsInRoi(fullFrame, roi,
                                                m_minBlobArea, m_maxBlobArea,
                                                TrackingConstants::DEFAULT_MIN_ASPECT_RATIO,
                                                TrackingConstants::DEFAULT_MAX_ASPECT_RATIO);
}

// Helper method to generate consistent debug labels
QString WormTracker::getDebugLabel(const QString& functionName) const {
    int displayId = m_wormId;
    if (m_direction == TrackingDirection::Backward) {
        displayId = -m_wormId;
    }

    int frameNumber = -1;
    if (m_direction == TrackingDirection::Forward) {
        frameNumber = (m_videoKeyFrameNum + m_sequenceIndex);
    } else {
        frameNumber = (m_videoKeyFrameNum - 1 - m_sequenceIndex);
    }

    return QString("WT: %1|FN%2|").arg(displayId).arg(frameNumber);
}

QRectF WormTracker::adjustSearchWindowPos(const cv::Point2f& wormCenter, const cv::Size& frameSize) {
    qreal roiWidth = m_searchWindowEdge;
    qreal roiHeight = m_searchWindowEdge;
    qreal roiX = static_cast<qreal>(wormCenter.x) - roiWidth / 2.0;
    qreal roiY = static_cast<qreal>(wormCenter.y) - roiHeight / 2.0;

    roiX = qMax(0.0, roiX);
    roiY = qMax(0.0, roiY);

    if (roiX + roiWidth > frameSize.width) {
        roiX = static_cast<qreal>(frameSize.width) - roiWidth;
    }
    if (roiY + roiHeight > frameSize.height) {
        roiY = static_cast<qreal>(frameSize.height) - roiHeight;
    }
    roiX = qMax(0.0, roiX);
    roiY = qMax(0.0, roiY);

    roiWidth = qMin(roiWidth, static_cast<qreal>(frameSize.width));
    roiHeight = qMin(roiHeight, static_cast<qreal>(frameSize.height));

    return QRectF(roiX, roiY, roiWidth, roiHeight);
}
