/**
 * @file wormtracker.h
 * @brief Per-worm tracker processing frames forward/backward from a keyframe.
 *
 * Responsibilities:
 *  - Maintain per-worm tracking state and a fixed-size search window.
 *  - For each frame, choose an anchor (primary) blob, report the full blob, and emit updates.
 *  - Detect and react to merges/splits/lost-tracking scenarios; pause on split for external resolution.
 *  - Emit lifecycle and progress signals suitable for cross-thread consumption.
 *
 * State machine notes (Tracking::TrackerState, declared in trackingcommon.h):
 *  - Idle: constructed; startTracking() not yet called. Never re-entered.
 *  - TrackingSingle: tracking a single worm-sized blob.
 *  - TrackingMerged: blob likely represents multiple worms (merged entity).
 *  - PausedForSplit: split detected; the tracker stops advancing frames and reports the candidate blobs
 *    via positionUpdated(). TrackingManager resolves the split synchronously in its frame-update handler
 *    and queues resumeTrackingWithAssignedTarget(), which returns the tracker to TrackingSingle or
 *    TrackingLost.
 *  - TrackingLost: target not found; attempt recovery using last-known position/ROI heuristics.
 *  - Transitions are driven by helpers such as updateTrackingState(), detectSplitByAreaReduction(),
 *    detectMergeByAreaIncrease(), and boundary/area plausibility checks.
 *
 * Signals (semantics):
 *  - positionUpdated(wormId, frameNumber, primaryBlob, fullBlob, searchWindowUsed, state, splitCandidates):
 *      Per-frame update. primaryBlob is the anchor used to extend the track; fullBlob may be larger (merged) for state logic.
 *      splitCandidates is populated only when entering PausedForSplit.
 *  - splitDetectedAndPaused(wormId, frameNumber, detectedBlobs):
 *      Emitted when a merged entity appears to split. The tracker pauses. TrackingManager should resolve by calling
 *      resumeTrackingWithAssignedTarget(...).
 *  - stateChanged(wormId, newState, associatedEntityId):
 *      State transitions for UI/manager consumption; associatedEntityId may reference a merge representative if applicable.
 *  - progress(wormId, percentDone), finished(), errorOccurred(wormId, msg):
 *      Lifecycle/progress reporting from the worker thread.
 *
 * Threading:
 *  - Instances are intended to run on their own QThread. All signals should be delivered via queued connections
 *    to TrackingManager/UI. The underlying frames pointer is non-owning and must remain valid for the tracker lifetime.
 *
 * Public API (semantics):
 *  - WormTracker(int wormId, QRectF initialSearchWindow, TrackingDirection direction, int videoKeyFrameNum, QObject* parent):
 *      Construct a tracker for a conceptual worm. initialSearchWindow is the fixed-size search window (centered on the worm at keyframe);
 *      direction selects forward/backward traversal; videoKeyFrameNum is the absolute keyframe index in the original video.
 *  - setFrames(const std::vector<cv::Mat>* frames):
 *      Non-owning pointer to pre-processed frames (forward or reverse order depending on direction). Must remain valid during tracking.
 *  - startTracking():
 *      Begin processing on the worker thread; emits progress/positionUpdated/stateChanged and eventually finished()/errorOccurred().
 *  - continueTracking():
 *      Internal loop progression; typically invoked by the tracker's own thread control.
 *  - stopTracking():
 *      Request a cooperative stop; a finished() signal will follow once the loop exits.
 *  - resumeTrackingWithAssignedTarget(const Tracking::DetectedBlob& targetBlob):
 *      Resume after PausedForSplit by assigning the selected post-split target (chosen by TrackingManager).
 *
 * Private helpers (high-level intent):
 *  - processFrame/processFrameAsSingle/processFrameAsMerged:
 *      Core per-frame decision logic; selects primary/full blobs, evaluates boundaries, and updates state.
 *  - handleLostTracking/handleSingleBlobCase/handleMultipleBlobsCase:
 *      Branch handlers for common scenarios; may transition to Lost/PausedForSplit/TrackingAsMerged.
 *  - detectSplitByAreaReduction/detectMergeByAreaIncrease:
 *      Heuristics guiding transitions between single vs merged states.
 *  - findPersistingAnchor/findPersistingComponent/selectBestBlobCandidate:
 *      Blob selection utilities emphasizing temporal consistency across frames.
 *  - initializeFrameProcessing/adjustSearchWindowPos/findPlausibleBlobsInRoi:
 *      ROI management and candidate enumeration within the fixed-size search window.
 */

// wormtracker.h
#ifndef WORMTRACKER_H
#define WORMTRACKER_H

#include <QObject>
#include <QThread>
#include <QRectF>
#include <QPointF>
#include <QList>
#include <QSizeF>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#if __has_include(<opencv2/geometry.hpp>)
#include <opencv2/geometry.hpp>
#endif

#include "trackingcommon.h" // Defines Tracking::DetectedBlob

class WormTracker : public QObject {
    Q_OBJECT

public:
    enum class TrackingDirection {
        Forward,
        Backward
    };
    Q_ENUM(TrackingDirection)

    // Helper structure for frame processing
    struct FrameProcessingContext {
        int frameNumber;
        QRectF searchWindowUsedForThisFrame;
        QList<Tracking::DetectedBlob> blobsInFixedRoi;
        int plausibleBlobsInFixedRoi;
    };

    explicit WormTracker(int wormId,
                         QRectF initialSearchWindow, // This is the fixed-size search window
                         TrackingDirection direction,
                         int videoKeyFrameNum, // Original video keyframe number
                         QObject *parent = nullptr);
    ~WormTracker();

    void setFrames(const std::vector<cv::Mat>* frames); // Pointer to avoid copying large data
    int getWormId() const { return m_wormId; }
    TrackingDirection getDirection() const { return m_direction; }
    Tracking::TrackerState getCurrentTrackerState() const { return m_currentState; }
    cv::Point2f getLastKnownPosition() const { return m_lastKnownPosition; }
    double getBaselineSingleWormArea() const { return m_baselineSingleWormArea; }
    //Tracking::DetectedBlob getLastPrimaryBlob() const { return m_lastPrimaryBlob; } // Getter for the last tracked blob


public slots:
    void startTracking();
    void continueTracking(); // Internal slot for loop progression
    void stopTracking();     // Request to stop the tracking loop
    //void resumeTrackingWithNewTarget(int targetId, const Tracking::DetectedBlob& targetBlob); // Called by TrackingManager after a split
    void resumeTrackingWithAssignedTarget(const Tracking::DetectedBlob& targetBlob);
    //void confirmTargetIsMerged(int mergedEntityID, const QPointF& mergedBlobCentroid, const QRectF& mergedBlobRoi); // Called by TrackingManager


signals:
    void finished(); // Emitted when the tracker has finished its work (completed, stopped, or errored)
    void progress(int wormId, int percentDone); // Reports percentage of frames processed

    /**
     * @brief Emitted each frame a worm's position is updated.
     * @param wormId The conceptual ID of the worm being tracked.
     * @param frameNumber The absolute frame index in the source video.
     * @param primaryBlob The characteristics of the blob chosen as the primary target for this frame.
     * @param fullBlob The full blob being tracked (could be merged entity).
     * @param searchWindowUsed The fixed-size search window that was used to find blobs in this frame.
     * @param currentState The current tracking state.
     * @param splitCandidates List of all candidate blobs when in PausedForSplit state (empty otherwise).
     */
    void positionUpdated(int wormId,
                         int frameNumber,
                         const Tracking::DetectedBlob& primaryBlob,
                         const Tracking::DetectedBlob& fullBlob,
                         QRectF searchWindowUsed,
                         Tracking::TrackerState currentState,
                         const QList<Tracking::DetectedBlob>& splitCandidates = QList<Tracking::DetectedBlob>());

    /**
     * @brief Emitted when the tracker was in a merged state and detects that the merged entity has split.
     * The tracker will pause after emitting this, awaiting instruction from TrackingManager.
     * @param wormId The ID of the worm this tracker is responsible for.
     * @param frameNumber The frame number where the split was detected.
     * @param detectedBlobs A list of all distinct blobs found after the split.
     */
    void splitDetectedAndPaused(int wormId,
                                int frameNumber,
                                const QList<Tracking::DetectedBlob>& detectedBlobs);

    /**
     * @brief Emitted when the tracker's internal state changes.
     * @param wormId The ID of the worm.
     * @param newState The new TrackerState.
     * @param associatedEntityId Optional: If merged, the ID of the entity it's merged with (e.g. representative ID from TrackingManager).
     * If split, could be an ID related to the split event.
     */
    void stateChanged(int wormId, Tracking::TrackerState newState, int associatedEntityId = -1);

    void errorOccurred(int wormId, QString errorMessage); // If an unrecoverable error happens


private:
    // Main processing logic for a frame
    bool processFrame(bool asMerged, const cv::Mat& frame, int sequenceIndex, QRectF& currentSearchWindow);
    bool processFrameAsSingle(const cv::Mat& frame, int sequenceIndex, QRectF& currentSearchWindowInOut);
    bool processFrameAsMerged(const cv::Mat& frame, int sequenceIndex, QRectF& currentSearchWindowInOut);
    //bool processFrameAsMergedWorms(const cv::Mat& frame, int sequenceIndex, QRectF& currentFixedSearchRoiInOut);
    
    // Helper methods for unified frame processing
    bool handleLostTracking(const FrameProcessingContext& context, QRectF& currentSearchWindow);
    bool handleSingleBlobCase(bool asMerged, const Tracking::DetectedBlob& blob, const cv::Mat& frame, 
                             const FrameProcessingContext& context, QRectF& currentSearchWindow);
    bool handleMultipleBlobsCase(bool asMerged, const QList<Tracking::DetectedBlob>& blobs, 
                                const cv::Mat& frame, const FrameProcessingContext& context, QRectF& currentSearchWindow);
    bool handleNonBoundaryBlob(bool asMerged, const Tracking::DetectedBlob& blob, 
                              const FrameProcessingContext& context, const cv::Mat& frame, QRectF& currentSearchWindow);
    bool handleBoundaryTouchingBlob(bool asMerged, const Tracking::DetectedBlob& blob, 
                                   const cv::Mat& frame, const FrameProcessingContext& context, QRectF& currentSearchWindow);
    
    // Blob analysis helpers
    Tracking::DetectedBlob expandBlobTouchingBoundary(const Tracking::DetectedBlob& initialBlob, 
                                                    QRectF& expandedRoi, const cv::Mat& frame);
    bool detectSplitByAreaReduction(const Tracking::DetectedBlob& currentBlob);
    bool isMergedAreaBackToSingle(const Tracking::DetectedBlob& currentBlob) const;
    QList<Tracking::DetectedBlob> filterNearbySplitCandidates(
        const QList<Tracking::DetectedBlob>& candidates,
        const QPointF& anchorCenter) const;
    void updateSingleWormAreaBaseline(const Tracking::DetectedBlob& blob);
    bool detectMergeByAreaIncrease(const Tracking::DetectedBlob& currentBlob);
    Tracking::DetectedBlob findPersistingAnchor(const Tracking::DetectedBlob& currentBlob, 
                                              const cv::Size& frameSize, const FrameProcessingContext& context);
    Tracking::DetectedBlob selectBestBlobCandidate(const QList<Tracking::DetectedBlob>& blobs);
    bool updateTrackingState(const Tracking::DetectedBlob& blobForAnchor, const Tracking::DetectedBlob& blobToReport,
                            const QList<Tracking::DetectedBlob>& splitCandidates, Tracking::TrackerState nextState,
                            const FrameProcessingContext& context, const cv::Size& frameSize, QRectF& currentSearchWindow);
    bool isBlobTouchingBoundary(const Tracking::DetectedBlob& blob, const QRectF& roi, const cv::Size& frameSize) const;
    enum VideoEdgeFlag : uint8_t {
        EdgeNone   = 0,
        EdgeLeft   = 1 << 0,
        EdgeRight  = 1 << 1,
        EdgeTop    = 1 << 2,
        EdgeBottom = 1 << 3
    };
    uint8_t videoEdgesTouched(const QRectF& bbox, const cv::Size& frameSize, double marginPx = 2.0) const;
    static double bboxGapDistance(const QRectF& a, const QRectF& b);
    void filterBlobsForVideoBoundaryState(QList<Tracking::DetectedBlob>& blobs, const cv::Size& frameSize);

    // Helper functions
    FrameProcessingContext initializeFrameProcessing(const cv::Mat& frame, int sequenceIndex, const QRectF& searchRoi);
    QRectF adjustSearchWindowPos(const cv::Point2f& wormCenter, const cv::Size& frameSize); // Adjusts fixed-size ROI position
    QList<Tracking::DetectedBlob> findPlausibleBlobsInRoi(const cv::Mat& fullFrame, const QRectF& roi);
    Tracking::DetectedBlob findLargestBlobComponentInMask(const cv::Mat& mask, const QString& debugContextName);
    
    // Debug helper function
    QString getDebugLabel(const QString& functionName) const;

    /**
     * @brief Analyzes the overlap and new growth between a blob from the previous frame
     * and a (potentially larger/merged) blob in the current frame.
     * @param previousFrameBlob The DetectedBlob of the worm from the previous frame.
     * @param currentFrameBlob The DetectedBlob from the current frame (could be a merged entity).
     * @param frameSize The size of the current video frame (for creating masks).
     * @param frameNumberForDebug Optional: Frame number for debug logging.
     * @return A DetectedBlob representing the most likely continuation of previousFrameBlob
     * within currentFrameBlob. Returns an invalid DetectedBlob if analysis is inconclusive.
     */
    Tracking::DetectedBlob findPersistingComponent(
        const Tracking::DetectedBlob& previousFrameBlob,
        const Tracking::DetectedBlob& currentFrameBlob,
        const cv::Size& frameSize,
        int frameNumberForDebug = -1);


    // --- Configuration & State (Permanent or set at init) ---
    int m_wormId;                           // Conceptual ID of the worm this tracker instance is for
    TrackingDirection m_direction;          // Forward or Backward from keyframe
    const std::vector<cv::Mat>* m_framesToProcess; // Pointer to frame data (not owned)
    qreal m_searchWindowEdge;                 // Edge length of the fixed square search window
    int m_videoKeyFrameNum;                 // Original video keyframe number where tracking starts
    double m_minBlobArea;                   // Plausibility parameter: minimum blob area
    double m_maxBlobArea;                   // Plausibility parameter: maximum blob area (for a single worm)

    // --- Transient State (Changes during tracking) ---
    QRectF m_currentSearchWindow;              // Current fixed-size ROI used for searching in the current frame
    cv::Point2f m_lastKnownPosition;        // Last known centroid of the tracked blob (used as fallback)
    int m_sequenceIndex;                    // Index into m_framesToProcess (0..N-1); NOT a video frame number
    bool m_trackingActive;                  // Flag to control the tracking loop
    bool m_skipMergeDetectionNextFrame;     // Flag to skip merge detection for one frame after resuming from split
    Tracking::TrackerState m_currentState;            // Current operational state of this tracker
    Tracking::DetectedBlob m_lastPrimaryBlob; // Characteristics of the blob successfully tracked in the *previous* frame
    Tracking::DetectedBlob m_lastFullBlob;  // basically a state descriptor
        // This is updated *after* processing a frame and choosing a target.

    // Per-worm single-worm area baseline (updated only on clean TrackingSingle frames)
    // and non-shrinking merge-episode peak area, used to prevent TrackingMerged from
    // latching onto a single worm after a gradual or low-contrast separation.
    double m_baselineSingleWormArea = 0.0;
    int    m_baselineAreaSamples = 0;
    double m_peakMergedArea = 0.0;
    double m_peakMergedHullArea = 0.0;

    // Video-boundary exit/reentry state: remembers where a worm left the field of view
    // so it stays Lost rather than jumping onto another worm, while re-acquiring if it
    // re-enters along the same video border near the exit point.
    uint8_t     m_lastBlobVideoEdges = EdgeNone;
    bool        m_exitedAtVideoBorder = false;
    cv::Point2f m_videoBorderExitPoint{0.f, 0.f};
    uint8_t     m_videoBorderExitEdges = EdgeNone;
    // Bounding boxes of interior/exiting border blobs ignored on the previous Lost frame,
    // so an interior worm shrinking as it exits cannot be mistaken for a new re-entry.
    QList<QRectF> m_ignoredBorderBlobs;
};

#endif // WORMTRACKER_H
