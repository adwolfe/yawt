/**
 * @file trackingmanager.h
 * @brief Coordinates multi-worm tracking, video processing, and cross-thread orchestration.
 *
 * Responsibilities:
 *  - Orchestrate end-to-end tracking: initial video processing, per-worm trackers (forward/backward),
 *    frame-atomic merge/split handling, progress aggregation, and finalization.
 *  - Own/coordinate worker threads (video processing, per-worm tracking, result saving).
 *  - Persist run metadata (threshold settings, input blobs) and populate merge history in storage.
 *
 * Threading model:
 *  - GUI thread constructs and connects to TrackingManager.
 *  - Video processing workers run on QThreads (chunked).
 *  - Per-worm trackers (forward/backward) run on QThreads.
 *  - Result saving reads an owned value snapshot on a separate QThread.
 *  - Cross-thread communication via queued signals/slots; registerMetaTypes() registers custom types.
 *
 * Lifecycle:
 *  - startFullTrackingProcess(...) initializes and launches workers.
 *  - cancelTracking() requests cooperative stop.
 *  - cleanupThreadsAndObjects() joins/cleans workers and clears transient state.
 *  - Emits trackingFinishedSuccessfully(...), trackingCancelled(), or trackingFailed(QString) on terminal states.
 *
 * Key signals:
 *  - overallTrackingProgress(int) — aggregate percent.
 *  - trackingStatusUpdate(QString) — human-readable status (e.g., chunk x/y, saving n%).
 *  - allTracksUpdated(Tracking::AllWormTracks) — incremental consolidated tracks.
 *  - trackingFinishedSuccessfully(QString), trackingFailed(QString), trackingCancelled().
 *  - savingProgress(int, QString), then centerlineFinished() after successful saving.
 *
 * Key data structures:
 *  - SharedBlob — per-frame merged-blob record used for merge/split logic.
 *  - m_frameMergeRecords, m_splitResolutionMap — per-frame maps for merge/split tracking.
 *  - m_trackHistory, m_wormTrackersList — per-worm frame-keyed track history and live workers.
 */
 // trackingmanager.h
#ifndef TRACKINGMANAGER_H
#define TRACKINGMANAGER_H

#include <QObject>
#include <QList>
#include <QMap>
#include "centerlinetypes.h"
#include <QString>
#include <QRectF>
#include <QThread>
#include <QSet>
#include <QMutex>
#include <QSharedPointer>
#include <QDateTime>
#include <QPointer>
#include <QDir>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>

#include "../data/trackingcommon.h"
#include <map>
#include "processing/videoprocessor.h" // For VideoProcessor type, not direct instantiation here
#include "wormtracker.h"    // For WormTracker type and enums
#include "../data/trackingdatastorage.h" // Central data storage
#include "centerlineworker.h"
#include "sharedblob.h"

// Constants for matching shared blobs on a frame
// SHARED_BLOB_IOU_THRESHOLD:
//   IoU threshold used to decide whether two bounding boxes (on the same frame) represent the
//   same physical merged blob. Higher values reduce false-positive merges but may split legitimate
//   merged blobs. Tune cautiously; affects merge history and split resolution.
// SHARED_BLOB_CENTROID_MAX_DIST_SQ:
//   Squared pixel distance threshold between centroids to consider blobs as the same physical
//   object on a frame. Kept squared to avoid costly sqrt; e.g., 100.0 ~= 10px radius.
//   Used as a secondary check alongside IoU to stabilize matching under small jitter.
const double SHARED_BLOB_IOU_THRESHOLD = 0.5;
const double SHARED_BLOB_CENTROID_MAX_DIST_SQ = 100.0;

// Split handling. A WormTracker that detects a split enters TrackerState::PausedForSplit and stops
// advancing frames, but it is never left waiting on other trackers or on the user: handleFrameUpdate()
// resolves the split synchronously (processFrameSpecificSplit -> attemptImmediateSplitResolution) and
// queues WormTracker::resumeTrackingWithAssignedTarget() with the chosen blob, or with an invalid blob
// to send the tracker to TrackingLost. The "paused" state therefore lasts only until that queued call
// runs on the tracker's thread. m_splitResolutionMap records the outcome per frame and worm.
// Forward declarations
class TrackingDataStorage;
namespace Debug { class DebugDataStore; }


class TrackingManager : public QObject {
    Q_OBJECT

public:
    /**
     * @brief Construct a TrackingManager with internally managed storage and models.
     * @param parent Optional QObject parent.
     */
    explicit TrackingManager(QObject* parent = nullptr);
    /**
     * @brief Construct a TrackingManager with external storage.
     * @param storage Pointer to central data storage (not owned if externally managed).
     * @param parent Optional QObject parent.
     */
    explicit TrackingManager(TrackingDataStorage* storage, QObject* parent = nullptr);
    explicit TrackingManager(TrackingDataStorage* storage,
                             Debug::DebugDataStore* debugStore,
                             QObject* parent = nullptr);
    /**
     * @brief Destructor. Ensures cleanup of worker threads and transient state.
     */
    ~TrackingManager();
    
    void setUmPerPixel(double umPerPixel);   // spatial scale in micrometres per pixel

    /**
     * @brief Set the active-contour parameters used by CenterlineWorker for ring/coiled
     *        frames during the post-tracking centerline phase.
     *
     * Must be called before startCenterlineComputation() (i.e. before tracking finishes
     * or just at startup) for the values to be picked up by the worker.
     */
    void setCenterlineSnakeParams(const Centerline::CenterlineSnakeParams& params);
    void setCenterlineEnabled(bool enabled);
    bool lastCenterlinePassRan() const { return m_lastCenterlinePassRan; }
    void setSkipMergedFrames(bool skip);
    void setEstimateMergedCenterlines(bool enable);
    void setSmoothCenterline(bool smooth);
    void setMaxReversalFraction(float fraction);
    void setLoadedRunContext(const QString& videoPath,
                             const QString& runDirectory,
                             int keyFrameNum);
    QString currentRunDirectory() const { return m_runDirectory; }
    QString currentVideoPath() const { return m_videoPath; }
    int currentKeyFrame() const { return m_keyFrameNum; }

public slots:
    /**
     * @brief Start a full multi-worm tracking run.
     * @param videoPath Path to the source video.
     * @param dataDirectory Optional per-run data directory (metadata, outputs).
     * @param keyFrameNum Frame index chosen as the keyframe.
     * @param initialWorms Initial worm descriptors (IDs, ROIs, colors).
     * @param settings Thresholding parameters for pre-processing.
     * @param totalFramesInVideoHint Optional hint for total frames (progress/bounds).
     * @param startFrame First included absolute frame (zero-based).
     * @param stopFrame Last included absolute frame, or -1 for the end of the video.
     */
    void startFullTrackingProcess(const QString& videoPath,
                                  const QString& dataDirectory,
                                  int keyFrameNum,
                                  const std::vector<Tracking::InitialWormInfo>& initialWorms,
                                  const Thresholding::ThresholdSettings& settings,
                                  int totalFramesInVideoHint,
                                  int startFrame = 0, int stopFrame = -1);
    /**
     * @brief Request cancellation of the current tracking run.
     *
     * Sets internal cancellation flags and asks workers to stop cooperatively.
     * A terminal signal (trackingCancelled or trackingFailed) will follow.
     */
    void cancelTracking();
    /**
     * @brief Join/clean all worker threads and clear transient state.
     *
     * Safe to call after cancel/fail or before a new run; idempotent.
     */
    void cleanupThreadsAndObjects(); // Made public slot so it can be called via QMetaObject::invokeMethod
    void startCenterlineComputation(); // Launch post-tracking centerline worker via QMetaObject::invokeMethod

private slots:
    // Video processing slots
    void handleInitialProcessingComplete(const std::vector<cv::Mat>& finalForwardFrames,
                                         const std::vector<cv::Mat>& finalReversedFrames,
                                         double fps,
                                         cv::Size frameSize);
    void handleVideoChunkProcessingError(int chunkId, const QString& errorMessage);
    void handleRangeProcessingProgress(int chunkId, int percentage);
    void handleRangeProcessingComplete(int chunkId,
                                       const std::vector<cv::Mat>& processedFrames,
                                       bool wasForwardChunk);

    // WormTracker slots
    void handleFrameUpdate(int reportingConceptualWormId,
                           int frameNumber,
                           const Tracking::DetectedBlob& primaryBlob, // Anchor blob for track history
                           const Tracking::DetectedBlob& fullBlob,    // Full blob for merge/state processing
                           QRectF searchWindowUsed,
                           Tracking::TrackerState currentState,
                           const QList<Tracking::DetectedBlob>& splitCandidates = QList<Tracking::DetectedBlob>());
    void handleWormTrackerFinished();
    void handleWormTrackerError(int reportingConceptualWormId, QString errorMessage);
    void handleWormTrackerProgress(int reportingConceptualWormId, int percentDone);

    // Centerline computation slots
    void handleCenterlineFinished();
    void handleCenterlineFailed(const QString& reason);

signals:
    /**
     * @brief Aggregate percent progress (0–100) across video processing and all trackers.
     */
    void overallTrackingProgress(int percentage);
    /**
     * @brief Human-readable status updates (e.g., "Processing chunk x/y", "Saving video n%").
     */
    void trackingStatusUpdate(const QString& statusMessage);
    /**
     * @brief Incremental consolidated tracks for UI/storage.
     * @param tracks Map of conceptual worm IDs to their current/complete tracks.
     */
    void allTracksUpdated(const Tracking::AllWormTracks& tracks);
    /**
     * @brief Tracking phase complete; centerlines and final saving follow.
     * @param outputPath Destination for the final workbook, which is not saved yet.
     */
    void trackingFinishedSuccessfully(const QString& outputPath);
    /**
     * @brief Emitted when the run fails irrecoverably.
     * @param reason Human-readable error explanation.
     */
    void trackingFailed(const QString& reason);
    /**
     * @brief Emitted when user/system cancellation completes.
     */
    void trackingCancelled();

    /**
     * @brief Percent complete (0–100) for the post-tracking centerline computation phase.
     */
    void centerlineProgress(int percentage);
    /**
     * @brief Emitted after centerline processing and successful final saving.
     */
    void centerlineFinished();

    // Progress through the final save phase; 100 is emitted only after success.
    void savingProgress(int percentage, const QString& status);


private:
    // Core logic for frame-atomic merge/split handling
    void processFrameSpecificMerge(int signedWormId, int frameNumber,
                                   const Tracking::DetectedBlob& reportedFullBlob,
                                   WormTracker* reportingTrackerInstance);
    void processFrameSpecificSplit(int signedWormId, int frameNumber,
                                   const QList<Tracking::DetectedBlob>& allSplitCandidates,
                                   const Tracking::DetectedBlob& chosenCandidate,
                                   WormTracker* reportingTrackerInstance);
    bool attemptImmediateSplitResolution(int signedWormId, int frameNumber, 
                                     const QList<Tracking::DetectedBlob>& allCandidates,
                                     const Tracking::DetectedBlob& chosenCandidate,
                                     WormTracker* trackerInstance);

    // Helper functions for signed worm IDs (direction-aware)
    int getSignedWormId(int conceptualWormId, WormTracker::TrackingDirection direction);
    int getUnsignedWormId(int signedWormId);
    WormTracker::TrackingDirection getDirectionFromSignedId(int signedWormId);

    // Helper and utility functions
    void launchWormTrackers();
    void updateOverallProgress();
    void checkForAllTrackersFinished();
    void rebuildFinalTracks();   // m_trackHistory -> m_finalTracks (sorted by frame)
    QString trackWorkbookOutputPath() const;
    void beginFinalization();
    void launchExportWhenWorkersStopped();
    void handleExportFinished();
    double calculateIoU(const QRectF& r1, const QRectF& r2) const;
    bool isBlobOccupiedByOtherSingleWorm(int signedWormId, int frameNumber, const QRectF& bbox) const;
    void assembleProcessedFrames(); // For parallel video processing
    size_t getProcessedVideoMemoryUsage() const; // Returns memory usage in bytes
    void clearProcessedVideoMemory(); // Clear processed video data from memory

    // (startCenterlineComputation is declared as a public slot above)
    
    // JSON storage methods
    QString createVideoDirectory(const QString& dataDirectory, const QString& videoPath);
    QString createRunDirectory(const QString& videoDirectory);
    void saveThresholdingJson(const QString& directoryPath, const Thresholding::ThresholdSettings& settings);
    void saveInputBlobs(const QString& directoryPath, const std::vector<Tracking::InitialWormInfo>& worms);
    bool compareThresholdSettings(const QString& filePath, const Thresholding::ThresholdSettings& currentSettings);
    QJsonObject thresholdSettingsToJson(const Thresholding::ThresholdSettings& settings) const;
    QJsonObject initialWormInfoToJson(const Tracking::InitialWormInfo& worm) const;

    // Basic tracking parameters
    QString m_videoPath;
    QString m_dataDirectory;
    QString m_videoDirectory;
    QString m_runDirectory;
    int m_keyFrameNum;
    std::vector<Tracking::InitialWormInfo> m_initialWormInfos;
    Thresholding::ThresholdSettings m_thresholdSettings;
    int m_totalFramesInVideoHint;
    bool m_isTrackingRunning;
    bool m_cancelRequested;

    // Video processing members (for parallel processing)
    QList<QPointer<QThread>> m_videoProcessorThreads; // One per VideoProcessor chunk worker (lifetime: run scoped)
    int m_videoProcessorsFinishedCount;
    int m_totalVideoChunksToProcess;
    QMap<int, std::vector<cv::Mat>> m_assembledForwardFrameChunks;
    QMap<int, std::vector<cv::Mat>> m_assembledBackwardFrameChunks;
    QMap<int, int> m_videoChunkProgressMap;
    std::vector<cv::Mat> m_finalProcessedForwardFrames;
    std::vector<cv::Mat> m_finalProcessedReversedFrames;
    double m_videoFps;
    double m_umPerPixel = 0.0;
    cv::Size m_videoFrameSize;

    // Worm object and tracker management
    // Track history while a run is in progress: conceptual wormId -> (frameNumber -> point).
    // Keyed by frame so the forward and backward trackers can interleave and overwrite,
    // and std::map yields the points in frame order when the final tracks are built.
    QMap<int, std::map<int, Tracking::TrackPoint>> m_trackHistory;
    QList<WormTracker*> m_wormTrackersList;  // List of active tracker instances
    QMap<int, WormTracker*> m_wormIdToForwardTrackerInstanceMap;
    QMap<int, WormTracker*> m_wormIdToBackwardTrackerInstanceMap;
    QList<QPointer<QThread>> m_trackerThreads; // One per WormTracker instance (forward/backward per conceptual worm)
    int m_expectedTrackersToFinish;
    int m_finishedTrackersCount;
    int m_videoProcessingOverallProgress;
    QMap<WormTracker*, int> m_individualTrackerProgress; // WormTracker instance -> progress %
    Tracking::AllWormTracks m_finalTracks; // Final consolidated tracks
    TrackingDataStorage* m_storage;        // Pointer to central data storage
    Debug::DebugDataStore* m_debugStore = nullptr; // Pointer to process diagnostic storage

    // --- Data structures for frame-atomic merge/split logic ---
    // m_frameMergeRecords:
    //   frame -> list of distinct shared blobs observed on that frame (SharedBlob).
    //   This is the authoritative per-frame view used to reason about merges/splits independent of trackers.
    QMap<int, QList<SharedBlob>> m_frameMergeRecords;

    // Active TrackingSingle worm bounding boxes per frame (frame -> signedWormId -> bbox),
    // used during split resolution to avoid stealing a blob already owned by a single worm.
    QMap<int, QMap<int, QRectF>> m_singleWormBlobsByFrame;

    // m_splitResolutionMap:
    //   frame -> (conceptualWormId -> chosen DetectedBlob) after a split decision for that frame.
    //   Records which shared blob each worm selected immediately post-split for reproducibility and UI overlays.
    QMap<int, QMap<int, Tracking::DetectedBlob>> m_splitResolutionMap;

    // Monotonic counter to generate unique SharedBlob::uniqueId values per run.
    int m_nextSharedBlobId;

    // m_wormToSharedBlobIdMap:
    //   conceptualWormId -> SharedBlob::uniqueId for the current frame.
    //   Enables quick lookups of the shared blob membership for continuity across frames.
    QMap<int, int> m_wormToSharedBlobIdMap;


    // Centerline computation members (post-tracking background phase)
    QList<QPointer<QThread>> m_centerlineThreads;
    QList<QPointer<CenterlineWorker>> m_centerlineWorkers;
    QMap<int, int> m_centerlineWorkerProgress;
    int m_centerlineWorkersFinishedCount = 0;
    int m_totalCenterlineWorkers = 0;
    QSharedPointer<QMutex> m_centerlineStorageMutex;
    bool m_isPostProcessing = false;
    bool m_isFinalizing = false;
    QPointer<QThread> m_exportThread;
    QString m_exportError;

    // Active-contour parameters for ring/coiled-frame refinement. Configured via
    // setCenterlineSnakeParams(); applied to the worker right before doWork().
    Centerline::CenterlineSnakeParams m_centerlineSnakeParams;
    bool m_centerlineEnabled = true;
    bool m_lastCenterlinePassRan = false;
    bool m_skipMergedFrames = true;
    bool m_estimateMergedCenterlines = false;
    bool m_runningMergeCenterlinePass = false;
    bool m_smoothCenterline = true;
    float m_maxReversalFraction = 0.25f;
    QMap<int, QList<int>> m_headTailSwapData;     // net (XOR) swaps per worm
    QMap<int, QList<int>> m_centerlineReviewData; // frames flagged for human review per worm
    QMap<int, QList<int>> m_motionHeadTailSwapData;  // motion-pass swaps per worm
    QMap<int, QList<int>> m_geoHeadTailSwapData;  // geometry-pass swaps per worm

    // General utilities
    QMutex m_dataMutex; // Protects shared data structures
    
    // Populate per-frame merge groups into TrackingDataStorage (batch write at end of tracking)
    void populateMergeHistoryInStorage();
    
    // Helper method to register meta types
    void registerMetaTypes();
};

#endif // TRACKINGMANAGER_H
