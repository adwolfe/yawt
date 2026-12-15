#ifndef CENTERLINEWORKER_H
#define CENTERLINEWORKER_H

#include <QObject>
#include <QList>
#include <QMutex>
#include <QSharedPointer>
#include <QString>
#include "centerlinetypes.h"
#include "../data/trackingdatastorage.h"
#include "../data/trackingcommon.h"

namespace Debug {
class DebugDataStore;
struct CenterlineFrameDebug;
}

/**
 * @class CenterlineWorker
 * @brief Background worker that populates centerline data after tracking.
 *
 * Runs on a QThread after tracking completes. Iterates over all stored blobs, calls
 * populateCenterlineFromContour() for blobs that have contour data but no centerline,
 * and writes the result back to storage via setDetectedBlobForFrame().
 *
 * Always skips Lost frames. Merged frames are skipped when setSkipMergedFrames(true)
 * is enabled; otherwise they are processed with ambiguous-blob topology.
 *
 * For ring/coiled frames where a previous-frame centerline is available, runs the
 * active-contour ("snake") refinement using parameters set via setSnakeParams(). The
 * snake is allowed to self-intersect; legacy skeleton-with-cut path is kept as a
 * fallback when the snake is disabled or fails.
 */
class CenterlineWorker : public QObject {
    Q_OBJECT

public:
    explicit CenterlineWorker(TrackingDataStorage* storage,
                              Debug::DebugDataStore* debugStore = nullptr,
                              QObject* parent = nullptr);

    /**
     * @brief Configure the active-contour refinement used on ring/coiled frames.
     *        Must be called before doWork() to take effect.
     */
    void setSnakeParams(const Centerline::CenterlineSnakeParams& params);
    void setWormIds(const QList<int>& wormIds);
    void setClearBaselinesAtStart(bool clearAtStart);
    void setSharedStorageMutex(const QSharedPointer<QMutex>& mutex);
    void setSkipMergedFrames(bool skip);
    // Pass 4 (opt-in): after Passes 1-3 settle single-worm oriented centerlines
    // for all worms, estimate centerlines across multi-worm merge spans using
    // entry/exit anchors and joint multi-worm geometry. Merged frames keep
    // TrackPointQuality::Merged and TopologyState::Merged so estimates remain
    // cleanly separable from single-worm metrics. Default false.
    void setEstimateMergedCenterlines(bool enable);
    bool estimateMergedCenterlines() const;
    // When true, doWork() skips Passes 1-3 and runs only cross-worm Pass 4
    // against already-settled single-worm centerlines in storage. Used by
    // TrackingManager after parallel per-worm threads finish.
    void setMergePassOnly(bool mergeOnly);
    void setFps(double fps);
    // Fraction of within-window steps allowed to point against the majority direction
    // before the segment is considered ambiguous and skipped (0 = any reversal skips,
    // 1 = never skip). Default 0.25.
    void setMaxReversalFraction(float fraction);
    // When enabled, applies a Savitzky-Golay (degree-2) filter across frames to
    // guide centerline midpoints, then re-relaxes each affected centerline while
    // keeping the detected head/tail positions pinned.
    // By default the window scales with FPS (~0.28 s, clamped to half-window [2, 15]);
    // setSgHalfWindow() overrides this with an explicit half-window in frames.
    void setSmoothCenterline(bool smooth);
    void setSgHalfWindow(int halfWindow);
    void setSgWindowSeconds(double seconds);
    int effectiveSgHalfWindow() const;

public slots:
    void doWork();

signals:
    void progress(int percentage);
    void finished();
    void failed(const QString& reason);
    // Emitted once per worm with the frames flipped by the motion-based pass.
    void headTailMotionSwapEvent(int wormId, QList<int> swappedFrames);
    // Emitted once per worm with the frames flipped by the geometry-based pass.
    void headTailGeometrySwapEvent(int wormId, QList<int> swappedFrames);
    // Emitted once per worm after both passes; net set of frames whose
    // centerline is reversed (XOR of direction and geometry flips).
    void headTailSwapEvent(int wormId, QList<int> swappedFrames);
    // Emitted once per worm with the frames whose centerline was flagged for
    // human review (reason stored on BlobCenterline::reviewReason).
    void centerlineReviewEvent(int wormId, QList<int> reviewFrames);

private:
    QMap<int, Tracking::DetectedBlob> getDetectedBlobsForFrame(int frameNumber) const;
    QList<Tracking::MergeGroup> getMergeGroupsForFrame(int frameNumber) const;
    Centerline::TipFeatureBaseline getTipBaseline(int wormId) const;
    void setDetectedBlobForFrame(int frameNumber, int wormId, const Tracking::DetectedBlob& blob);
    void recordTipFeatureSample(int wormId, float curvatureMagnitude, float width);
    void recordBodyLengthSample(int wormId, float length);
    void setCenterlineDebugFrame(const Debug::CenterlineFrameDebug& record);

    TrackingDataStorage* m_storage;
    Debug::DebugDataStore* m_debugStore;
    Centerline::CenterlineSnakeParams m_snakeParams;
    QList<int> m_wormIds;
    bool m_clearBaselinesAtStart = true;
    bool m_skipMergedFrames = true;
    bool m_estimateMergedCenterlines = false;
    bool m_mergePassOnly = false;
    double m_fps = 25.0;
    float m_maxReversalFraction = 0.25f;
    bool m_smoothCenterline = true;
    double m_sgWindowSeconds = 0.28;
    int m_sgHalfWindowOverride = -1;
    QSharedPointer<QMutex> m_sharedStorageMutex;
};

#endif // CENTERLINEWORKER_H
