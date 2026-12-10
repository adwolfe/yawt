#ifndef VIDEOLOADER_H
#define VIDEOLOADER_H

#include <QWidget>
#include <QString>
#include <QImage>
#include <QPixmap>
#include <QTimer>
#include <QRectF>
#include <QPainter>
#include <QPainterPath>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QCursor>
#include <QList>
#include <QMap>
#include <QSet>
#include <vector>
#include <QColor>
#include <QDir>
#include <QFileInfo>
#include <QStandardPaths>
#include <QThread>
#include <QMutex>
#include <QMutexLocker>
#include <QWaitCondition>
#include <QQueue>
#include <QDateTime>
#include <QAtomicInt>

#include <functional>
#include <memory>

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>
#include <opencv2/imgproc.hpp>

#include "../../data/trackingcommon.h" // Contains TableItems::AnnotationItem, Tracking::DetectedBlob, etc.
#include "../../data/trackingdatastorage.h" // Central data storage
#include "../../data/referenceannotations.h"

// Forward declarations
class TrackingDataStorage;

#include "framecache.h"

// Frame loader declarations moved to a separate header: src/gui/widgets/frameloader.h
// Forward-declare the worker class here to avoid exposing internal types.
class FrameLoader;





class VideoLoader : public QWidget {
    Q_OBJECT

public:
    void setFrameCrop(int first, int last);
    explicit VideoLoader(QWidget *parent = nullptr);
    ~VideoLoader();

    /**
 * @brief Defines the user interaction modes for the VideoLoader widget.
 * User can select one interaction mode at a time.
 */
    enum class InteractionMode {
        PanZoom,        // For panning and zooming the video
        DrawROI,        // For drawing a Region of Interest
        Point,          // For selecting a single point marker
        Crop,           // For defining a crop area (uses DrawROI mechanics initially)
        EditBlobs,      // For selecting/clicking blobs on the thresholded image to add to AnnotationTableModel
        EditTracks,     // For interacting with displayed tracks (e.g., selecting, merging - future)
        ReferenceAnnotation // Independent human labels, available in --debug only
    };
    /**
 * @brief Defines the visual content modes for the VideoLoader widget.
 * User can select one view mode at a time.
 */
    enum class ViewModeOption {
        None          = 0x00,   // No active view overlays/modes
        Threshold     = 0x01,   // Show thresholded image as base
        Blobs         = 0x02,   // Overlay blob information
        Tracks        = 0x04,   // Overlay track information
        Centerlines     = 0x08,   // Overlay computed centerlines
        TipCandidates = 0x10    // Overlay candidate head/tail (tip) points
        // You could add combined flags like:
        // AllOverlays = Blobs | Tracks,
        // FullDebug = Threshold | Blobs | Tracks
    };
    Q_DECLARE_FLAGS(ViewModeOptions, ViewModeOption) // Creates ViewModeOptions, which is QFlags<ViewModeOption>
    Q_FLAG(ViewModeOptions) // Makes ViewModeOptions usable in Qt's property system, if needed

    enum class TrackDisplayMode {
        Centroid,           // Draw track using blob centroid positions (default)
        CenterlineMidpoint  // Draw track using centerline midpoint positions
    };

    enum class CropShape {
        Rectangle,
        Circle
    };

    // --- Public Methods ---
    void setTrackingDataStorage(TrackingDataStorage* storage);
    bool isVideoLoaded() const;
    int getTotalFrames() const;
    double getFPS() const;
    double loadedUmPerPixel() const { return m_loadedUmPerPixel; }
    int getCurrentFrameNumber() const;
    QImage getCurrentQImageFrame() const;
    // Return a QImage for an arbitrary frame number. This may consult the internal cache
    // and, if implemented in the .cpp, may synchronously convert a cached cv::Mat to QImage.
    // If the frame is not available this should return a null QImage.
    QImage getQImageForFrame(int frameNumber) const;
    // Return a QImage for an arbitrary frame number, loading from disk synchronously if missing
    // and inserting into the cache. Intended for paused/stepped usage.
    // Returns the cached image, or queues a read and returns null until it arrives.
    QImage getOrLoadQImageForFrame(int frameNumber);
    // Populate the cache with a small sequential window around a center frame.
    void cacheWindowAroundFrame(int centerFrame, int radius);
    // Read and cache the next sequential frame if the capture is already positioned.
    bool prefetchNextSequentialFrame();
    // Convenience helper: return a map of frameNumber -> QImage for the provided list of frames.
    // Frames that cannot be retrieved will map to a null QImage. Useful for callers that need
    // multiple cropped frames to send to MiniLoader in one batch.
    QMap<int, QImage> getQImagesForFrames(const QList<int>& frameNumbers) const;
    QSize getVideoFrameSize() const;
    double getZoomFactor() const;
    QRectF getCurrentRoi() const; // The general purpose ROI (e.g., for processing)
    InteractionMode getCurrentInteractionMode() const;
    VideoLoader::ViewModeOptions getActiveViewModes() const;
    double getPlaybackSpeed() const;
    QString getCurrentVideoPath() const;
    QString getDataDirectory() const;
    CropShape getCropShape() const;
    QPair<int, int> getFrameCrop() const { return {m_cropStartFrame, m_cropStopFrame}; }
    void setReferenceViewActive(bool active);
    void setReferenceOverlay(const QMap<int, ReferenceAnnotations::Frame>& annotations, int selectedWorm);
    double videoPixelsPerWidgetPixel() const;
    void setVideoLoadGuard(std::function<bool()> guard) { m_videoLoadGuard = std::move(guard); }

    // Frame cache management
    void setCacheSize(int maxFrames);
    int getCacheSize() const;
    double getCacheHitRate() const;

    // --- Thresholding and Pre-processing Status Getters ---
    // bool isThresholdViewEnabled() const; // This will be controlled by ViewMode::Threshold
    Thresholding::ThresholdSettings getCurrentThresholdSettings() const;
    Thresholding::ThresholdAlgorithm getCurrentThresholdAlgorithm() const;
    int getThresholdValue() const;
    bool getAssumeLightBackground() const;
    int getAdaptiveBlockSize() const;
    double getAdaptiveCValue() const;
    bool isBlurEnabled() const;
    int getBlurKernelSize() const;
    double getBlurSigmaX() const;



public slots:
    // --- Control Slots ---
    // Returns whether the request was accepted; completion is reported by videoLoaded/videoLoadFailed.
    bool loadVideo(const QString &filePath);
    void play();
    void pause();
    void seekToFrame(int frameNumber, bool suppressEmit = false);
    void setZoomFactor(double factor);
    void setZoomFactorAtPoint(double factor, const QPointF& widgetPoint);
    void centerOnVideoPoint(const QPointF& videoPoint);

    // --- Mode Setting Slots ---
    void setInteractionMode(InteractionMode mode);
    void setViewModeOption(VideoLoader::ViewModeOption option, bool active);

    void clearRoi(); // Clears the general purpose ROI

    /** Enter/leave scale-measure mode.
     *  First click sets start; second click finalises and emits scaleMeasured().
     *  Automatically exits measure mode after emission. */
    void setScaleMeasureMode(bool enabled);
    void setPlaybackSpeed(double multiplier);
    // void clearWormSelections(); // Will be obsolete as selections are not stored here temporarily

    // --- Thresholding & Pre-processing Control Slots ---
    // void toggleThresholdView(bool enabled); // Replaced by setViewMode(ViewMode::Threshold)
    void setThresholdAlgorithm(Thresholding::ThresholdAlgorithm algorithm);
    void setThresholdValue(int value);
    void setAssumeLightBackground(bool isLight);
    void setAdaptiveThresholdBlockSize(int blockSize);
    void setAdaptiveThresholdC(double cValue);
    void setEnableBackgroundSubtraction(bool enabled);
    void setEnableBlur(bool enabled);
    void setBlurKernelSize(int kernelSize);
    void setBlurSigmaX(double sigmaX);

    // --- Slots for Data Display from Models ---
    /**
     * @brief Sets or updates the list of AnnotationItems (worms, ROIs, reference points) to be displayed.
     * Called by MainWindow when the AnnotationTableModel changes.
     * @param items The list of items to display.
     */
    void updateItemsToDisplay(const QList<TableItems::AnnotationItem>& items);

    /**
     * @brief Sets the tracks to be displayed.
     * @param tracks The map of track ID to track points.
     */
    void setTracksToDisplay(const Tracking::AllWormTracks& tracks);

    /**
     * @brief Sets which track IDs should be visible.
     * @param visibleTrackIDs Set of IDs for visible tracks.
     */
    void setVisibleTrackIDs(const QSet<int>& visibleTrackIDs);

    void clearDisplayedTracks(); // Clears m_allTracksToDisplay and m_visibleTrackIDs
    void setPendingHeadTailSwapPreview(int wormId, int startFrame, int endFrame, bool active);
    void setTrackDisplayMode(TrackDisplayMode mode);
    void setCropShape(CropShape shape);

    // Slot for per-item Worm Color Updates removed.
    // Consumers should use the bulk `itemsChanged(const QList<TableItems::AnnotationItem>&)` signal
    // from `TrackingDataStorage` / `AnnotationTableModel` and rebuild id->color maps from that list.


signals:
    // --- UI Update Signals ---
    void videoLoadStarted(const QString& filePath);
    void videoLoaded(const QString& filePath, int totalFrames, double fps, QSize frameSize);
    void cachedFrameAvailable(int frameNumber);
    void videoLoadFailed(const QString& filePath, const QString& errorMessage);
    void videoProcessingStarted(const QString& message);
    void videoProcessingProgress(int currentStep, int totalSteps, const QString& message);
    void videoProcessingFinished(const QString& message, bool success);
    void frameChanged(int currentFrameNumber, const QImage& currentFrame); // QImage is current frame (raw or thresholded based on ViewMode)
    void framePresented(int frameNumber); // Also emitted for silent seeks; reference labels follow the displayed frame.
    void playbackStateChanged(bool isPlaying, double currentSpeed);
    void roiDefined(const QRectF &roi); // For the general purpose ROI
    void pointDefined(const QPointF &point); // For the point marker tool
    void zoomFactorChanged(double newZoomFactor);

    void interactionModeChanged(InteractionMode newMode);
    // Source-video cursor coordinates in crop mode; (-1, -1) when outside the video.
    void cropCursorPositionChanged(const QPointF& videoPosition);
    void activeViewModesChanged(VideoLoader::ViewModeOptions newModes);

    void thresholdParametersChanged(const Thresholding::ThresholdSettings& newSettings);
    void playbackSpeedChanged(double newSpeedMultiplier);

    /** Emitted after the second click in scale-measure mode.
     *  @p pixelLength  Euclidean distance in video (camera) pixels. */
    void scaleMeasured(double pixelLength);

    /**
     * @brief Emitted when a blob is clicked by the user in EditBlobs mode,
     * suggesting it should be added to the AnnotationTableModel.
     * @param blobData The data of the clicked blob (centroid, bounding box in video coordinates).
     */
    void blobClickedForAddition(const Tracking::DetectedBlob& blobData);

    void trackPointClicked(int wormId, int frameNumber, QPointF videoPoint); // For interaction in EditTracks mode
    void referencePointerPressed(QPointF videoPoint, bool removePoint);
    void referencePointerMoved(QPointF videoPoint);
    void referencePointerReleased();

    /**
     * @brief Emitted when the data directory is created or changed.
     * @param directoryPath The path to the data directory.
     */
    void dataDirectoryChanged(const QString& directoryPath);


protected:
    // --- Qt Event Handlers ---
    void paintEvent(QPaintEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void leaveEvent(QEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseDoubleClickEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void resizeEvent(QResizeEvent *event) override;

private slots:
    void processNextFrame();

private:
    // --- Helper Methods ---
    void presentFrame(int frameNumber, const cv::Mat& frame, bool suppressEmit);
    void displayFrame(int frameNumber, bool suppressEmit = false); // Will now consider ViewMode for QImage content
    void convertCvMatToQImage(const cv::Mat &mat, QImage &qimg) const;
    QRectF calculateTargetRect() const;
    QPointF mapPointToVideo(const QPointF& widgetPoint) const;
    QPointF mapPointFromVideo(const QPointF& videoPoint) const;
    void updateCursorShape();
    void clampPanOffset();
    QRectF constrainCropCircleToFrame(const QRectF& cropCircleRect) const;
    QRectF cropCircleFromCenterAndRadius(const QPointF& center, qreal radius) const;
    void handleRoiDefinedForCrop(const QRectF& cropRoiVideoCoords);
    static bool performVideoCrop(const QString& sourceFilePath,
                                 double fallbackFps,
                                 const QRectF& cropRectVideoCoords,
                                 CropShape cropShape,
                                 bool circularOutsideWhite,
                                 QString& outCroppedFilePath,
                                 QString& outErrorMessage,
                                 const std::function<void(int, int, const QString&)>& progressCallback = {});
    void applyThresholding(); // Applies thresholding to currentCvFrame, stores in m_thresholdedFrame_mono
    void updateTimerInterval();
    void emitThresholdParametersChanged();
    QColor getTrackColor(int wormId) const; // Used for drawing tracks
    void rebuildCenterlineMidpointCache();
    void invalidateTrackGeometry();
    void rebuildTrackPaths();
    void drawTrackOverlay(QPainter& painter, const QRectF& targetRect);
    void paintReferenceOverlay(QPainter& painter);

    // Frame caching and loading helpers
    bool getCachedFrame(int frameNumber, cv::Mat& outFrame);
    void preloadAdjacentFrames(int centerFrame, int radius = 5);
    void startFrameLoader();
    void stopFrameLoader();

private slots:
    void onFrameLoaded(quint64 generation, int frameNumber, cv::Mat frame);
    void onFrameLoadError(quint64 generation, int frameNumber, QString error);

private:
    // --- OpenCV Video Members ---
    quint64 m_videoGeneration = 0;
    bool m_videoReady = false;
    std::function<bool()> m_videoLoadGuard;
    bool m_referenceViewActive = false;
    bool m_referencePointerDown = false;
    QImage m_referenceRawFrame;
    QMap<int, ReferenceAnnotations::Frame> m_referenceOverlay;
    int m_referenceSelectedWorm = 1;
    double m_loadedUmPerPixel = 0.0;
    bool m_pendingSeekSuppressEmit = false;
    cv::Mat currentCvFrame;          // Holds the raw/original current frame from video
    cv::Mat m_thresholdedFrame_mono; // Holds the binary thresholded version of currentCvFrame

    // --- Qt Display Members ---
    QImage currentQImageFrame;       // The QImage actually painted (can be raw, thresholded, etc.)
    QTimer *playbackTimer;

    // --- Video Properties ---
    QString currentFilePath;
    int totalFramesCount;
    int m_cropStartFrame = 0;
    int m_cropStopFrame = 0;
    double framesPerSecond;
    int currentFrameIdx;
    QSize originalFrameSize;

    // --- Playback State ---
    bool m_isPlaying;
    double m_playbackSpeedMultiplier;

    // --- Mode States ---
    InteractionMode m_currentInteractionMode;
    ViewModeOptions m_activeViewModes;
    bool m_isPanning;
    QPointF m_lastMousePos;

    // --- ROI & Crop Selection Members ---
    enum class CropCircleEditMode {
        None,
        Creating,
        Moving,
        Resizing
    };

    QRectF m_activeRoiRect;         // The general purpose ROI (e.g., for processing or display)
    QRectF m_activeCropCircleRect;  // Crop circle bounding square in video coordinates
    QPoint m_roiStartPointWidget;   // For drawing ROI interactively
    QPoint m_roiEndPointWidget;     // For drawing ROI interactively
    bool m_isDefiningRoi;           // True when user is dragging to define an ROI
    CropShape m_cropShape;
    CropCircleEditMode m_cropCircleEditMode;
    QPointF m_cropDragStartVideo;
    QRectF m_cropDragStartRect;

    // --- Data for Display (received from models) ---
    QList<TableItems::AnnotationItem> m_itemsToDisplay; // List of blobs/worms to display (from AnnotationTableModel)
    Tracking::AllWormTracks m_allTracksToDisplay;  // All tracks data
    QSet<int> m_visibleTrackIDs;         // IDs of tracks that should be currently rendered
    mutable QMap<int, QColor> m_trackColors; // Cache for track/item colors
    TrackingDataStorage* m_storage;      // Pointer to central data storage
    TrackDisplayMode m_trackDisplayMode; // Whether to draw centroid or centerline midpoint tracks
    QMap<int, QMap<int, QPointF>> m_centerlineMidpointCache; // wormId -> frameNum -> midpoint
    bool m_centerlineMidpointsDirty = true;
    bool m_trackPathsDirty = true;
    QMap<int, QPainterPath> m_trackPaths; // Source-video coordinates, independent of the view.
    QImage m_trackOverlay; // View-sized transparent image at the widget's device pixel ratio.
    bool m_trackOverlayDirty = true;
    QRectF m_trackOverlayTargetRect;
    QSize m_trackOverlayPixelSize;
    qreal m_trackOverlayDevicePixelRatio = 0;
    QMap<int, QColor> m_trackOverlayColors; // Only currently visible tracks.

    // --- Pending Head/Tail Swap Preview (visual only until confirmed) ---
    bool m_hasPendingHeadTailSwapPreview = false;
    int  m_pendingSwapWormId = -1;
    int  m_pendingSwapStartFrame = -1;
    int  m_pendingSwapEndFrame = -1;

    // --- Zoom & Pan Members ---
    double m_zoomFactor;
    QPointF m_panOffset;

    // --- Scale measure ---
    bool    m_scaleMeasureMode  = false;
    bool    m_scaleHasStart     = false;
    QPointF m_scaleStartVideo;    // video coords of first click
    QPointF m_scaleCurrentVideo;  // video coords of live cursor

    // --- Thresholding & Pre-processing Members ---
    // bool m_showThresholdMask; // This state is now part of m_currentViewMode (ViewMode::Threshold)
    Thresholding::ThresholdAlgorithm m_thresholdAlgorithm;
    int m_thresholdValue;
    bool m_assumeLightBackground;
    int m_adaptiveBlockSize;
    double m_adaptiveC;
    bool m_enableBackgroundSubtraction = false;
    cv::Mat m_medianBackground;
    bool m_enableBlur;
    int m_blurKernelSize;
    double m_blurSigmaX;

    // --- Data Directory ---
    QString m_dataDirectory;  // Path to the "yawt" directory for data storage

    // --- Frame Caching and Background Loading ---
    std::shared_ptr<FrameCache> m_frameCache;                  // Thread-safe frame cache
    FrameLoader* m_frameLoader;                // Background frame loader
    QThread* m_frameLoaderThread;              // Thread for background loading
    int m_lastPreloadCenter;                   // Last center frame for preloading
    mutable QAtomicInt m_pendingSeekFrame;     // Frame number for pending seek operation
    int m_cacheStreamNextFrame;                // Next sequential frame for paused prefetch
};

Q_DECLARE_OPERATORS_FOR_FLAGS(VideoLoader::ViewModeOptions)

#endif // VIDEOLOADER_H
