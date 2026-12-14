#include "videoloader.h"
#include "frameloader.h"
#include "../../core/centerlinegeometry.h"

#include <QDebug>
#include <QtConcurrent>
#include <QFutureWatcher>
#include <QProgressDialog>
#include <QEventLoop>
#include "../../utils/thresholdingutils.h"
#include <cmath>
#include "../../utils/loggingcategories.h"
#include "../../utils/cvimageutils.h"
#include "../../utils/debugutils.h"
#include <QFileInfo>
#include <QMessageBox>
#include <QApplication>
#include <QClipboard>
#include <QPushButton>
#include <QPainterPath>
#include <QPointer>
#include <QRandomGenerator>
#include <QResizeEvent>
#include <QWheelEvent>
#include <QtMath>
#include <QStandardPaths>
#include <algorithm> // Required for std::find_if

// Default crop parameters
#define DEFAULT_CROP_EXTENSION ".mp4"
#define DEFAULT_CROP_FOURCC cv::VideoWriter::fourcc('H', '2', '6', '4')

namespace {
// Source-video pixels, using the same rounding and bounds as crop export.
QRect cropPixelRect(const QRectF& selection, const QSize& frameSize, bool circle,
                    bool evenDimensions = true) {
    QRect crop(qRound(selection.x()), qRound(selection.y()),
               qRound(selection.width()), qRound(selection.height()));
    crop.moveLeft(qMax(0, crop.x()));
    crop.moveTop(qMax(0, crop.y()));
    crop.setWidth(qMin(crop.width(), frameSize.width() - crop.x()));
    crop.setHeight(qMin(crop.height(), frameSize.height() - crop.y()));
    if (circle && crop.width() > 0 && crop.height() > 0) {
        const int side = qMin(qMin(crop.width(), crop.height()),
                              qMin(frameSize.width(), frameSize.height()));
        crop.setSize(QSize(side, side));
        crop.moveLeft(qBound(0, crop.x(), frameSize.width() - side));
        crop.moveTop(qBound(0, crop.y(), frameSize.height() - side));
    }
    if (evenDimensions && crop.isValid()) {
        crop.setWidth(crop.width() - crop.width() % 2);
        crop.setHeight(crop.height() - crop.height() % 2);
    }
    return crop;
}

QString cropFilter(const QRect& crop) {
    return QStringLiteral("crop=%1:%2:%3:%4")
        .arg(crop.width()).arg(crop.height()).arg(crop.x()).arg(crop.y());
}

QRectF squareFromDiagonal(const QPointF& start, const QPointF& end) {
    const qreal dx = end.x() - start.x();
    const qreal dy = end.y() - start.y();
    const qreal side = qMax(qAbs(dx), qAbs(dy));
    if (side <= 0.0) {
        return QRectF();
    }

    const QPointF topLeft(start.x() + (dx < 0.0 ? -side : 0.0),
                          start.y() + (dy < 0.0 ? -side : 0.0));
    return QRectF(topLeft, QSizeF(side, side)).normalized();
}

bool pointInCircleRect(const QPointF& point, const QRectF& circleRect) {
    if (circleRect.isNull() || !circleRect.isValid()) {
        return false;
    }

    const QPointF center = circleRect.center();
    const qreal radius = circleRect.width() / 2.0;
    const qreal dx = point.x() - center.x();
    const qreal dy = point.y() - center.y();
    return (dx * dx + dy * dy) <= radius * radius;
}
}

/* FrameLoader implementation moved to src/gui/widgets/frameloader.cpp.
 * The class declaration is available via the included "frameloader.h".
 */

// Define a click tolerance for selecting track points (in widget pixels)
const qreal TRACK_POINT_CLICK_TOLERANCE = 5.0;
const qreal TRACK_LINE_WIDTH = 2.0;
const qreal CENTERLINE_LINE_WIDTH = 4.0;

VideoLoader::VideoLoader(QWidget* parent)
    : QWidget(parent),
    playbackTimer(new QTimer(this)),
    totalFramesCount(0),
    framesPerSecond(0.0),
    currentFrameIdx(-1),
    m_isPlaying(false),
    m_playbackSpeedMultiplier(1.0),
    m_currentInteractionMode(InteractionMode::PanZoom),
    m_activeViewModes(ViewModeOption::None),
    m_isPanning(false),
    m_isDefiningRoi(false),
    m_cropShape(CropShape::Rectangle),
    m_cropCircleEditMode(CropCircleEditMode::None),
    m_zoomFactor(1.0),
    m_panOffset(0.0, 0.0),
    m_storage(nullptr),
    m_thresholdAlgorithm(Thresholding::ThresholdAlgorithm::Global),
    m_thresholdValue(100),
    m_assumeLightBackground(true),
    m_adaptiveBlockSize(11),
    m_adaptiveC(2.0),
    m_enableBlur(false),
    m_blurKernelSize(5),
    m_blurSigmaX(0.0),
    m_dataDirectory(),
    m_frameCache(nullptr),
    m_frameLoader(nullptr),
    m_frameLoaderThread(nullptr),
    m_lastPreloadCenter(-1),
    m_pendingSeekFrame(-1),
    m_cacheStreamNextFrame(-1),
    m_trackDisplayMode(TrackDisplayMode::CenterlineMidpoint) {
    setAutoFillBackground(true);
    QPalette pal = palette();
    pal.setColor(QPalette::Window, Qt::black);
    setPalette(pal);
    connect(playbackTimer, &QTimer::timeout, this,
            &VideoLoader::processNextFrame);
    setMouseTracking(true);
    updateCursorShape();

    playbackTimer->setTimerType(Qt::PreciseTimer);

    // Initialize frame caching system
    m_frameCache = std::make_shared<FrameCache>(500);
    startFrameLoader();
}

void VideoLoader::setTrackingDataStorage(TrackingDataStorage* storage) {
    if (m_storage == storage) return;
    if (m_storage) disconnect(m_storage, nullptr, this, nullptr);
    m_storage = storage;
    m_centerlineMidpointsDirty = true;
    invalidateTrackGeometry();

    // If we have valid storage, connect to its signals
    if (m_storage) {
        // Connect to storage's signals to update display when data changes
        // Use the bulk itemsChanged signal to receive the full items list so we can
        // update our internal color map via updateItemsToDisplay(...)
        connect(m_storage, &TrackingDataStorage::itemsChanged, this, &VideoLoader::updateItemsToDisplay);
        connect(m_storage, &TrackingDataStorage::itemChanged, this, [this](int) {
            m_trackOverlayDirty = true;
            update();
        });

        connect(m_storage, &TrackingDataStorage::allDataChanged, this, [this]() {
            // Blob edits can change the midpoint geometry even if tracks are unchanged.
            m_centerlineMidpointsDirty = true;
            invalidateTrackGeometry();
            update();
        });
    }
}

VideoLoader::~VideoLoader() {
    stopFrameLoader();

    if (m_frameCache) {
        m_frameCache.reset();
    }

}

// --- Public Methods & Getters ---
bool VideoLoader::isVideoLoaded() const {
    return m_videoReady && totalFramesCount > 0;
}
int VideoLoader::getTotalFrames() const { return totalFramesCount; }
double VideoLoader::getFPS() const { return framesPerSecond; }
int VideoLoader::getCurrentFrameNumber() const { return currentFrameIdx; }
QImage VideoLoader::getCurrentQImageFrame() const { return currentQImageFrame;}
QSize VideoLoader::getVideoFrameSize() const { return originalFrameSize; }
double VideoLoader::getZoomFactor() const {
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader::getZoomFactor() called - returning:" << m_zoomFactor;
    return m_zoomFactor;
}
QRectF VideoLoader::getCurrentRoi() const { return m_activeRoiRect; }
VideoLoader::InteractionMode VideoLoader::getCurrentInteractionMode() const {
    return m_currentInteractionMode;
}
VideoLoader::ViewModeOptions VideoLoader::getActiveViewModes() const {
    return m_activeViewModes;
}
double VideoLoader::getPlaybackSpeed() const {
    return m_playbackSpeedMultiplier;
}
QString VideoLoader::getCurrentVideoPath() const { return currentFilePath; }

QString VideoLoader::getDataDirectory() const { return m_dataDirectory; }

VideoLoader::CropShape VideoLoader::getCropShape() const { return m_cropShape; }

Thresholding::ThresholdSettings VideoLoader::getCurrentThresholdSettings() const {
    Thresholding::ThresholdSettings settings;
    settings.assumeLightBackground = m_assumeLightBackground;
    settings.algorithm = m_thresholdAlgorithm;
    settings.globalThresholdValue = m_thresholdValue;
    settings.adaptiveBlockSize = m_adaptiveBlockSize;
    settings.adaptiveCValue = m_adaptiveC;
    settings.enableBackgroundSubtraction = m_enableBackgroundSubtraction;
    settings.medianBackground = m_medianBackground;
    settings.enableBlur = m_enableBlur;
    settings.blurKernelSize = m_blurKernelSize;
    settings.blurSigmaX = m_blurSigmaX;
    return settings;
}
Thresholding::ThresholdAlgorithm VideoLoader::getCurrentThresholdAlgorithm() const {
    return m_thresholdAlgorithm;
}
int VideoLoader::getThresholdValue() const { return m_thresholdValue; }
bool VideoLoader::getAssumeLightBackground() const {
    return m_assumeLightBackground;
}
int VideoLoader::getAdaptiveBlockSize() const { return m_adaptiveBlockSize; }
double VideoLoader::getAdaptiveCValue() const { return m_adaptiveC; }
bool VideoLoader::isBlurEnabled() const { return m_enableBlur; }
int VideoLoader::getBlurKernelSize() const { return m_blurKernelSize; }
double VideoLoader::getBlurSigmaX() const { return m_blurSigmaX; }

// --- Control Slots ---
bool VideoLoader::loadVideo(const QString& filePath) {
    if (m_videoLoadGuard && !m_videoLoadGuard()) return false;
    if (m_isPlaying) pause();

    // If there is existing user or processing state, prompt before clearing it.
    // Loading a new video removes blobs, tracks, merge state, detected blobs, and cached pose data.
    if (m_storage && m_storage->hasAnyData()) {
        int resp = QMessageBox::question(this,
                                         "Clear Annotations?",
                                         "Loading a new video will remove all blobs, tracks, merge state, detected blobs, and annotations. Do you want to continue?",
                                         QMessageBox::Yes | QMessageBox::No);
        if (resp != QMessageBox::Yes) {
            YAWT_INFO(lcGuiVideoLoader) << "VideoLoader::loadVideo - user cancelled loading due to existing annotations.";
            return false;
        }
        // User confirmed: clear the central storage (this emits signals so models/views update).
        m_storage->clearAllData();
    }

    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader::loadVideo() - resetting zoom factor from" << m_zoomFactor << "to 1.0";
    m_zoomFactor = 1.0;
    m_panOffset = QPointF(0.0, 0.0);
    m_activeRoiRect = QRectF();
    m_activeCropCircleRect = QRectF();
    m_itemsToDisplay.clear();
    clearDisplayedTracks();

    m_isPanning = false;
    m_referencePointerDown = false;
    m_referenceOverlay.clear();
    m_referenceRawFrame = QImage();
    m_isDefiningRoi = false;
    m_cropCircleEditMode = CropCircleEditMode::None;

    m_currentInteractionMode = InteractionMode::PanZoom;
    m_activeViewModes = ViewModeOption::None;

    emit videoLoadStarted(filePath);
    currentFilePath = filePath;
    m_videoReady = false;
    totalFramesCount = 0;
    currentFrameIdx = -1;
    currentCvFrame.release();
    m_medianBackground.release();
    currentQImageFrame = QImage();
    originalFrameSize = QSize();
    m_dataDirectory.clear();
    m_loadedUmPerPixel = 0.0;
    m_lastPreloadCenter = -1;
    m_pendingSeekFrame = -1;
    m_cacheStreamNextFrame = -1;
    ++m_videoGeneration;
    if (!m_frameLoader) return false;
    m_frameLoader->setVideoPath(filePath, m_videoGeneration);
    update();
    return true;
}

void VideoLoader::play() {
    if (!isVideoLoaded() || m_isPlaying) return;
    if (m_pendingSeekFrame < 0 && currentFrameIdx >= m_cropStopFrame && totalFramesCount > 0) {
        seekToFrame(m_cropStartFrame, true);
    }
    if (m_pendingSeekFrame < 0 && currentFrameIdx == -1 && totalFramesCount > 0) {
        seekToFrame(m_cropStartFrame, true);
    }
    m_isPlaying = true;
    updateTimerInterval();
    playbackTimer->start();
    emit playbackStateChanged(true, m_playbackSpeedMultiplier);
}

void VideoLoader::pause() {
    if (!m_isPlaying && !playbackTimer->isActive()) return;
    m_isPlaying = false;
    playbackTimer->stop();
    emit playbackStateChanged(false, m_playbackSpeedMultiplier);
}

void VideoLoader::setFrameCrop(int first, int last) {
    m_cropStartFrame = qBound(0, first, qMax(0, totalFramesCount - 1));
    m_cropStopFrame = qBound(m_cropStartFrame, last, qMax(0, totalFramesCount - 1));
    const int target = m_pendingSeekFrame >= 0 ? m_pendingSeekFrame.loadRelaxed() : currentFrameIdx;
    if (target < m_cropStartFrame || target > m_cropStopFrame)
        seekToFrame(qBound(m_cropStartFrame, target, m_cropStopFrame));
}

void VideoLoader::seekToFrame(int frameNumber, bool suppressEmit) {
    if (!isVideoLoaded()) return;
    frameNumber = qBound(m_cropStartFrame, frameNumber, m_cropStopFrame);
    // Explicit navigation supersedes all speculative work at the old position.
    if (m_frameLoader && m_pendingSeekFrame != frameNumber) m_frameLoader->clearRequests();
    m_lastPreloadCenter = -1;
    displayFrame(frameNumber, suppressEmit);
}

void VideoLoader::setZoomFactor(double factor) {
    setZoomFactorAtPoint(factor, rect().center());
}

void VideoLoader::setZoomFactorAtPoint(double factor, const QPointF& widgetPoint) {
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader::setZoomFactorAtPoint() called with factor:" << factor << "current zoom:" << m_zoomFactor;
    if (!isVideoLoaded()) return;
    double newZoomFactor = qBound(0.05, factor, 50.0);
    if (qFuzzyCompare(m_zoomFactor, newZoomFactor)) return;
    QPointF videoPointBeforeZoom = mapPointToVideo(widgetPoint);
    m_zoomFactor = newZoomFactor;
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader::setZoomFactorAtPoint() - zoom changed to:" << m_zoomFactor;

    if (videoPointBeforeZoom.x() < 0 || videoPointBeforeZoom.y() < 0) {
        QSizeF widgetSize = size();
        QRectF targetRectNow = calculateTargetRect();
        m_panOffset.setX((widgetSize.width() - targetRectNow.width()) / 2.0 - (targetRectNow.topLeft().x() - m_panOffset.x()));
        m_panOffset.setY((widgetSize.height() - targetRectNow.height()) / 2.0 - (targetRectNow.topLeft().y() - m_panOffset.y()));
    } else {
        QPointF widgetPointAfterZoom = mapPointFromVideo(videoPointBeforeZoom);
        m_panOffset += (widgetPoint - widgetPointAfterZoom);
    }
    clampPanOffset();
    update();
    emit zoomFactorChanged(m_zoomFactor);
}

void VideoLoader::centerOnVideoPoint(const QPointF& videoPoint) {
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader::centerOnVideoPoint called with point:" << videoPoint;
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader: isVideoLoaded():" << isVideoLoaded() << "zoomFactor:" << m_zoomFactor;

    if (!isVideoLoaded() || m_zoomFactor <= 0) {
        YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader::centerOnVideoPoint - early return: video not loaded or invalid zoom";
        return;
    }

    // Bounds checking for video point
    if (videoPoint.isNull() || videoPoint.x() < 0 || videoPoint.y() < 0) {
        YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader::centerOnVideoPoint - early return: invalid video point";
        return;
    }

    // Ensure point is within video frame bounds
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader: originalFrameSize:" << originalFrameSize << "videoPoint:" << videoPoint;
    if (videoPoint.x() >= originalFrameSize.width() || videoPoint.y() >= originalFrameSize.height()) {
        YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader::centerOnVideoPoint - early return: point outside frame bounds";
        return;
    }

    // Get the center of the widget
    QSizeF widgetSize = size();
    QPointF widgetCenter(widgetSize.width() / 2.0, widgetSize.height() / 2.0);
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader: widgetSize:" << widgetSize << "widgetCenter:" << widgetCenter;

    // Calculate where the video point currently maps to in widget coordinates
    QPointF currentWidgetPoint = mapPointFromVideo(videoPoint);
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader: currentWidgetPoint:" << currentWidgetPoint;

    // If the mapping failed (returns -1, -1 for errors), don't adjust
    if (currentWidgetPoint == QPointF(-1, -1)) {
        YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader::centerOnVideoPoint - early return: mapping to widget coordinates failed";
        return;
    }

    // Calculate the offset needed to move the video point to the center
    QPointF offsetNeeded = widgetCenter - currentWidgetPoint;
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader: offsetNeeded:" << offsetNeeded << "current m_panOffset:" << m_panOffset;

    // Apply the offset to the pan
    m_panOffset += offsetNeeded;
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader: new m_panOffset:" << m_panOffset;

    // Clamp to valid bounds and update
    clampPanOffset();
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader: m_panOffset after clamp:" << m_panOffset;
    update();
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader::centerOnVideoPoint - completed successfully";
}

// --- Mode Setting Slots ---
void VideoLoader::setInteractionMode(InteractionMode mode) {
    if (mode == InteractionMode::ReferenceAnnotation && !DebugUtils::isDebugCaptureEnabled()) return;
    if (m_currentInteractionMode == mode) return;
    m_currentInteractionMode = mode;
    m_isPanning = false;
    m_referencePointerDown = false;
    m_isDefiningRoi = false;
    m_cropCircleEditMode = CropCircleEditMode::None;
    if (mode != InteractionMode::Crop) {
        m_activeCropCircleRect = QRectF();
    }
    updateCursorShape();
    emit interactionModeChanged(m_currentInteractionMode);
    YAWT_INFO(lcGuiVideoLoader) << "Interaction mode set to:" << static_cast<int>(m_currentInteractionMode);
    update();
}

void VideoLoader::setReferenceViewActive(bool active) {
    m_referenceViewActive = active && DebugUtils::isDebugCaptureEnabled();
    setFocusPolicy(m_referenceViewActive ? Qt::StrongFocus : Qt::NoFocus);
    if (m_referenceViewActive && !currentCvFrame.empty())
        convertCvMatToQImage(currentCvFrame, m_referenceRawFrame);
    else m_referenceRawFrame = QImage();
    update();
}

void VideoLoader::setReferenceOverlay(const QMap<int, ReferenceAnnotations::Frame>& annotations, int selectedWorm) {
    m_referenceOverlay = annotations;
    m_referenceSelectedWorm = selectedWorm;
    update();
}

double VideoLoader::videoPixelsPerWidgetPixel() const {
    const auto target = calculateTargetRect();
    return target.width() > 0 ? originalFrameSize.width() / target.width() : 1.0;
}

void VideoLoader::setViewModeOption(VideoLoader::ViewModeOption option, bool active) {
    ViewModeOptions oldModes = m_activeViewModes;

    m_activeViewModes.setFlag(option, active);

    if (oldModes == m_activeViewModes) {
        return;
    }

    YAWT_DEBUG(lcGuiVideoLoader) << "Active view modes changed. New flags:" << QString::number(static_cast<int>(m_activeViewModes), 16);

    if (isVideoLoaded() && currentFrameIdx >= 0) {
        bool thresholdStateChanged = (oldModes.testFlag(ViewModeOption::Threshold) != m_activeViewModes.testFlag(ViewModeOption::Threshold));
        if (thresholdStateChanged) {
            displayFrame(currentFrameIdx, true);
        }
    }
    emit activeViewModesChanged(m_activeViewModes);
    update();
}


void VideoLoader::clearRoi() {
    if (!m_activeRoiRect.isNull()) {
        m_activeRoiRect = QRectF();
        update();
        emit roiDefined(m_activeRoiRect);
    }
}

void VideoLoader::setScaleMeasureMode(bool enabled)
{
    m_scaleMeasureMode = enabled;
    m_scaleHasStart    = false;
    if (enabled) {
        // Suspend current interaction mode visually without changing the stored mode.
        setCursor(Qt::CrossCursor);
    } else {
        updateCursorShape();
    }
    update();
}

void VideoLoader::setPlaybackSpeed(double multiplier) {
    // Match the UI's supported range; actual throughput depends on decoding and
    // presentation cost because playback preserves every source frame.
    double newSpeed = qBound(0.1, multiplier, 20.0);
    if (qFuzzyCompare(m_playbackSpeedMultiplier, newSpeed)) return;
    m_playbackSpeedMultiplier = newSpeed;
    if (m_isPlaying) {
        playbackTimer->stop();
        updateTimerInterval();
        playbackTimer->start();
    }
    emit playbackSpeedChanged(m_playbackSpeedMultiplier);
    emit playbackStateChanged(m_isPlaying, m_playbackSpeedMultiplier);
}

// --- Thresholding & Pre-processing Control Slots ---
void VideoLoader::setThresholdAlgorithm(Thresholding::ThresholdAlgorithm algorithm) {
    if (m_thresholdAlgorithm == algorithm) return;
    m_thresholdAlgorithm = algorithm;
    if (isVideoLoaded() && currentFrameIdx >= 0) {
        applyThresholding();
        if (m_activeViewModes.testFlag(ViewModeOption::Threshold)) {
            displayFrame(currentFrameIdx, true);
        }
    }
    emitThresholdParametersChanged();
}

void VideoLoader::setThresholdValue(int value) {
    value = qBound(0, value, 255);
    if (m_thresholdValue == value) return;
    m_thresholdValue = value;
    if (isVideoLoaded() && currentFrameIdx >= 0 && m_thresholdAlgorithm == Thresholding::ThresholdAlgorithm::Global) {
        applyThresholding();
        if (m_activeViewModes.testFlag(ViewModeOption::Threshold)) {
            displayFrame(currentFrameIdx, true);
        }
    }
    emitThresholdParametersChanged();
}

void VideoLoader::setAssumeLightBackground(bool isLight) {
    if (m_assumeLightBackground == isLight) return;
    m_assumeLightBackground = isLight;
    if (isVideoLoaded() && currentFrameIdx >= 0) {
        applyThresholding();
        if (m_activeViewModes.testFlag(ViewModeOption::Threshold)) {
            displayFrame(currentFrameIdx, true);
        }
    }
    emitThresholdParametersChanged();
}

void VideoLoader::setAdaptiveThresholdBlockSize(int blockSize) {
    if (blockSize < 3) blockSize = 3;
    if (blockSize % 2 == 0) blockSize += 1;
    if (m_adaptiveBlockSize == blockSize) return;
    m_adaptiveBlockSize = blockSize;
    if (isVideoLoaded() && currentFrameIdx >= 0 &&
        (m_thresholdAlgorithm == Thresholding::ThresholdAlgorithm::AdaptiveMean ||
         m_thresholdAlgorithm == Thresholding::ThresholdAlgorithm::AdaptiveGaussian)) {
        applyThresholding();
        if (m_activeViewModes.testFlag(ViewModeOption::Threshold)) {
            displayFrame(currentFrameIdx, true);
        }
    }
    emitThresholdParametersChanged();
}

void VideoLoader::setAdaptiveThresholdC(double cValue) {
    cValue = qBound(-50.0, cValue, 50.0);
    if (qFuzzyCompare(m_adaptiveC, cValue)) return;
    m_adaptiveC = cValue;
    if (isVideoLoaded() && currentFrameIdx >= 0 &&
        (m_thresholdAlgorithm == Thresholding::ThresholdAlgorithm::AdaptiveMean ||
         m_thresholdAlgorithm == Thresholding::ThresholdAlgorithm::AdaptiveGaussian)) {
        applyThresholding();
        if (m_activeViewModes.testFlag(ViewModeOption::Threshold)) {
            displayFrame(currentFrameIdx, true);
        }
    }
    emitThresholdParametersChanged();
}

void VideoLoader::setEnableBackgroundSubtraction(bool enabled) {
    if (enabled == m_enableBackgroundSubtraction &&
        (!enabled || !isVideoLoaded() || !m_medianBackground.empty())) return;
    pause();
    m_enableBackgroundSubtraction = enabled;
    if (enabled && isVideoLoaded() && m_medianBackground.empty()) {
        QProgressDialog progress("Estimating background from video frames…", QString(), 0, 0, this);
        progress.setWindowModality(Qt::ApplicationModal);
        progress.setCancelButton(nullptr);
        progress.setMinimumDuration(0);
        QFutureWatcher<cv::Mat> watcher;
        QEventLoop loop;
        connect(&watcher, &QFutureWatcher<cv::Mat>::finished, &loop, &QEventLoop::quit);
        const auto generation = m_videoGeneration;
        watcher.setFuture(QtConcurrent::run(ThresholdingUtils::computeVideoBackground, currentFilePath));
        progress.show();
        if (!watcher.isFinished()) loop.exec();
        progress.hide();
        if (generation != m_videoGeneration) return;
        m_medianBackground = watcher.result();
        if (m_medianBackground.empty()) {
            m_enableBackgroundSubtraction = false;
            QMessageBox::warning(this, "Background subtraction",
                                 "Could not estimate the background from this video. Background subtraction has been disabled.");
        }
    }
    if (isVideoLoaded() && currentFrameIdx >= 0) displayFrame(currentFrameIdx, true);
    emitThresholdParametersChanged();
}

void VideoLoader::setEnableBlur(bool enabled) {
    if (m_enableBlur == enabled) return;
    m_enableBlur = enabled;
    if (isVideoLoaded() && currentFrameIdx >= 0) {
        applyThresholding();
        if (m_activeViewModes.testFlag(ViewModeOption::Threshold)) {
            displayFrame(currentFrameIdx, true);
        }
    }
    emitThresholdParametersChanged();
}

void VideoLoader::setBlurKernelSize(int kernelSize) {
    if (kernelSize < 3) kernelSize = 3;
    if (kernelSize % 2 == 0) kernelSize += 1;
    if (m_blurKernelSize == kernelSize) return;
    m_blurKernelSize = kernelSize;
    if (isVideoLoaded() && currentFrameIdx >= 0 && m_enableBlur) {
        applyThresholding();
        if (m_activeViewModes.testFlag(ViewModeOption::Threshold)) {
            displayFrame(currentFrameIdx, true);
        }
    }
    emitThresholdParametersChanged();
}

void VideoLoader::setBlurSigmaX(double sigmaX) {
    sigmaX = qMax(0.0, sigmaX);
    if (qFuzzyCompare(m_blurSigmaX, sigmaX)) return;
    m_blurSigmaX = sigmaX;
    if (isVideoLoaded() && currentFrameIdx >= 0 && m_enableBlur) {
        applyThresholding();
        if (m_activeViewModes.testFlag(ViewModeOption::Threshold)) {
            displayFrame(currentFrameIdx, true);
        }
    }
    emitThresholdParametersChanged();
}

// --- Slots for Data Display from Models ---
void VideoLoader::updateItemsToDisplay(const QList<TableItems::AnnotationItem>& items) {
    // For backward compatibility - simply store in our local cache
    // In the future, this won't be needed as we'll get items directly from storage
    m_itemsToDisplay = items;
    for (const TableItems::AnnotationItem& item : items) {
        if (item.color.isValid()) {
            m_trackColors[item.id] = item.color;
        }
    }
    m_trackOverlayDirty = true;
    if (m_activeViewModes.testFlag(ViewModeOption::Tracks) ||
        m_activeViewModes.testFlag(ViewModeOption::Blobs) ||
        m_activeViewModes.testFlag(ViewModeOption::Centerlines)) {
        update();
    }
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader: Items to display updated. Count:" << m_itemsToDisplay.size();
}

void VideoLoader::setTracksToDisplay(const Tracking::AllWormTracks& tracks) {
    // For backward compatibility - in the future we'll get tracks directly from storage
    m_allTracksToDisplay = tracks;
    m_centerlineMidpointsDirty = true;
    invalidateTrackGeometry();
    if (m_activeViewModes.testFlag(ViewModeOption::Tracks) ||
        m_activeViewModes.testFlag(ViewModeOption::Blobs) ||
        m_activeViewModes.testFlag(ViewModeOption::Centerlines)) {
        update();
    }
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader: Tracks set for display. Count:" << m_allTracksToDisplay.size();
}

void VideoLoader::setVisibleTrackIDs(const QSet<int>& visibleTrackIDs) {
    if (m_visibleTrackIDs == visibleTrackIDs) return;
    m_visibleTrackIDs = visibleTrackIDs;
    m_trackOverlayDirty = true;
    if (m_activeViewModes.testFlag(ViewModeOption::Tracks) ||
        m_activeViewModes.testFlag(ViewModeOption::Blobs) ||
        m_activeViewModes.testFlag(ViewModeOption::Centerlines)) {
        update();
    }
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader: Visible track IDs updated. Count:" << m_visibleTrackIDs.size();
}

void VideoLoader::clearDisplayedTracks() {
    m_allTracksToDisplay.clear();
    m_visibleTrackIDs.clear();
    m_hasPendingHeadTailSwapPreview = false;
    m_pendingSwapWormId = -1;
    m_pendingSwapStartFrame = -1;
    m_pendingSwapEndFrame = -1;
    m_centerlineMidpointCache.clear();
    m_centerlineMidpointsDirty = true;
    m_trackPaths.clear();
    invalidateTrackGeometry();
    // m_trackColors is cleared on new video load.
    if (m_activeViewModes.testFlag(ViewModeOption::Tracks) ||
        m_activeViewModes.testFlag(ViewModeOption::Blobs) ||
        m_activeViewModes.testFlag(ViewModeOption::Centerlines)) {
        update();
    }
    YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader: All displayed tracks (data) cleared.";
}

void VideoLoader::setPendingHeadTailSwapPreview(int wormId, int startFrame, int endFrame, bool active) {
    const bool normalizedActive = active && wormId >= 0 && startFrame <= endFrame;
    const int nextWormId = normalizedActive ? wormId : -1;
    const int nextStart = normalizedActive ? startFrame : -1;
    const int nextEnd = normalizedActive ? endFrame : -1;
    if (m_hasPendingHeadTailSwapPreview == normalizedActive &&
        m_pendingSwapWormId == nextWormId &&
        m_pendingSwapStartFrame == nextStart &&
        m_pendingSwapEndFrame == nextEnd) {
        return;
    }
    m_hasPendingHeadTailSwapPreview = normalizedActive;
    m_pendingSwapWormId = nextWormId;
    m_pendingSwapStartFrame = nextStart;
    m_pendingSwapEndFrame = nextEnd;
    if (m_activeViewModes.testFlag(ViewModeOption::Centerlines) ||
        m_activeViewModes.testFlag(ViewModeOption::TipCandidates)) {
        update();
    }
}

void VideoLoader::setTrackDisplayMode(TrackDisplayMode mode) {
    if (m_trackDisplayMode == mode) return;
    m_trackDisplayMode = mode;
    invalidateTrackGeometry();
    if (m_activeViewModes.testFlag(ViewModeOption::Tracks))
        update();
}

void VideoLoader::setCropShape(CropShape shape) {
    if (m_cropShape == shape) return;
    m_cropShape = shape;
    m_isDefiningRoi = false;
    m_cropCircleEditMode = CropCircleEditMode::None;
    m_activeCropCircleRect = QRectF();
    update();
}

void VideoLoader::rebuildCenterlineMidpointCache() {
    m_centerlineMidpointsDirty = false;
    m_centerlineMidpointCache.clear();
    if (!m_storage) return;
    for (const auto& [wormId, trackPoints] : m_allTracksToDisplay) {
        QMap<int, QPointF>& wormCache = m_centerlineMidpointCache[wormId];
        for (const auto& pt : trackPoints) {
            if (pt.quality == Tracking::TrackPointQuality::Lost) continue;
            const auto* blob = m_storage->findDetectedBlob(pt.frameNumber, wormId);
            if (blob && blob->isValid && !blob->centerline.points.empty()) {
                const auto& clPts = blob->centerline.points;
                const cv::Point2f& mid = clPts[clPts.size() / 2];
                wormCache[pt.frameNumber] = QPointF(mid.x, mid.y);
            }
        }
    }
}

void VideoLoader::invalidateTrackGeometry() {
    m_trackPathsDirty = true;
    m_trackOverlayDirty = true;
    m_trackOverlay = QImage();
}

void VideoLoader::rebuildTrackPaths() {
    m_trackPaths.clear();
    if (m_trackDisplayMode == TrackDisplayMode::CenterlineMidpoint && m_centerlineMidpointsDirty)
        rebuildCenterlineMidpointCache();
    for (const auto& [wormId, points] : m_allTracksToDisplay) {
        const auto midpoints = m_centerlineMidpointCache.constFind(wormId);
        QPainterPath path;
        bool first = true;
        for (const auto& point : points) {
            if (point.quality == Tracking::TrackPointQuality::Lost) continue;
            QPointF position(point.position.x, point.position.y);
            if (m_trackDisplayMode == TrackDisplayMode::CenterlineMidpoint &&
                midpoints != m_centerlineMidpointCache.constEnd())
                position = midpoints->value(point.frameNumber, position);
            // Match the source bounds used by mapPointFromVideo(). View clipping
            // happens during rasterization, so panning does not rebuild geometry.
            position.setX(qBound(0.0, position.x(), qreal(originalFrameSize.width())));
            position.setY(qBound(0.0, position.y(), qreal(originalFrameSize.height())));
            if (first) { path.moveTo(position); first = false; }
            else path.lineTo(position);
        }
        if (!path.isEmpty()) m_trackPaths.insert(wormId, path);
    }
    m_trackPathsDirty = false;
    m_trackOverlayDirty = true;
}

void VideoLoader::drawTrackOverlay(QPainter& painter, const QRectF& targetRect) {
    if (originalFrameSize.isEmpty() || !targetRect.isValid()) return;
    if (m_trackPathsDirty) rebuildTrackPaths();

    // Inspect only the small per-worm style list. Storage visibility/color changes
    // are reflected even when they did not replace the track data.
    QMap<int, QColor> colors;
    for (auto it = m_trackPaths.cbegin(); it != m_trackPaths.cend(); ++it) {
        if (!m_visibleTrackIDs.contains(it.key())) continue;
        bool visible = false;
        if (m_storage) {
            const auto* item = m_storage->getItem(it.key());
            visible = item && item->visible;
        } else {
            for (const auto& item : m_itemsToDisplay)
                if (item.id == it.key()) { visible = item.visible; break; }
        }
        if (visible) colors.insert(it.key(), getTrackColor(it.key()));
    }

    const qreal ratio = devicePixelRatioF();
    const QSize pixelSize(qCeil(width() * ratio), qCeil(height() * ratio));
    if (m_trackOverlayDirty || targetRect != m_trackOverlayTargetRect ||
        pixelSize != m_trackOverlayPixelSize || ratio != m_trackOverlayDevicePixelRatio ||
        colors != m_trackOverlayColors) {
        m_trackOverlay = QImage();
        if (!colors.isEmpty() && !pixelSize.isEmpty()) {
            m_trackOverlay = QImage(pixelSize, QImage::Format_ARGB32_Premultiplied);
            m_trackOverlay.setDevicePixelRatio(ratio);
            m_trackOverlay.fill(Qt::transparent);
            QPainter overlayPainter(&m_trackOverlay);
            overlayPainter.setRenderHint(QPainter::Antialiasing, true);
            QTransform transform;
            transform.translate(targetRect.left(), targetRect.top());
            transform.scale(targetRect.width() / originalFrameSize.width(),
                            targetRect.height() / originalFrameSize.height());
            for (auto it = colors.cbegin(); it != colors.cend(); ++it) {
                // Transform the cached path, keeping the original two-pixel pen
                // width at every zoom level rather than scaling the stroke.
                overlayPainter.strokePath(transform.map(m_trackPaths.value(it.key())),
                                          QPen(it.value(), TRACK_LINE_WIDTH));
            }
        }
        m_trackOverlayTargetRect = targetRect;
        m_trackOverlayPixelSize = pixelSize;
        m_trackOverlayDevicePixelRatio = ratio;
        m_trackOverlayColors = colors;
        m_trackOverlayDirty = false;
    }
    if (!m_trackOverlay.isNull()) painter.drawImage(QPointF(0, 0), m_trackOverlay);
}

/* Per-item color update slot removed.
 *
 * Color updates are now propagated via the bulk `itemsChanged(const QList<TableItems::AnnotationItem>&)`
 * signal emitted by `TrackingDataStorage` / `AnnotationTableModel`. Consumers (including VideoLoader)
 * should rebuild their id->color maps from that list (see setTrackingDataStorage() where the
 * `itemsChanged` connection triggers updates/repaints).
 *
 * The previous per-item `updateWormColor` implementation has been removed to centralize and
 * simplify color propagation.
 */

// --- Frame Processing and Display ---
void VideoLoader::displayFrame(int frameNumber, bool suppressEmit) {
    if (!isVideoLoaded() || originalFrameSize.isEmpty()) return;
    if (frameNumber < 0 || frameNumber >= totalFramesCount) return;

    cv::Mat cachedFrame;
    if (!getCachedFrame(frameNumber, cachedFrame)) {
        if (m_pendingSeekFrame == frameNumber) {
            m_pendingSeekSuppressEmit = suppressEmit;
            return;
        }
        m_pendingSeekFrame = frameNumber;
        m_pendingSeekSuppressEmit = suppressEmit;
        if (m_frameLoader) m_frameLoader->requestSingleFrame(frameNumber, 100);
        return;
    }
    presentFrame(frameNumber, cachedFrame, suppressEmit);
}

void VideoLoader::presentFrame(int frameNumber, const cv::Mat& frame, bool suppressEmit) {
    if (frameNumber < m_cropStartFrame || frameNumber > m_cropStopFrame) return;
    m_pendingSeekFrame = -1;
    currentCvFrame = frame;
    if (m_referenceViewActive) convertCvMatToQImage(frame, m_referenceRawFrame);
    if (m_isPlaying) preloadAdjacentFrames(frameNumber, 10);

    if (!currentCvFrame.empty()) {
        currentFrameIdx = frameNumber;
        if (m_activeViewModes.testFlag(ViewModeOption::Threshold)) applyThresholding();
        else m_thresholdedFrame_mono.release();
    }

    if (m_activeViewModes.testFlag(ViewModeOption::Threshold) && !m_thresholdedFrame_mono.empty()) {
        convertCvMatToQImage(m_thresholdedFrame_mono, currentQImageFrame);
    } else if (!currentCvFrame.empty()) {
        convertCvMatToQImage(currentCvFrame, currentQImageFrame);
    } else {
        currentQImageFrame = QImage(originalFrameSize, QImage::Format_RGB888);
        currentQImageFrame.fill(Qt::darkGray);
    }

    if (!suppressEmit) {
        emit frameChanged(currentFrameIdx, currentQImageFrame);
    }
    emit framePresented(currentFrameIdx);
    update();
}

void VideoLoader::convertCvMatToQImage(const cv::Mat& mat, QImage& qimg) const {
    qimg = CvImageUtils::matToQImage(mat);
}

void VideoLoader::processNextFrame() {
    if (!m_isPlaying || !isVideoLoaded() || m_pendingSeekFrame >= 0) return;
    if (currentFrameIdx < m_cropStopFrame) {
        displayFrame(currentFrameIdx + 1);
    } else {
        pause();
    }
}

// --- Event Handlers ---
void VideoLoader::paintEvent(QPaintEvent* event) {
    Q_UNUSED(event);
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setRenderHint(QPainter::SmoothPixmapTransform, true);

    if (currentQImageFrame.isNull() || !isVideoLoaded()) {
        painter.fillRect(rect(), palette().color(QPalette::Window));
        painter.setPen(Qt::gray);
        painter.drawText(rect(), Qt::AlignCenter, "Video not loaded or frame unavailable.");
        return;
    }

    QRectF targetRect = calculateTargetRect();
    if (m_referenceViewActive) {
        painter.drawImage(targetRect, m_referenceRawFrame, m_referenceRawFrame.rect());
        paintReferenceOverlay(painter);
        return;
    }
    painter.drawImage(targetRect, currentQImageFrame, currentQImageFrame.rect());

    // Draw general purpose ROI if active
    if (!m_activeRoiRect.isNull() && m_activeRoiRect.isValid() &&
        m_currentInteractionMode == InteractionMode::DrawROI) {
        QPointF roiTopLeftWidget = mapPointFromVideo(m_activeRoiRect.topLeft());
        QPointF roiBottomRightWidget = mapPointFromVideo(m_activeRoiRect.bottomRight());
        if (roiTopLeftWidget.x() >= 0 && roiBottomRightWidget.x() >= 0) {
            painter.setPen(QPen(Qt::red, 2, Qt::DashLine));
            painter.drawRect(QRectF(roiTopLeftWidget, roiBottomRightWidget).normalized());
        }
    }

    if (m_currentInteractionMode == InteractionMode::Crop &&
        m_cropShape == CropShape::Circle &&
        !m_activeCropCircleRect.isNull() && m_activeCropCircleRect.isValid()) {
        const QPointF cropTopLeftWidget = mapPointFromVideo(m_activeCropCircleRect.topLeft());
        const QPointF cropBottomRightWidget = mapPointFromVideo(m_activeCropCircleRect.bottomRight());
        if (cropTopLeftWidget.x() >= 0 && cropBottomRightWidget.x() >= 0) {
            const QRectF cropCircleWidget = QRectF(cropTopLeftWidget, cropBottomRightWidget).normalized();
            painter.setPen(QPen(Qt::red, 2, Qt::DashLine));
            painter.setBrush(Qt::NoBrush);
            painter.drawEllipse(cropCircleWidget);

            const QPointF handlePoint(cropCircleWidget.right(), cropCircleWidget.center().y());
            painter.setPen(QPen(Qt::cyan, 2, Qt::SolidLine));
            painter.drawRect(QRectF(handlePoint.x() - 4.0, handlePoint.y() - 4.0, 8.0, 8.0));
        }
    }

    // Draw temporary ROI during definition
    if ((m_currentInteractionMode == InteractionMode::DrawROI ||
         (m_currentInteractionMode == InteractionMode::Crop && m_cropShape == CropShape::Rectangle)) &&
        m_isDefiningRoi) {
        painter.setPen(QPen(Qt::cyan, 1, Qt::SolidLine));
        painter.drawRect(QRect(m_roiStartPointWidget, m_roiEndPointWidget).normalized());
    }

    if (m_currentInteractionMode == InteractionMode::Crop && DebugUtils::isDebugCaptureEnabled()) {
        QRectF selection = m_activeCropCircleRect;
        if (m_cropShape == CropShape::Rectangle && m_isDefiningRoi) {
            const QPointF start = mapPointToVideo(m_roiStartPointWidget);
            const QPointF end = mapPointToVideo(m_roiEndPointWidget);
            if (start.x() >= 0 && end.x() >= 0)
                selection = QRectF(start, end).normalized();
        }
        const QRect crop = cropPixelRect(selection, originalFrameSize,
                                         m_cropShape == CropShape::Circle);
        if (crop.isValid()) {
            const QString text = QStringLiteral("X: %1  Y: %2  Width: %3  Height: %4\n%5%6")
                .arg(crop.x()).arg(crop.y()).arg(crop.width()).arg(crop.height())
                .arg(cropFilter(crop))
                .arg(m_cropShape == CropShape::Circle ? QStringLiteral(" (bounding box)") : QString());
            painter.save();
            const QRect textBounds = painter.fontMetrics().boundingRect(
                QRect(0, 0, width(), height()), Qt::AlignLeft, text);
            const QRect panel(8, 8, textBounds.width() + 16, textBounds.height() + 12);
            painter.fillRect(panel, QColor(0, 0, 0, 200));
            painter.setPen(Qt::white);
            painter.drawText(panel.adjusted(8, 6, -8, -6), Qt::AlignLeft, text);
            painter.restore();
        }
    }

    auto drawPointMarker = [&](const QPointF& centerWidget, const QColor& color) {
        QPen pointPen(color, 2);
        painter.setPen(pointPen);
        painter.setBrush(Qt::NoBrush);
        const qreal radius = 6.0;
        const qreal plusHalf = 4.0;
        painter.drawEllipse(centerWidget, radius, radius);
        painter.drawLine(QPointF(centerWidget.x() - plusHalf, centerWidget.y()),
                         QPointF(centerWidget.x() + plusHalf, centerWidget.y()));
        painter.drawLine(QPointF(centerWidget.x(), centerWidget.y() - plusHalf),
                         QPointF(centerWidget.x(), centerWidget.y() + plusHalf));
    };

    auto isPointItem = [](const TableItems::AnnotationItem& item) {
        if (item.type == TableItems::ItemType::StartPoint ||
            item.type == TableItems::ItemType::EndPoint) {
            return true;
        }
        if (item.type == TableItems::ItemType::Region) {
            const QRectF& ob = item.originalClickedBoundingBox;
            return ob.isNull() || ob.isEmpty() || ob.width() <= 0.0 || ob.height() <= 0.0;
        }
        return false;
    };

    auto drawPersistentPointItems = [&]() {
        const QList<TableItems::AnnotationItem>& itemsToDisplay =
            m_storage ? m_storage->getAllItems() : m_itemsToDisplay;

        for (const TableItems::AnnotationItem& item : std::as_const(itemsToDisplay)) {
            if (!item.visible || !isPointItem(item)) {
                continue;
            }

            const QPointF centroidWidget = mapPointFromVideo(item.initialCentroid);
            if (centroidWidget.x() >= 0) {
                drawPointMarker(centroidWidget, getTrackColor(item.id));
            }
        }
    };

    // --- MODIFIED BLOB DRAWING LOGIC ---
    if (m_activeViewModes.testFlag(ViewModeOption::Blobs)) {
        if (!m_allTracksToDisplay.empty() && currentFrameIdx >= 0) {
            // Tracking has run, display current frame's blob positions from tracks
            for (int wormId : std::as_const(m_visibleTrackIDs)) {
                if (m_allTracksToDisplay.count(wormId)) {
                    // Check if this track's item is set to visible
                    bool isVisible = false;
                    if (m_storage) {
                        // Get item from storage if available
                        const TableItems::AnnotationItem* item = m_storage->getItem(wormId);
                        if (item) {
                            isVisible = item->visible;
                        }
                    } else {
                        // Fallback to legacy method
                        for (const TableItems::AnnotationItem& item : std::as_const(m_itemsToDisplay)) {
                            if (item.id == wormId) {
                                isVisible = item.visible;
                                break;
                            }
                        }
                    }
                    if (!isVisible) continue;

                    // Use optimized lookup instead of linear search
                    QPointF wormPosition;
                    QRectF wormRoi;
                    if (m_storage && m_storage->getWormDataForFrame(wormId, currentFrameIdx, wormPosition, wormRoi)) {
                        QColor itemColor = getTrackColor(wormId);

                        // Draw Bounding Box for current frame from track data
                        QRectF bboxVideo = wormRoi;
                        if (bboxVideo.isValid()) {
                            QPointF bbTopLeftWidget = mapPointFromVideo(bboxVideo.topLeft());
                            QPointF bbBottomRightWidget = mapPointFromVideo(bboxVideo.bottomRight());
                            if (bbTopLeftWidget.x() >= 0 && bbBottomRightWidget.x() >= 0) { // Check if on screen
                                QPen blobPen(itemColor); // Create a pen with the item's color
                                blobPen.setStyle(Qt::DotLine); // Set style for bounding box
                                blobPen.setWidth(1);          // Set width for bounding box
                                painter.setPen(blobPen);
                                painter.drawRect(QRectF(bbTopLeftWidget, bbBottomRightWidget).normalized());
                            }
                        }

                        // Draw Centroid for current frame from track data
                        QPointF centroidVideo = wormPosition;
                        QPointF centroidWidget = mapPointFromVideo(centroidVideo);
                        if (centroidWidget.x() >= 0) { // Check if on screen
                            painter.setPen(QPen(itemColor, 2)); // Outline for centroid
                            painter.setBrush(itemColor);        // Fill for centroid
                            painter.drawEllipse(centroidWidget, 3, 3); // Draw a small circle for the centroid
                            painter.setBrush(Qt::NoBrush);      // Reset brush
                        }
                    }
                }
            }
        } else if ((m_storage && m_storage->getItemCount() > 0) || !m_itemsToDisplay.isEmpty()) {
            // Fallback: Tracking not run or no tracks, display initial blob selections

            // If storage is available, use it
            const QList<TableItems::AnnotationItem>& itemsToDisplay =
                m_storage ? m_storage->getAllItems() : m_itemsToDisplay;

            for (const TableItems::AnnotationItem& item : std::as_const(itemsToDisplay)) {
                // Only show items with visible checkbox checked
                if (!item.visible) continue;

                // No need to filter by selection - visibility is controlled only by the checkbox

                QColor itemColor = getTrackColor(item.id);

                if (isPointItem(item)) continue;

                // Draw Initial Bounding Box
                QRectF bboxVideo = item.initialBoundingBox;
                QPointF bbTopLeftWidget = mapPointFromVideo(bboxVideo.topLeft());
                QPointF bbBottomRightWidget = mapPointFromVideo(bboxVideo.bottomRight());
                if (bbTopLeftWidget.x() >= 0 && bbBottomRightWidget.x() >= 0) {
                    QPen blobPen(itemColor);
                    blobPen.setStyle(Qt::SolidLine); // Solid line for initial selections
                    blobPen.setWidth(1);
                    painter.setPen(blobPen);
                    painter.drawRect(QRectF(bbTopLeftWidget, bbBottomRightWidget).normalized());
                }

                // Draw Initial Centroid
                QPointF centroidVideo = item.initialCentroid;
                QPointF centroidWidget = mapPointFromVideo(centroidVideo);
                if (centroidWidget.x() >= 0) {
                    painter.setPen(QPen(itemColor, 2));
                    painter.setBrush(itemColor);
                    painter.drawEllipse(centroidWidget, 3, 3);
                    painter.setBrush(Qt::NoBrush);
                }
            }
        }
    }
    // --- END OF MODIFIED BLOB DRAWING LOGIC ---

    drawPersistentPointItems();

    if (m_activeViewModes.testFlag(ViewModeOption::Centerlines) && m_storage && currentFrameIdx >= 0) {
        const QMap<int, Tracking::DetectedBlob> blobs = m_storage->getDetectedBlobsForFrame(currentFrameIdx);
        QSet<int> centerlineIds = m_visibleTrackIDs;
        if (centerlineIds.isEmpty()) {
            for (auto it = blobs.constBegin(); it != blobs.constEnd(); ++it) {
                centerlineIds.insert(it.key());
            }
        }

        for (int wormId : std::as_const(centerlineIds)) {
            const TableItems::AnnotationItem* item = m_storage->getItem(wormId);
            if (!item || !item->visible) {
                continue;
            }

            const Tracking::DetectedBlob blob = blobs.value(wormId);
            if (!blob.isValid || blob.contourPoints.empty()) {
                continue;
            }

            const QList<QPointF> centerlinePoints =
                Centerline::extractResampledCenterlinePoints(blob, 10);
            if (centerlinePoints.isEmpty()) {
                continue;
            }

            QPolygonF centerlinePolyline;
            centerlinePolyline.reserve(centerlinePoints.size());
            for (int pointIndex = 0; pointIndex < centerlinePoints.size(); ++pointIndex) {
                const QPointF widgetPoint = mapPointFromVideo(centerlinePoints.at(pointIndex));
                if (widgetPoint.x() < 0) {
                    continue;
                }
                centerlinePolyline.append(widgetPoint);
            }

            if (centerlinePolyline.size() < 2) {
                continue;
            }

            const QColor centerlineColor = getTrackColor(wormId);
            QPen centerlinePen(centerlineColor, CENTERLINE_LINE_WIDTH);
            centerlinePen.setCosmetic(true);
            centerlinePen.setCapStyle(Qt::RoundCap);
            centerlinePen.setJoinStyle(Qt::RoundJoin);
            painter.setPen(centerlinePen);
            painter.setBrush(Qt::NoBrush);
            painter.drawPolyline(centerlinePolyline);

            // Mark head (front), tail (back) and centerline-centroid (middle).
            // Different fills make head/tail orientation legible at a glance and
            // the centroid distinguishes the centerline-derived center from the
            // blob centroid (which can be inside the hole of a coiled worm).
            // When the worm is large enough on screen, enlarge the endpoint dots
            // slightly and render crisp H/T labels inside them; hide labels when
            // zoomed far out so tiny worms don't become cluttered.
            qreal screenCenterlineLength = 0.0;
            for (int i = 1; i < centerlinePolyline.size(); ++i) {
                screenCenterlineLength +=
                    QLineF(centerlinePolyline.at(i - 1), centerlinePolyline.at(i)).length();
            }
            const bool showTipLabels = (screenCenterlineLength >= 24.0);
            const qreal endpointRadius = showTipLabels ? 7.0 : (CENTERLINE_LINE_WIDTH * 1.4);
            const qreal centroidRadius = CENTERLINE_LINE_WIDTH * 1.1;
            const bool previewSwapped =
                m_hasPendingHeadTailSwapPreview &&
                wormId == m_pendingSwapWormId &&
                currentFrameIdx >= m_pendingSwapStartFrame &&
                currentFrameIdx <= m_pendingSwapEndFrame;
            const QPointF nosePoint = previewSwapped ? centerlinePolyline.last() : centerlinePolyline.first();
            const QPointF tailPoint = previewSwapped ? centerlinePolyline.first() : centerlinePolyline.last();
            const QPointF midPoint  = centerlinePolyline.at(centerlinePolyline.size() / 2);

            QPen dotPen(Qt::black, 1.0);
            dotPen.setCosmetic(true);

            QPen previewDotPen(QColor(0xF9, 0x73, 0x16), 2.8);  // bold orange highlight for pending swap
            previewDotPen.setCosmetic(true);

            const qreal tipDrawRadius = previewSwapped ? endpointRadius * 1.15 : endpointRadius;
            painter.setPen(previewSwapped ? previewDotPen : dotPen);
            painter.setBrush(QColor(0x70, 0xE6, 0x9D));  // head
            painter.drawEllipse(nosePoint, tipDrawRadius, tipDrawRadius);
            painter.setBrush(QColor(0xD0, 0xB8, 0xE0));  // tail
            painter.drawEllipse(tailPoint, tipDrawRadius, tipDrawRadius);

            if (showTipLabels) {
                painter.save();
                QFont labelFont = painter.font();
                labelFont.setBold(true);
                labelFont.setPixelSize(9);
                painter.setFont(labelFont);
                painter.setPen(QColor(0x11, 0x11, 0x11));
                const auto drawTipLabel = [&](const QPointF& pt, const QString& letter) {
                    const QRectF box(pt.x() - tipDrawRadius, pt.y() - tipDrawRadius,
                                     tipDrawRadius * 2.0, tipDrawRadius * 2.0);
                    painter.drawText(box, Qt::AlignCenter, letter);
                };
                drawTipLabel(nosePoint, QStringLiteral("H"));
                drawTipLabel(tailPoint, QStringLiteral("T"));
                painter.restore();
            }

            painter.setPen(dotPen);
            painter.setBrush(QColor(255, 255, 0));   // yellow = centerline-centroid
            painter.drawEllipse(midPoint, centroidRadius, centroidRadius);

            if (blob.centerline.hasCutPoint) {
                const QPointF cutPoint = mapPointFromVideo(
                    QPointF(blob.centerline.cutPoint.x, blob.centerline.cutPoint.y));
                if (cutPoint.x() >= 0) {
                    const qreal cutRadius = CENTERLINE_LINE_WIDTH * 1.25;
                    painter.setPen(QPen(Qt::black, 1.0));
                    painter.setBrush(QColor(255, 0, 255));
                    painter.drawRect(QRectF(cutPoint.x() - cutRadius,
                                            cutPoint.y() - cutRadius,
                                            cutRadius * 2.0,
                                            cutRadius * 2.0));
                }
            }
        }
    }

    // ── Tip-candidate overlay ────────────────────────────────────────────────
    // Phase-B preprocessing dots: head/tail candidates produced per-frame from
    // the blob's geometry, plus hidden tips inferred by the routing stage.
    // Snap candidates are green circles, axis-boundary estimates yellow circles,
    // curvature peaks magenta squares, and hidden estimates orange squares.
    if (m_activeViewModes.testFlag(ViewModeOption::TipCandidates) && m_storage && currentFrameIdx >= 0) {
        const QMap<int, Tracking::DetectedBlob> tipBlobs = m_storage->getDetectedBlobsForFrame(currentFrameIdx);
        QSet<int> tipIds = m_visibleTrackIDs;
        if (tipIds.isEmpty()) {
            for (auto it = tipBlobs.constBegin(); it != tipBlobs.constEnd(); ++it) {
                tipIds.insert(it.key());
            }
        }

        for (int wormId : std::as_const(tipIds)) {
            const TableItems::AnnotationItem* item = m_storage->getItem(wormId);
            if (!item || !item->visible) continue;

            const Tracking::DetectedBlob blob = tipBlobs.value(wormId);
            if (!blob.isValid || blob.centerline.tipCandidates.empty()) continue;

            const qreal dotRadius  = CENTERLINE_LINE_WIDTH * 1.05;
            const qreal ringRadius = CENTERLINE_LINE_WIDTH * 1.95;
            QPen edgePen(Qt::black, 1.2);
            edgePen.setCosmetic(true);

            // Phase B: candidate dots (one per tipCandidate).
            for (const Tracking::TipCandidate& tc : blob.centerline.tipCandidates) {
                const QPointF pt = mapPointFromVideo(QPointF(tc.point.x, tc.point.y));
                if (pt.x() < 0) continue;

                painter.setPen(edgePen);
                if (tc.source == Tracking::TipCandidate::Source::SkeletonEndpoint) {
                    // Filled green circle — skeleton degree-1 endpoint.
                    painter.setBrush(QColor(60, 220, 80));
                    painter.drawEllipse(pt, dotRadius, dotRadius);
                } else if (tc.source == Tracking::TipCandidate::Source::BilateralCap ||
                           tc.source == Tracking::TipCandidate::Source::AxisBoundary) {
                    painter.setBrush(QColor(255, 240, 0));
                    painter.drawEllipse(pt, dotRadius, dotRadius);
                } else if (tc.source == Tracking::TipCandidate::Source::CurvaturePeak) {
                    // Hollow magenta square — curvature peak.
                    painter.setBrush(Qt::NoBrush);
                    QPen peakPen(QColor(220, 60, 220), 1.6);
                    peakPen.setCosmetic(true);
                    painter.setPen(peakPen);
                    painter.drawRect(QRectF(pt.x() - dotRadius, pt.y() - dotRadius,
                                            dotRadius * 2.0, dotRadius * 2.0));
                } else {
                    // Hollow orange square — hypothesized hidden end (S-1).
                    painter.setBrush(Qt::NoBrush);
                    QPen hypPen(QColor(255, 165, 0), 1.6);
                    hypPen.setCosmetic(true);
                    painter.setPen(hypPen);
                    painter.drawRect(QRectF(pt.x() - dotRadius, pt.y() - dotRadius,
                                            dotRadius * 2.0, dotRadius * 2.0));
                }
            }

            // Phase C.1: head/tail assignment overlay. Drawn over the
            // candidate dots so the assignment is visually obvious without
            // hiding which detector surfaced each tip.
            auto drawRoleRing = [&](int idx, const QColor& color) {
                if (idx < 0 || idx >= static_cast<int>(blob.centerline.tipCandidates.size())) return;
                const cv::Point2f& cv = blob.centerline.tipCandidates[idx].point;
                const QPointF pt = mapPointFromVideo(QPointF(cv.x, cv.y));
                if (pt.x() < 0) return;
                QPen ringPen(color, 2.0);
                ringPen.setCosmetic(true);
                painter.setPen(ringPen);
                painter.setBrush(Qt::NoBrush);
                painter.drawEllipse(pt, ringRadius, ringRadius);
            };
            const bool previewSwapped =
                m_hasPendingHeadTailSwapPreview &&
                wormId == m_pendingSwapWormId &&
                currentFrameIdx >= m_pendingSwapStartFrame &&
                currentFrameIdx <= m_pendingSwapEndFrame;
            const int displayHeadIdx = previewSwapped ? blob.centerline.tailTipIdx : blob.centerline.headTipIdx;
            const int displayTailIdx = previewSwapped ? blob.centerline.headTipIdx : blob.centerline.tailTipIdx;
            drawRoleRing(displayHeadIdx, QColor(0x70, 0xE6, 0x9D));  // head
            drawRoleRing(displayTailIdx, QColor(0xD0, 0xB8, 0xE0));  // tail
            if (previewSwapped) {
                auto drawPendingHighlight = [&](int idx) {
                    if (idx < 0 || idx >= static_cast<int>(blob.centerline.tipCandidates.size())) return;
                    const cv::Point2f& cv = blob.centerline.tipCandidates[idx].point;
                    const QPointF pt = mapPointFromVideo(QPointF(cv.x, cv.y));
                    if (pt.x() < 0) return;
                    QPen hiPen(QColor(0xF9, 0x73, 0x16), 2.8);
                    hiPen.setCosmetic(true);
                    painter.setPen(hiPen);
                    painter.setBrush(Qt::NoBrush);
                    painter.drawEllipse(pt, ringRadius + 2.5, ringRadius + 2.5);
                };
                drawPendingHighlight(displayHeadIdx);
                drawPendingHighlight(displayTailIdx);
            }
        }
    }

    if (m_activeViewModes.testFlag(ViewModeOption::Tracks) && currentFrameIdx >= 0)
        drawTrackOverlay(painter, targetRect);
    // ── Scale-measure overlay ────────────────────────────────────────────────
    if (m_scaleMeasureMode && isVideoLoaded()) {
        const QColor scaleColor(255, 220, 60);

        if (!m_scaleHasStart) {
            painter.setPen(QPen(scaleColor, 1));
            painter.drawText(rect().adjusted(6, 6, -6, -6),
                             Qt::AlignBottom | Qt::AlignLeft,
                             "Click to set start of measurement line");
        } else {
            QPointF sw = mapPointFromVideo(m_scaleStartVideo);
            QPointF ew = mapPointFromVideo(m_scaleCurrentVideo);

            // Dashed line
            painter.setPen(QPen(scaleColor, 2, Qt::DashLine));
            painter.drawLine(sw, ew);

            // Crosshair at start
            const qreal arm = 8.0;
            painter.setPen(QPen(scaleColor, 2, Qt::SolidLine));
            painter.drawLine(sw + QPointF(-arm, 0), sw + QPointF(arm, 0));
            painter.drawLine(sw + QPointF(0, -arm), sw + QPointF(0, arm));

            // Crosshair at current end
            painter.setPen(QPen(scaleColor, 1, Qt::SolidLine));
            painter.drawLine(ew + QPointF(-arm * 0.7, 0), ew + QPointF(arm * 0.7, 0));
            painter.drawLine(ew + QPointF(0, -arm * 0.7), ew + QPointF(0, arm * 0.7));

            // Live pixel-length annotation
            QPointF delta = m_scaleCurrentVideo - m_scaleStartVideo;
            double px = std::sqrt(delta.x() * delta.x() + delta.y() * delta.y());
            QPointF mid = (sw + ew) / 2.0;
            painter.setPen(scaleColor);
            painter.drawText(mid + QPointF(6, -6), QString("%1 px").arg(px, 0, 'f', 1));

            painter.setPen(QPen(scaleColor, 1));
            painter.drawText(rect().adjusted(6, 6, -6, -6),
                             Qt::AlignBottom | Qt::AlignLeft,
                             "Click to set end of measurement line");
        }
    }
} // End of paintEvent

void VideoLoader::paintReferenceOverlay(QPainter& painter) {
    painter.save();
    painter.setClipRect(calculateTargetRect().intersected(rect()));
    for (auto it = m_referenceOverlay.cbegin(); it != m_referenceOverlay.cend(); ++it) {
        const auto& a = it.value();
        const bool selected = it.key() == m_referenceSelectedWorm;
        const QColor color = selected ? QColor("#00ffff") : QColor("#ffcc66");
        painter.setPen(QPen(color, selected ? 2.0 : 1.0));
        painter.setBrush(Qt::NoBrush);
        QPolygonF line;
        for (const auto& p : a.centerline) line.append(mapPointFromVideo(p));
        painter.drawPolyline(line);
        for (const auto& p : line) painter.drawEllipse(p, 3, 3);
        auto marker = [&](const std::optional<QPointF>& p, const QString& label) {
            if (!p) return;
            const auto wp = mapPointFromVideo(*p);
            painter.drawEllipse(wp, 5, 5);
            painter.drawText(wp + QPointF(7, -7), QString("%1 %2").arg(it.key()).arg(label));
        };
        marker(a.position, "P");
        marker(a.endA, a.orientation == "a_is_head" ? "A / head" : a.orientation == "b_is_head" ? "A / tail" : "A");
        marker(a.endB, a.orientation == "b_is_head" ? "B / head" : a.orientation == "a_is_head" ? "B / tail" : "B");
    }
    painter.restore();
}

void VideoLoader::mousePressEvent(QMouseEvent* event) {
    m_lastMousePos = event->position();
    if (!isVideoLoaded()) { QWidget::mousePressEvent(event); return; }
    if (m_referenceViewActive && event->button() == Qt::LeftButton) setFocus(Qt::MouseFocusReason);

    if (m_referenceViewActive && m_currentInteractionMode == InteractionMode::ReferenceAnnotation) {
        if (event->button() == Qt::LeftButton || event->button() == Qt::RightButton) {
            pause();
            const auto p = mapPointToVideo(event->position());
            if (m_pendingSeekFrame < 0 && p.x() >= 0 && p.y() >= 0) {
                setFocus(Qt::MouseFocusReason);
                m_referencePointerDown = event->button() == Qt::LeftButton;
                emit referencePointerPressed(QPointF(qMin(p.x(), originalFrameSize.width() - 1.0),
                                                     qMin(p.y(), originalFrameSize.height() - 1.0)),
                                             event->button() == Qt::RightButton);
            }
            event->accept();
            return;
        }
    }

    // Scale-measure mode intercepts all left clicks before the normal mode handling.
    if (m_scaleMeasureMode && event->button() == Qt::LeftButton) {
        QPointF vp = mapPointToVideo(event->position());
        if (vp.x() >= 0) {
            if (!m_scaleHasStart) {
                m_scaleStartVideo   = vp;
                m_scaleCurrentVideo = vp;
                m_scaleHasStart     = true;
            } else {
                // Second click — finalise.
                QPointF delta = vp - m_scaleStartVideo;
                double px = std::sqrt(delta.x() * delta.x() + delta.y() * delta.y());
                m_scaleHasStart    = false;
                m_scaleMeasureMode = false;
                updateCursorShape();
                update();
                emit scaleMeasured(px);
            }
            event->accept();
            return;
        }
    }

    if (event->button() == Qt::LeftButton) {
        if (m_currentInteractionMode == InteractionMode::Crop && m_cropShape == CropShape::Circle) {
            const QPointF videoCoords = mapPointToVideo(event->position());
            if (videoCoords.x() >= 0) {
                m_cropCircleEditMode = CropCircleEditMode::Creating;
                if (!m_activeCropCircleRect.isNull() && m_activeCropCircleRect.isValid()) {
                    const QPointF center = m_activeCropCircleRect.center();
                    const qreal radius = m_activeCropCircleRect.width() / 2.0;
                    const qreal dx = videoCoords.x() - center.x();
                    const qreal dy = videoCoords.y() - center.y();
                    const qreal distance = qSqrt(dx * dx + dy * dy);
                    const qreal edgeTolerance = qMax(8.0 / qMax(m_zoomFactor, 0.001), radius * 0.05);
                    if (qAbs(distance - radius) <= edgeTolerance) {
                        m_cropCircleEditMode = CropCircleEditMode::Resizing;
                    } else if (distance < radius) {
                        m_cropCircleEditMode = CropCircleEditMode::Moving;
                    } else {
                        m_activeCropCircleRect = QRectF();
                    }
                }

                m_cropDragStartVideo = videoCoords;
                m_cropDragStartRect = m_activeCropCircleRect;
                m_roiStartPointWidget = event->pos();
                m_roiEndPointWidget = event->pos();
                m_isDefiningRoi = true;
                update();
                event->accept();
            } else {
                m_isDefiningRoi = false;
                m_cropCircleEditMode = CropCircleEditMode::None;
            }
            return;
        }

        if (m_currentInteractionMode == InteractionMode::DrawROI ||
            (m_currentInteractionMode == InteractionMode::Crop && m_cropShape == CropShape::Rectangle)) {
            QPointF videoCoords = mapPointToVideo(event->position());
            if (videoCoords.x() >= 0) {
                m_roiStartPointWidget = event->pos(); m_roiEndPointWidget = event->pos();
                m_isDefiningRoi = true; update(); event->accept();
            } else { m_isDefiningRoi = false; }
            return;
        }

        if (m_currentInteractionMode == InteractionMode::Point) {
            QPointF videoPoint = mapPointToVideo(event->position());
            if (videoPoint.x() >= 0) {
                emit pointDefined(videoPoint);
                event->accept();
                return;
            }
        }

        // For other modes, first attempt mode-specific handling, otherwise fall back to panning.
        if (m_currentInteractionMode == InteractionMode::EditBlobs) {
            bool handled = false;
            if (!m_thresholdedFrame_mono.empty()) {
                QPointF clickVideoPoint = mapPointToVideo(event->position());
                if (clickVideoPoint.x() >= 0) {
                    Tracking::DetectedBlob blobData = Tracking::findClickedBlob(m_thresholdedFrame_mono, clickVideoPoint);
                    if (blobData.isValid) {
                        YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader: Blob clicked for addition. Centroid:" << blobData.centroid;
                        emit blobClickedForAddition(blobData);
                        handled = true;
                    } else {
                        YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader: No valid blob found at click point:" << clickVideoPoint;
                    }
                }
            } else if (!m_activeViewModes.testFlag(ViewModeOption::Threshold)) {
                YAWT_INFO(lcGuiVideoLoader) << "VideoLoader: EditBlobs mode active, but Threshold view is not. Blob selection might be inaccurate or disabled.";
            } else {
                YAWT_INFO(lcGuiVideoLoader) << "VideoLoader: Cannot select blob, thresholded image is not available (and it should be if Threshold view is on).";
            }

            if (!handled) {
                // Fallback to panning
                m_isPanning = true; updateCursorShape(); event->accept();
            } else {
                event->accept();
            }
            return;
        }

        if (m_currentInteractionMode == InteractionMode::EditTracks) {
            QPointF clickWidgetPoint = event->position();
            int bestTrackId = -1; int bestFrameNum = -1; QPointF bestVideoPoint;
            double minDistanceSq = TRACK_POINT_CLICK_TOLERANCE * TRACK_POINT_CLICK_TOLERANCE;
            for (int wormId : std::as_const(m_visibleTrackIDs)) {
                // Only interact with tracks for items with visible checkbox checked
                bool isVisible = false;
                if (m_storage) {
                    // Get item from storage if available
                    const TableItems::AnnotationItem* item = m_storage->getItem(wormId);
                    if (item) {
                        isVisible = item->visible;
                    }
                } else {
                    // Fallback to legacy method
                    for (const TableItems::AnnotationItem& item : std::as_const(m_itemsToDisplay)) {
                        if (item.id == wormId) {
                            isVisible = item.visible;
                            break;
                        }
                    }
                }
                if (!isVisible) continue;

                if (m_allTracksToDisplay.count(wormId)) {
                    const auto& trackPoints = m_allTracksToDisplay.at(wormId);
                    for (const auto& pt : trackPoints) {
                        // Skip lost tracking points for mouse interaction
                        if (pt.quality == Tracking::TrackPointQuality::Lost) {
                            continue;
                        }

                        QPointF videoPt(pt.position.x, pt.position.y);
                        QPointF widgetPt = mapPointFromVideo(videoPt);
                        if (widgetPt.x() < 0) continue;
                        double dx = widgetPt.x() - clickWidgetPoint.x();
                        double dy = widgetPt.y() - clickWidgetPoint.y();
                        double distSq = dx * dx + dy * dy;
                        if (distSq < minDistanceSq) {
                            minDistanceSq = distSq; bestTrackId = wormId;
                            bestFrameNum = pt.frameNumber; bestVideoPoint = videoPt;
                        }
                    }
                }
            }
            if (bestTrackId != -1) {
                YAWT_INFO(lcGuiVideoLoader) << "Track point clicked: Worm ID" << bestTrackId << "Frame" << bestFrameNum;
                emit trackPointClicked(bestTrackId, bestFrameNum, bestVideoPoint);
                event->accept();
            } else {
                // Fallback to panning
                m_isPanning = true; updateCursorShape(); event->accept();
            }
            return;
        }

        // Default / PanZoom or any other modes: start panning
        m_isPanning = true; updateCursorShape(); event->accept();
    } else {
        QWidget::mousePressEvent(event);
    }
}

// ... (mouseMoveEvent, mouseReleaseEvent, wheelEvent, resizeEvent, and private helpers remain the same) ...
// (Make sure to copy the full content of these functions from your previous complete version)
void VideoLoader::mouseMoveEvent(QMouseEvent* event) {
    QPointF currentPos = event->position();
    QPointF delta = currentPos - m_lastMousePos;
    m_lastMousePos = currentPos;
    if (m_currentInteractionMode == InteractionMode::Crop)
        emit cropCursorPositionChanged(mapPointToVideo(currentPos));
    if (!isVideoLoaded()) {
        QWidget::mouseMoveEvent(event);
        return;
    }
    if (m_referencePointerDown) {
        const auto p = mapPointToVideo(currentPos);
        if (p.x() >= 0 && p.y() >= 0)
            emit referencePointerMoved(QPointF(qMin(p.x(), originalFrameSize.width() - 1.0),
                                               qMin(p.y(), originalFrameSize.height() - 1.0)));
        event->accept();
        return;
    }
    // Keep the live measurement line updated while in scale-measure mode.
    if (m_scaleMeasureMode && m_scaleHasStart) {
        QPointF vp = mapPointToVideo(currentPos);
        if (vp.x() >= 0) m_scaleCurrentVideo = vp;
        update();
        event->accept();
        return;
    }
    if (m_currentInteractionMode == InteractionMode::Crop &&
        m_cropShape == CropShape::Circle &&
        m_isDefiningRoi && (event->buttons() & Qt::LeftButton)) {
        const QPointF videoCoords = mapPointToVideo(event->position());
        if (videoCoords.x() >= 0) {
            m_roiEndPointWidget = event->pos();
            if (m_cropCircleEditMode == CropCircleEditMode::Creating) {
                m_activeCropCircleRect = constrainCropCircleToFrame(
                    squareFromDiagonal(m_cropDragStartVideo, videoCoords));
            } else if (m_cropCircleEditMode == CropCircleEditMode::Moving) {
                const QPointF videoDelta = videoCoords - m_cropDragStartVideo;
                m_activeCropCircleRect = constrainCropCircleToFrame(
                    m_cropDragStartRect.translated(videoDelta));
            } else if (m_cropCircleEditMode == CropCircleEditMode::Resizing) {
                const QPointF center = m_cropDragStartRect.center();
                const qreal dx = videoCoords.x() - center.x();
                const qreal dy = videoCoords.y() - center.y();
                m_activeCropCircleRect = cropCircleFromCenterAndRadius(center, qSqrt(dx * dx + dy * dy));
            }
            update();
        }
        event->accept();
    } else if (m_isPanning && (event->buttons() & Qt::LeftButton)) {
        m_panOffset += delta;
        clampPanOffset();
        update();
        event->accept();
    } else if ((m_currentInteractionMode == InteractionMode::DrawROI ||
                (m_currentInteractionMode == InteractionMode::Crop && m_cropShape == CropShape::Rectangle)) &&
               m_isDefiningRoi && (event->buttons() & Qt::LeftButton)) {
        m_roiEndPointWidget = event->pos();
        update();
        event->accept();
    } else {
        QWidget::mouseMoveEvent(event);
    }
}
void VideoLoader::leaveEvent(QEvent* event) {
    if (m_currentInteractionMode == InteractionMode::Crop)
        emit cropCursorPositionChanged(QPointF(-1, -1));
    QWidget::leaveEvent(event);
}

void VideoLoader::mouseReleaseEvent(QMouseEvent* event) {
    if (m_referencePointerDown && event->button() == Qt::LeftButton) {
        const auto p = mapPointToVideo(event->position());
        if (p.x() >= 0 && p.y() >= 0)
            emit referencePointerMoved(QPointF(qMin(p.x(), originalFrameSize.width() - 1.0),
                                               qMin(p.y(), originalFrameSize.height() - 1.0)));
        m_referencePointerDown = false;
        emit referencePointerReleased();
        event->accept();
        return;
    }
    if (!isVideoLoaded()) {
        QWidget::mouseReleaseEvent(event);
        return;
    }
    if (event->button() == Qt::LeftButton) {
        if (m_isPanning) {
            m_isPanning = false;
            updateCursorShape();
            event->accept();
        } else if (m_isDefiningRoi &&
                   m_currentInteractionMode == InteractionMode::Crop &&
                   m_cropShape == CropShape::Circle) {
            m_isDefiningRoi = false;
            if (m_activeCropCircleRect.width() < 5.0 || m_activeCropCircleRect.height() < 5.0) {
                m_activeCropCircleRect = QRectF();
            }
            m_cropCircleEditMode = CropCircleEditMode::None;
            update();
            updateCursorShape();
            event->accept();
        } else if (m_isDefiningRoi &&
                   (m_currentInteractionMode == InteractionMode::DrawROI ||
                    (m_currentInteractionMode == InteractionMode::Crop && m_cropShape == CropShape::Rectangle))) {
            m_roiEndPointWidget = event->pos();
            m_isDefiningRoi = false;
            QPointF vs = mapPointToVideo(m_roiStartPointWidget),
                ve = mapPointToVideo(m_roiEndPointWidget);
            QRectF dRect;
            if (vs.x() >= 0 && ve.x() >= 0) {
                dRect = QRectF(vs, ve).normalized();
                if (dRect.width() < 5 || dRect.height() < 5) dRect = QRectF();
            }

            if (m_currentInteractionMode == InteractionMode::DrawROI) {
                m_activeRoiRect = dRect;
                emit roiDefined(m_activeRoiRect);
            } else if (m_currentInteractionMode == InteractionMode::Crop) {
                if (!dRect.isNull() && dRect.isValid())
                    handleRoiDefinedForCrop(dRect);
                else
                    setInteractionMode(InteractionMode::PanZoom);
            }
            update();
            updateCursorShape();
            event->accept();
        }
    } else {
        QWidget::mouseReleaseEvent(event);
    }
}

void VideoLoader::mouseDoubleClickEvent(QMouseEvent* event) {
    if (!isVideoLoaded()) {
        QWidget::mouseDoubleClickEvent(event);
        return;
    }

    if (event->button() == Qt::LeftButton &&
        m_currentInteractionMode == InteractionMode::Crop &&
        m_cropShape == CropShape::Circle &&
        !m_activeCropCircleRect.isNull() && m_activeCropCircleRect.isValid()) {
        const QPointF videoCoords = mapPointToVideo(event->position());
        if (videoCoords.x() >= 0 && pointInCircleRect(videoCoords, m_activeCropCircleRect)) {
            handleRoiDefinedForCrop(m_activeCropCircleRect);
            event->accept();
            return;
        }
    }

    QWidget::mouseDoubleClickEvent(event);
}


void VideoLoader::wheelEvent(QWheelEvent* event) {
    if (!isVideoLoaded()) {
        event->ignore();
        return;
    }

    int steps = 0;
    double zs_for_this_event; // Zoom speed factor (e.g., 0.15 for 15%)
    QPointF zoomAtPos = event->position();

    bool isTouchpad = (event->device()->type() == QInputDevice::DeviceType::TouchPad);
    bool hasPixelDelta = !event->pixelDelta().isNull() && event->pixelDelta().y() != 0;
    bool hasAngleDelta = !event->angleDelta().isNull() && event->angleDelta().y() != 0;

    if (isTouchpad && hasPixelDelta) {
        // SCENARIO: Touchpad, pixelDelta().y() is small (e.g., +/-1), events are frequent.
        //qDebug() << "Trackpad event (using pixelDelta):" << event->pixelDelta().y();

        // Directly use the small delta as steps.
        // If pixelDelta().y() is indeed +/-1, then steps will be +/-1.
        steps = event->pixelDelta().y();

        // *** KEY ADJUSTMENT: Use a much smaller zoom factor for these events. ***
        // Instead of 0.15 (15%), try something like 0.01 to 0.03 (1% to 3%).
        // This means each of the many small scroll events contributes a tiny zoom.
        zs_for_this_event = 0.02; // TUNABLE: Start with 2%. Adjust as needed (e.g., 0.01, 0.015, 0.025, 0.03)

    } else if (hasAngleDelta) {
        // STANDARD MOUSE WHEEL or other devices primarily using angleDelta.
        // This also catches touchpads that might only provide angleDelta.
        YAWT_DEBUG(lcGuiVideoLoader) << "Mouse Wheel/Other (using angleDelta):" << event->angleDelta().y();
        int angleY = event->angleDelta().y();

        // angleDelta() is typically in 1/8ths of a degree.
        // A standard mouse wheel "notch" or "tick" is 15 degrees (15 * 8 = 120 delta units).
        // This calculation results in steps = +/-1 for each physical notch of the mouse wheel.
        steps = angleY / 120;

        // Use the original, larger zoom factor for these less frequent, distinct "notch" events.
        zs_for_this_event = 0.15; // 15% zoom per notch.

        // Special consideration if it's a touchpad using angleDelta:
        if (isTouchpad) {
            YAWT_DEBUG(lcGuiVideoLoader) << "Touchpad is using angleDelta. Steps:" << steps << "with zs:" << zs_for_this_event;
            // If this still feels too fast/slow for a touchpad using angleDelta,
            // you might need to adjust 'steps' or 'zs_for_this_event' specifically here.
            // For example, if touchpad angleDelta is also small and frequent:
            // steps = angleY / 60; // Make steps more sensitive
            // zs_for_this_event = 0.05; // Use a smaller zoom factor
        }

    } else if (hasPixelDelta) {
        // For non-touchpad devices that might provide pixelDelta (e.g., some high-resolution mice)
        // but were not caught by the (isTouchpad && hasPixelDelta) condition.
        YAWT_DEBUG(lcGuiVideoLoader) << "High-resolution Mouse/Other (using pixelDelta):" << event->pixelDelta().y();
        int pixelY = event->pixelDelta().y();

        // These pixel values might be larger than the touchpad's +/-1.
        // Normalize them to small step counts (e.g. by dividing).
        int divisor = 20; // TUNABLE: How many pixels for one logical "step".
        steps = pixelY / divisor;
        if (pixelY != 0 && steps == 0) { // Ensure at least one step for small movements
            steps = (pixelY > 0) ? 1 : -1;
        }
        // Use the standard zoom factor if steps are now normalized to +/-1, +/-2, etc.
        zs_for_this_event = 0.15;

    } else {
        // No recognized scroll delta information in the event.
        event->ignore();
        return;
    }

    if (steps == 0) {
        // If, after processing, there are no effective steps to take, ignore the event.
        event->ignore();
        return;
    }

    double mult = qPow(1.0 + zs_for_this_event, steps);
    setZoomFactorAtPoint(m_zoomFactor * mult, zoomAtPos);
    event->accept();
}


void VideoLoader::resizeEvent(QResizeEvent* event) {
    QWidget::resizeEvent(event);
    if (isVideoLoaded()) {
        clampPanOffset();
        update();
    }
}

// --- Private Helper Methods ---
void VideoLoader::updateCursorShape() {
    if (!isVideoLoaded()) {
        setCursor(Qt::ArrowCursor);
        return;
    }
    // If panning is active in any interaction mode, show the hand cursor
    if (m_isPanning) {
        setCursor(Qt::ClosedHandCursor);
        return;
    }
    switch (m_currentInteractionMode) {
    case InteractionMode::PanZoom:
        setCursor(Qt::OpenHandCursor);
        break;
    case InteractionMode::DrawROI:
    case InteractionMode::Point:
    case InteractionMode::Crop:
    case InteractionMode::ReferenceAnnotation:
        setCursor(Qt::CrossCursor);
        break;
    case InteractionMode::EditBlobs:
        setCursor(Qt::PointingHandCursor);
        break;
    case InteractionMode::EditTracks:
        setCursor(Qt::ArrowCursor);
        break;
    default:
        setCursor(Qt::ArrowCursor);
        break;
    }
}

QRectF VideoLoader::calculateTargetRect() const {
    if (originalFrameSize.isEmpty() || m_zoomFactor <= 0) return QRectF();
    QSizeF ws = size(), imageSz = originalFrameSize, scaledSize = imageSz;
    scaledSize.scale(ws, Qt::KeepAspectRatio);
    QSizeF zoomedSize = scaledSize * m_zoomFactor;
    QPointF ctl((ws.width() - zoomedSize.width()) / 2.0,
                (ws.height() - zoomedSize.height()) / 2.0);
    return QRectF(ctl + m_panOffset, zoomedSize);
}
QPointF VideoLoader::mapPointToVideo(
    const QPointF& wp) const {
    if (currentQImageFrame.isNull() || originalFrameSize.isEmpty() ||
        m_zoomFactor <= 0)
        return QPointF(-1, -1);
    QRectF tr = calculateTargetRect();
    if (!tr.isValid() || tr.width() <= 0 || tr.height() <= 0 || !tr.contains(wp))
        return QPointF(-1, -1);
    double nx = (wp.x() - tr.left()) / tr.width(),
        ny = (wp.y() - tr.top()) / tr.height();
    return QPointF(qBound(0.0, nx * originalFrameSize.width(),
                          (qreal)originalFrameSize.width()),
                   qBound(0.0, ny * originalFrameSize.height(),
                          (qreal)originalFrameSize.height()));
}
QPointF VideoLoader::mapPointFromVideo(
    const QPointF& vp) const {
    if (currentQImageFrame.isNull() || originalFrameSize.isEmpty() ||
        m_zoomFactor <= 0 || originalFrameSize.width() <= 0 ||
        originalFrameSize.height() <= 0)
        return QPointF(-1, -1);
    QRectF tr = calculateTargetRect();
    if (!tr.isValid() || tr.width() <= 0 || tr.height() <= 0)
        return QPointF(-1, -1);
    QPointF cvp(qBound(0.0, vp.x(), (qreal)originalFrameSize.width()),
                qBound(0.0, vp.y(), (qreal)originalFrameSize.height()));
    double nx = cvp.x() / originalFrameSize.width(),
        ny = cvp.y() / originalFrameSize.height();
    return QPointF(tr.left() + nx * tr.width(), tr.top() + ny * tr.height());
}
void VideoLoader::clampPanOffset() {
    if (!isVideoLoaded() || m_zoomFactor <= 0) return;
    QRectF targetRect = calculateTargetRect();
    QSizeF widgetSz = size();
    QPointF currentTopLeftNoPan = targetRect.topLeft() - m_panOffset;
    if (targetRect.width() <= widgetSz.width())
        m_panOffset.setX((widgetSz.width() - targetRect.width()) / 2.0 -
                         currentTopLeftNoPan.x());
    else {
        qreal minPanX =
            widgetSz.width() - targetRect.width() - currentTopLeftNoPan.x() - 50;
        qreal maxPanX = -currentTopLeftNoPan.x() + 50;
        m_panOffset.setX(qBound(minPanX, m_panOffset.x(), maxPanX));
    }
    if (targetRect.height() <= widgetSz.height())
        m_panOffset.setY((widgetSz.height() - targetRect.height()) / 2.0 -
                         currentTopLeftNoPan.y());
    else {
        qreal minPanY =
            widgetSz.height() - targetRect.height() - currentTopLeftNoPan.y() - 50;
        qreal maxPanY = -currentTopLeftNoPan.y() + 50;
        m_panOffset.setY(qBound(minPanY, m_panOffset.y(), maxPanY));
    }
}

QRectF VideoLoader::constrainCropCircleToFrame(const QRectF& cropCircleRect) const {
    if (cropCircleRect.isNull() || !cropCircleRect.isValid()) {
        return QRectF();
    }

    const qreal frameWidth = static_cast<qreal>(originalFrameSize.width());
    const qreal frameHeight = static_cast<qreal>(originalFrameSize.height());
    if (frameWidth <= 0.0 || frameHeight <= 0.0) {
        return QRectF();
    }

    qreal side = qMin(cropCircleRect.width(), cropCircleRect.height());
    side = qMin(side, qMin(frameWidth, frameHeight));
    if (side <= 0.0) {
        return QRectF();
    }

    const qreal x = qBound(0.0, cropCircleRect.x(), frameWidth - side);
    const qreal y = qBound(0.0, cropCircleRect.y(), frameHeight - side);
    return QRectF(x, y, side, side);
}

QRectF VideoLoader::cropCircleFromCenterAndRadius(const QPointF& center, qreal radius) const {
    const qreal frameWidth = static_cast<qreal>(originalFrameSize.width());
    const qreal frameHeight = static_cast<qreal>(originalFrameSize.height());
    if (frameWidth <= 0.0 || frameHeight <= 0.0) {
        return QRectF();
    }

    const qreal maxRadius = qMin(qMin(center.x(), frameWidth - center.x()),
                                 qMin(center.y(), frameHeight - center.y()));
    radius = qBound(2.5, radius, maxRadius);
    return QRectF(center.x() - radius, center.y() - radius,
                  radius * 2.0, radius * 2.0);
}

void VideoLoader::handleRoiDefinedForCrop(
    const QRectF& cropRoiVideoCoords) {
    if (cropRoiVideoCoords.isNull() || !cropRoiVideoCoords.isValid()) {
        setInteractionMode(InteractionMode::PanZoom);
        return;
    }
    const CropShape cropShape = m_cropShape;
    const QRect pixelRect = cropPixelRect(cropRoiVideoCoords, originalFrameSize,
                                          cropShape == CropShape::Circle);
    if (!pixelRect.isValid()) {
        setInteractionMode(InteractionMode::PanZoom);
        return;
    }
    const QString filter = cropFilter(pixelRect);
    QString confirmMessage = cropShape == CropShape::Circle
        ? QStringLiteral("Crop video to circular ROI?")
        : QStringLiteral("Crop video to ROI?");
    const bool debugEnabled = DebugUtils::isDebugCaptureEnabled();
    if (debugEnabled) {
        confirmMessage += QStringLiteral(
        "\n\nSource-video pixels (origin at top left):\n"
        "X: %1  Y: %2  Width: %3  Height: %4\n\nffmpeg: -vf \"%5\"%6")
        .arg(pixelRect.x()).arg(pixelRect.y()).arg(pixelRect.width()).arg(pixelRect.height())
        .arg(filter)
        .arg(cropShape == CropShape::Circle
                 ? QStringLiteral("\nThe ffmpeg filter crops the bounding box; it does not apply the circular mask.")
                 : QString());
    }
    QMessageBox confirmation(QMessageBox::Question, QStringLiteral("Confirm Crop"),
                             confirmMessage, QMessageBox::Yes | QMessageBox::No, this);
    confirmation.setTextFormat(Qt::PlainText);
    QPushButton* copyButton = nullptr;
    if (debugEnabled) {
        confirmation.setTextInteractionFlags(Qt::TextSelectableByMouse | Qt::TextSelectableByKeyboard);
        copyButton = confirmation.addButton(QStringLiteral("Copy ffmpeg filter"), QMessageBox::ActionRole);
        connect(copyButton, &QPushButton::clicked, this, [filter]() {
            QApplication::clipboard()->setText(filter);
        });
    }
    // Action buttons close QMessageBox too: reopen after copying so export remains optional.
    int response;
    do {
        response = confirmation.exec();
    } while (copyButton && confirmation.clickedButton() == copyButton);
    if (response == QMessageBox::Yes) {
        const QString sourceFilePath = currentFilePath;
        const double fallbackFps = framesPerSecond;
        const QRectF cropRect = cropRoiVideoCoords;
        const bool circularOutsideWhite = m_assumeLightBackground;
        QPointer<VideoLoader> self(this);

        emit videoProcessingStarted("Cropping video...");
        emit videoProcessingProgress(0, totalFramesCount, "Preparing crop...");

        QThread* cropThread = QThread::create([self, sourceFilePath, fallbackFps, cropRect, cropShape, circularOutsideWhite]() {
            QString croppedFilePath;
            QString cropError;
            const bool success = VideoLoader::performVideoCrop(
                sourceFilePath,
                fallbackFps,
                cropRect,
                cropShape,
                circularOutsideWhite,
                croppedFilePath,
                cropError,
                [self](int current, int total, const QString& message) {
                    if (!self) return;
                    emit self->videoProcessingProgress(current, total, message);
                });

            if (!self) return;
            QMetaObject::invokeMethod(self, [self, success, croppedFilePath, cropError]() {
                if (!self) return;
                if (success && !croppedFilePath.isEmpty()) {
                    emit self->videoProcessingFinished("Video cropped.", true);
                    self->m_activeCropCircleRect = QRectF();
                    self->loadVideo(croppedFilePath);
                } else {
                    emit self->videoProcessingFinished("Crop failed.", false);
                    QMessageBox::critical(self,
                                          "Crop Error",
                                          cropError.isEmpty()
                                              ? QStringLiteral("Failed to crop video.")
                                              : QStringLiteral("Failed to crop video.\n\n%1").arg(cropError));
                }
            }, Qt::QueuedConnection);
        });
        connect(cropThread, &QThread::finished, cropThread, &QObject::deleteLater);
        cropThread->start();
    }
    setInteractionMode(InteractionMode::PanZoom);
    m_isDefiningRoi = false;
    update();
}
bool VideoLoader::performVideoCrop(
    const QString& sourceFilePath,
    double fallbackFps,
    const QRectF& cropRectVideoCoords,
    CropShape cropShape,
    bool circularOutsideWhite,
    QString& outCroppedFilePath,
    QString& outErrorMessage,
    const std::function<void(int, int, const QString&)>& progressCallback) {
    outCroppedFilePath.clear();
    outErrorMessage.clear();

    auto reportProgress = [&progressCallback](int current, int total, const QString& message) {
        if (progressCallback) progressCallback(current, total, message);
    };

    if (sourceFilePath.isEmpty()) {
        outErrorMessage = QStringLiteral("No source video file path is set.");
        return false;
    }
    if (cropRectVideoCoords.isNull() || !cropRectVideoCoords.isValid() ||
        cropRectVideoCoords.width() <= 0 || cropRectVideoCoords.height() <= 0) {
        outErrorMessage = QStringLiteral("The selected crop rectangle is invalid: x=%1, y=%2, width=%3, height=%4.")
                              .arg(cropRectVideoCoords.x())
                              .arg(cropRectVideoCoords.y())
                              .arg(cropRectVideoCoords.width())
                              .arg(cropRectVideoCoords.height());
        return false;
    }

    reportProgress(0, 0, QStringLiteral("Opening source video..."));
    cv::VideoCapture origVid;
    if (!origVid.open(sourceFilePath.toStdString())) {
        outErrorMessage = QStringLiteral("OpenCV could not reopen the source video:\n%1").arg(sourceFilePath);
        return false;
    }

    const int totalFrames = static_cast<int>(origVid.get(cv::CAP_PROP_FRAME_COUNT));
    double origFps = origVid.get(cv::CAP_PROP_FPS);
    if (origFps <= 0) origFps = fallbackFps > 0 ? fallbackFps : 25.0;
    const int srcFourcc = static_cast<int>(origVid.get(cv::CAP_PROP_FOURCC));

    cv::Mat firstFrame;
    if (!origVid.read(firstFrame) || firstFrame.empty()) {
        origVid.release();
        outErrorMessage = QStringLiteral("OpenCV opened the source video, but could not read the first frame.");
        return false;
    }

    const QRect pixelRect = cropPixelRect(cropRectVideoCoords,
        QSize(firstFrame.cols, firstFrame.rows), cropShape == CropShape::Circle, false);
    cv::Rect cvCR(pixelRect.x(), pixelRect.y(), pixelRect.width(), pixelRect.height());

    if (cvCR.width <= 0 || cvCR.height <= 0) {
        origVid.release();
        outErrorMessage = QStringLiteral("The selected crop rectangle is outside the video frame. Video frame is %1x%2; crop is x=%3, y=%4, width=%5, height=%6.")
                              .arg(firstFrame.cols)
                              .arg(firstFrame.rows)
                              .arg(cvCR.x)
                              .arg(cvCR.y)
                              .arg(cvCR.width)
                              .arg(cvCR.height);
        return false;
    }

    QStringList notes;
    if (cvCR.width % 2 != 0) {
        --cvCR.width;
        notes.append(QStringLiteral("Crop width was odd and was reduced by 1 pixel for video encoder compatibility."));
    }
    if (cvCR.height % 2 != 0) {
        --cvCR.height;
        notes.append(QStringLiteral("Crop height was odd and was reduced by 1 pixel for video encoder compatibility."));
    }
    if (cropShape == CropShape::Circle && cvCR.width != cvCR.height) {
        const int side = qMin(cvCR.width, cvCR.height);
        cvCR.width = side;
        cvCR.height = side;
        notes.append(QStringLiteral("Circular crop was adjusted to a square bounding box."));
    }

    if (cvCR.width <= 1 || cvCR.height <= 1) {
        origVid.release();
        outErrorMessage = QStringLiteral("The crop rectangle is too small after encoder-compatible sizing: %1x%2.")
                              .arg(cvCR.width)
                              .arg(cvCR.height);
        return false;
    }

    const cv::Size cropFrameSize(cvCR.width, cvCR.height);
    const QFileInfo sourceInfo(sourceFilePath);
    const QString outputBase = QDir(sourceInfo.absolutePath()).filePath(sourceInfo.completeBaseName() + QStringLiteral("_cropped"));

    struct CropWriterAttempt {
        QString label;
        QString suffix;
        int fourcc;
    };

    QList<CropWriterAttempt> attempts;
    if (srcFourcc != 0) {
        const char fc[5] = {
            static_cast<char>(srcFourcc & 0xFF),
            static_cast<char>((srcFourcc >> 8) & 0xFF),
            static_cast<char>((srcFourcc >> 16) & 0xFF),
            static_cast<char>((srcFourcc >> 24) & 0xFF),
            '\0'
        };
        const QString srcSuffix = sourceInfo.suffix().isEmpty() ? QStringLiteral("avi") : sourceInfo.suffix().toLower();
        attempts.append({QStringLiteral("Source codec (%1) / .%2").arg(QString::fromLatin1(fc, 4), srcSuffix),
                          srcSuffix, srcFourcc});
    }
    attempts.append({QStringLiteral("H264 / .mp4"), QStringLiteral("mp4"), cv::VideoWriter::fourcc('H','2','6','4')});
    attempts.append({QStringLiteral("AVC1 / .mp4"), QStringLiteral("mp4"), cv::VideoWriter::fourcc('a','v','c','1')});
    attempts.append({QStringLiteral("MP4V / .mp4"), QStringLiteral("mp4"), cv::VideoWriter::fourcc('m','p','4','v')});
    attempts.append({QStringLiteral("MJPG / .avi"), QStringLiteral("avi"), cv::VideoWriter::fourcc('M','J','P','G')});

    reportProgress(0, totalFrames, QStringLiteral("Opening crop writer..."));

    QStringList attemptErrors;
    cv::VideoWriter writer;
    QString selectedPath;
    QString selectedAttempt;
    for (const CropWriterAttempt& attempt : attempts) {
        const QString candidatePath = outputBase + QStringLiteral(".") + attempt.suffix;
        QFile::remove(candidatePath);

        try {
            if (writer.open(candidatePath.toStdString(), attempt.fourcc, origFps, cropFrameSize, true)) {
                selectedPath = candidatePath;
                selectedAttempt = attempt.label;
                break;
            }
        } catch (const cv::Exception& e) {
            attemptErrors.append(QStringLiteral("%1: OpenCV exception while opening writer: %2")
                                     .arg(attempt.label, QString::fromLocal8Bit(e.what())));
            writer.release();
            continue;
        }

        attemptErrors.append(QStringLiteral("%1: VideoWriter did not open for %2, fps=%3, size=%4x%5.")
                                 .arg(attempt.label,
                                      candidatePath,
                                      QString::number(origFps, 'f', 3),
                                      QString::number(cropFrameSize.width),
                                      QString::number(cropFrameSize.height)));
        writer.release();
    }

    if (!writer.isOpened()) {
        origVid.release();
        outErrorMessage = QStringLiteral(
                              "OpenCV could not open a VideoWriter for any supported crop format.\n\n"
                              "Tried:\n%1\n\n"
                              "On Windows, H264/MP4 usually requires opencv_videoio_ffmpeg*.dll and a compatible openh264*.dll beside yawt.exe. "
                              "If those are present and this still fails, the OpenCV build may not include an encoder for H264/MP4. The MJPG/AVI fallback also failed.")
                              .arg(attemptErrors.join(QStringLiteral("\n")));
        return false;
    }

    cv::Mat circleMask;
    if (cropShape == CropShape::Circle) {
        circleMask = cv::Mat(cvCR.height, cvCR.width, CV_8UC1, cv::Scalar(0));
        cv::circle(circleMask,
                   cv::Point(cvCR.width / 2, cvCR.height / 2),
                   qMin(cvCR.width, cvCR.height) / 2,
                   cv::Scalar(255),
                   cv::FILLED);
    }

    auto writeCroppedFrame = [&](const cv::Mat& frame, QString& error) -> bool {
        if (frame.empty()) return true;
        if (cvCR.x < 0 || cvCR.y < 0 || cvCR.x + cvCR.width > frame.cols || cvCR.y + cvCR.height > frame.rows) {
            error = QStringLiteral("Frame size changed or crop is out of bounds. Frame=%1x%2, crop x=%3, y=%4, width=%5, height=%6.")
                        .arg(frame.cols)
                        .arg(frame.rows)
                        .arg(cvCR.x)
                        .arg(cvCR.y)
                        .arg(cvCR.width)
                        .arg(cvCR.height);
            return false;
        }

        try {
            cv::Mat croppedFrame = frame(cvCR);
            cv::Mat outputFrame;
            if (croppedFrame.channels() == 1) {
                cv::cvtColor(croppedFrame, outputFrame, cv::COLOR_GRAY2BGR);
            } else if (croppedFrame.channels() == 4) {
                cv::cvtColor(croppedFrame, outputFrame, cv::COLOR_BGRA2BGR);
            } else {
                outputFrame = croppedFrame;
            }

            if (cropShape == CropShape::Circle) {
                const cv::Scalar outsideFill = circularOutsideWhite
                    ? cv::Scalar::all(255)
                    : cv::Scalar::all(0);
                cv::Mat circularFrame(outputFrame.size(), outputFrame.type(), outsideFill);
                outputFrame.copyTo(circularFrame, circleMask);
                outputFrame = circularFrame;
            }

            writer.write(outputFrame);
            return true;
        } catch (const cv::Exception& e) {
            error = QStringLiteral("OpenCV exception while writing cropped frame: %1")
                        .arg(QString::fromLocal8Bit(e.what()));
            return false;
        }
    };

    int frameCount = 0;
    QString writeError;
    if (writeCroppedFrame(firstFrame, writeError)) {
        ++frameCount;
        reportProgress(frameCount, totalFrames, QStringLiteral("Cropping frame %1 of %2...")
                                          .arg(frameCount)
                                          .arg(totalFrames > 0 ? QString::number(totalFrames) : QStringLiteral("?")));
    } else {
        origVid.release();
        writer.release();
        outErrorMessage = writeError;
        return false;
    }

    cv::Mat frame;
    while (origVid.read(frame)) {
        if (frame.empty()) continue;
        if (!writeCroppedFrame(frame, writeError)) {
            break;
        }
        ++frameCount;
        if (totalFrames <= 0 || frameCount == totalFrames || frameCount % 10 == 0) {
            reportProgress(frameCount,
                           totalFrames,
                           QStringLiteral("Cropping frame %1 of %2...")
                               .arg(frameCount)
                               .arg(totalFrames > 0 ? QString::number(totalFrames) : QStringLiteral("?")));
        }
    }

    origVid.release();
    writer.release();

    const QFileInfo outputInfo(selectedPath);
    if (frameCount <= 0 || !outputInfo.exists() || outputInfo.size() <= 0) {
        outErrorMessage = QStringLiteral("Crop writer opened using %1, but produced no usable output. Frames written=%2, output=%3, file size=%4 bytes.")
                              .arg(selectedAttempt)
                              .arg(frameCount)
                              .arg(selectedPath)
                              .arg(outputInfo.exists() ? outputInfo.size() : -1);
        if (!writeError.isEmpty()) {
            outErrorMessage += QStringLiteral("\n\nWrite error: %1").arg(writeError);
        }
        return false;
    }

    reportProgress(totalFrames > 0 ? totalFrames : frameCount,
                   totalFrames > 0 ? totalFrames : frameCount,
                   QStringLiteral("Crop complete."));

    outCroppedFilePath = selectedPath;
    if (!notes.isEmpty()) {
        YAWT_INFO(lcGuiVideoLoader) << "Crop export notes:" << notes.join(" ");
    }
    YAWT_INFO(lcGuiVideoLoader) << "Crop exported" << selectedPath
                                << "using" << selectedAttempt
                                << "frames" << frameCount
                                << "size" << cropFrameSize.width << "x" << cropFrameSize.height;
    return true;
}

void VideoLoader::applyThresholding() {
    ThresholdingUtils::applyThresholding(currentCvFrame, m_thresholdedFrame_mono,
                                         getCurrentThresholdSettings());
}
void VideoLoader::updateTimerInterval() {
    if (framesPerSecond > 0 && m_playbackSpeedMultiplier > 0)
        playbackTimer->setInterval(qMax(
            1, qRound(1000.0 / (framesPerSecond * m_playbackSpeedMultiplier))));
    else
        playbackTimer->setInterval(40);
}
void VideoLoader::emitThresholdParametersChanged() {
    emit thresholdParametersChanged(getCurrentThresholdSettings());
}

QColor VideoLoader::getTrackColor(int wormId) const {
    // First check if the item exists in storage
    if (m_storage) {
        const TableItems::AnnotationItem* item = m_storage->getItem(wormId);
        if (item && item->color.isValid()) {
            return item->color;
        }
    }

    // Fall back to cached colors
    if (m_trackColors.contains(wormId)) {
        return m_trackColors.value(wormId);
    }

    // Generate a random color if not found
    quint32 seed = static_cast<quint32>(wormId + 0xABCDEF);
    QRandomGenerator generator(seed);
    int hue = generator.bounded(360);
    int saturation = 180 + generator.bounded(76);
    int value = 180 + generator.bounded(76);
    QColor color = QColor::fromHsv(hue, saturation, value);
    m_trackColors.insert(wormId, color);
    return color;
}

void VideoLoader::startFrameLoader() {
    if (m_frameLoaderThread) {
        stopFrameLoader();
    }

    m_frameLoader = new FrameLoader();
    m_frameLoaderThread = new QThread(this);
    m_frameLoader->moveToThread(m_frameLoaderThread);

    // Provide the loader with our shared frame cache (if available) so the loader
    // can populate the cache from the worker thread without involving the UI thread.
    if (m_frameCache) {
        m_frameLoader->setFrameCache(m_frameCache);
    }

    // Connect signals - force queued delivery for cross-thread signals to ensure
    // slots run in the receiver (GUI) thread and arguments are copied through Qt's meta system.
    connect(m_frameLoader, &FrameLoader::videoOpened, this,
            [this](quint64 generation, int count, double fps, QSize size,
                   const QString& dataDir, double umPerPixel) {
        if (generation != m_videoGeneration) return;
        m_videoReady = true;
        totalFramesCount = count;
        m_cropStartFrame = 0;
        m_cropStopFrame = qMax(0, count - 1);
        framesPerSecond = fps;
        originalFrameSize = size;
        m_dataDirectory = dataDir;
        m_loadedUmPerPixel = umPerPixel;
        if (!dataDir.isEmpty()) emit dataDirectoryChanged(dataDir);
        emit videoLoaded(currentFilePath, count, fps, size);
        if (generation != m_videoGeneration) return;
        if (m_enableBackgroundSubtraction) setEnableBackgroundSubtraction(true);
        seekToFrame(0);
        cacheWindowAroundFrame(0, 4);
        emit zoomFactorChanged(m_zoomFactor);
        emit roiDefined(m_activeRoiRect);
        emit playbackSpeedChanged(m_playbackSpeedMultiplier);
        emitThresholdParametersChanged();
        emit interactionModeChanged(m_currentInteractionMode);
        emit activeViewModesChanged(m_activeViewModes);
        updateCursorShape();
    }, Qt::QueuedConnection);
    connect(m_frameLoader, &FrameLoader::videoOpenFailed, this,
            [this](quint64 generation, const QString& error) {
        if (generation != m_videoGeneration) return;
        m_videoReady = false;
        emit videoLoadFailed(currentFilePath, error);
    }, Qt::QueuedConnection);
    connect(m_frameLoaderThread, &QThread::started, m_frameLoader, &FrameLoader::processRequests);
    connect(m_frameLoader, &FrameLoader::frameLoaded, this, &VideoLoader::onFrameLoaded, Qt::QueuedConnection);
    connect(m_frameLoader, &FrameLoader::frameLoadError, this, &VideoLoader::onFrameLoadError, Qt::QueuedConnection);
    connect(m_frameLoaderThread, &QThread::finished, m_frameLoader, &QObject::deleteLater);

    m_frameLoaderThread->start();
    YAWT_INFO(lcGuiVideoLoader) << "VideoLoader: Frame loader thread started";
}

void VideoLoader::stopFrameLoader() {
    if (m_frameLoader) m_frameLoader->stop();
    if (m_frameLoaderThread) {
        // A codec or remote-disk read may still be in progress. Let the worker
        // finish it without blocking the GUI or terminating it inside OpenCV.
        // The worker retains shared ownership of the cache until it exits.
        m_frameLoaderThread->setParent(nullptr);
        connect(m_frameLoaderThread, &QThread::finished,
                m_frameLoaderThread, &QObject::deleteLater);
        m_frameLoaderThread->quit();
    }
    m_frameLoader = nullptr;
    m_frameLoaderThread = nullptr;
}

bool VideoLoader::getCachedFrame(int frameNumber, cv::Mat& outFrame) {
    if (!m_frameCache) {
        return false;
    }
    return m_frameCache->getFrame(frameNumber, outFrame);
}

QImage VideoLoader::getQImageForFrame(int frameNumber) const {
    // Return a QImage for an arbitrary frame number if available in the cache.
    // This does not attempt to synchronously load from disk; it only consults the in-memory cache.
    if (frameNumber < 0 || (totalFramesCount > 0 && frameNumber >= totalFramesCount)) {
        return QImage();
    }

    cv::Mat mat;
    if (m_frameCache && m_frameCache->getFrame(frameNumber, mat)) {
        QImage qimg;
        convertCvMatToQImage(mat, qimg);
        return qimg;
    }

    // Not present in cache -> return null QImage
    return QImage();
}

QImage VideoLoader::getOrLoadQImageForFrame(int frameNumber) {
    const QImage cached = getQImageForFrame(frameNumber);
    if (cached.isNull() && isVideoLoaded() && frameNumber >= 0 && frameNumber < totalFramesCount
        && m_frameLoader)
        m_frameLoader->requestSingleFrame(frameNumber, 10);
    return cached;
}

void VideoLoader::cacheWindowAroundFrame(int centerFrame, int radius) {
    if (!isVideoLoaded() || !m_frameLoader || centerFrame < 0 || radius < 0) return;
    QList<int> frames;
    const int end = qMin(totalFramesCount - 1, centerFrame + radius);
    for (int f = qMax(0, centerFrame - radius); f <= end; ++f)
        frames.append(f);
    m_frameLoader->requestFrames(frames, 10);
    m_cacheStreamNextFrame = end + 1;
}

bool VideoLoader::prefetchNextSequentialFrame() {
    if (!isVideoLoaded() || !m_frameLoader || m_cacheStreamNextFrame < 0
        || m_cacheStreamNextFrame >= totalFramesCount) return false;
    m_frameLoader->requestSingleFrame(m_cacheStreamNextFrame++, 10);
    return true;
}

QMap<int, QImage> VideoLoader::getQImagesForFrames(const QList<int>& frameNumbers) const {
    QMap<int, QImage> result;
    for (int fn : frameNumbers) {
        result.insert(fn, getQImageForFrame(fn));
    }
    return result;
}

void VideoLoader::preloadAdjacentFrames(int centerFrame, int radius) {
    if (!m_frameLoader || !m_frameCache || centerFrame < 0) {
        return;
    }

    // Avoid redundant preloading
    if (centerFrame == m_lastPreloadCenter) {
        return;
    }

    m_lastPreloadCenter = centerFrame;

    // Create list of frames to preload
    QList<int> framesToLoad;

    // Decode ahead in file order during playback rather than alternating
    // backwards/forwards seeks into the codec's keyframes.
    const int start = m_isPlaying ? centerFrame + 1 : qMax(0, centerFrame - radius);
    const int end = qMin(totalFramesCount - 1, centerFrame + radius);
    for (int frame = start; frame <= end; ++frame)
        if (!m_frameCache->hasFrame(frame)) framesToLoad.append(frame);

    if (!framesToLoad.isEmpty()) {
        // Higher priority for closer frames
        int priority = 10 - qMin(radius, 9); // Priority 1-10
        m_frameLoader->requestFrames(framesToLoad, priority);
        YAWT_DEBUG(lcGuiVideoLoader) << "VideoLoader: Requested preload of" << framesToLoad.size() << "frames around" << centerFrame;
    }
}

void VideoLoader::onFrameLoaded(quint64 generation, int frameNumber, cv::Mat frame) {
    if (generation != m_videoGeneration || !m_videoReady) return;
    if (m_pendingSeekFrame == frameNumber) {
        const bool suppressEmit = m_pendingSeekSuppressEmit;
        presentFrame(frameNumber, frame, suppressEmit);
    } else if (!m_isPlaying && currentFrameIdx >= 0) {
        // Neighbor frames arriving later can now refresh the crop preview.
        emit cachedFrameAvailable(frameNumber);
    }
}

void VideoLoader::onFrameLoadError(quint64 generation, int frameNumber, QString error) {
    if (generation != m_videoGeneration) return;
    YAWT_WARN(lcGuiVideoLoader) << "Failed to load frame" << frameNumber << ":" << error;
    if (m_pendingSeekFrame == frameNumber) {
        m_pendingSeekFrame = -1;
        pause();
    }
}

void VideoLoader::setCacheSize(int maxFrames) {
    if (m_frameCache) {
        m_frameCache->setMaxSize(maxFrames);
        qDebug() << "VideoLoader: Cache size set to" << maxFrames;
    }
}

int VideoLoader::getCacheSize() const {
    return m_frameCache ? m_frameCache->size() : 0;
}

double VideoLoader::getCacheHitRate() const {
    return m_frameCache ? m_frameCache->hitRate() : 0.0;
}
