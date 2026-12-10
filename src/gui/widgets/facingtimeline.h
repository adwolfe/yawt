#ifndef FACINGTIMELINE_H
#define FACINGTIMELINE_H

#include <QWidget>
#include <QColor>
#include <optional>

#include "../../core/wormfacing.h"
#include "../../data/annotationcorrectionlog.h"

class QLabel;
class QPushButton;

/**
 * Square-wave readout of one worm's facing over the whole video, with
 * interactive head/tail swap preview and confirmation controls.
 *
 * Three levels: Forward/Head First on top, Reverse/Tail First on the bottom,
 * and a dotted midline wherever no head/tail could be assigned. It shows a
 * single worm — the one selected in the worm table — because the question it
 * answers ("is this worm's head on the right end?") is per-worm.
 *
 * Interaction matches WormTimeline: wheel to zoom, drag to pan, click or drag
 * the current-frame line to scrub. The top-right Prior / After buttons mark
 * a pending swap range on the timeline (previewed in dark over a faded
 * original); Confirm prompts and emits headTailSwapRequested().
 */
class FacingTimeline : public QWidget
{
    Q_OBJECT

public:
    explicit FacingTimeline(QWidget* parent = nullptr);
    ~FacingTimeline() override = default;

    void setTotalFrames(int totalFrames);
    void setCurrentFrame(int frame);

    /** Show a worm's series. Pass an empty series to show the placeholder. */
    void setSeries(const WormFacing::Series& series, const QColor& wormColor);
    void clearSeries();

    /** Discard any unconfirmed Prior/After swap markers. */
    void clearPendingSwap();
    bool hasPendingSwap() const;

    int wormId() const { return m_series.wormId; }

    QSize sizeHint() const override;
    QSize minimumSizeHint() const override;

signals:
    void frameScrubbed(int frame);
    void pendingHeadTailSwapChanged(int wormId, int startFrame, int endFrame, bool active);
    void headTailSwapRequested(int wormId,
                               int startFrame,
                               int endFrame,
                               AnnotationCorrections::AnchorMode anchorMode,
                               std::optional<int> anchorStartFrame,
                               std::optional<int> anchorEndFrame);

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;

private:
    void setupHeaderControls();
    void updateHeaderControls();
    void emitPendingSwapChanged();
    void onPriorClicked();
    void onAfterClicked();
    void onClearSwapClicked();
    void onConfirmSwapClicked();

    bool resolvedPendingRange(int& outStart,
                              int& outEnd,
                              AnnotationCorrections::AnchorMode& outMode) const;

    int labelWidth() const;
    int headerHeight() const;
    int scaleBarHeight() const;
    QRect contentRect() const;
    double frameToX(int frame, const QRect& content) const;
    int xToFrame(double x, const QRect& content) const;
    void clampPan(const QRect& content);

    /** Level y for each facing, given the plotting band. */
    double facingY(WormFacing::Facing facing, const QRect& content) const;

    void drawPlaceholder(QPainter& p, const QRect& content, const QString& message);
    void drawTrace(QPainter& p, const QRect& content);
    void drawScaleBar(QPainter& p, const QRect& content);
    void drawLabels(QPainter& p, const QRect& labels, const QRect& content);

    QWidget*     m_headerWidget = nullptr;
    QLabel*      m_wormLabel = nullptr;
    QLabel*      m_statsLabel = nullptr;
    QLabel*      m_swapPromptLabel = nullptr;
    QPushButton* m_priorButton = nullptr;
    QPushButton* m_afterButton = nullptr;
    QPushButton* m_clearSwapButton = nullptr;
    QPushButton* m_confirmSwapButton = nullptr;

    int m_totalFrames = 0;
    int m_currentFrame = 0;

    WormFacing::Series m_series;
    QColor m_wormColor = QColor(120, 120, 120);

    // Pending head/tail swap bounds marked via Prior / After buttons.
    std::optional<int> m_pendingStartFrame;  // set by After (inclusive lower bound)
    std::optional<int> m_pendingEndFrame;    // set by Prior (inclusive upper bound)

    // Frame -> sample index, for the hover/scrub readout. Sparse tracks mean a
    // frame may have no sample.
    QVector<int> m_sampleIndexByFrame;
    void rebuildFrameIndex();

    double m_zoom = 1.0;
    double m_panX = 0.0;
    bool   m_isPanning = false;
    double m_lastPanX = 0.0;
    bool   m_isDraggingFrame = false;

    int m_leftPadding = 8;
    int m_topPadding = 4;
    int m_bottomPadding = 6;
};

#endif // FACINGTIMELINE_H
