#include "facingtimeline.h"

#include <QFontMetrics>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPaintEvent>
#include <QPolygonF>
#include <QPushButton>
#include <QVBoxLayout>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>

using WormFacing::Facing;

namespace {

constexpr int kLabelGap = 6;
constexpr int kRightPad = 8;
constexpr double kDotRadius = 3.5;
constexpr double kDotTextGap = 6.0;
constexpr double kMaxBandHalfSpan = 22.0;

// Match VideoLoader's centerline head (front) and tail (back) marker colors.
QColor forwardColor() { return QColor(0x70, 0xE6, 0x9D); }  // head
QColor reverseColor() { return QColor(0xD0, 0xB8, 0xE0); }  // tail
QColor neutralColor() { return QColor(140, 140, 140); }

// Dark, high-contrast preview colors for pending head/tail swaps.
QColor darkPreviewForwardColor() { return QColor(0x1E, 0x6B, 0x3D); }
QColor darkPreviewReverseColor() { return QColor(0x5E, 0x3D, 0x7A); }
QColor swapMarkerColor()         { return QColor(0xD9, 0x77, 0x06); }

QString forwardLabel() { return QStringLiteral("Forward/Head First"); }
QString reverseLabel() { return QStringLiteral("Reverse/Tail First"); }
QString neutralLabel() { return QStringLiteral("No head/tail"); }

Facing invertedFacing(Facing facing)
{
    switch (facing) {
    case Facing::Forward:    return Facing::Reverse;
    case Facing::Reverse:    return Facing::Forward;
    case Facing::Unassigned: return Facing::Unassigned;
    }
    return Facing::Unassigned;
}

QColor colorFor(Facing facing)
{
    switch (facing) {
    case Facing::Forward:    return forwardColor();
    case Facing::Reverse:    return reverseColor();
    case Facing::Unassigned: break;
    }
    return neutralColor();
}

QColor previewColorFor(Facing facing)
{
    switch (facing) {
    case Facing::Forward:    return darkPreviewForwardColor();
    case Facing::Reverse:    return darkPreviewReverseColor();
    case Facing::Unassigned: break;
    }
    return neutralColor();
}

// Keep pastel head/tail colors legible as text on light window backgrounds.
QColor readableTextColor(const QColor& base, const QColor& background)
{
    if (background.lightness() > 150) {
        return base.darker(190);
    }
    return base;
}

int niceFrameStep(int frameSpan)
{
    if (frameSpan <= 0) return 1;
    const int targets[] = {10, 25, 50, 100, 200, 500, 1000, 2000, 5000, 10000};
    for (int t : targets) {
        if (frameSpan / t <= 8) return t;
    }
    return targets[9];
}

} // namespace

FacingTimeline::FacingTimeline(QWidget* parent)
    : QWidget(parent)
{
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Minimum);
    setMinimumHeight(124);
    setAttribute(Qt::WA_OpaquePaintEvent, true);
    setMouseTracking(true);

    setupHeaderControls();
    updateHeaderControls();
}

void FacingTimeline::setupHeaderControls()
{
    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(m_leftPadding, m_topPadding, kRightPad, 0);
    rootLayout->setSpacing(0);

    m_headerWidget = new QWidget(this);
    auto* headerLayout = new QHBoxLayout(m_headerWidget);
    headerLayout->setContentsMargins(4, 0, 0, 2);
    headerLayout->setSpacing(6);

    m_wormLabel = new QLabel(m_headerWidget);
    QFont titleFont = font();
    titleFont.setBold(true);
    m_wormLabel->setFont(titleFont);

    m_statsLabel = new QLabel(m_headerWidget);
    QFont smallFont = font();
    smallFont.setPointSizeF(std::max(8.0, smallFont.pointSizeF() - 1));
    m_statsLabel->setFont(smallFont);

    m_swapPromptLabel = new QLabel(tr("Head/Tail swap from frame:"), m_headerWidget);
    m_swapPromptLabel->setFont(smallFont);

    auto makeButton = [&](const QString& text, const QString& tip) {
        auto* btn = new QPushButton(text, m_headerWidget);
        btn->setFont(smallFont);
        btn->setAutoDefault(false);
        btn->setToolTip(tip);
        btn->setFixedHeight(22);
        btn->setSizePolicy(QSizePolicy::Minimum, QSizePolicy::Fixed);
        return btn;
    };

    m_priorButton = makeButton(
        tr("Prior"),
        tr("Mark all frames up to and including the current frame to swap head/tail.\n"
           "Move earlier and click After to limit the swap to an interior segment."));
    m_afterButton = makeButton(
        tr("After"),
        tr("Mark all frames from the current frame onward to swap head/tail.\n"
           "Move later and click Prior to limit the swap to an interior segment."));
    m_clearSwapButton = makeButton(
        tr("Clear"),
        tr("Clear pending head/tail swap markers without changing the data."));
    m_confirmSwapButton = makeButton(
        tr("Confirm"),
        tr("Apply the previewed head/tail swap after confirmation."));

    headerLayout->addWidget(m_wormLabel);
    headerLayout->addWidget(m_statsLabel);
    headerLayout->addStretch(1);
    headerLayout->addWidget(m_swapPromptLabel);
    headerLayout->addWidget(m_priorButton);
    headerLayout->addWidget(m_afterButton);
    headerLayout->addWidget(m_clearSwapButton);
    headerLayout->addWidget(m_confirmSwapButton);

    rootLayout->addWidget(m_headerWidget);
    rootLayout->addStretch(1);

    connect(m_priorButton, &QPushButton::clicked, this, &FacingTimeline::onPriorClicked);
    connect(m_afterButton, &QPushButton::clicked, this, &FacingTimeline::onAfterClicked);
    connect(m_clearSwapButton, &QPushButton::clicked, this, &FacingTimeline::onClearSwapClicked);
    connect(m_confirmSwapButton, &QPushButton::clicked, this, &FacingTimeline::onConfirmSwapClicked);
}

void FacingTimeline::updateHeaderControls()
{
    const bool hasSeries = !m_series.isEmpty();

    if (!hasSeries) {
        m_wormLabel->clear();
        m_statsLabel->clear();
        m_priorButton->setEnabled(false);
        m_afterButton->setEnabled(false);
        m_confirmSwapButton->setEnabled(false);
        m_clearSwapButton->setVisible(false);
        return;
    }

    m_wormLabel->setText(tr("Worm %1").arg(m_series.wormId));
    QPalette wormPal = m_wormLabel->palette();
    wormPal.setColor(QPalette::WindowText, m_wormColor);
    m_wormLabel->setPalette(wormPal);

    m_priorButton->setEnabled(true);
    m_afterButton->setEnabled(true);

    int pendingStart = 0;
    int pendingEnd = 0;
    AnnotationCorrections::AnchorMode mode = AnnotationCorrections::AnchorMode::Range;
    const bool pending = resolvedPendingRange(pendingStart, pendingEnd, mode);

    m_confirmSwapButton->setEnabled(pending);
    m_clearSwapButton->setVisible(pending);

    const int assigned = m_series.forwardCount + m_series.reverseCount;
    if (assigned <= 0) {
        m_statsLabel->clear();
        return;
    }

    const double currentRevPct = m_series.reverseFraction() * 100.0;
    if (!pending) {
        m_statsLabel->setText(tr("%1% reverse").arg(currentRevPct, 0, 'f', 0));
        return;
    }

    int previewRev = 0;
    for (const WormFacing::Sample& s : m_series.samples) {
        const bool inRange = (s.frame >= pendingStart && s.frame <= pendingEnd);
        const Facing f = inRange ? invertedFacing(s.facing) : s.facing;
        if (f == Facing::Reverse) ++previewRev;
    }
    const double previewRevPct = (static_cast<double>(previewRev) / static_cast<double>(assigned)) * 100.0;

    QString rangeLabel;
    switch (mode) {
    case AnnotationCorrections::AnchorMode::Prior:
        rangeLabel = tr("≤ %1").arg(pendingEnd);
        break;
    case AnnotationCorrections::AnchorMode::After:
        rangeLabel = tr("≥ %1").arg(pendingStart);
        break;
    case AnnotationCorrections::AnchorMode::Range:
        rangeLabel = tr("%1–%2").arg(pendingStart).arg(pendingEnd);
        break;
    }

    m_statsLabel->setText(tr("%1% → %2% rev [%3]")
                              .arg(currentRevPct, 0, 'f', 0)
                              .arg(previewRevPct, 0, 'f', 0)
                              .arg(rangeLabel));
}

void FacingTimeline::emitPendingSwapChanged()
{
    int startFrame = -1;
    int endFrame = -1;
    AnnotationCorrections::AnchorMode mode = AnnotationCorrections::AnchorMode::Range;
    if (resolvedPendingRange(startFrame, endFrame, mode)) {
        emit pendingHeadTailSwapChanged(m_series.wormId, startFrame, endFrame, true);
    } else {
        emit pendingHeadTailSwapChanged(-1, -1, -1, false);
    }
}

void FacingTimeline::onPriorClicked()
{
    if (m_series.isEmpty()) return;
    const int frame = m_currentFrame;

    if (m_pendingStartFrame.has_value() && frame >= *m_pendingStartFrame) {
        m_pendingEndFrame = frame;
    } else {
        m_pendingStartFrame.reset();
        m_pendingEndFrame = frame;
    }
    updateHeaderControls();
    emitPendingSwapChanged();
    update();
}

void FacingTimeline::onAfterClicked()
{
    if (m_series.isEmpty()) return;
    const int frame = m_currentFrame;

    if (m_pendingEndFrame.has_value() && frame <= *m_pendingEndFrame) {
        m_pendingStartFrame = frame;
    } else {
        m_pendingEndFrame.reset();
        m_pendingStartFrame = frame;
    }
    updateHeaderControls();
    emitPendingSwapChanged();
    update();
}

void FacingTimeline::onClearSwapClicked()
{
    clearPendingSwap();
}

void FacingTimeline::onConfirmSwapClicked()
{
    int startFrame = 0;
    int endFrame = 0;
    AnnotationCorrections::AnchorMode mode = AnnotationCorrections::AnchorMode::Range;
    if (!resolvedPendingRange(startFrame, endFrame, mode)) {
        return;
    }

    int trackPointsInRange = 0;
    int assignedInRange = 0;
    for (const WormFacing::Sample& s : m_series.samples) {
        if (s.frame < startFrame || s.frame > endFrame) continue;
        ++trackPointsInRange;
        if (s.facing != Facing::Unassigned) ++assignedInRange;
    }

    if (trackPointsInRange == 0) {
        QMessageBox::information(
            this,
            tr("Head/Tail Swap"),
            tr("There are no track points for Worm %1 in frames %2–%3.")
                .arg(m_series.wormId)
                .arg(startFrame)
                .arg(endFrame));
        return;
    }

    const QString message =
        tr("Reverse head and tail for Worm %1 on frames %2–%3?\n\n"
           "%4 frame(s) in range (%5 with head/tail assignment).\n"
           "This change will be recorded in the annotation correction log and saved to the run.")
            .arg(m_series.wormId)
            .arg(startFrame)
            .arg(endFrame)
            .arg(trackPointsInRange)
            .arg(assignedInRange);

    const QMessageBox::StandardButton reply = QMessageBox::question(
        this,
        tr("Confirm Head/Tail Swap"),
        message,
        QMessageBox::Yes | QMessageBox::Cancel,
        QMessageBox::Cancel);

    if (reply != QMessageBox::Yes) {
        return;
    }

    const int wormId = m_series.wormId;
    const std::optional<int> anchorStart = m_pendingStartFrame;
    const std::optional<int> anchorEnd = m_pendingEndFrame;
    clearPendingSwap();

    emit headTailSwapRequested(wormId, startFrame, endFrame, mode, anchorStart, anchorEnd);
}

bool FacingTimeline::hasPendingSwap() const
{
    return m_pendingStartFrame.has_value() || m_pendingEndFrame.has_value();
}

void FacingTimeline::clearPendingSwap()
{
    if (!hasPendingSwap()) return;
    m_pendingStartFrame.reset();
    m_pendingEndFrame.reset();
    updateHeaderControls();
    emitPendingSwapChanged();
    update();
}

bool FacingTimeline::resolvedPendingRange(int& outStart,
                                          int& outEnd,
                                          AnnotationCorrections::AnchorMode& outMode) const
{
    if (m_series.isEmpty() || !hasPendingSwap()) return false;

    const int minFrame = m_series.samples.front().frame;
    const int maxFrame = m_series.samples.back().frame;

    if (m_pendingStartFrame.has_value() && m_pendingEndFrame.has_value()) {
        outStart = *m_pendingStartFrame;
        outEnd = *m_pendingEndFrame;
        outMode = AnnotationCorrections::AnchorMode::Range;
    } else if (m_pendingEndFrame.has_value()) {
        outStart = minFrame;
        outEnd = *m_pendingEndFrame;
        outMode = AnnotationCorrections::AnchorMode::Prior;
    } else {
        outStart = *m_pendingStartFrame;
        outEnd = maxFrame;
        outMode = AnnotationCorrections::AnchorMode::After;
    }

    return outStart <= outEnd;
}

void FacingTimeline::setTotalFrames(int totalFrames)
{
    if (totalFrames < 0) totalFrames = 0;
    if (m_totalFrames == totalFrames) return;
    m_totalFrames = totalFrames;
    rebuildFrameIndex();
    update();
}

void FacingTimeline::setCurrentFrame(int frame)
{
    if (frame < 0) frame = 0;
    if (m_currentFrame == frame) return;
    m_currentFrame = frame;
    update();
}

void FacingTimeline::setSeries(const WormFacing::Series& series, const QColor& wormColor)
{
    const bool wormChanged = (m_series.wormId != series.wormId) || series.isEmpty();
    const bool hadPending = hasPendingSwap();
    m_series = series;
    m_wormColor = wormColor.isValid() ? wormColor : QColor(120, 120, 120);
    if (wormChanged) {
        m_pendingStartFrame.reset();
        m_pendingEndFrame.reset();
    }
    rebuildFrameIndex();
    updateHeaderControls();
    if (wormChanged && hadPending) {
        emitPendingSwapChanged();
    }
    update();
}

void FacingTimeline::clearSeries()
{
    const bool hadPending = hasPendingSwap();
    m_series = WormFacing::Series{};
    m_pendingStartFrame.reset();
    m_pendingEndFrame.reset();
    m_sampleIndexByFrame.clear();
    setToolTip(QString());
    updateHeaderControls();
    if (hadPending) {
        emitPendingSwapChanged();
    }
    update();
}

void FacingTimeline::rebuildFrameIndex()
{
    m_sampleIndexByFrame.assign(std::max(0, m_totalFrames), -1);
    for (int i = 0; i < m_series.samples.size(); ++i) {
        const int frame = m_series.samples[i].frame;
        if (frame >= 0 && frame < m_sampleIndexByFrame.size()) {
            m_sampleIndexByFrame[frame] = i;
        }
    }
}

QSize FacingTimeline::sizeHint() const
{
    return QSize(520, 138);
}

QSize FacingTimeline::minimumSizeHint() const
{
    return QSize(320, 124);
}

int FacingTimeline::labelWidth() const
{
    QFont levelFont = font();
    levelFont.setPointSizeF(std::max(8.0, levelFont.pointSizeF() - 1));
    const QFontMetrics fm(levelFont);

    const int maxText = std::max({
        fm.horizontalAdvance(forwardLabel()),
        fm.horizontalAdvance(reverseLabel()),
        fm.horizontalAdvance(neutralLabel())
    });
    const int dotAllowance = static_cast<int>(std::ceil(kDotRadius * 2.0 + kDotTextGap));
    return 4 + dotAllowance + maxText + 6;
}

int FacingTimeline::headerHeight() const
{
    if (m_headerWidget) {
        return std::max(26, m_headerWidget->sizeHint().height() + 4);
    }
    return 28;
}

int FacingTimeline::scaleBarHeight() const
{
    QFont tickFont = font();
    tickFont.setPointSizeF(std::max(8.0, tickFont.pointSizeF() - 1));
    const QFontMetrics fm(tickFont);
    return fm.height() + 10;
}

QRect FacingTimeline::contentRect() const
{
    const int lw = labelWidth();
    const int top = m_topPadding + headerHeight();
    return QRect(
        m_leftPadding + lw + kLabelGap,
        top,
        std::max(1, width() - m_leftPadding - lw - kLabelGap - kRightPad),
        std::max(1, height() - top - m_bottomPadding)
    );
}

double FacingTimeline::frameToX(int frame, const QRect& content) const
{
    if (m_totalFrames <= 1) return content.left();
    double t = static_cast<double>(frame) / static_cast<double>(m_totalFrames - 1);
    t = std::clamp(t, 0.0, 1.0);
    return content.left() + t * (content.width() * m_zoom) - m_panX;
}

int FacingTimeline::xToFrame(double x, const QRect& content) const
{
    if (m_totalFrames <= 1) return 0;
    const double virtualWidth = content.width() * m_zoom;
    if (virtualWidth <= 0.0) return 0;
    double t = (x - content.left() + m_panX) / virtualWidth;
    t = std::clamp(t, 0.0, 1.0);
    return static_cast<int>(std::round(t * static_cast<double>(m_totalFrames - 1)));
}

void FacingTimeline::clampPan(const QRect& content)
{
    const double virtualWidth = content.width() * m_zoom;
    if (virtualWidth <= content.width()) {
        m_panX = 0.0;
        return;
    }
    m_panX = std::clamp(m_panX, 0.0, virtualWidth - content.width());
}

double FacingTimeline::facingY(Facing facing, const QRect& content) const
{
    // Center a compact forward/reverse band inside the trace region above the scale bar.
    const double traceTop = content.top() + 8.0;
    const double traceBottom = std::max(traceTop + 16.0,
                                        static_cast<double>(content.bottom() - scaleBarHeight() - 4));
    const double mid = (traceTop + traceBottom) * 0.5;

    QFont levelFont = font();
    levelFont.setPointSizeF(std::max(8.0, levelFont.pointSizeF() - 1));
    const double minSpacing = static_cast<double>(QFontMetrics(levelFont).height()) + 2.0;
    const double maxAvailableHalf = std::max(8.0, (traceBottom - traceTop) * 0.45);
    const double halfSpan = std::min(maxAvailableHalf, std::max(minSpacing, kMaxBandHalfSpan));

    switch (facing) {
    case Facing::Forward: return mid - halfSpan;
    case Facing::Reverse: return mid + halfSpan;
    case Facing::Unassigned: break;
    }
    return mid;
}

void FacingTimeline::paintEvent(QPaintEvent* event)
{
    Q_UNUSED(event);
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.fillRect(rect(), palette().window());

    const QRect content = contentRect();
    const QRect labels(m_leftPadding, content.top(), labelWidth(), content.height());

    if (m_series.isEmpty()) {
        drawPlaceholder(p, content,
                        m_totalFrames > 0 ? QStringLiteral("Select a worm")
                                          : QStringLiteral("No tracking data"));
        p.setPen(QPen(palette().mid().color(), 1.0));
        p.setBrush(Qt::NoBrush);
        p.drawRect(content.adjusted(0, 0, -1, -1));
        return;
    }

    drawTrace(p, content);
    drawScaleBar(p, content);

    p.setPen(QPen(palette().mid().color(), 1.0));
    p.setBrush(Qt::NoBrush);
    p.drawRect(content.adjusted(0, 0, -1, -1));

    drawLabels(p, labels, content);
}

void FacingTimeline::drawPlaceholder(QPainter& p, const QRect& content, const QString& message)
{
    p.setPen(palette().text().color());
    QFont f = font();
    f.setItalic(true);
    p.setFont(f);
    const QFontMetrics fm(f);
    const int tw = fm.horizontalAdvance(message);
    const int baseline = content.center().y() + (fm.ascent() - fm.descent()) / 2;
    p.drawText(content.left() + (content.width() - tw) / 2, baseline, message);
}

void FacingTimeline::drawTrace(QPainter& p, const QRect& content)
{
    p.save();
    p.setClipRect(content);

    const bool lightBg = palette().window().color().lightness() > 150;
    const double yForward = facingY(Facing::Forward, content);
    const double yReverse = facingY(Facing::Reverse, content);
    const double yNeutral = facingY(Facing::Unassigned, content);
    const int traceAreaBottom = content.bottom() - scaleBarHeight();

    int pendingStart = 0;
    int pendingEnd = -1;
    AnnotationCorrections::AnchorMode pendingMode = AnnotationCorrections::AnchorMode::Range;
    const bool hasPending = resolvedPendingRange(pendingStart, pendingEnd, pendingMode);

    // Subtle shaded band showing the frames slated for head/tail swap.
    if (hasPending) {
        const double xStart = frameToX(pendingStart, content);
        const double xEnd = frameToX(pendingEnd, content);
        const double left = std::max(static_cast<double>(content.left()), std::min(xStart, xEnd));
        const double right = std::min(static_cast<double>(content.right()), std::max(xStart, xEnd));
        if (right >= left) {
            p.fillRect(QRectF(left, content.top(), std::max(2.0, right - left),
                              std::max(1, traceAreaBottom - content.top())),
                       lightBg ? QColor(0, 0, 0, 18) : QColor(255, 255, 255, 22));
        }
    }

    // Guide lines at the three levels.
    QPen guidePen(palette().mid().color());
    guidePen.setWidthF(1.0);
    guidePen.setStyle(Qt::DotLine);
    p.setPen(guidePen);
    p.drawLine(QPointF(content.left(), yForward), QPointF(content.right(), yForward));
    p.drawLine(QPointF(content.left(), yNeutral), QPointF(content.right(), yNeutral));
    p.drawLine(QPointF(content.left(), yReverse), QPointF(content.right(), yReverse));

    const QVector<WormFacing::Sample>& samples = m_series.samples;

    // Helper that draws runs of constant facing over [sliceBegin, sliceEnd).
    enum class DrawStyle { Normal, FadedOriginal, DarkPreview };
    auto drawSlice = [&](int sliceBegin, int sliceEnd, DrawStyle style) {
        if (sliceBegin >= sliceEnd) return;
        const bool invert = (style == DrawStyle::DarkPreview);
        const bool faded = (style == DrawStyle::FadedOriginal);
        const bool darkPreview = (style == DrawStyle::DarkPreview);

        auto effectiveFacing = [&](int idx) {
            const Facing raw = samples[idx].facing;
            return invert ? invertedFacing(raw) : raw;
        };
        auto strokeColor = [&](Facing f) {
            QColor c = darkPreview ? previewColorFor(f) : colorFor(f);
            if (faded) c.setAlpha(68);
            return c;
        };

        int runStart = sliceBegin;
        while (runStart < sliceEnd) {
            const Facing facing = effectiveFacing(runStart);
            int runEnd = runStart;
            while (runEnd + 1 < sliceEnd && effectiveFacing(runEnd + 1) == facing) {
                ++runEnd;
            }

            const double y = facingY(facing, content);
            const double x0 = frameToX(samples[runStart].frame, content);
            const double x1 = frameToX(samples[runEnd].frame, content);

            if (x1 >= content.left() - 2 && x0 <= content.right() + 2) {
                const QPointF p0(x0, y);
                const QPointF p1(std::max(x1, x0 + 1.0), y);

                if (!faded && !darkPreview && lightBg && facing != Facing::Unassigned) {
                    QPen outlinePen(QColor(0, 0, 0, 90), 4.5, Qt::SolidLine, Qt::FlatCap);
                    p.setPen(outlinePen);
                    p.drawLine(p0, p1);
                }

                QPen pen(strokeColor(facing));
                if (facing == Facing::Unassigned) {
                    pen.setStyle(Qt::DotLine);
                    pen.setWidthF(faded ? 1.5 : 2.0);
                } else {
                    pen.setStyle(Qt::SolidLine);
                    pen.setWidthF(faded ? 2.0 : (darkPreview ? 3.5 : 3.0));
                }
                pen.setCapStyle(Qt::FlatCap);
                p.setPen(pen);
                p.drawLine(p0, p1);

                if (runEnd + 1 < sliceEnd) {
                    const Facing next = effectiveFacing(runEnd + 1);
                    const double yNext = facingY(next, content);
                    const double xNext = frameToX(samples[runEnd + 1].frame, content);
                    const bool dotted = (next == Facing::Unassigned || facing == Facing::Unassigned);
                    if (!faded && !darkPreview && lightBg && !dotted) {
                        QPen riserOutline(QColor(0, 0, 0, 80), 3.2, Qt::SolidLine);
                        p.setPen(riserOutline);
                        p.drawLine(QPointF(xNext, y), QPointF(xNext, yNext));
                    }
                    QPen riser(strokeColor(next));
                    riser.setWidthF(faded ? 1.5 : (darkPreview ? 2.5 : 2.0));
                    riser.setStyle(dotted ? Qt::DotLine : Qt::SolidLine);
                    p.setPen(riser);
                    p.drawLine(QPointF(xNext, y), QPointF(xNext, yNext));
                }
            }

            runStart = runEnd + 1;
        }
    };

    if (!hasPending) {
        drawSlice(0, samples.size(), DrawStyle::Normal);
    } else {
        int rangeBegin = 0;
        while (rangeBegin < samples.size() && samples[rangeBegin].frame < pendingStart) {
            ++rangeBegin;
        }
        int rangeEnd = rangeBegin;
        while (rangeEnd < samples.size() && samples[rangeEnd].frame <= pendingEnd) {
            ++rangeEnd;
        }

        // Unchanged stretches before and after the pending swap.
        drawSlice(0, rangeBegin, DrawStyle::Normal);
        drawSlice(rangeEnd, samples.size(), DrawStyle::Normal);

        // Inside the pending range: faded original behind, bold dark swapped preview on top.
        drawSlice(rangeBegin, rangeEnd, DrawStyle::FadedOriginal);
        drawSlice(rangeBegin, rangeEnd, DrawStyle::DarkPreview);

        // Boundary cut markers on the timeline.
        auto drawCutMarker = [&](int frame, int flagDir) {
            const double x = frameToX(frame, content);
            if (x < content.left() - 6 || x > content.right() + 6) return;

            QPen markPen(swapMarkerColor(), 2.0, Qt::SolidLine);
            p.setPen(markPen);
            p.drawLine(QPointF(x, content.top()), QPointF(x, traceAreaBottom));

            // Small flag at the top of the marker pointing into the swapped segment.
            p.setPen(Qt::NoPen);
            p.setBrush(swapMarkerColor());
            QPolygonF flag;
            const double topY = content.top() + 1.0;
            if (flagDir > 0) {
                flag << QPointF(x, topY) << QPointF(x + 7.0, topY + 4.0) << QPointF(x, topY + 8.0);
            } else if (flagDir < 0) {
                flag << QPointF(x, topY) << QPointF(x - 7.0, topY + 4.0) << QPointF(x, topY + 8.0);
            } else {
                flag << QPointF(x - 4.5, topY) << QPointF(x + 4.5, topY) << QPointF(x, topY + 7.0);
            }
            p.drawPolygon(flag);
        };

        if (m_pendingStartFrame.has_value() && m_pendingEndFrame.has_value() &&
            *m_pendingStartFrame == *m_pendingEndFrame) {
            drawCutMarker(*m_pendingStartFrame, 0);
        } else {
            if (m_pendingStartFrame.has_value()) drawCutMarker(*m_pendingStartFrame, +1);
            if (m_pendingEndFrame.has_value()) drawCutMarker(*m_pendingEndFrame, -1);
        }
    }

    // Current-frame marker.
    if (m_totalFrames > 0) {
        const double curX = frameToX(m_currentFrame, content);
        QPen curPen(palette().text().color());
        curPen.setStyle(Qt::DashLine);
        curPen.setWidthF(1.5);
        p.setPen(curPen);
        p.drawLine(QPointF(curX, content.top()), QPointF(curX, traceAreaBottom));
    }

    p.restore();
}

void FacingTimeline::drawScaleBar(QPainter& p, const QRect& content)
{
    QFont tickFont = font();
    tickFont.setPointSizeF(std::max(8.0, tickFont.pointSizeF() - 1));
    p.setFont(tickFont);
    const QFontMetrics fm(tickFont);

    const int barY = content.bottom() - fm.height() - 4;
    p.setPen(QPen(palette().mid().color(), 1.0));
    p.drawLine(QPointF(content.left(), barY), QPointF(content.right(), barY));

    if (m_totalFrames <= 1) return;

    const double virtualWidth = content.width() * m_zoom;
    if (virtualWidth <= 0.0) return;

    const double leftFrameF = (m_panX / virtualWidth) * (m_totalFrames - 1);
    const double rightFrameF = ((m_panX + content.width()) / virtualWidth) * (m_totalFrames - 1);
    const int leftFrame = std::max(0, static_cast<int>(std::floor(leftFrameF)));
    const int rightFrame = std::min(m_totalFrames - 1, static_cast<int>(std::ceil(rightFrameF)));
    const int step = niceFrameStep(std::max(1, rightFrame - leftFrame));

    p.save();
    p.setClipRect(content);
    const double textBaseline = barY + 3 + fm.ascent();
    for (int f = (leftFrame / step) * step; f <= rightFrame; f += step) {
        const double x = frameToX(f, content);
        if (x < content.left() - 1 || x > content.right() + 1) continue;
        p.setPen(QPen(palette().mid().color(), 1.0));
        p.drawLine(QPointF(x, barY - 3), QPointF(x, barY + 3));

        const QString label = QString::number(f);
        const double tw = fm.horizontalAdvance(label);
        const double textX = std::clamp(x - tw / 2.0,
                                        static_cast<double>(content.left() + 2),
                                        static_cast<double>(content.right() - tw - 2));
        p.setPen(palette().text().color());
        p.drawText(QPointF(textX, textBaseline), label);
    }
    p.restore();
}

void FacingTimeline::drawLabels(QPainter& p, const QRect& labels, const QRect& content)
{
    p.save();
    p.setClipRect(labels);

    const QColor bg = palette().window().color();
    QFont levelFont = font();
    levelFont.setPointSizeF(std::max(8.0, levelFont.pointSizeF() - 1));
    p.setFont(levelFont);
    const QFontMetrics fm(levelFont);
    const double baselineOffset = (fm.ascent() - fm.descent()) * 0.5;

    const double dotCenterX = labels.left() + 4.0 + kDotRadius;
    const double textX = dotCenterX + kDotRadius + kDotTextGap;

    auto drawLevel = [&](Facing facing, const QString& text, bool showDot) {
        const double y = facingY(facing, content);
        const QColor c = colorFor(facing);
        if (showDot) {
            p.setPen(QPen(Qt::black, 1.0));
            p.setBrush(c);
            p.drawEllipse(QPointF(dotCenterX, y), kDotRadius, kDotRadius);
        }
        p.setPen(readableTextColor(c, bg));
        p.drawText(QPointF(textX, y + baselineOffset), text);
    };

    drawLevel(Facing::Forward, forwardLabel(), true);
    drawLevel(Facing::Unassigned, neutralLabel(), false);
    drawLevel(Facing::Reverse, reverseLabel(), true);

    p.restore();
}

void FacingTimeline::mousePressEvent(QMouseEvent* event)
{
    if (event->button() != Qt::LeftButton) {
        QWidget::mousePressEvent(event);
        return;
    }

    const QRect content = contentRect();
    const double curX = frameToX(m_currentFrame, content);

    if (std::abs(event->position().x() - curX) <= 6.0 && content.contains(event->position().toPoint())) {
        m_isDraggingFrame = true;
        event->accept();
        return;
    }

    if (content.contains(event->position().toPoint())) {
        const int frame = xToFrame(event->position().x(), content);
        m_currentFrame = frame;
        m_isDraggingFrame = true;
        update();
        emit frameScrubbed(frame);
        event->accept();
        return;
    }

    m_isPanning = true;
    m_lastPanX = event->position().x();
    event->accept();
}

void FacingTimeline::mouseMoveEvent(QMouseEvent* event)
{
    const QRect content = contentRect();

    if (m_isDraggingFrame) {
        const int frame = xToFrame(event->position().x(), content);
        if (frame != m_currentFrame) {
            m_currentFrame = frame;
            update();
            emit frameScrubbed(frame);
        }
        event->accept();
        return;
    }

    if (m_isPanning) {
        const double dx = event->position().x() - m_lastPanX;
        m_lastPanX = event->position().x();
        m_panX -= dx;
        clampPan(content);
        update();
        event->accept();
        return;
    }

    // Hover readout: facing and signed speed at the frame under the cursor.
    if (!m_series.isEmpty() && content.contains(event->position().toPoint())) {
        const int frame = xToFrame(event->position().x(), content);
        const int index = (frame >= 0 && frame < m_sampleIndexByFrame.size())
                              ? m_sampleIndexByFrame[frame]
                              : -1;
        if (index >= 0) {
            const WormFacing::Sample& s = m_series.samples[index];
            auto labelFor = [](Facing f) {
                switch (f) {
                case Facing::Forward:    return forwardLabel();
                case Facing::Reverse:    return reverseLabel();
                case Facing::Unassigned: return neutralLabel();
                }
                return neutralLabel();
            };

            int pStart = 0, pEnd = -1;
            AnnotationCorrections::AnchorMode pMode = AnnotationCorrections::AnchorMode::Range;
            const bool inPending = resolvedPendingRange(pStart, pEnd, pMode) &&
                                   frame >= pStart && frame <= pEnd;

            if (inPending && s.facing != Facing::Unassigned) {
                setToolTip(QStringLiteral("Frame %1: %2 → %3 (pending swap, %4 px/frame)")
                               .arg(s.frame)
                               .arg(labelFor(s.facing))
                               .arg(labelFor(invertedFacing(s.facing)))
                               .arg(s.speed, 0, 'f', 2));
            } else {
                setToolTip(QStringLiteral("Frame %1: %2 (%3 px/frame)")
                               .arg(s.frame)
                               .arg(labelFor(s.facing))
                               .arg(s.speed, 0, 'f', 2));
            }
        } else {
            setToolTip(QStringLiteral("Frame %1: no track point").arg(frame));
        }
    } else {
        setToolTip(QString());
    }

    QWidget::mouseMoveEvent(event);
}

void FacingTimeline::mouseReleaseEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton) {
        m_isPanning = false;
        m_isDraggingFrame = false;
    }
    QWidget::mouseReleaseEvent(event);
}

void FacingTimeline::wheelEvent(QWheelEvent* event)
{
    const double delta = event->angleDelta().y();
    if (delta == 0.0 || m_totalFrames <= 1) {
        event->accept();
        return;
    }

    const QRect content = contentRect();
    const double prevVirtualWidth = content.width() * m_zoom;

    double t = 0.0;
    if (prevVirtualWidth > 0.0) {
        t = std::clamp((event->position().x() - content.left() + m_panX) / prevVirtualWidth, 0.0, 1.0);
    }

    const double factor = (delta > 0.0) ? 1.1 : (1.0 / 1.1);
    m_zoom = std::clamp(m_zoom * factor, 1.0, 40.0);

    const double newVirtualWidth = content.width() * m_zoom;
    m_panX = t * newVirtualWidth - (event->position().x() - content.left());
    clampPan(content);

    update();
    event->accept();
}
