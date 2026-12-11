#include "core/wormfacing.h"
#include "data/annotationcorrectionlog.h"
#include "data/trackingdatastorage.h"
#include "gui/widgets/facingtimeline.h"

#include <QApplication>
#include <QDir>
#include <QPushButton>
#include <QTemporaryDir>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

void require(bool cond, const std::string& msg)
{
    if (!cond) throw std::runtime_error("FAILED: " + msg);
}

Tracking::DetectedBlob makeBlob(float x, bool swappedHeadTail)
{
    Tracking::DetectedBlob blob;
    blob.isValid = true;
    blob.area = 100.0;
    blob.centroid = QPointF(x, 50.0);
    blob.boundingBox = QRectF(x - 10.0, 45.0, 20.0, 10.0);

    Tracking::TipCandidate rightTip;
    rightTip.point = cv::Point2f(x + 10.f, 50.f);
    Tracking::TipCandidate leftTip;
    leftTip.point = cv::Point2f(x - 10.f, 50.f);

    blob.centerline.tipCandidates = {rightTip, leftTip};
    if (!swappedHeadTail) {
        blob.centerline.headTipIdx = 0;
        blob.centerline.tailTipIdx = 1;
        blob.centerline.points = {rightTip.point, cv::Point2f(x, 50.f), leftTip.point};
    } else {
        blob.centerline.headTipIdx = 1;
        blob.centerline.tailTipIdx = 0;
        blob.centerline.points = {leftTip.point, cv::Point2f(x, 50.f), rightTip.point};
    }
    blob.centerline.topology = Tracking::TopologyState::Clean;
    return blob;
}

void testWormFacingAndSwap()
{
    TrackingDataStorage storage;
    const int wormId = storage.addItem(QPointF(0, 50), QRectF(-10, 45, 20, 10),
                                       0, TableItems::ItemType::Worm);

    // Worm moves steadily +x across frames 0..59.
    // Frames 20..39 have head/tail swapped (pointing -x while moving +x -> Reverse).
    Tracking::Track track;
    for (int f = 0; f < 60; ++f) {
        Tracking::TrackPoint tp;
        tp.frameNumber = f;
        tp.position = cv::Point2f(static_cast<float>(f) * 2.f, 50.f);
        tp.searchWindow = QRectF(tp.position.x - 15.f, 35.f, 30.f, 30.f);
        tp.quality = Tracking::TrackPointQuality::Single;
        track.push_back(tp);

        const bool swapped = (f >= 20 && f <= 39);
        storage.setDetectedBlobForFrame(f, wormId, makeBlob(tp.position.x, swapped));
    }
    storage.setTrackForWorm(wormId, track);

    const WormFacing::Series before = WormFacing::computeSeries(storage.getAllTracks().at(wormId), wormId);
    require(before.samples.size() == 60, "series has 60 samples");
    require(before.samples[5].facing == WormFacing::Facing::Forward, "frame 5 initially Forward");
    require(before.samples[30].facing == WormFacing::Facing::Reverse, "frame 30 initially Reverse");
    require(before.samples[50].facing == WormFacing::Facing::Forward, "frame 50 initially Forward");

    // Reverse frames 20..39.
    const QList<int> affected = storage.reverseHeadTailRange(wormId, 20, 39);
    require(affected.size() == 20, "20 frames affected by swap");
    require(affected.front() == 20 && affected.back() == 39, "affected bounds match 20..39");

    // Verify blob centerline points & tip indices flipped on frame 30, untouched on frame 10.
    const auto* blob30 = storage.findDetectedBlob(30, wormId);
    require(blob30 != nullptr, "blob 30 exists");
    require(blob30->centerline.headTipIdx == 0 && blob30->centerline.tailTipIdx == 1,
            "blob 30 tip indices swapped");
    require(blob30->centerline.points.front().x > blob30->centerline.points.back().x,
            "blob 30 centerline reversed");

    const auto* blob10 = storage.findDetectedBlob(10, wormId);
    require(blob10 != nullptr && blob10->centerline.headTipIdx == 0, "blob 10 untouched");

    // Facing should now be Forward across the entire track.
    const WormFacing::Series after = WormFacing::computeSeries(storage.getAllTracks().at(wormId), wormId);
    require(after.reverseCount == 0, "zero reversed frames after swap");
    require(after.forwardCount == 60, "all 60 frames Forward after swap");

    // Verify involution (undo-readiness): applying the exact same range restores original.
    storage.reverseHeadTailRange(wormId, affected.front(), affected.back());
    const WormFacing::Series undone = WormFacing::computeSeries(storage.getAllTracks().at(wormId), wormId);
    require(undone.samples[30].facing == WormFacing::Facing::Reverse, "re-swapping restores Reverse at frame 30");
}

void testCorrectionLogRoundTrip()
{
    QTemporaryDir tmp;
    require(tmp.isValid(), "temp dir valid");
    const QString path = QDir(tmp.path()).filePath(AnnotationCorrections::defaultFileName());

    AnnotationCorrections::Log log;
    log.videoPath = QStringLiteral("/tmp/sample.mp4");

    AnnotationCorrections::Entry e1;
    e1.action = AnnotationCorrections::Action::HeadTailSwap;
    e1.wormId = 4;
    e1.startFrame = 0;
    e1.endFrame = 250;
    e1.anchorMode = AnnotationCorrections::AnchorMode::Prior;
    e1.anchorEndFrame = 250;
    e1.affectedFrames = {0, 1, 2, 250};
    log.append(e1);

    AnnotationCorrections::Entry e2;
    e2.action = AnnotationCorrections::Action::HeadTailSwap;
    e2.wormId = 4;
    e2.startFrame = 100;
    e2.endFrame = 200;
    e2.anchorMode = AnnotationCorrections::AnchorMode::Range;
    e2.anchorStartFrame = 100;
    e2.anchorEndFrame = 200;
    e2.affectedFrames = {100, 150, 200};
    log.append(e2);

    QString err;
    require(AnnotationCorrections::save(path, log, &err), "save succeeded: " + err.toStdString());

    AnnotationCorrections::Log loaded;
    require(AnnotationCorrections::load(path, &loaded, &err), "load succeeded: " + err.toStdString());
    require(loaded.entries.size() == 2, "loaded 2 entries");
    require(loaded.entries[0].id == 1 && loaded.entries[1].id == 2, "monotonic entry IDs");
    require(loaded.entries[0].anchorMode == AnnotationCorrections::AnchorMode::Prior, "e1 mode Prior");
    require(!loaded.entries[0].anchorStartFrame.has_value() && loaded.entries[0].anchorEndFrame == 250,
            "e1 anchors preserved");
    require(loaded.entries[1].anchorMode == AnnotationCorrections::AnchorMode::Range, "e2 mode Range");
    require(loaded.entries[1].anchorStartFrame == 100 && loaded.entries[1].anchorEndFrame == 200,
            "e2 anchors preserved");
    require(loaded.entries[1].affectedFrames == QList<int>({100, 150, 200}), "e2 affected frames preserved");
    require(!loaded.entries[0].timestamp.isEmpty(), "timestamp populated");
}

void testFacingTimelineWidgetControls()
{
    FacingTimeline widget;
    widget.resize(700, 140);
    widget.setTotalFrames(100);

    WormFacing::Series series;
    series.wormId = 7;
    for (int f = 0; f < 100; ++f) {
        WormFacing::Sample s;
        s.frame = f;
        s.facing = (f >= 30 && f <= 80) ? WormFacing::Facing::Reverse : WormFacing::Facing::Forward;
        s.speed = (s.facing == WormFacing::Facing::Forward) ? 1.5f : -1.5f;
        series.samples.append(s);
        if (s.facing == WormFacing::Facing::Forward) ++series.forwardCount;
        else ++series.reverseCount;
    }
    widget.setSeries(series, QColor(200, 80, 40));

    QPushButton* priorBtn = nullptr;
    QPushButton* afterBtn = nullptr;
    QPushButton* clearBtn = nullptr;
    QPushButton* confirmBtn = nullptr;
    for (QPushButton* btn : widget.findChildren<QPushButton*>()) {
        if (btn->text() == "Prior") priorBtn = btn;
        else if (btn->text() == "After") afterBtn = btn;
        else if (btn->text() == "Clear") clearBtn = btn;
        else if (btn->text() == "Confirm") confirmBtn = btn;
    }
    require(priorBtn && afterBtn && clearBtn && confirmBtn, "all 4 swap buttons exist");
    require(!widget.hasPendingSwap(), "no pending swap initially");
    require(!confirmBtn->isEnabled(), "Confirm disabled initially");

    int lastWorm = -1, lastStart = -1, lastEnd = -1;
    bool lastActive = false;
    QObject::connect(&widget, &FacingTimeline::pendingHeadTailSwapChanged,
                     [&](int wormId, int startFrame, int endFrame, bool active) {
        lastWorm = wormId;
        lastStart = startFrame;
        lastEnd = endFrame;
        lastActive = active;
    });

    // Click Prior at frame 80 -> marks [0..80]
    widget.setCurrentFrame(80);
    priorBtn->click();
    require(widget.hasPendingSwap(), "pending swap active after Prior");
    require(confirmBtn->isEnabled(), "Confirm enabled after Prior");
    require(lastActive && lastWorm == 7 && lastStart == 0 && lastEnd == 80,
            "preview signal emitted for Prior [0..80]");

    // Move left to frame 30 and click After -> narrows to [30..80]
    widget.setCurrentFrame(30);
    afterBtn->click();
    require(widget.hasPendingSwap(), "pending swap active after After");
    require(lastActive && lastWorm == 7 && lastStart == 30 && lastEnd == 80,
            "preview signal emitted for Range [30..80]");

    // Render widget offscreen to exercise full paint path with markers + preview
    const QPixmap rendered = widget.grab();
    require(!rendered.isNull() && rendered.width() > 0 && rendered.height() > 0, "widget rendered cleanly");

    // Click Clear -> clears pending swap
    clearBtn->click();
    require(!widget.hasPendingSwap(), "pending swap cleared");
    require(!confirmBtn->isEnabled(), "Confirm disabled after Clear");
    require(!lastActive, "preview signal cleared on Clear");
}

} // namespace

int main(int argc, char** argv)
{
    QApplication app(argc, argv);
    try {
        testWormFacingAndSwap();
        testCorrectionLogRoundTrip();
        testFacingTimelineWidgetControls();
    } catch (const std::exception& ex) {
        std::cerr << ex.what() << std::endl;
        return 1;
    }
    std::cout << "facing_timeline_regression: all checks passed" << std::endl;
    return 0;
}
