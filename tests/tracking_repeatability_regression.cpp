#include "core/trackingmanager.h"
#include "data/trackingcommon.h"
#include "data/trackingdatastorage.h"
#include "data/wormsjsoncodec.h"
#include "utils/thresholdingutils.h"
#include "utils/yawtjsonio.h"

#include <QApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLoggingCategory>
#include <QSaveFile>
#include <QTemporaryDir>
#include <QThread>

#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void check(bool condition, const std::string& message)
{
    if (!condition) throw std::runtime_error(message);
}

bool waitFor(const std::function<bool()>& ready, int timeoutMs = 120000)
{
    QElapsedTimer timer;
    timer.start();
    while (!ready() && timer.elapsed() < timeoutMs) {
        QApplication::processEvents(QEventLoop::AllEvents, 10);
        QThread::msleep(1);
    }
    return ready();
}

struct QualityCounts {
    int single = 0;
    int merged = 0;
    int split = 0;
    int lost = 0;
    int stuckMerged = 0;  // Merged frames whose blob area is <= 1.25x median single-worm area
};

struct RunResult {
    Tracking::AllWormTracks tracks;
    QMap<int, QMap<int, Tracking::DetectedBlob>> blobsByFrame;
    QMap<int, QList<Tracking::MergeGroup>> mergeGroups;
    QualityCounts counts;
};

struct RunConfig {
    QString videoPath;
    int totalFrames = 0;
    int keyFrame = 0;
    int startFrame = 0;
    int stopFrame = 0;
    std::vector<Tracking::InitialWormInfo> initialWorms;
    Thresholding::ThresholdSettings thresholdSettings;
    QString sourceLabel;
};

QualityCounts computeQualityCounts(
    const Tracking::AllWormTracks& tracks,
    const QMap<int, QMap<int, Tracking::DetectedBlob>>& blobsByFrame)
{
    QualityCounts counts;
    for (const auto& [wormId, pts] : tracks) {
        std::vector<double> singleAreas;
        for (const auto& tp : pts) {
            using Q = Tracking::TrackPointQuality;
            switch (tp.quality) {
            case Q::Single: ++counts.single; break;
            case Q::Merged: ++counts.merged; break;
            case Q::Split:  ++counts.split;  break;
            case Q::Lost:   ++counts.lost;   break;
            }
            if (tp.quality == Q::Single) {
                const auto fit = blobsByFrame.constFind(tp.frameNumber);
                if (fit != blobsByFrame.constEnd()) {
                    const auto wit = fit->constFind(wormId);
                    if (wit != fit->constEnd() && wit->isValid && wit->area > 0.0) {
                        singleAreas.push_back(wit->area);
                    }
                }
            }
        }

        double medianSingleArea = 0.0;
        if (!singleAreas.empty()) {
            const size_t mid = singleAreas.size() / 2;
            std::nth_element(singleAreas.begin(), singleAreas.begin() + mid, singleAreas.end());
            medianSingleArea = singleAreas[mid];
        }

        if (medianSingleArea > 0.0) {
            for (const auto& tp : pts) {
                if (tp.quality != Tracking::TrackPointQuality::Merged) continue;
                const auto fit = blobsByFrame.constFind(tp.frameNumber);
                if (fit == blobsByFrame.constEnd()) continue;
                const auto wit = fit->constFind(wormId);
                if (wit != fit->constEnd() && wit->isValid &&
                    wit->area > 0.0 && wit->area <= medianSingleArea * 1.25) {
                    ++counts.stuckMerged;
                }
            }
        }
    }
    return counts;
}

RunResult executeTrackingRun(const RunConfig& cfg)
{
    QTemporaryDir tempOut;
    check(tempOut.isValid(), "Failed to create temporary output directory");

    TrackingDataStorage storage;
    for (const auto& w : cfg.initialWorms) {
        storage.addItem(w.initialSearchWindow.center(),
                        w.initialSearchWindow,
                        cfg.keyFrame,
                        TableItems::ItemType::Worm);
    }

    TrackingManager manager(&storage);
    manager.setCenterlineEnabled(false);

    bool finished = false;
    bool saved = false;
    QString error;
    Tracking::AllWormTracks tracks;

    QObject::connect(&manager, &TrackingManager::allTracksUpdated,
                     [&](const Tracking::AllWormTracks& result) { tracks = result; });
    QObject::connect(&manager, &TrackingManager::trackingFinishedSuccessfully,
                     [&](const QString&) { finished = true; });
    QObject::connect(&manager, &TrackingManager::centerlineFinished,
                     [&] { saved = true; });
    QObject::connect(&manager, &TrackingManager::trackingFailed,
                     [&](const QString& message) { error = message; });

    manager.startFullTrackingProcess(cfg.videoPath,
                                     tempOut.path(),
                                     cfg.keyFrame,
                                     cfg.initialWorms,
                                     cfg.thresholdSettings,
                                     cfg.totalFrames,
                                     cfg.startFrame,
                                     cfg.stopFrame);

    const bool done = waitFor([&] { return saved || !error.isEmpty(); }, 300000);
    check(done, "TrackingManager timed out waiting for completion");
    if (!error.isEmpty()) throw std::runtime_error("Tracking failed: " + error.toStdString());
    check(finished, "trackingFinishedSuccessfully was not emitted before centerlineFinished");

    RunResult res;
    res.tracks = std::move(tracks);
    res.blobsByFrame = storage.detectedBlobsSnapshot();
    res.mergeGroups = storage.getAllMergeGroups();
    res.counts = computeQualityCounts(res.tracks, res.blobsByFrame);

    manager.cleanupThreadsAndObjects();
    return res;
}

struct TrackDiffReport {
    bool exactMatch = true;
    int mismatchedPoints = 0;
    int qualityDiffPoints = 0;
    double maxPosDelta = 0.0;
    int firstDiffFrame = -1;
    int firstDiffWormId = -1;
    std::string firstDiffDetail;

    // Unordered set-level comparison across worms at each frame (detects ID swaps vs true drift)
    bool setPositionsMatch = true;
    double maxSetPosDelta = 0.0;
    int firstSetDiffFrame = -1;
    std::string firstSetDiffDetail;
};

TrackDiffReport compareTracks(const Tracking::AllWormTracks& a,
                              const Tracking::AllWormTracks& b,
                              double posEps = 1e-3)
{
    TrackDiffReport rep;

    if (a.size() != b.size()) {
        rep.exactMatch = false;
        rep.firstDiffDetail = "worm count differs (" + std::to_string(a.size()) +
                              " vs " + std::to_string(b.size()) + ")";
    }

    // Index frame -> wormId -> TrackPoint
    std::map<int, std::map<int, Tracking::TrackPoint>> byFrameA, byFrameB;
    std::set<int> allFrames;
    for (const auto& [wid, pts] : a) {
        for (const auto& tp : pts) {
            byFrameA[tp.frameNumber][wid] = tp;
            allFrames.insert(tp.frameNumber);
        }
    }
    for (const auto& [wid, pts] : b) {
        for (const auto& tp : pts) {
            byFrameB[tp.frameNumber][wid] = tp;
            allFrames.insert(tp.frameNumber);
        }
    }

    for (int f : allFrames) {
        const auto& ma = byFrameA[f];
        const auto& mb = byFrameB[f];

        // 1. Per-worm exact comparison
        std::set<int> wormIds;
        for (const auto& [w, _] : ma) wormIds.insert(w);
        for (const auto& [w, _] : mb) wormIds.insert(w);

        for (int wid : wormIds) {
            const auto ia = ma.find(wid);
            const auto ib = mb.find(wid);
            if (ia == ma.end() || ib == mb.end()) {
                rep.exactMatch = false;
                ++rep.mismatchedPoints;
                if (rep.firstDiffFrame < 0) {
                    rep.firstDiffFrame = f;
                    rep.firstDiffWormId = wid;
                    rep.firstDiffDetail = "missing track point";
                }
                continue;
            }
            const auto& pa = ia->second;
            const auto& pb = ib->second;
            const double dx = pa.position.x - pb.position.x;
            const double dy = pa.position.y - pb.position.y;
            const double dist = std::sqrt(dx * dx + dy * dy);
            if (dist > rep.maxPosDelta) rep.maxPosDelta = dist;

            const bool qualDiff = (pa.quality != pb.quality);
            if (qualDiff) ++rep.qualityDiffPoints;

            if (dist > posEps || qualDiff) {
                rep.exactMatch = false;
                ++rep.mismatchedPoints;
                if (rep.firstDiffFrame < 0) {
                    rep.firstDiffFrame = f;
                    rep.firstDiffWormId = wid;
                    char buf[160];
                    std::snprintf(buf, sizeof(buf),
                                  "pos=(%.2f,%.2f)->(%.2f,%.2f) d=%.2fpx quality=%d->%d",
                                  pa.position.x, pa.position.y,
                                  pb.position.x, pb.position.y,
                                  dist, static_cast<int>(pa.quality), static_cast<int>(pb.quality));
                    rep.firstDiffDetail = buf;
                }
            }
        }

        // 2. Unordered set-level comparison per quality bucket:
        //    - Single points must match strictly within posEps (deterministic single-worm centroids).
        //    - Merged points must match in count and within mergedAnchorEps (25 px), since two async
        //      trackers on the exact same merged blob may record either the merged blob's centroid or
        //      a persisting-component anchor inside that same blob depending on split/merge order.
        //    - Lost counts must match identically.
        auto matchPointSet = [&](const std::vector<cv::Point2f>& ptsA,
                                 const std::vector<cv::Point2f>& ptsB,
                                 double tol,
                                 const char* label) {
            if (ptsA.size() != ptsB.size()) {
                rep.setPositionsMatch = false;
                if (rep.firstSetDiffFrame < 0) {
                    rep.firstSetDiffFrame = f;
                    rep.firstSetDiffDetail = std::string(label) + " count " +
                                             std::to_string(ptsA.size()) + " vs " +
                                             std::to_string(ptsB.size());
                }
                return;
            }
            std::vector<bool> used(ptsB.size(), false);
            for (const auto& pa : ptsA) {
                double bestD = std::numeric_limits<double>::max();
                int bestJ = -1;
                for (size_t j = 0; j < ptsB.size(); ++j) {
                    if (used[j]) continue;
                    const double dx = pa.x - ptsB[j].x;
                    const double dy = pa.y - ptsB[j].y;
                    const double d = std::sqrt(dx * dx + dy * dy);
                    if (d < bestD) { bestD = d; bestJ = static_cast<int>(j); }
                }
                if (bestJ >= 0) used[bestJ] = true;
                if (bestD > rep.maxSetPosDelta) rep.maxSetPosDelta = bestD;
                if (bestD > tol) {
                    rep.setPositionsMatch = false;
                    if (rep.firstSetDiffFrame < 0) {
                        rep.firstSetDiffFrame = f;
                        char buf[160];
                        std::snprintf(buf, sizeof(buf),
                                      "%s pos=(%.1f,%.1f) nearest d=%.2fpx (tol=%.2fpx)",
                                      label, pa.x, pa.y, bestD, tol);
                        rep.firstSetDiffDetail = buf;
                    }
                }
            }
        };

        std::vector<cv::Point2f> singleA, singleB, mergedA, mergedB;
        int lostA = 0, lostB = 0;
        for (const auto& [_, tp] : ma) {
            if (tp.quality == Tracking::TrackPointQuality::Lost) ++lostA;
            else if (tp.quality == Tracking::TrackPointQuality::Merged) mergedA.push_back(tp.position);
            else singleA.push_back(tp.position);
        }
        for (const auto& [_, tp] : mb) {
            if (tp.quality == Tracking::TrackPointQuality::Lost) ++lostB;
            else if (tp.quality == Tracking::TrackPointQuality::Merged) mergedB.push_back(tp.position);
            else singleB.push_back(tp.position);
        }
        if (lostA != lostB) {
            rep.setPositionsMatch = false;
            if (rep.firstSetDiffFrame < 0) {
                rep.firstSetDiffFrame = f;
                rep.firstSetDiffDetail = "Lost count " + std::to_string(lostA) + " vs " + std::to_string(lostB);
            }
        }
        matchPointSet(singleA, singleB, posEps, "Single");
        matchPointSet(mergedA, mergedB, std::max(posEps, 25.0), "Merged");
    }

    return rep;
}

// Compact baseline JSON I/O for cross-version comparison (no video or heavy contours).
void saveBaselineJson(const QString& path, const RunConfig& cfg, const RunResult& res)
{
    QJsonObject root;
    root["format"] = QStringLiteral("yawt_tracking_baseline");
    root["schemaVersion"] = 1;
    root["source"] = cfg.sourceLabel;
    root["keyFrame"] = cfg.keyFrame;
    root["startFrame"] = cfg.startFrame;
    root["stopFrame"] = cfg.stopFrame;

    QJsonObject summary;
    summary["wormCount"] = static_cast<int>(res.tracks.size());
    summary["singleFrames"] = res.counts.single;
    summary["mergedFrames"] = res.counts.merged;
    summary["splitFrames"] = res.counts.split;
    summary["lostFrames"] = res.counts.lost;
    summary["stuckMergedFrames"] = res.counts.stuckMerged;
    root["summary"] = summary;

    QJsonObject tracksObj;
    for (const auto& [wormId, pts] : res.tracks) {
        QJsonArray arr;
        for (const auto& tp : pts) {
            QJsonArray row;
            row.append(tp.frameNumber);
            row.append(static_cast<double>(tp.position.x));
            row.append(static_cast<double>(tp.position.y));
            row.append(static_cast<int>(tp.quality));
            arr.append(row);
        }
        tracksObj[QString::number(wormId)] = arr;
    }
    root["tracks"] = tracksObj;

    QSaveFile file(path);
    check(file.open(QIODevice::WriteOnly | QIODevice::Truncate),
          "Could not open baseline file for writing: " + path.toStdString());
    const QByteArray bytes = QJsonDocument(root).toJson(QJsonDocument::Compact);
    check(file.write(bytes) == bytes.size() && file.commit(),
          "Failed writing baseline file: " + path.toStdString());
}

Tracking::AllWormTracks loadBaselineTracks(const QString& path, QualityCounts* outCounts = nullptr)
{
    QJsonParseError parseErr;
    QString ioErr;
    const QJsonDocument doc = YawtJsonIO::readJsonDocument(path, &parseErr, &ioErr);
    check(parseErr.error == QJsonParseError::NoError && doc.isObject(),
          "Failed reading baseline JSON: " + path.toStdString());

    const QJsonObject root = doc.object();
    if (root.value("format").toString() == QLatin1String("yawt_tracking_baseline")) {
        Tracking::AllWormTracks tracks;
        const QJsonObject tracksObj = root.value("tracks").toObject();
        for (auto it = tracksObj.constBegin(); it != tracksObj.constEnd(); ++it) {
            bool ok = false;
            const int wormId = it.key().toInt(&ok);
            if (!ok || !it.value().isArray()) continue;
            Tracking::Track pts;
            for (const QJsonValue& v : it.value().toArray()) {
                const QJsonArray row = v.toArray();
                if (row.size() < 4) continue;
                Tracking::TrackPoint tp;
                tp.frameNumber = row[0].toInt();
                tp.position = cv::Point2f(static_cast<float>(row[1].toDouble()),
                                          static_cast<float>(row[2].toDouble()));
                tp.quality = static_cast<Tracking::TrackPointQuality>(row[3].toInt());
                pts.push_back(tp);
            }
            tracks[wormId] = std::move(pts);
        }
        if (outCounts) {
            const QJsonObject s = root.value("summary").toObject();
            outCounts->single = s.value("singleFrames").toInt();
            outCounts->merged = s.value("mergedFrames").toInt();
            outCounts->split = s.value("splitFrames").toInt();
            outCounts->lost = s.value("lostFrames").toInt();
            outCounts->stuckMerged = s.value("stuckMergedFrames").toInt();
        }
        return tracks;
    }

    // Also accept a PROC_*/worms.json directly!
    WormsJson::Document wdoc;
    QString werr;
    check(WormsJson::read(path, wdoc, &werr),
          "Failed reading worms.json baseline: " + werr.toStdString());
    if (outCounts) {
        *outCounts = computeQualityCounts(wdoc.tracks, wdoc.blobsByFrame);
    }
    return wdoc.tracks;
}

RunConfig loadRunConfigFromProcDir(const QString& runDirPath,
                                   const QString& videoOverride,
                                   int startOverride,
                                   int stopOverride)
{
    const QDir dir(runDirPath);
    check(dir.exists(), "Run directory does not exist: " + runDirPath.toStdString());

    const QString wormsPath = dir.filePath("worms.json");
    const QString thresholdPath = dir.filePath("thresholding.json");
    const QString inputBlobsPath = dir.filePath("input_blobs.json");
    check(QFileInfo::exists(wormsPath), "Missing worms.json in " + runDirPath.toStdString());
    check(QFileInfo::exists(thresholdPath), "Missing thresholding.json in " + runDirPath.toStdString());
    check(QFileInfo::exists(inputBlobsPath), "Missing input_blobs.json in " + runDirPath.toStdString());

    RunConfig cfg;
    cfg.sourceLabel = dir.dirName();

    // 1. Load worms.json header for keyFrame and default frame range
    WormsJson::Document wdoc;
    QString werr;
    check(WormsJson::read(wormsPath, wdoc, &werr), "Failed reading worms.json: " + werr.toStdString());
    cfg.keyFrame = wdoc.keyFrame;

    // 2. Locate video file (override -> above yawt/ -> worms.json videoPath)
    if (!videoOverride.isEmpty()) {
        cfg.videoPath = videoOverride;
    } else {
        QDir cursor(dir);
        const QString baseName = QFileInfo(dir.absolutePath()).dir().dirName();
        while (cursor.dirName() != "yawt" && cursor.cdUp()) {}
        if (cursor.dirName() == "yawt" && cursor.cdUp()) {
            for (const QString& name : cursor.entryList(QDir::Files | QDir::Readable)) {
                if (QFileInfo(name).completeBaseName() == baseName) {
                    cfg.videoPath = cursor.filePath(name);
                    break;
                }
            }
        }
        if (cfg.videoPath.isEmpty() && QFileInfo::exists(wdoc.videoPath)) {
            cfg.videoPath = wdoc.videoPath;
        }
    }
    check(!cfg.videoPath.isEmpty() && QFileInfo::exists(cfg.videoPath),
          "Could not locate source video for run (pass --video /path/to/video)");

    cv::VideoCapture cap(cfg.videoPath.toStdString());
    check(cap.isOpened(), "Could not open source video: " + cfg.videoPath.toStdString());
    cfg.totalFrames = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_COUNT));
    cap.release();
    check(cfg.totalFrames > 0, "Source video reports 0 frames");

    // Default frame range from recorded tracks in worms.json
    int minRecorded = cfg.totalFrames;
    int maxRecorded = -1;
    for (const auto& [_, pts] : wdoc.tracks) {
        if (!pts.empty()) {
            minRecorded = std::min(minRecorded, pts.front().frameNumber);
            maxRecorded = std::max(maxRecorded, pts.back().frameNumber);
        }
    }
    cfg.startFrame = (startOverride >= 0) ? startOverride : (minRecorded < cfg.totalFrames ? minRecorded : 0);
    cfg.stopFrame = (stopOverride >= 0) ? stopOverride : (maxRecorded >= 0 ? maxRecorded : cfg.totalFrames - 1);
    check(cfg.keyFrame >= cfg.startFrame && cfg.keyFrame <= cfg.stopFrame,
          "keyFrame (" + std::to_string(cfg.keyFrame) + ") must lie inside [startFrame, stopFrame]");

    // 3. Load thresholding.json
    QJsonParseError parseErr;
    const QJsonDocument threshDoc = YawtJsonIO::readJsonDocument(thresholdPath, &parseErr);
    check(parseErr.error == QJsonParseError::NoError && threshDoc.isObject(),
          "Failed parsing thresholding.json");
    const QJsonObject t = threshDoc.object();
    auto& s = cfg.thresholdSettings;
    s.algorithm = static_cast<Thresholding::ThresholdAlgorithm>(t.value("algorithm").toInt(0));
    s.globalThresholdValue = t.value("globalThresholdValue").toInt(90);
    s.assumeLightBackground = t.value("assumeLightBackground").toBool(true);
    s.adaptiveBlockSize = t.value("adaptiveBlockSize").toInt(3);
    s.adaptiveCValue = t.value("adaptiveCValue").toDouble(0.0);
    s.enableBackgroundSubtraction = t.value("enableBackgroundSubtraction").toBool(false);
    s.enableBlur = t.value("enableBlur").toBool(false);
    s.blurKernelSize = t.value("blurKernelSize").toInt(3);
    s.blurSigmaX = t.value("blurSigmaX").toDouble(0.0);
    if (s.enableBackgroundSubtraction) {
        s.medianBackground = ThresholdingUtils::computeVideoBackground(cfg.videoPath);
    }

    // 4. Load input_blobs.json
    const QJsonDocument blobsDoc = YawtJsonIO::readJsonDocument(inputBlobsPath, &parseErr);
    check(parseErr.error == QJsonParseError::NoError && blobsDoc.isObject(),
          "Failed parsing input_blobs.json");
    for (const QJsonValue& v : blobsDoc.object().value("worms").toArray()) {
        if (!v.isObject()) continue;
        const QJsonObject obj = v.toObject();
        const QJsonObject r = obj.value("initialRoi").toObject();
        Tracking::InitialWormInfo info;
        info.id = obj.value("id").toInt();
        info.initialSearchWindow = QRectF(r.value("x").toDouble(), r.value("y").toDouble(),
                                          r.value("width").toDouble(), r.value("height").toDouble());
        info.color = QColor(Qt::cyan);
        cfg.initialWorms.push_back(info);
    }
    check(!cfg.initialWorms.empty(), "input_blobs.json contains no worms");
    return cfg;
}

void drawDarkWorm(cv::Mat& frame, cv::Point p1, cv::Point p2, int thickness = 7)
{
    cv::line(frame, p1, p2, cv::Scalar(15, 15, 15), thickness, cv::LINE_8);
}

// Synthetic Case 1: 3 non-interacting worms moving forward & backward from mid-video keyframe.
// Must be 100% bit-for-bit deterministic across repeated runs.
void runSyntheticIndependentRepeatability(int numRuns, bool strictDeterminism)
{
    QTemporaryDir tmp;
    check(tmp.isValid(), "temp dir for synthetic independent test");
    const QString videoPath = tmp.path() + "/synthetic_independent.avi";

    const int nFrames = 40;
    const cv::Size sz(320, 240);
    {
        cv::VideoWriter writer(videoPath.toStdString(),
                               cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 30, sz);
        check(writer.isOpened(), "create synthetic_independent.avi");
        for (int f = 0; f < nFrames; ++f) {
            cv::Mat img(sz, CV_8UC3, cv::Scalar(240, 240, 240));
            drawDarkWorm(img, {40 + f * 2, 50},  {60 + f * 2, 50});
            drawDarkWorm(img, {260 - f * 2, 120}, {280 - f * 2, 120});
            drawDarkWorm(img, {140 + f, 185 - f / 2}, {160 + f, 185 - f / 2});
            writer.write(img);
        }
    }

    RunConfig cfg;
    cfg.videoPath = videoPath;
    cfg.totalFrames = nFrames;
    cfg.keyFrame = 20;
    cfg.startFrame = 0;
    cfg.stopFrame = nFrames - 1;
    cfg.sourceLabel = "synthetic_independent";
    cfg.thresholdSettings.assumeLightBackground = true;
    cfg.thresholdSettings.globalThresholdValue = 128;

    auto makeWorm = [](int id, double cx, double cy) {
        Tracking::InitialWormInfo w;
        w.id = id;
        w.initialSearchWindow = QRectF(cx - 28, cy - 28, 56, 56);
        w.color = QColor(Qt::green);
        return w;
    };
    cfg.initialWorms = {
        makeWorm(1, 50 + 20 * 2, 50),
        makeWorm(2, 270 - 20 * 2, 120),
        makeWorm(3, 150 + 20, 185 - 10)
    };

    std::vector<RunResult> results;
    for (int r = 0; r < numRuns; ++r) {
        results.push_back(executeTrackingRun(cfg));
    }

    const RunResult& ref = results[0];
    check(ref.counts.lost == 0, "synthetic_independent: expected 0 lost frames");
    check(ref.counts.merged == 0, "synthetic_independent: expected 0 merged frames");

    for (int r = 1; r < numRuns; ++r) {
        const TrackDiffReport diff = compareTracks(ref.tracks, results[r].tracks);
        check(diff.exactMatch,
              "synthetic_independent run " + std::to_string(r + 1) +
                  " diverged from run 1 at frame " + std::to_string(diff.firstDiffFrame) +
                  " worm " + std::to_string(diff.firstDiffWormId) + ": " + diff.firstDiffDetail);
    }

    (void)strictDeterminism;
    std::cout << "[PASS] synthetic_independent: " << numRuns << " runs bit-for-bit identical ("
              << ref.counts.single << " single, " << ref.counts.lost << " lost)" << std::endl;
}

// Synthetic Case 2: 2 worms start separate, merge into a body-on-body overlap, then separate.
// Run through the FULL multi-threaded TrackingManager N times to verify both:
//   - physical invariants (0 lost, no stuck merge, both worms tracked after separation)
//   - run-to-run repeatability (and reports any async ID swap if it occurs).
void runSyntheticMergeSplitRepeatability(int numRuns, bool strictDeterminism)
{
    QTemporaryDir tmp;
    check(tmp.isValid(), "temp dir for synthetic merge-split test");
    const QString videoPath = tmp.path() + "/synthetic_merge_split.avi";

    const int nFrames = 36;
    const cv::Size sz(300, 300);
    {
        cv::VideoWriter writer(videoPath.toStdString(),
                               cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 30, sz);
        check(writer.isOpened(), "create synthetic_merge_split.avi");
        for (int f = 0; f < nFrames; ++f) {
            cv::Mat img(sz, CV_8UC3, cv::Scalar(240, 240, 240));
            if (f < 8) {
                // Separate on keyframe 0..7
                drawDarkWorm(img, {140, 128}, {162, 128}, 7);
                drawDarkWorm(img, {140, 172}, {162, 172}, 7);
            } else if (f < 12) {
                // Approach & merge side-by-side
                drawDarkWorm(img, {136, 147}, {166, 147}, 7);
                drawDarkWorm(img, {140, 154}, {168, 154}, 7);
            } else if (f < 16) {
                // Tight gradual body-on-body overlap (single-frame ratio on separation >= 0.80)
                const int offset = std::max(1, 5 - (f - 12));
                drawDarkWorm(img, {140, 150}, {162, 150}, 7);
                drawDarkWorm(img, {140, 150 + offset}, {162, 150 + offset}, 7);
            } else {
                // Clean separation drifting apart vertically
                const int sep = 10 + (f - 16) * 2;
                drawDarkWorm(img, {140, 150 - sep}, {162, 150 - sep}, 7);
                drawDarkWorm(img, {140, 150 + sep}, {162, 150 + sep}, 7);
            }
            writer.write(img);
        }
    }

    RunConfig cfg;
    cfg.videoPath = videoPath;
    cfg.totalFrames = nFrames;
    cfg.keyFrame = 0;
    cfg.startFrame = 0;
    cfg.stopFrame = nFrames - 1;
    cfg.sourceLabel = "synthetic_merge_split";
    cfg.thresholdSettings.assumeLightBackground = true;
    cfg.thresholdSettings.globalThresholdValue = 128;

    Tracking::InitialWormInfo w1{1, QRectF(151 - 28, 128 - 28, 56, 56), QColor(Qt::green)};
    Tracking::InitialWormInfo w2{2, QRectF(151 - 28, 172 - 28, 56, 56), QColor(Qt::blue)};
    cfg.initialWorms = {w1, w2};

    std::vector<RunResult> results;
    for (int r = 0; r < numRuns; ++r) {
        results.push_back(executeTrackingRun(cfg));
    }

    int exactMatches = 0;
    int idSwaps = 0;

    for (int r = 0; r < numRuns; ++r) {
        const auto& res = results[r];
        check(res.counts.lost == 0,
              "synthetic_merge_split run " + std::to_string(r + 1) +
                  " had " + std::to_string(res.counts.lost) + " lost frames");

        // On final frame, both worms must be TrackingSingle and separated onto the two distinct worms!
        const auto& t1 = res.tracks.at(1);
        const auto& t2 = res.tracks.at(2);
        check(!t1.empty() && !t2.empty(), "both tracks populated");
        const auto& p1 = t1.back();
        const auto& p2 = t2.back();
        check(p1.quality == Tracking::TrackPointQuality::Single &&
                  p2.quality == Tracking::TrackPointQuality::Single,
              "synthetic_merge_split run " + std::to_string(r + 1) +
                  ": worm remained latched in Merged on final frame");
        const double finalSep = std::abs(p1.position.y - p2.position.y);
        check(finalSep > 40.0,
              "synthetic_merge_split run " + std::to_string(r + 1) +
                  ": both trackers ended on the same worm (final y-separation=" +
                  std::to_string(finalSep) + " px)");

        if (r > 0) {
            const TrackDiffReport diff = compareTracks(results[0].tracks, res.tracks, 0.5);
            if (diff.exactMatch) {
                ++exactMatches;
            } else if (diff.setPositionsMatch) {
                ++idSwaps;
                if (strictDeterminism) {
                    throw std::runtime_error(
                        "synthetic_merge_split run " + std::to_string(r + 1) +
                        " swapped IDs vs run 1 at frame " + std::to_string(diff.firstDiffFrame) +
                        " (" + diff.firstDiffDetail + ")");
                }
            } else {
                throw std::runtime_error(
                    "synthetic_merge_split run " + std::to_string(r + 1) +
                    " diverged in position set at frame " + std::to_string(diff.firstSetDiffFrame) +
                    " (maxSetDelta=" + std::to_string(diff.maxSetPosDelta) + " px)");
            }
        }
    }

    std::cout << "[PASS] synthetic_merge_split: " << numRuns << " runs, 0 lost, 0 stuck merges, "
              << exactMatches << "/" << (numRuns - 1) << " bit-for-bit identical"
              << (idSwaps > 0 ? (", " + std::to_string(idSwaps) + " post-merge ID swap(s) due to async thread order") : "")
              << std::endl;
}

// Real-video fixtures under tests/test_data/ (run automatically when present).
void runBundledTestDataRegressions(int numRuns, bool strictDeterminism)
{
    const QDir repoRoot(qEnvironmentVariable("YAWT_REPO_ROOT", QStringLiteral(".")));
    // 1. S4_N2_TEST: 4 worms, 251 frames — verify set-level repeatability and 0 stuck merges.
    const QString test1Proc = repoRoot.filePath(QStringLiteral("tests/test_data/yawt/S4_N2_TEST/PROC_2026-12-11-110751"));
    if (QFileInfo::exists(test1Proc + "/worms.json")) {
        const RunConfig cfg = loadRunConfigFromProcDir(test1Proc, QString(), -1, -1);
        const int runs = std::min(numRuns, 3);
        std::vector<RunResult> results;
        for (int r = 0; r < runs; ++r) {
            results.push_back(executeTrackingRun(cfg));
        }
        for (int r = 0; r < runs; ++r) {
            check(results[r].counts.stuckMerged == 0,
                  "S4_N2_TEST run " + std::to_string(r + 1) + " had stuck-merged frames");
            // Worm 1 exits right border going backward around frame 78 and must stay Lost on 0..75
            // (instead of jumping across the clamped ROI onto Worm 2).
            const auto& w1 = results[r].tracks.at(1);
            for (const auto& tp : w1) {
                if (tp.frameNumber <= 75) {
                    check(tp.quality == Tracking::TrackPointQuality::Lost,
                          "S4_N2_TEST run " + std::to_string(r + 1) +
                              ": exited Worm 1 must stay Lost at frame " + std::to_string(tp.frameNumber));
                }
            }
            // Worm 4 exits border going forward around frame 189 and must stay Lost on 195..250.
            const auto& w4 = results[r].tracks.at(4);
            for (const auto& tp : w4) {
                if (tp.frameNumber >= 195) {
                    check(tp.quality == Tracking::TrackPointQuality::Lost,
                          "S4_N2_TEST run " + std::to_string(r + 1) +
                              ": exited Worm 4 must stay Lost at frame " + std::to_string(tp.frameNumber));
                }
            }
            if (r > 0) {
                const TrackDiffReport diff = compareTracks(results[0].tracks, results[r].tracks, 0.5);
                check(diff.setPositionsMatch,
                      "S4_N2_TEST run " + std::to_string(r + 1) + " diverged in position set at frame " +
                          std::to_string(diff.firstSetDiffFrame) + " (" + diff.firstSetDiffDetail + ")");
                if (strictDeterminism) {
                    check(diff.exactMatch, "S4_N2_TEST strict determinism failed at frame " +
                                               std::to_string(diff.firstDiffFrame));
                }
            }
        }
        std::cout << "[PASS] fixture S4_N2_TEST (" << runs << " runs, Single="
                  << results[0].counts.single << ", Merged=" << results[0].counts.merged
                  << ", Lost=" << results[0].counts.lost << ", StuckMergedEst=0)" << std::endl;
    }

    // 2. S4_N2_TEST2: 3 worms, 1251 frames — late 3-worm encounter (frames 1144..1250) AND
    //    backward boundary exits (bottom exit ~411, right exit ~306, right exit ~44).
    const QString test2Proc = repoRoot.filePath(QStringLiteral("tests/test_data/yawt/S4_N2_TEST2/PROC_2026-12-11-111452"));
    if (QFileInfo::exists(test2Proc + "/worms.json")) {
        const RunConfig cfg = loadRunConfigFromProcDir(test2Proc, QString(), -1, -1);
        const int runs = std::min(numRuns, 3);
        std::vector<RunResult> results;
        for (int r = 0; r < runs; ++r) {
            results.push_back(executeTrackingRun(cfg));
            check(results.back().counts.stuckMerged == 0,
                  "S4_N2_TEST2 run " + std::to_string(r + 1) + " had stuck-merged frames");
            const auto& tracks = results.back().tracks;
            check(tracks.size() == 3, "S4_N2_TEST2: expected 3 worm tracks");

            // Verify backward video-boundary exits stay Lost instead of jumping onto other worms:
            // frames 0..40 -> all 3 worms have exited FOV (3 Lost);
            // frames 100..300 -> 2 worms have exited FOV (2 Lost, 1 Single).
            std::map<int, int> lostByFrame;
            std::map<int, int> singleByFrame;
            for (const auto& [wid, pts] : tracks) {
                for (const auto& tp : pts) {
                    if (tp.quality == Tracking::TrackPointQuality::Lost) lostByFrame[tp.frameNumber]++;
                    if (tp.quality == Tracking::TrackPointQuality::Single) singleByFrame[tp.frameNumber]++;
                }
            }
            for (int f : {0, 20, 40}) {
                check(lostByFrame[f] == 3,
                      "S4_N2_TEST2 run " + std::to_string(r + 1) + ": expected 3 Lost worms at frame " +
                          std::to_string(f) + " (got " + std::to_string(lostByFrame[f]) + ")");
            }
            for (int f : {60, 150, 250, 300}) {
                check(lostByFrame[f] == 2 && singleByFrame[f] == 1,
                      "S4_N2_TEST2 run " + std::to_string(r + 1) + ": expected 2 Lost + 1 Single at frame " +
                          std::to_string(f) + " (got Lost=" + std::to_string(lostByFrame[f]) +
                          ", Single=" + std::to_string(singleByFrame[f]) + ")");
            }

            // Build frame lookup for frames 1140..1250
            std::map<int, std::map<int, Tracking::TrackPoint>> byFrame;
            for (const auto& [wid, pts] : tracks) {
                for (const auto& tp : pts) {
                    if (tp.frameNumber >= 1140) {
                        check(tp.quality != Tracking::TrackPointQuality::Lost,
                              "S4_N2_TEST2 run " + std::to_string(r + 1) +
                                  ": unexpected Lost at frame " + std::to_string(tp.frameNumber) +
                                  " worm " + std::to_string(wid));
                        byFrame[tp.frameNumber][wid] = tp;
                    }
                }
            }

            // On these separated frames, all 3 physical worms exist as 3 distinct blobs:
            // verify all 3 trackers are Single and pairwise separated by > 10 px (no duplicate/unmarked worm).
            for (int f : {1171, 1194, 1227, 1243}) {
                const auto& m = byFrame.at(f);
                check(m.size() == 3, "S4_N2_TEST2 missing worm at frame " + std::to_string(f));
                std::vector<cv::Point2f> pts;
                for (const auto& [wid, tp] : m) {
                    check(tp.quality == Tracking::TrackPointQuality::Single,
                          "S4_N2_TEST2 run " + std::to_string(r + 1) + ": worm " +
                              std::to_string(wid) + " not Single at separated frame " + std::to_string(f));
                    pts.push_back(tp.position);
                }
                for (size_t i = 0; i < pts.size(); ++i) {
                    for (size_t j = i + 1; j < pts.size(); ++j) {
                        const double dx = pts[i].x - pts[j].x;
                        const double dy = pts[i].y - pts[j].y;
                        const double dist = std::sqrt(dx * dx + dy * dy);
                        check(dist > 10.0,
                              "S4_N2_TEST2 run " + std::to_string(r + 1) +
                                  ": two trackers collapsed onto the same worm at frame " +
                                  std::to_string(f) + " (dist=" + std::to_string(dist) + " px)");
                    }
                }
            }

            if (r > 0) {
                const TrackDiffReport diff = compareTracks(results[0].tracks, results[r].tracks, 0.5);
                check(diff.setPositionsMatch,
                      "S4_N2_TEST2 run " + std::to_string(r + 1) + " diverged in position set at frame " +
                          std::to_string(diff.firstSetDiffFrame) + " (" + diff.firstSetDiffDetail + ")");
                if (strictDeterminism) {
                    check(diff.exactMatch, "S4_N2_TEST2 strict determinism failed at frame " +
                                               std::to_string(diff.firstDiffFrame));
                }
            }
        }
        std::cout << "[PASS] fixture S4_N2_TEST2 (" << runs
                  << " runs, all 3 worms tracked distinctly across 1140..1250, 0 lost in late encounter)"
                  << std::endl;
    }

    // 3. S4_N2_TEST3: 3 worms, 1750 frames — 3-worm merge with partial 3->(2+1) splits and
    //    immediate re-merge at frames 1260..1324. Previously starved the 3rd tracker with an
    //    invalid blob on frame 1262, leaving 2 trackers in TrackingSingle on the 2-worm cluster
    //    and abandoning the exited 3rd worm completely untracked across frames 1267..1322.
    const QString test3Proc = repoRoot.filePath(QStringLiteral("tests/test_data/yawt/S4_N2_TEST3/PROC_2026-12-11-115101"));
    if (QFileInfo::exists(test3Proc + "/worms.json")) {
        const RunConfig cfg = loadRunConfigFromProcDir(test3Proc, QString(), -1, -1);
        const int runs = std::min(numRuns, 3);
        std::vector<RunResult> results;
        for (int r = 0; r < runs; ++r) {
            results.push_back(executeTrackingRun(cfg));
            check(results.back().counts.stuckMerged == 0,
                  "S4_N2_TEST3 run " + std::to_string(r + 1) + " had stuck-merged frames");
            const auto& tracks = results.back().tracks;
            check(tracks.size() == 3, "S4_N2_TEST3: expected 3 worm tracks");

            std::map<int, std::map<int, Tracking::TrackPoint>> byFrame;
            for (const auto& [wid, pts] : tracks) {
                for (const auto& tp : pts) {
                    if (tp.frameNumber >= 1255 && tp.frameNumber <= 1330) {
                        check(tp.quality != Tracking::TrackPointQuality::Lost,
                              "S4_N2_TEST3 run " + std::to_string(r + 1) +
                                  ": unexpected Lost during 3-worm encounter at frame " +
                                  std::to_string(tp.frameNumber) + " worm " + std::to_string(wid));
                        byFrame[tp.frameNumber][wid] = tp;
                    }
                }
            }

            // Fully separated frames right before and after the 2-worm + 1-single phase:
            // all 3 trackers must be Single and pairwise > 10 px apart.
            for (int f : {1267, 1268, 1323, 1324}) {
                const auto& m = byFrame.at(f);
                check(m.size() == 3, "S4_N2_TEST3 missing worm at frame " + std::to_string(f));
                std::vector<cv::Point2f> pts;
                for (const auto& [wid, tp] : m) {
                    check(tp.quality == Tracking::TrackPointQuality::Single,
                          "S4_N2_TEST3 run " + std::to_string(r + 1) + ": worm " +
                              std::to_string(wid) + " not Single at separated frame " + std::to_string(f));
                    pts.push_back(tp.position);
                }
                for (size_t i = 0; i < pts.size(); ++i) {
                    for (size_t j = i + 1; j < pts.size(); ++j) {
                        const double dx = pts[i].x - pts[j].x;
                        const double dy = pts[i].y - pts[j].y;
                        check(std::sqrt(dx * dx + dy * dy) > 10.0,
                              "S4_N2_TEST3 run " + std::to_string(r + 1) +
                                  ": two trackers collapsed onto same worm at frame " + std::to_string(f));
                    }
                }
            }

            // During frames 1275..1322, 1 worm exited the 3-worm merge (Single, separated > 20 px)
            // while the other 2 remained Merged: verify 1 Single + 2 Merged and separated by > 20 px.
            for (int f : {1275, 1290, 1300, 1315, 1322}) {
                const auto& m = byFrame.at(f);
                std::vector<cv::Point2f> singles;
                std::vector<cv::Point2f> mergeds;
                for (const auto& [wid, tp] : m) {
                    if (tp.quality == Tracking::TrackPointQuality::Single) singles.push_back(tp.position);
                    else if (tp.quality == Tracking::TrackPointQuality::Merged) mergeds.push_back(tp.position);
                }
                check(singles.size() == 1 && mergeds.size() == 2,
                      "S4_N2_TEST3 run " + std::to_string(r + 1) +
                          ": expected 1 Single + 2 Merged at frame " + std::to_string(f) +
                          " (got Single=" + std::to_string(singles.size()) +
                          ", Merged=" + std::to_string(mergeds.size()) + ")");
                for (const auto& mp : mergeds) {
                    const double dx = singles[0].x - mp.x;
                    const double dy = singles[0].y - mp.y;
                    check(std::sqrt(dx * dx + dy * dy) > 20.0,
                          "S4_N2_TEST3 run " + std::to_string(r + 1) +
                              ": Single worm not tracking the exited blob at frame " + std::to_string(f));
                }
            }

            if (r > 0) {
                const TrackDiffReport diff = compareTracks(results[0].tracks, results[r].tracks, 0.5);
                check(diff.setPositionsMatch,
                      "S4_N2_TEST3 run " + std::to_string(r + 1) + " diverged in position set at frame " +
                          std::to_string(diff.firstSetDiffFrame) + " (" + diff.firstSetDiffDetail + ")");
                if (strictDeterminism) {
                    check(diff.exactMatch, "S4_N2_TEST3 strict determinism failed at frame " +
                                               std::to_string(diff.firstDiffFrame));
                }
            }
        }
        std::cout << "[PASS] fixture S4_N2_TEST3 (" << runs
                  << " runs, 3->(2+1) partial split & exited worm tracked cleanly across 1260..1324, StuckMergedEst=0)"
                  << std::endl;
    }
}

void runRealProcRepeatability(const QString& procDir,
                              const QString& videoOverride,
                              int numRuns,
                              int startOverride,
                              int stopOverride,
                              const QString& saveBaselinePath,
                              const QString& compareBaselinePath,
                              bool compareAgainstProcWorms,
                              bool strictDeterminism)
{
    const RunConfig cfg = loadRunConfigFromProcDir(procDir, videoOverride, startOverride, stopOverride);
    std::cout << "Replaying " << cfg.sourceLabel.toStdString()
              << " (" << cfg.initialWorms.size() << " worms, frames "
              << cfg.startFrame << ".." << cfg.stopFrame
              << ", keyFrame=" << cfg.keyFrame
              << ", runs=" << numRuns << ")..." << std::endl;

    std::vector<RunResult> results;
    for (int r = 0; r < numRuns; ++r) {
        QElapsedTimer t;
        t.start();
        results.push_back(executeTrackingRun(cfg));
        const auto& c = results.back().counts;
        std::cout << "  Run " << (r + 1) << "/" << numRuns
                  << " (" << (t.elapsed() / 1000.0) << "s): "
                  << "Single=" << c.single << " Merged=" << c.merged
                  << " Split=" << c.split << " Lost=" << c.lost
                  << " StuckMergedEst=" << c.stuckMerged << std::endl;
    }

    if (!saveBaselinePath.isEmpty()) {
        saveBaselineJson(saveBaselinePath, cfg, results[0]);
        std::cout << "Saved baseline snapshot to " << saveBaselinePath.toStdString() << std::endl;
    }

    // Run-to-run repeatability report
    bool anyDivergence = false;
    for (int r = 1; r < numRuns; ++r) {
        const TrackDiffReport diff = compareTracks(results[0].tracks, results[r].tracks, 0.01);
        if (diff.exactMatch) {
            std::cout << "  Run " << (r + 1) << " vs Run 1: EXACT MATCH" << std::endl;
        } else {
            anyDivergence = true;
            std::cout << "  Run " << (r + 1) << " vs Run 1: DIVERGED ("
                      << diff.mismatchedPoints << " pts, qualityDiff=" << diff.qualityDiffPoints
                      << ", maxPosDelta=" << diff.maxPosDelta << " px, setMatch="
                      << (diff.setPositionsMatch ? "yes (ID swap)" : "no")
                      << ", first @ frame " << diff.firstDiffFrame
                      << " worm " << diff.firstDiffWormId << ": " << diff.firstDiffDetail << ")"
                      << std::endl;
        }
    }

    // Optional comparison against a saved baseline JSON or the PROC_*'s own worms.json
    const QString baselineToCompare = !compareBaselinePath.isEmpty()
                                          ? compareBaselinePath
                                          : (compareAgainstProcWorms ? QDir(procDir).filePath("worms.json") : QString());
    if (!baselineToCompare.isEmpty()) {
        QualityCounts baseCounts;
        const Tracking::AllWormTracks baseTracks = loadBaselineTracks(baselineToCompare, &baseCounts);
        const TrackDiffReport diff = compareTracks(baseTracks, results[0].tracks, 0.01);
        const auto& cur = results[0].counts;
        std::cout << "Comparison vs " << baselineToCompare.toStdString() << ":" << std::endl;
        std::cout << "  Baseline: Single=" << baseCounts.single << " Merged=" << baseCounts.merged
                  << " Split=" << baseCounts.split << " Lost=" << baseCounts.lost
                  << " StuckMergedEst=" << baseCounts.stuckMerged << std::endl;
        std::cout << "  Current : Single=" << cur.single << " Merged=" << cur.merged
                  << " Split=" << cur.split << " Lost=" << cur.lost
                  << " StuckMergedEst=" << cur.stuckMerged << std::endl;
        if (diff.exactMatch) {
            std::cout << "  Tracks  : EXACT MATCH" << std::endl;
        } else {
            std::cout << "  Tracks  : " << diff.mismatchedPoints << " differing pts, maxPosDelta="
                      << diff.maxPosDelta << " px, setMatch=" << (diff.setPositionsMatch ? "yes" : "no")
                      << ", first @ frame " << diff.firstDiffFrame << " worm " << diff.firstDiffWormId
                      << ": " << diff.firstDiffDetail << std::endl;
        }
    }

    if (strictDeterminism && anyDivergence) {
        throw std::runtime_error("Strict determinism check failed: runs diverged across executions");
    }
}

void printUsage()
{
    std::cout
        << "Usage: tracking_repeatability_regression [options]\n"
        << "  (no --run)               Run built-in synthetic multi-worm repeatability suite\n"
        << "  --run <PROC_dir>         Replay an existing PROC_* folder read-only\n"
        << "  --video <path>           Override video path when using --run\n"
        << "  --runs <N>               Number of repeated runs (default: 5 synthetic, 3 --run)\n"
        << "  --start <frame>          Override start frame for --run\n"
        << "  --stop <frame>           Override stop frame for --run\n"
        << "  --save-baseline <json>   Write compact baseline JSON snapshot of Run 1\n"
        << "  --compare <json>         Compare Run 1 against a saved baseline or worms.json\n"
        << "  --compare-run            Compare Run 1 against <PROC_dir>/worms.json\n"
        << "  --strict-determinism     Fail if any two runs differ (including post-merge ID swaps)\n";
}

} // namespace

int main(int argc, char** argv)
{
    QApplication app(argc, argv);
    QLoggingCategory::setFilterRules("*.debug=false\n*.info=false");

    QString procDir;
    QString videoOverride;
    QString saveBaselinePath;
    QString compareBaselinePath;
    int numRuns = -1;
    int startOverride = -1;
    int stopOverride = -1;
    bool compareProcWorms = false;
    bool strictDeterminism = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto needVal = [&](const char* name) -> std::string {
            if (i + 1 >= argc) throw std::runtime_error(std::string("Missing value for ") + name);
            return argv[++i];
        };
        if (arg == "--help" || arg == "-h") {
            printUsage();
            return 0;
        } else if (arg == "--run") {
            procDir = QString::fromStdString(needVal("--run"));
        } else if (arg == "--video") {
            videoOverride = QString::fromStdString(needVal("--video"));
        } else if (arg == "--runs") {
            numRuns = std::max(1, std::stoi(needVal("--runs")));
        } else if (arg == "--start") {
            startOverride = std::stoi(needVal("--start"));
        } else if (arg == "--stop") {
            stopOverride = std::stoi(needVal("--stop"));
        } else if (arg == "--save-baseline") {
            saveBaselinePath = QString::fromStdString(needVal("--save-baseline"));
        } else if (arg == "--compare") {
            compareBaselinePath = QString::fromStdString(needVal("--compare"));
        } else if (arg == "--compare-run") {
            compareProcWorms = true;
        } else if (arg == "--strict-determinism") {
            strictDeterminism = true;
        } else {
            std::cerr << "Unknown option: " << arg << std::endl;
            printUsage();
            return 2;
        }
    }

    try {
        if (procDir.isEmpty()) {
            const int runs = (numRuns > 0) ? numRuns : 5;
            runSyntheticIndependentRepeatability(runs, strictDeterminism);
            runSyntheticMergeSplitRepeatability(runs, strictDeterminism);
            runBundledTestDataRegressions(runs, strictDeterminism);
            std::cout << "tracking_repeatability_regression: all checks passed" << std::endl;
        } else {
            const int runs = (numRuns > 0) ? numRuns : 3;
            runRealProcRepeatability(procDir, videoOverride, runs, startOverride, stopOverride,
                                     saveBaselinePath, compareBaselinePath, compareProcWorms,
                                     strictDeterminism);
        }
    } catch (const std::exception& ex) {
        std::cerr << "FAIL: " << ex.what() << std::endl;
        return 1;
    }
    return 0;
}
