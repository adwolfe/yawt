#include "core/centerlinegeometry.h"
#include "core/centerlinetypes.h"
#include "core/centerlineworker.h"
#include "core/wormfacing.h"
#include "data/trackingcommon.h"
#include "data/trackingdatastorage.h"
#include "data/wormsjsoncodec.h"

#include <QCoreApplication>
#include <QDir>
#include <QFileInfo>
#include <QLoggingCategory>
#include <QMap>
#include <QString>

#include <opencv2/videoio.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void require(bool condition, const std::string& message)
{
    if (!condition) {
        throw std::runtime_error(message);
    }
}

QString findRepoRoot()
{
    const QString envRoot = qEnvironmentVariable("YAWT_REPO_ROOT");
    if (!envRoot.isEmpty() && QDir(envRoot).exists("tests/test_data")) {
        return QDir(envRoot).absolutePath();
    }
    QDir cursor(QCoreApplication::applicationDirPath());
    for (int i = 0; i < 6; ++i) {
        if (cursor.exists("tests/test_data")) {
            return cursor.absolutePath();
        }
        if (!cursor.cdUp()) {
            break;
        }
    }
    if (QDir::current().exists("tests/test_data")) {
        return QDir::current().absolutePath();
    }
    throw std::runtime_error("Could not locate tests/test_data directory (set YAWT_REPO_ROOT)");
}

double readVideoFps(const QString& videoPath, double fallbackFps)
{
    cv::VideoCapture cap(videoPath.toStdString());
    if (cap.isOpened()) {
        const double fps = cap.get(cv::CAP_PROP_FPS);
        if (std::isfinite(fps) && fps > 0.1) {
            return fps;
        }
    }
    return fallbackFps;
}

struct DatasetSpec {
    const char* name;
    const char* videoRelPath;
    const char* wormsJsonRelPath;
    double fallbackFps;
};

struct ReviewBreakdown {
    int total = 0;
    int lowMargin = 0;
    int highCost = 0;
    int skipped = 0;
    int unresolved = 0;
    int unnamedChain = 0;
    int other = 0;
};

struct WormScore {
    int wormId = -1;
    int totalFrames = 0;
    int cleanFrames = 0;
    int selfCrossedFrames = 0;
    int selfCrossedResolved = 0;
    int selfCrossedUnresolved = 0;
    int mergedWithCenterline = 0;
    int lostWithCenterline = 0;
    int badPointCount = 0;
    int spacingSpikes = 0;
    int cleanFolds = 0;
    float maxSpacingRatio = 1.f;
    float medianCleanLength = 0.f;
    float medianSelfCrossedLength = 0.f;
    int forwardFrames = 0;
    int reverseFrames = 0;
    double reverseFraction = 0.0;
    ReviewBreakdown review;
};

struct RunOutput {
    QMap<int, QMap<int, Tracking::DetectedBlob>> blobsByFrame;
    QMap<int, QList<int>> motionSwaps;
    QMap<int, QList<int>> geoSwaps;
    QMap<int, QList<int>> netSwaps;
    QMap<int, QList<int>> reviewEvents;
    std::vector<WormScore> scores;
};

float polylineArcLength(const std::vector<cv::Point2f>& pts)
{
    float total = 0.f;
    for (size_t i = 1; i < pts.size(); ++i) {
        total += static_cast<float>(cv::norm(pts[i] - pts[i - 1]));
    }
    return total;
}

float spacingRatio(const std::vector<cv::Point2f>& pts)
{
    if (pts.size() < 3) {
        return 1.f;
    }
    float minSeg = std::numeric_limits<float>::max();
    float maxSeg = 0.f;
    for (size_t i = 1; i < pts.size(); ++i) {
        const float seg = static_cast<float>(cv::norm(pts[i] - pts[i - 1]));
        minSeg = std::min(minSeg, seg);
        maxSeg = std::max(maxSeg, seg);
    }
    if (minSeg <= 1e-5f) {
        return std::numeric_limits<float>::infinity();
    }
    return maxSeg / minSeg;
}

bool hasHairpinFold(const std::vector<cv::Point2f>& pts)
{
    for (size_t i = 1; i + 1 < pts.size(); ++i) {
        const cv::Point2f v1 = pts[i] - pts[i - 1];
        const cv::Point2f v2 = pts[i + 1] - pts[i];
        const float l1 = std::hypot(v1.x, v1.y);
        const float l2 = std::hypot(v2.x, v2.y);
        if (l1 < 1e-4f || l2 < 1e-4f) return true;
        const float cosA = (v1.x * v2.x + v1.y * v2.y) / (l1 * l2);
        if (cosA < -0.25f) return true; // >104 deg sharp reversal in a single step
    }
    return false;
}

WormsJson::Document loadStrippedDocument(const QString& wormsJsonPath)
{
    WormsJson::Document doc;
    QString err;
    require(WormsJson::read(wormsJsonPath, doc, &err),
            "Failed to read " + wormsJsonPath.toStdString() + ": " + err.toStdString());
    doc.tipBaselines.clear();
    for (auto frameIt = doc.blobsByFrame.begin(); frameIt != doc.blobsByFrame.end(); ++frameIt) {
        for (auto wormIt = frameIt->begin(); wormIt != frameIt->end(); ++wormIt) {
            wormIt->centerline = Tracking::BlobCenterline{};
        }
    }
    for (auto& [wid, track] : doc.tracks) {
        (void)wid;
        for (auto& tp : track) {
            tp.bodyLength = 0.0;
            tp.hasTips = false;
            tp.headTip = cv::Point2f(0.f, 0.f);
            tp.tailTip = cv::Point2f(0.f, 0.f);
        }
    }
    return doc;
}

RunOutput runCenterlinePipeline(const WormsJson::Document& strippedDoc,
                                double fps,
                                const Centerline::CenterlineSnakeParams& snakeParams = {},
                                bool skipMerged = true,
                                bool smoothMidpoint = true)
{
    TrackingDataStorage storage;
    WormsJson::Document copy = strippedDoc;
    storage.applyWormsDocument(std::move(copy));

    RunOutput out;
    CenterlineWorker worker(&storage);
    worker.setSnakeParams(snakeParams);
    worker.setSkipMergedFrames(skipMerged);
    worker.setSmoothCenterline(smoothMidpoint);
    worker.setFps(fps);

    bool finished = false;
    QString failedReason;
    QObject::connect(&worker, &CenterlineWorker::headTailMotionSwapEvent,
                     [&](int wormId, QList<int> frames) { out.motionSwaps[wormId] = frames; });
    QObject::connect(&worker, &CenterlineWorker::headTailGeometrySwapEvent,
                     [&](int wormId, QList<int> frames) { out.geoSwaps[wormId] = frames; });
    QObject::connect(&worker, &CenterlineWorker::headTailSwapEvent,
                     [&](int wormId, QList<int> frames) { out.netSwaps[wormId] = frames; });
    QObject::connect(&worker, &CenterlineWorker::centerlineReviewEvent,
                     [&](int wormId, QList<int> frames) { out.reviewEvents[wormId] = frames; });
    QObject::connect(&worker, &CenterlineWorker::finished, [&]() { finished = true; });
    QObject::connect(&worker, &CenterlineWorker::failed,
                     [&](const QString& reason) { failedReason = reason; });

    worker.doWork();
    require(failedReason.isEmpty(), "CenterlineWorker failed: " + failedReason.toStdString());
    require(finished, "CenterlineWorker did not emit finished()");

    storage.refreshDerivedTrackData();
    out.blobsByFrame = storage.detectedBlobsSnapshot();

    // Verify deterministic ascending sort on all emitted frame lists.
    for (const auto* mapPtr : {&out.motionSwaps, &out.geoSwaps, &out.netSwaps, &out.reviewEvents}) {
        for (auto it = mapPtr->constBegin(); it != mapPtr->constEnd(); ++it) {
            require(std::is_sorted(it.value().begin(), it.value().end()),
                    "CenterlineWorker emitted unsorted frame list for worm " +
                        std::to_string(it.key()));
        }
    }

    const int expectedPts = std::max(4, snakeParams.nPoints);
    const auto& tracks = storage.getAllTracks();
    for (const auto& [wormId, track] : tracks) {
        WormScore ws;
        ws.wormId = wormId;
        ws.totalFrames = static_cast<int>(track.size());

        std::vector<float> cleanLengths;
        std::vector<float> selfCrossedLengths;

        for (const Tracking::TrackPoint& tp : track) {
            const auto fit = out.blobsByFrame.constFind(tp.frameNumber);
            const Tracking::DetectedBlob* blob = nullptr;
            if (fit != out.blobsByFrame.constEnd()) {
                const auto wit = fit->constFind(wormId);
                if (wit != fit->constEnd()) {
                    blob = &wit.value();
                }
            }

            if (tp.quality == Tracking::TrackPointQuality::Lost) {
                if (blob && !blob->centerline.points.empty()) {
                    ++ws.lostWithCenterline;
                }
                continue;
            }
            if (tp.quality == Tracking::TrackPointQuality::Merged) {
                if (blob && !blob->centerline.points.empty()) {
                    ++ws.mergedWithCenterline;
                }
                continue;
            }
            if (!blob || !blob->isValid) {
                continue;
            }

            const auto& cl = blob->centerline;
            if (cl.topology == Tracking::TopologyState::Clean) {
                ++ws.cleanFrames;
                if (static_cast<int>(cl.points.size()) != expectedPts) {
                    ++ws.badPointCount;
                } else {
                    cleanLengths.push_back(polylineArcLength(cl.points));
                    const float sr = spacingRatio(cl.points);
                    if (sr > ws.maxSpacingRatio) {
                        ws.maxSpacingRatio = sr;
                    }
                    if (sr > 1.5f) {
                        ++ws.spacingSpikes;
                    }
                    if (hasHairpinFold(cl.points)) {
                        ++ws.cleanFolds;
                    }
                }
            } else if (cl.topology == Tracking::TopologyState::SelfCrossed) {
                ++ws.selfCrossedFrames;
                if (cl.points.size() >= 2) {
                    ++ws.selfCrossedResolved;
                    if (static_cast<int>(cl.points.size()) != expectedPts) {
                        ++ws.badPointCount;
                    } else {
                        selfCrossedLengths.push_back(polylineArcLength(cl.points));
                    }
                } else {
                    ++ws.selfCrossedUnresolved;
                }
            }

            if (cl.needsReview) {
                ++ws.review.total;
                const QString& r = cl.reviewReason;
                if (r.contains(QStringLiteral("contact bridge margin"))) {
                    ++ws.review.lowMargin;
                } else if (r.contains(QStringLiteral("bridge frame cost"))) {
                    ++ws.review.highCost;
                } else if (r.contains(QStringLiteral("bridge skipped"))) {
                    ++ws.review.skipped;
                } else if (r.contains(QStringLiteral("no route")) ||
                           r.contains(QStringLiteral("no viable"))) {
                    ++ws.review.unresolved;
                } else if (r.contains(QStringLiteral("head/tail naming undetermined"))) {
                    ++ws.review.unnamedChain;
                } else {
                    ++ws.review.other;
                }
            }
        }

        auto median = [](std::vector<float>& vals) -> float {
            if (vals.empty()) return 0.f;
            std::nth_element(vals.begin(), vals.begin() + vals.size() / 2, vals.end());
            return vals[vals.size() / 2];
        };
        ws.medianCleanLength = median(cleanLengths);
        ws.medianSelfCrossedLength = median(selfCrossedLengths);

        const WormFacing::Series facing = WormFacing::computeSeries(track, wormId);
        ws.forwardFrames = facing.forwardCount;
        ws.reverseFrames = facing.reverseCount;
        ws.reverseFraction = facing.reverseFraction();

        out.scores.push_back(ws);
    }

    return out;
}

void verifyExactRepeatability(const RunOutput& a, const RunOutput& b, const std::string& label)
{
    require(a.netSwaps == b.netSwaps, label + ": net headTailSwapEvent differs across runs");
    require(a.reviewEvents == b.reviewEvents, label + ": centerlineReviewEvent differs across runs");
    require(a.blobsByFrame.size() == b.blobsByFrame.size(), label + ": frame count differs across runs");

    for (auto fit = a.blobsByFrame.constBegin(); fit != a.blobsByFrame.constEnd(); ++fit) {
        const int frame = fit.key();
        require(b.blobsByFrame.contains(frame), label + ": missing frame in second run");
        const auto& mapA = fit.value();
        const auto& mapB = b.blobsByFrame[frame];
        require(mapA.size() == mapB.size(), label + ": worm blob count differs on frame " + std::to_string(frame));
        for (auto wit = mapA.constBegin(); wit != mapA.constEnd(); ++wit) {
            const int wid = wit.key();
            require(mapB.contains(wid), label + ": missing worm in second run");
            const auto& clA = wit.value().centerline;
            const auto& clB = mapB[wid].centerline;
            require(clA.topology == clB.topology, label + ": topology differs");
            require(clA.headTipIdx == clB.headTipIdx && clA.tailTipIdx == clB.tailTipIdx,
                    label + ": tip role indices differ");
            require(clA.needsReview == clB.needsReview && clA.reviewReason == clB.reviewReason,
                    label + ": review flag/reason differs");
            require(clA.points.size() == clB.points.size(), label + ": centerline size differs");
            for (size_t k = 0; k < clA.points.size(); ++k) {
                require(cv::norm(clA.points[k] - clB.points[k]) < 1e-4,
                        label + ": centerline vertex differs across runs on frame " +
                            std::to_string(frame));
            }
        }
    }
}

} // namespace

int main(int argc, char** argv)
{
    QCoreApplication app(argc, argv);
    if (!qEnvironmentVariableIsSet("QT_LOGGING_RULES")) {
        QLoggingCategory::setFilterRules(QStringLiteral("yawt.*=false"));
    }

    try {
        const QString repoRoot = findRepoRoot();
        const QDir dataDir(QDir(repoRoot).filePath("tests/test_data"));

        const std::vector<DatasetSpec> datasets = {
            {"S4_N2_TEST",
             "S4_N2_TEST.avi",
             "yawt/S4_N2_TEST/PROC_2026-12-11-110751/worms.json",
             3.75},
            {"S4_N2_TEST2",
             "S4_N2_TEST2.avi",
             "yawt/S4_N2_TEST2/PROC_2026-12-11-111452/worms.json",
             3.75},
            {"S4_N2_TEST3",
             "S4_N2_TEST3.avi",
             "yawt/S4_N2_TEST3/PROC_2026-12-11-115101/worms.json",
             3.75},
        };

        int grandClean = 0;
        int grandSelfCrossed = 0;
        int grandResolved = 0;
        int grandUnresolved = 0;
        int grandSpikes = 0;
        int grandFolds = 0;
        int grandForward = 0;
        int grandReverse = 0;
        ReviewBreakdown grandReview;

        std::cout << std::fixed << std::setprecision(1);

        for (size_t d = 0; d < datasets.size(); ++d) {
            const DatasetSpec& ds = datasets[d];
            const QString videoPath = dataDir.filePath(ds.videoRelPath);
            const QString wormsPath = dataDir.filePath(ds.wormsJsonRelPath);
            const double fps = readVideoFps(videoPath, ds.fallbackFps);
            const WormsJson::Document stripped = loadStrippedDocument(wormsPath);

            const RunOutput run1 = runCenterlinePipeline(stripped, fps);

            // Repeatability check on the first dataset (and fast enough to verify exact determinism).
            if (d == 0) {
                const RunOutput run2 = runCenterlinePipeline(stripped, fps);
                verifyExactRepeatability(run1, run2, ds.name);
            }

            std::cout << "=== " << ds.name << " (" << fps << " fps) ===\n";
            for (const WormScore& ws : run1.scores) {
                grandClean += ws.cleanFrames;
                grandSelfCrossed += ws.selfCrossedFrames;
                grandResolved += ws.selfCrossedResolved;
                grandUnresolved += ws.selfCrossedUnresolved;
                grandSpikes += ws.spacingSpikes;
                grandFolds += ws.cleanFolds;
                grandForward += ws.forwardFrames;
                grandReverse += ws.reverseFrames;
                grandReview.total += ws.review.total;
                grandReview.lowMargin += ws.review.lowMargin;
                grandReview.highCost += ws.review.highCost;
                grandReview.skipped += ws.review.skipped;
                grandReview.unresolved += ws.review.unresolved;
                grandReview.unnamedChain += ws.review.unnamedChain;
                grandReview.other += ws.review.other;

                std::cout << "  worm " << ws.wormId
                          << ": clean=" << ws.cleanFrames
                          << " sc=" << ws.selfCrossedFrames
                          << " (res=" << ws.selfCrossedResolved
                          << ", unres=" << ws.selfCrossedUnresolved << ")"
                          << " len=" << ws.medianCleanLength
                          << "/" << ws.medianSelfCrossedLength
                          << " spikes=" << ws.spacingSpikes
                          << " folds=" << ws.cleanFolds
                          << " rev=" << (ws.reverseFraction * 100.0) << "%"
                          << " review=" << ws.review.total
                          << " [margin=" << ws.review.lowMargin
                          << " cost=" << ws.review.highCost
                          << " skip=" << ws.review.skipped
                          << " unres=" << ws.review.unresolved
                          << " unnamed=" << ws.review.unnamedChain << "]\n";

                // Hard invariants every dataset must always satisfy:
                require(ws.mergedWithCenterline == 0,
                        std::string(ds.name) + " worm " + std::to_string(ws.wormId) +
                            ": merged frames produced centerlines despite skipMergedFrames=true");
                require(ws.lostWithCenterline == 0,
                        std::string(ds.name) + " worm " + std::to_string(ws.wormId) +
                            ": lost frames produced centerlines");
                require(ws.badPointCount == 0,
                        std::string(ds.name) + " worm " + std::to_string(ws.wormId) +
                            ": centerline point count did not match nPoints");
                if (ws.medianCleanLength > 0.f && ws.medianSelfCrossedLength > 0.f) {
                    const float ratio = ws.medianSelfCrossedLength / ws.medianCleanLength;
                    require(ratio >= 0.75f && ratio <= 1.15f,
                            std::string(ds.name) + " worm " + std::to_string(ws.wormId) +
                                ": self-crossed median length drifted outside body-length window");
                }
            }
        }

        const double grandRevPct = (grandForward + grandReverse) > 0
            ? (100.0 * static_cast<double>(grandReverse) / static_cast<double>(grandForward + grandReverse))
            : 0.0;
        std::cout << "=== TOTAL (" << datasets.size() << " videos) ===\n"
                  << "  clean=" << grandClean
                  << " selfCrossed=" << grandSelfCrossed
                  << " resolved=" << grandResolved
                  << " unresolved=" << grandUnresolved
                  << " spikes=" << grandSpikes
                  << " folds=" << grandFolds
                  << " rev=" << grandRevPct << "%"
                  << " review=" << grandReview.total
                  << " [margin=" << grandReview.lowMargin
                  << " cost=" << grandReview.highCost
                  << " skip=" << grandReview.skipped
                  << " unres=" << grandReview.unresolved
                  << " unnamed=" << grandReview.unnamedChain
                  << " other=" << grandReview.other << "]\n";

        // ── Hard Omega-Turn Test Videos (cropped from S4_N2-0_0001_cropped) ──
        // Hand-verified ground-truth head positions before and after each omega
        // turn (in cropped video coordinates). Printed before final ceiling
        // assertions so diagnostics always show both suites.
        struct AnchorCheck {
            const char* label;
            int relFrame;
            cv::Point2f trueHead;
        };
        struct OmegaDatasetSpec {
            DatasetSpec dataset;
            int wormId;
            std::vector<AnchorCheck> anchors;
        };
        const std::vector<OmegaDatasetSpec> omegaDatasets = {
            {{"OMEGA_TEST_W2",
              "OMEGA_TEST_W2.avi",
              "yawt/OMEGA_TEST_W2/PROC_2026-12-14-124938/worms.json",
              3.75},
             2,
             {{"pre-omega (src 1122)",  58, {56.4f, 65.6f}},
              {"post-omega (src 1139)", 75, {64.0f, 48.2f}},
              {"exit-crawl (src 1194)", 130, {34.0f, 37.6f}}}},
            {{"OMEGA_TEST_W3",
              "OMEGA_TEST_W3.avi",
              "yawt/OMEGA_TEST_W3/PROC_2026-12-14-124938/worms.json",
              3.75},
             3,
             {{"pre-turn1 (src 1135)",   0, {32.7f, 143.3f}},
              {"post-turn1 (src 1197)", 62, {101.0f, 130.2f}},
              {"post-turn2 (src 1245)", 110, {88.7f, 145.7f}},
              {"post-turn3 (src 1295)", 160, {126.8f, 112.2f}}}},
            {{"OMEGA_TEST_W4",
              "OMEGA_TEST_W4.avi",
              "yawt/OMEGA_TEST_W4/PROC_2026-12-14-124938/worms.json",
              3.75},
             4,
             {{"pre-omega (src 1303)",   0, {51.3f, 61.3f}},
              {"post-omega (src 1382)", 79, {82.1f, 61.9f}},
              {"exit-crawl (src 1428)", 125, {88.7f, 113.3f}}}},
        };

        int omegaAnchorsTotal = 0;
        int omegaAnchorsHeadMatch = 0;
        int omegaAnchorsConsistent = 0;
        std::cout << "\n=== OMEGA-TURN BENCHMARK CASES ===\n";
        for (const OmegaDatasetSpec& ods : omegaDatasets) {
            const QString videoPath = dataDir.filePath(ods.dataset.videoRelPath);
            const QString wormsPath = dataDir.filePath(ods.dataset.wormsJsonRelPath);
            const double fps = readVideoFps(videoPath, ods.dataset.fallbackFps);
            const WormsJson::Document stripped = loadStrippedDocument(wormsPath);

            const RunOutput run1 = runCenterlinePipeline(stripped, fps);
            const RunOutput run2 = runCenterlinePipeline(stripped, fps);
            verifyExactRepeatability(run1, run2, ods.dataset.name);

            require(run1.scores.size() == 1, std::string(ods.dataset.name) + ": expected 1 worm");
            const WormScore& ws = run1.scores.front();
            require(ws.mergedWithCenterline == 0 && ws.lostWithCenterline == 0 &&
                    ws.badPointCount == 0 && ws.spacingSpikes == 0 && ws.cleanFolds == 0,
                    std::string(ods.dataset.name) + ": geometry hygiene failed");
            require(ws.selfCrossedUnresolved == 0,
                    std::string(ods.dataset.name) + ": unexpected unresolved omega frame");

            std::cout << "  " << ods.dataset.name
                      << ": clean=" << ws.cleanFrames
                      << " sc=" << ws.selfCrossedFrames
                      << " rev=" << (ws.reverseFraction * 100.0) << "%"
                      << " review=" << ws.review.total
                      << " [margin=" << ws.review.lowMargin
                      << " cost=" << ws.review.highCost
                      << " skip=" << ws.review.skipped << "]\n";

            bool firstMatches = false;
            bool haveFirst = false;
            int datasetHeadMatch = 0;
            for (const AnchorCheck& ac : ods.anchors) {
                ++omegaAnchorsTotal;
                require(run1.blobsByFrame.contains(ac.relFrame) &&
                            run1.blobsByFrame[ac.relFrame].contains(ods.wormId),
                        std::string(ods.dataset.name) + ": missing anchor frame " + std::to_string(ac.relFrame));
                const std::vector<cv::Point2f> pts =
                    run1.blobsByFrame.value(ac.relFrame).value(ods.wormId).centerline.points;
                require(pts.size() >= 2,
                        std::string(ods.dataset.name) + ": empty centerline on anchor frame " + std::to_string(ac.relFrame));
                const float dHead = static_cast<float>(cv::norm(pts.front() - ac.trueHead));
                const float dTail = static_cast<float>(cv::norm(pts.back() - ac.trueHead));
                const bool headMatches = dHead < dTail;
                if (!haveFirst) {
                    firstMatches = headMatches;
                    haveFirst = true;
                }
                const bool consistentWithEntry = (headMatches == firstMatches);
                if (headMatches) {
                    ++omegaAnchorsHeadMatch;
                    ++datasetHeadMatch;
                }
                if (consistentWithEntry) ++omegaAnchorsConsistent;
                std::cout << "    anchor " << ac.label << " rel=" << ac.relFrame
                          << ": H=(" << pts.front().x << "," << pts.front().y << ")"
                          << " T=(" << pts.back().x << "," << pts.back().y << ")"
                          << " -> " << (headMatches ? "HEAD_OK" : "SWAPPED")
                          << (consistentWithEntry ? " (consistent)" : " (FLIPPED_ACROSS_TURN)") << "\n";
            }

            if (std::string(ods.dataset.name) == "OMEGA_TEST_W2") {
                require(datasetHeadMatch == static_cast<int>(ods.anchors.size()),
                        "OMEGA_TEST_W2: head/tail swapped across omega turn");
                require(ws.reverseFraction <= 0.25,
                        "OMEGA_TEST_W2: reverse fraction regressed above 25%");
            } else if (std::string(ods.dataset.name) == "OMEGA_TEST_W4") {
                require(datasetHeadMatch == static_cast<int>(ods.anchors.size()),
                        "OMEGA_TEST_W4: head/tail swapped across omega turn");
                require(ws.review.total == 0,
                        "OMEGA_TEST_W4: expected zero review flags on clean omega turn");
            }
        }
        std::cout << "  OMEGA ANCHOR SCORE: head_exact=" << omegaAnchorsHeadMatch << "/" << omegaAnchorsTotal
                  << "  turn_consistent=" << omegaAnchorsConsistent << "/" << omegaAnchorsTotal << "\n";
        require(omegaAnchorsHeadMatch >= 8, "omega-turn head_exact anchor score regressed below 8/10");
        require(omegaAnchorsConsistent >= 8, "omega-turn turn_consistent anchor score regressed below 8/10");

        // Regression ceilings (updated for bidirectional self-loops, overlap
        // sliding, and 3D right-hand chirality).
        require(grandClean >= 6000, "unexpectedly low clean centerline count across test videos");
        require(grandUnresolved <= 45, "unresolved self-crossed frame count regressed above ceiling");
        require(grandSpikes == 0, "clean centerline spacing spikes regressed above 0");
        require(grandFolds <= 2, "clean centerline hairpin folds regressed above ceiling");
        require(grandRevPct <= 30.0, "aggregate facing reverse fraction regressed above 30%");
        require(grandReview.unnamedChain == 0, "unexpected unnamed continuity chain across test videos");
        require(grandReview.total <= 620, "flagged-for-review frame count regressed above ceiling");

        std::cout << "Centerline pipeline real-video regression passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
