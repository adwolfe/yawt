#include "core/centerlinegeometry.h"
#include "core/centerlinetypes.h"
#include "core/centerlineworker.h"
#include "data/trackingcommon.h"
#include "data/trackingdatastorage.h"
#include "data/wormsjsoncodec.h"

#include <QCoreApplication>
#include <QDir>
#include <QFileInfo>
#include <QLoggingCategory>
#include <QMap>
#include <QString>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <numeric>
#include <set>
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

struct FeaturedCase {
    const char* dataset;
    const char* label;
    std::vector<int> wormIds;
    int approxStart;
    int approxEnd;
    bool degenerateGuard = false;
};

struct RunResult {
    QMap<int, QMap<int, Tracking::DetectedBlob>> blobsByFrame;
    std::map<int, std::map<int, Tracking::TrackPoint>> trackPoints;
    QMap<int, QList<Tracking::MergeGroup>> mergeGroupsByFrame;
};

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

RunResult runPipeline(const WormsJson::Document& strippedDoc,
                      double fps,
                      bool estimateMerged,
                      const Centerline::CenterlineSnakeParams& snakeParams = {})
{
    TrackingDataStorage storage;
    WormsJson::Document copy = strippedDoc;
    storage.applyWormsDocument(std::move(copy));

    CenterlineWorker worker(&storage);
    worker.setSnakeParams(snakeParams);
    worker.setSkipMergedFrames(true);
    worker.setEstimateMergedCenterlines(estimateMerged);
    worker.setSmoothCenterline(true);
    worker.setFps(fps);

    bool finished = false;
    QString failedReason;
    QObject::connect(&worker, &CenterlineWorker::finished, [&]() { finished = true; });
    QObject::connect(&worker, &CenterlineWorker::failed,
                     [&](const QString& reason) { failedReason = reason; });

    worker.doWork();
    require(failedReason.isEmpty(), "CenterlineWorker failed: " + failedReason.toStdString());
    require(finished, "CenterlineWorker did not emit finished()");

    storage.refreshDerivedTrackData();

    RunResult res;
    res.blobsByFrame = storage.detectedBlobsSnapshot();
    const auto& tracks = storage.getAllTracks();
    for (const auto& [wid, track] : tracks) {
        for (const Tracking::TrackPoint& tp : track) {
            res.trackPoints[wid][tp.frameNumber] = tp;
        }
    }
    res.mergeGroupsByFrame = strippedDoc.mergeGroupsByFrame;
    return res;
}

bool sameBlobContour(const Tracking::DetectedBlob& a, const Tracking::DetectedBlob& b)
{
    if (!a.isValid || !b.isValid) {
        return false;
    }
    if (a.contourPoints.size() != b.contourPoints.size() || a.contourPoints.empty()) {
        return false;
    }
    if (std::abs(a.area - b.area) > 1e-2) {
        return false;
    }
    const size_t n = a.contourPoints.size();
    return a.contourPoints.front() == b.contourPoints.front() &&
           a.contourPoints[n / 2] == b.contourPoints[n / 2] &&
           a.contourPoints.back() == b.contourPoints.back();
}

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
    if (pts.size() < 3) {
        return false;
    }
    for (size_t i = 1; i + 1 < pts.size(); ++i) {
        const cv::Point2f v1 = pts[i] - pts[i - 1];
        const cv::Point2f v2 = pts[i + 1] - pts[i];
        const float n1 = static_cast<float>(cv::norm(v1));
        const float n2 = static_cast<float>(cv::norm(v2));
        if (n1 < 1e-4f || n2 < 1e-4f) {
            continue;
        }
        const float cosA = (v1.x * v2.x + v1.y * v2.y) / (n1 * n2);
        if (cosA < -0.5f) {
            return true;
        }
    }
    return false;
}

float medianOf(std::vector<float> v)
{
    if (v.empty()) {
        return 0.f;
    }
    const size_t mid = v.size() / 2;
    std::nth_element(v.begin(), v.begin() + mid, v.end());
    return v[mid];
}

struct BlobMask {
    cv::Mat mask;
    cv::Point origin;
};

BlobMask rasterizeBlob(const Tracking::DetectedBlob& blob, int pad = 4)
{
    BlobMask out;
    if (blob.contourPoints.size() < 3) {
        return out;
    }
    int minX = blob.contourPoints[0].x;
    int maxX = minX;
    int minY = blob.contourPoints[0].y;
    int maxY = minY;
    for (const cv::Point& p : blob.contourPoints) {
        minX = std::min(minX, p.x);
        maxX = std::max(maxX, p.x);
        minY = std::min(minY, p.y);
        maxY = std::max(maxY, p.y);
    }
    out.origin = cv::Point(minX - pad, minY - pad);
    const int w = maxX - minX + 1 + 2 * pad;
    const int h = maxY - minY + 1 + 2 * pad;
    out.mask = cv::Mat::zeros(h, w, CV_8UC1);
    std::vector<cv::Point> shifted;
    shifted.reserve(blob.contourPoints.size());
    for (const cv::Point& p : blob.contourPoints) {
        shifted.push_back(p - out.origin);
    }
    cv::fillPoly(out.mask, std::vector<std::vector<cv::Point>>{shifted}, cv::Scalar(255));
    for (const auto& hole : blob.holeContourPoints) {
        if (hole.size() < 3) {
            continue;
        }
        std::vector<cv::Point> hShifted;
        hShifted.reserve(hole.size());
        for (const cv::Point& p : hole) {
            hShifted.push_back(p - out.origin);
        }
        cv::fillPoly(out.mask, std::vector<std::vector<cv::Point>>{hShifted}, cv::Scalar(0));
    }
    return out;
}

// Fraction of polyline points inside (or within 1.5 px of) the blob mask.
float inMaskFraction(const std::vector<cv::Point2f>& pts, const BlobMask& bm)
{
    if (pts.empty() || bm.mask.empty()) {
        return 0.f;
    }
    cv::Mat dilated;
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
    cv::dilate(bm.mask, dilated, kernel);
    int inside = 0;
    for (const cv::Point2f& p : pts) {
        const int x = static_cast<int>(std::lround(p.x)) - bm.origin.x;
        const int y = static_cast<int>(std::lround(p.y)) - bm.origin.y;
        if (x >= 0 && y >= 0 && x < dilated.cols && y < dilated.rows &&
            dilated.at<uchar>(y, x) > 0) {
            ++inside;
        }
    }
    return static_cast<float>(inside) / static_cast<float>(pts.size());
}

// Fraction of the merged blob mask covered by the union of estimated worm tubes.
float unionMaskCoverage(const BlobMask& bm,
                        const std::vector<std::vector<cv::Point2f>>& curves,
                        const std::vector<float>& halfWidths)
{
    if (bm.mask.empty() || curves.empty()) {
        return 0.f;
    }
    const int maskPx = cv::countNonZero(bm.mask);
    if (maskPx <= 0) {
        return 0.f;
    }
    cv::Mat covered = cv::Mat::zeros(bm.mask.size(), CV_8UC1);
    for (size_t c = 0; c < curves.size(); ++c) {
        const auto& pts = curves[c];
        if (pts.size() < 2) {
            continue;
        }
        const float r = (c < halfWidths.size() && halfWidths[c] > 0.5f) ? halfWidths[c] : 2.2f;
        const int thickness = std::max(2, static_cast<int>(std::lround(2.3f * r)));
        std::vector<cv::Point> poly;
        poly.reserve(pts.size());
        for (const cv::Point2f& p : pts) {
            poly.emplace_back(static_cast<int>(std::lround(p.x)) - bm.origin.x,
                              static_cast<int>(std::lround(p.y)) - bm.origin.y);
        }
        cv::polylines(covered, poly, false, cv::Scalar(255), thickness, cv::LINE_8);
    }
    cv::Mat inter;
    cv::bitwise_and(bm.mask, covered, inter);
    return static_cast<float>(cv::countNonZero(inter)) / static_cast<float>(maskPx);
}

struct WormBaseline {
    float length = 0.f;
    float area = 0.f;
    float halfWidth = 2.2f;
};

std::map<int, WormBaseline> computeWormBaselines(const RunResult& res)
{
    std::map<int, WormBaseline> out;
    for (const auto& [wid, frameMap] : res.trackPoints) {
        std::vector<float> lengths;
        std::vector<float> areas;
        std::vector<float> halfWidths;
        for (const auto& [f, tp] : frameMap) {
            if (tp.quality != Tracking::TrackPointQuality::Single) {
                continue;
            }
            const auto fit = res.blobsByFrame.constFind(f);
            if (fit == res.blobsByFrame.constEnd()) {
                continue;
            }
            const auto wit = fit->constFind(wid);
            if (wit == fit->constEnd() || !wit->isValid) {
                continue;
            }
            const auto& blob = wit.value();
            if (blob.area > 0.0) {
                areas.push_back(static_cast<float>(blob.area));
            }
            if (blob.centerline.topology == Tracking::TopologyState::Clean &&
                blob.centerline.points.size() >= 4) {
                const float len = polylineArcLength(blob.centerline.points);
                if (len > 5.f) {
                    lengths.push_back(len);
                    // Area ≈ 2 * r * L for a smooth ribbon -> r ≈ area / (2 * L).
                    if (blob.area > 0.0) {
                        halfWidths.push_back(static_cast<float>(blob.area) / (2.f * len));
                    }
                }
            }
        }
        WormBaseline wb;
        wb.length = medianOf(lengths);
        wb.area = medianOf(areas);
        wb.halfWidth = halfWidths.empty() ? 2.2f : std::clamp(medianOf(halfWidths), 1.2f, 8.0f);
        out[wid] = wb;
    }
    return out;
}

struct MergeSpan {
    std::vector<int> wormIds;
    std::vector<int> frames;
    int fStart() const { return frames.front(); }
    int fEnd() const { return frames.back(); }
};

// Extract true shared-blob merge spans: contiguous frames where the exact same
// set of >=2 worms have TrackPointQuality::Merged and share the same contour.
std::vector<MergeSpan> extractTrueMergeSpans(const RunResult& res)
{
    std::set<int> allFrames;
    for (const auto& [wid, frameMap] : res.trackPoints) {
        (void)wid;
        for (const auto& [f, tp] : frameMap) {
            if (tp.quality == Tracking::TrackPointQuality::Merged) {
                allFrames.insert(f);
            }
        }
    }

    std::map<std::vector<int>, MergeSpan> active;
    std::vector<MergeSpan> spans;

    for (int f : allFrames) {
        const auto fit = res.blobsByFrame.constFind(f);
        if (fit == res.blobsByFrame.constEnd()) {
            continue;
        }
        std::vector<int> mergedWorms;
        for (const auto& [wid, frameMap] : res.trackPoints) {
            auto it = frameMap.find(f);
            if (it == frameMap.end() || it->second.quality != Tracking::TrackPointQuality::Merged) {
                continue;
            }
            const auto wit = fit->constFind(wid);
            if (wit != fit->constEnd() && wit->isValid && wit->contourPoints.size() >= 3) {
                mergedWorms.push_back(wid);
            }
        }
        std::sort(mergedWorms.begin(), mergedWorms.end());

        // Partition mergedWorms on frame f into groups that actually share a blob contour.
        std::vector<bool> visited(mergedWorms.size(), false);
        std::set<std::vector<int>> curGroups;
        for (size_t i = 0; i < mergedWorms.size(); ++i) {
            if (visited[i]) {
                continue;
            }
            visited[i] = true;
            std::vector<int> grp = {mergedWorms[i]};
            const auto& bi = fit->value(mergedWorms[i]);
            for (size_t j = i + 1; j < mergedWorms.size(); ++j) {
                if (visited[j]) {
                    continue;
                }
                const auto& bj = fit->value(mergedWorms[j]);
                if (sameBlobContour(bi, bj)) {
                    visited[j] = true;
                    grp.push_back(mergedWorms[j]);
                }
            }
            if (grp.size() >= 2) {
                std::sort(grp.begin(), grp.end());
                curGroups.insert(grp);
            }
        }

        // Flush any active group not continuing on frame f.
        for (auto it = active.begin(); it != active.end();) {
            if (!curGroups.count(it->first) || it->second.frames.back() != f - 1) {
                spans.push_back(std::move(it->second));
                it = active.erase(it);
            } else {
                ++it;
            }
        }
        for (const auto& grp : curGroups) {
            auto it = active.find(grp);
            if (it != active.end() && it->second.frames.back() == f - 1) {
                it->second.frames.push_back(f);
            } else {
                MergeSpan ms;
                ms.wormIds = grp;
                ms.frames.push_back(f);
                active[grp] = std::move(ms);
            }
        }
    }
    for (auto& [k, s] : active) {
        (void)k;
        spans.push_back(std::move(s));
    }
    std::sort(spans.begin(), spans.end(), [](const MergeSpan& a, const MergeSpan& b) {
        if (a.fStart() != b.fStart()) {
            return a.fStart() < b.fStart();
        }
        return a.wormIds < b.wormIds;
    });
    return spans;
}

struct SpanMetrics {
    bool hasEntryAnchor = false;
    bool hasExitAnchor = false;
    float areaRatio = 0.f;
    bool degenerateArea = false;

    int totalFrames = 0;
    int fullyResolvedFrames = 0;
    int resolvedWormFrames = 0;
    int badPointCount = 0;
    int lowInMaskFrames = 0;
    int spacingSpikes = 0;
    int hairpinFolds = 0;
    int badLengthFrames = 0;
    int qualityViolations = 0;

    float meanRelLenErr = 0.f;
    float meanInMaskFrac = 0.f;
    float meanMaskCoverage = 0.f;
    float entryMaxTipJumpNorm = -1.f;
    float exitMaxTipJumpNorm = -1.f;
    float maxInnerTipStepNorm = -1.f;
};

bool hasCleanCenterline(const RunResult& res, int wid, int frame, const std::vector<cv::Point2f>** ptsOut = nullptr)
{
    auto wt = res.trackPoints.find(wid);
    if (wt == res.trackPoints.end()) {
        return false;
    }
    auto ft = wt->second.find(frame);
    if (ft == wt->second.end()) {
        return false;
    }
    if (ft->second.quality == Tracking::TrackPointQuality::Merged ||
        ft->second.quality == Tracking::TrackPointQuality::Lost) {
        return false;
    }
    const auto fit = res.blobsByFrame.constFind(frame);
    if (fit == res.blobsByFrame.constEnd()) {
        return false;
    }
    const auto wit = fit->constFind(wid);
    if (wit == fit->constEnd() || !wit->isValid || wit->centerline.points.size() < 4) {
        return false;
    }
    if (ptsOut) {
        *ptsOut = &wit->centerline.points;
    }
    return true;
}

SpanMetrics scoreSpan(const RunResult& res,
                      const MergeSpan& span,
                      const std::map<int, WormBaseline>& baselines,
                      int expectedPts)
{
    SpanMetrics sm;
    sm.totalFrames = static_cast<int>(span.frames.size());

    sm.hasEntryAnchor = true;
    sm.hasExitAnchor = true;
    float sumBaseArea = 0.f;
    for (int wid : span.wormIds) {
        if (!hasCleanCenterline(res, wid, span.fStart() - 1)) {
            sm.hasEntryAnchor = false;
        }
        if (!hasCleanCenterline(res, wid, span.fEnd() + 1)) {
            sm.hasExitAnchor = false;
        }
        auto bit = baselines.find(wid);
        if (bit != baselines.end()) {
            sumBaseArea += bit->second.area;
        }
    }

    std::vector<float> areaRatios;
    double sumRelLenErr = 0.0;
    int lenSamples = 0;
    double sumInMask = 0.0;
    int inMaskSamples = 0;
    double sumMaskCov = 0.0;
    int maskCovSamples = 0;

    std::map<int, std::pair<cv::Point2f, cv::Point2f>> prevTips;
    float maxInnerNorm = 0.f;
    bool anyInnerStep = false;

    for (int f : span.frames) {
        const auto fit = res.blobsByFrame.constFind(f);
        if (fit == res.blobsByFrame.constEnd()) {
            continue;
        }
        const auto& repBlob = fit->value(span.wormIds[0]);
        if (sumBaseArea > 1.f) {
            areaRatios.push_back(static_cast<float>(repBlob.area) / sumBaseArea);
        }
        const BlobMask bm = rasterizeBlob(repBlob);

        int resolvedHere = 0;
        std::vector<std::vector<cv::Point2f>> curvesHere;
        std::vector<float> hwHere;

        for (int wid : span.wormIds) {
            const auto& blob = fit->value(wid);
            const auto& cl = blob.centerline;
            if (cl.points.empty()) {
                continue;
            }
            ++resolvedHere;
            ++sm.resolvedWormFrames;

            // Public contract: merged frames must retain Merged quality & topology.
            const auto tpIt = res.trackPoints.at(wid).find(f);
            if (tpIt == res.trackPoints.at(wid).end() ||
                tpIt->second.quality != Tracking::TrackPointQuality::Merged ||
                cl.topology != Tracking::TopologyState::Merged) {
                ++sm.qualityViolations;
            }

            if (static_cast<int>(cl.points.size()) != expectedPts) {
                ++sm.badPointCount;
            }
            const float sr = spacingRatio(cl.points);
            if (sr > 2.5f) {
                ++sm.spacingSpikes;
                std::cout << "    [SPIKE] w" << wid << " f=" << f << " sr=" << sr << "\n";
            }
            if (hasHairpinFold(cl.points)) {
                ++sm.hairpinFolds;
                std::cout << "    [FOLD ] w" << wid << " f=" << f << "\n";
            }
            const float imf = inMaskFraction(cl.points, bm);
            sumInMask += imf;
            ++inMaskSamples;
            if (imf < 0.90f) {
                ++sm.lowInMaskFrames;
            }

            const auto bit = baselines.find(wid);
            const float refL = (bit != baselines.end() && bit->second.length > 5.f)
                                   ? bit->second.length
                                   : 43.f;
            const float estL = polylineArcLength(cl.points);
            const float relErr = std::abs(estL - refL) / refL;
            sumRelLenErr += relErr;
            ++lenSamples;
            if (estL < 0.72f * refL || estL > 1.25f * refL) {
                ++sm.badLengthFrames;
            }

            const cv::Point2f curH = cl.points.front();
            const cv::Point2f curT = cl.points.back();
            auto pIt = prevTips.find(wid);
            if (pIt != prevTips.end()) {
                const float dH = static_cast<float>(cv::norm(curH - pIt->second.first)) / refL;
                const float dT = static_cast<float>(cv::norm(curT - pIt->second.second)) / refL;
                maxInnerNorm = std::max(maxInnerNorm, std::max(dH, dT));
                anyInnerStep = true;
            }
            prevTips[wid] = {curH, curT};

            curvesHere.push_back(cl.points);
            hwHere.push_back((bit != baselines.end()) ? bit->second.halfWidth : 2.2f);
        }

        if (resolvedHere == static_cast<int>(span.wormIds.size())) {
            ++sm.fullyResolvedFrames;
            sumMaskCov += unionMaskCoverage(bm, curvesHere, hwHere);
            ++maskCovSamples;
        }
    }

    sm.areaRatio = medianOf(areaRatios);
    sm.degenerateArea = (sm.areaRatio > 0.f && sm.areaRatio < 0.65f);
    if (lenSamples > 0) {
        sm.meanRelLenErr = static_cast<float>(sumRelLenErr / lenSamples);
    }
    if (inMaskSamples > 0) {
        sm.meanInMaskFrac = static_cast<float>(sumInMask / inMaskSamples);
    }
    if (maskCovSamples > 0) {
        sm.meanMaskCoverage = static_cast<float>(sumMaskCov / maskCovSamples);
    }
    if (anyInnerStep) {
        sm.maxInnerTipStepNorm = maxInnerNorm;
    }

    // Entry & exit boundary jumps when resolved on boundary frames.
    if (sm.hasEntryAnchor) {
        float maxJ = 0.f;
        bool ok = true;
        for (int wid : span.wormIds) {
            const std::vector<cv::Point2f>* anc = nullptr;
            hasCleanCenterline(res, wid, span.fStart() - 1, &anc);
            const auto& cl0 = res.blobsByFrame.value(span.fStart()).value(wid).centerline.points;
            if (!anc || cl0.size() < 2) {
                ok = false;
                break;
            }
            const float refL = std::max(10.f, baselines.at(wid).length);
            const float dH = static_cast<float>(cv::norm(cl0.front() - anc->front())) / refL;
            const float dT = static_cast<float>(cv::norm(cl0.back() - anc->back())) / refL;
            maxJ = std::max(maxJ, std::max(dH, dT));
        }
        if (ok) {
            sm.entryMaxTipJumpNorm = maxJ;
        }
    }
    if (sm.hasExitAnchor) {
        float maxJ = 0.f;
        bool ok = true;
        for (int wid : span.wormIds) {
            const std::vector<cv::Point2f>* anc = nullptr;
            hasCleanCenterline(res, wid, span.fEnd() + 1, &anc);
            const auto& cl1 = res.blobsByFrame.value(span.fEnd()).value(wid).centerline.points;
            if (!anc || cl1.size() < 2) {
                ok = false;
                break;
            }
            const float refL = std::max(10.f, baselines.at(wid).length);
            const float dH = static_cast<float>(cv::norm(cl1.front() - anc->front())) / refL;
            const float dT = static_cast<float>(cv::norm(cl1.back() - anc->back())) / refL;
            maxJ = std::max(maxJ, std::max(dH, dT));
        }
        if (ok) {
            sm.exitMaxTipJumpNorm = maxJ;
        }
    }

    return sm;
}

std::string formatWormIds(const std::vector<int>& wids)
{
    std::string s = "[";
    for (size_t i = 0; i < wids.size(); ++i) {
        if (i > 0) {
            s += ",";
        }
        s += std::to_string(wids[i]);
    }
    s += "]";
    return s;
}

void dumpContactSheet(const RunResult& res,
                      const MergeSpan& span,
                      const std::string& title,
                      const QString& outPath)
{
    std::vector<int> frames;
    frames.push_back(span.fStart() - 1);
    const int n = static_cast<int>(span.frames.size());
    if (n <= 8) {
        for (int f : span.frames) {
            frames.push_back(f);
        }
    } else {
        for (int i = 0; i < 8; ++i) {
            const int idx = static_cast<int>(std::lround(i * (n - 1) / 7.0));
            frames.push_back(span.frames[idx]);
        }
    }
    frames.push_back(span.fEnd() + 1);

    int minX = std::numeric_limits<int>::max();
    int minY = std::numeric_limits<int>::max();
    int maxX = std::numeric_limits<int>::min();
    int maxY = std::numeric_limits<int>::min();
    for (int f : frames) {
        const auto fit = res.blobsByFrame.constFind(f);
        if (fit == res.blobsByFrame.constEnd()) {
            continue;
        }
        for (int wid : span.wormIds) {
            const auto wit = fit->constFind(wid);
            if (wit == fit->constEnd() || !wit->isValid) {
                continue;
            }
            for (const cv::Point& p : wit->contourPoints) {
                minX = std::min(minX, p.x);
                maxX = std::max(maxX, p.x);
                minY = std::min(minY, p.y);
                maxY = std::max(maxY, p.y);
            }
        }
    }
    if (minX > maxX) {
        return;
    }
    const int pad = 6;
    minX -= pad;
    minY -= pad;
    maxX += pad;
    maxY += pad;
    const int rw = std::max(20, maxX - minX + 1);
    const int rh = std::max(20, maxY - minY + 1);
    const int scale = std::clamp(160 / std::max(rw, rh), 2, 4);
    const int tw = rw * scale;
    const int th = rh * scale + 22;

    const std::vector<cv::Scalar> colors = {
        cv::Scalar(70, 220, 70),
        cv::Scalar(70, 155, 255),
        cv::Scalar(255, 110, 220)
    };
    const int cols = 5;
    const int rows = (static_cast<int>(frames.size()) + cols - 1) / cols;
    cv::Mat canvas(rows * th, cols * tw, CV_8UC3, cv::Scalar(24, 24, 24));

    for (size_t idx = 0; idx < frames.size(); ++idx) {
        const int f = frames[idx];
        const bool inMerge = (f >= span.fStart() && f <= span.fEnd());
        cv::Mat roi(rh, rw, CV_8UC3, cv::Scalar(28, 28, 28));
        const auto fit = res.blobsByFrame.constFind(f);
        if (fit != res.blobsByFrame.constEnd()) {
            bool drewMerged = false;
            for (size_t wi = 0; wi < span.wormIds.size(); ++wi) {
                const int wid = span.wormIds[wi];
                const auto wit = fit->constFind(wid);
                if (wit == fit->constEnd() || !wit->isValid || wit->contourPoints.size() < 3) {
                    continue;
                }
                std::vector<cv::Point> poly;
                poly.reserve(wit->contourPoints.size());
                for (const cv::Point& p : wit->contourPoints) {
                    poly.emplace_back(p.x - minX, p.y - minY);
                }
                if (inMerge) {
                    if (!drewMerged) {
                        cv::fillPoly(roi, std::vector<std::vector<cv::Point>>{poly}, cv::Scalar(90, 90, 105));
                        cv::polylines(roi, poly, true, cv::Scalar(195, 195, 215), 1);
                        for (const auto& hole : wit->holeContourPoints) {
                            if (hole.size() < 3) {
                                continue;
                            }
                            std::vector<cv::Point> hp;
                            for (const cv::Point& p : hole) {
                                hp.emplace_back(p.x - minX, p.y - minY);
                            }
                            cv::fillPoly(roi, std::vector<std::vector<cv::Point>>{hp}, cv::Scalar(28, 28, 28));
                        }
                        drewMerged = true;
                    }
                } else {
                    const cv::Scalar col = colors[wi % colors.size()];
                    cv::fillPoly(roi, std::vector<std::vector<cv::Point>>{poly}, col * 0.4);
                    cv::polylines(roi, poly, true, col, 1);
                }
            }
        }

        cv::Mat roiUp;
        cv::resize(roi, roiUp, cv::Size(rw * scale, rh * scale), 0, 0, cv::INTER_NEAREST);

        // Draw centerlines at upscaled resolution so A and B are sharp and distinguishable.
        if (fit != res.blobsByFrame.constEnd()) {
            for (size_t wi = 0; wi < span.wormIds.size(); ++wi) {
                const int wid = span.wormIds[wi];
                const auto wit = fit->constFind(wid);
                if (wit == fit->constEnd() || wit->centerline.points.size() < 2) {
                    continue;
                }
                const cv::Scalar col = colors[wi % colors.size()];
                std::vector<cv::Point> cpts;
                cpts.reserve(wit->centerline.points.size());
                for (const cv::Point2f& p : wit->centerline.points) {
                    cpts.emplace_back(static_cast<int>(std::lround((p.x - minX) * scale)),
                                      static_cast<int>(std::lround((p.y - minY) * scale)));
                }
                cv::polylines(roiUp, cpts, false, col, 2, cv::LINE_AA);
                cv::circle(roiUp, cpts.front(), 4, cv::Scalar(0, 255, 255), -1, cv::LINE_AA);
                cv::circle(roiUp, cpts.back(), 3, col, -1, cv::LINE_AA);
            }
        }

        const int r = static_cast<int>(idx) / cols;
        const int c = static_cast<int>(idx) % cols;
        cv::Mat tile = canvas(cv::Rect(c * tw, r * th, tw, th));
        roiUp.copyTo(tile(cv::Rect(0, 22, rw * scale, rh * scale)));
        const std::string tag = inMerge ? "M" : (f < span.fStart() ? "IN" : "OUT");
        const std::string lbl = (idx == 0 ? (title + " f=" + std::to_string(f)) : ("f=" + std::to_string(f) + " [" + tag + "]"));
        cv::putText(tile, lbl, cv::Point(4, 15), cv::FONT_HERSHEY_SIMPLEX, 0.38,
                    inMerge ? cv::Scalar(235, 235, 235) : cv::Scalar(140, 235, 140), 1, cv::LINE_AA);
    }

    QDir().mkpath(QFileInfo(outPath).absolutePath());
    cv::imwrite(outPath.toStdString(), canvas);
}

void assertNonInterference(const RunResult& offRun, const RunResult& onRun, const std::string& dsName)
{
    for (const auto& [wid, frameMap] : offRun.trackPoints) {
        for (const auto& [f, tp] : frameMap) {
            if (tp.quality == Tracking::TrackPointQuality::Merged) {
                // Opt-in contract: when disabled, merged frames must remain empty.
                const auto& clOff = offRun.blobsByFrame.value(f).value(wid).centerline;
                require(clOff.points.empty(),
                        dsName + " w" + std::to_string(wid) + " f=" + std::to_string(f) +
                            ": merged frame has centerline while estimateMergedCenterlines=false");
                continue;
            }
            const auto& clOff = offRun.blobsByFrame.value(f).value(wid).centerline;
            const auto& clOn = onRun.blobsByFrame.value(f).value(wid).centerline;
            require(clOff.points.size() == clOn.points.size(),
                    dsName + " w" + std::to_string(wid) + " f=" + std::to_string(f) +
                        ": Pass 4 modified non-merged centerline point count");
            for (size_t i = 0; i < clOff.points.size(); ++i) {
                require(clOff.points[i] == clOn.points[i],
                        dsName + " w" + std::to_string(wid) + " f=" + std::to_string(f) +
                            ": Pass 4 altered non-merged centerline geometry");
            }
        }
    }
}

void assertDeterministicMerged(const RunResult& run1, const RunResult& run2, const std::string& dsName)
{
    for (const auto& [wid, frameMap] : run1.trackPoints) {
        for (const auto& [f, tp] : frameMap) {
            if (tp.quality != Tracking::TrackPointQuality::Merged) {
                continue;
            }
            const auto& p1 = run1.blobsByFrame.value(f).value(wid).centerline.points;
            const auto& p2 = run2.blobsByFrame.value(f).value(wid).centerline.points;
            require(p1.size() == p2.size(),
                    dsName + " w" + std::to_string(wid) + " f=" + std::to_string(f) +
                        ": nondeterministic merged centerline size across runs");
            for (size_t i = 0; i < p1.size(); ++i) {
                require(p1[i] == p2[i],
                        dsName + " w" + std::to_string(wid) + " f=" + std::to_string(f) +
                            ": nondeterministic merged centerline point across runs");
            }
        }
    }
}

} // namespace

int main(int argc, char* argv[])
{
    QCoreApplication app(argc, argv);
    QLoggingCategory::setFilterRules(QStringLiteral("yawt.*=false"));

    const QString debugPngDir = (argc >= 2) ? QString::fromLocal8Bit(argv[1]) : QString();

    try {
        const QString repoRoot = findRepoRoot();
        const std::vector<DatasetSpec> datasets = {
            {"S4_N2_TEST",
             "tests/test_data/S4_N2_TEST.avi",
             "tests/test_data/yawt/S4_N2_TEST/PROC_2026-12-11-110751/worms.json",
             25.0},
            {"S4_N2_TEST2",
             "tests/test_data/S4_N2_TEST2.avi",
             "tests/test_data/yawt/S4_N2_TEST2/PROC_2026-12-11-111452/worms.json",
             25.0},
            {"S4_N2_TEST3",
             "tests/test_data/S4_N2_TEST3.avi",
             "tests/test_data/yawt/S4_N2_TEST3/PROC_2026-12-11-115101/worms.json",
             25.0},
        };

        const std::vector<FeaturedCase> featuredCases = {
            {"S4_N2_TEST",  "Tip->T-Contact",             {1, 2},    145, 168, false},
            {"S4_N2_TEST",  "Tip->Hole-Loop",             {1, 2},    217, 247, false},
            {"S4_N2_TEST2", "ROI-Edge Degenerate Guard",  {1, 2},    310, 371, true},
            {"S4_N2_TEST2", "4-Tip X-Crossing",           {1, 3},    941, 968, false},
            {"S4_N2_TEST2", "Long Mixed (Hole+T+Par)",    {1, 2},   1082, 1145, false},
            {"S4_N2_TEST3", "3-Worm Partial-Anchor",      {1, 2, 3}, 1269, 1322, false},
            {"S4_N2_TEST3", "Pure Tip-to-Tip (Long)",     {1, 2},   1411, 1419, false},
            {"S4_N2_TEST3", "Fat-Core 4-Tip X-Crossing",  {1, 3},   1423, 1447, false},
            {"S4_N2_TEST3", "Extra-Fat Parallel->T",      {1, 2},   1624, 1655, false},
        };

        const Centerline::CenterlineSnakeParams snakeParams;
        const int expectedPts = std::max(4, snakeParams.nPoints);

        int totalReal2WormSpans = 0;
        int totalReal2WormFrames = 0;
        int totalReal2WormResolvedFrames = 0;
        double weightedMaskCov = 0.0;
        double weightedInMask = 0.0;
        double weightedLenErr = 0.0;
        int totalDegenerateSpans = 0;
        int totalDegenerateResolved = 0;
        int totalMultiWorm3PlusSpans = 0;
        int totalHygieneViolations = 0;
        int totalBadPts = 0;
        int totalSpikes = 0;
        int totalFolds = 0;
        int totalQualityViolations = 0;
        int featuredFound = 0;

        std::cout << std::fixed << std::setprecision(2);
        std::cout << "=== Centerline Merge Pass (Pass 4) Benchmark ===\n";

        for (const DatasetSpec& ds : datasets) {
            const QString videoPath = QDir(repoRoot).filePath(ds.videoRelPath);
            const QString wormsPath = QDir(repoRoot).filePath(ds.wormsJsonRelPath);
            const double fps = readVideoFps(videoPath, ds.fallbackFps);
            const WormsJson::Document stripped = loadStrippedDocument(wormsPath);

            const RunResult offRun = runPipeline(stripped, fps, /*estimateMerged=*/false, snakeParams);
            const RunResult onRun = runPipeline(stripped, fps, /*estimateMerged=*/true, snakeParams);

            assertNonInterference(offRun, onRun, ds.name);

            if (std::string(ds.name) == "S4_N2_TEST") {
                const RunResult onRun2 = runPipeline(stripped, fps, /*estimateMerged=*/true, snakeParams);
                assertDeterministicMerged(onRun, onRun2, ds.name);
            }

            const auto baselines = computeWormBaselines(onRun);
            const auto spans = extractTrueMergeSpans(onRun);

            std::cout << "\n[" << ds.name << "] fps=" << fps << " trueSharedMergeSpans=" << spans.size() << "\n";
            for (const auto& [wid, wb] : baselines) {
                std::cout << "  w" << wid << " baseline: L=" << wb.length
                          << " px, area=" << wb.area << ", halfW=" << wb.halfWidth << " px\n";
            }

            for (size_t i = 0; i < spans.size(); ++i) {
                const MergeSpan& sp = spans[i];
                const SpanMetrics sm = scoreSpan(onRun, sp, baselines, expectedPts);

                totalQualityViolations += sm.qualityViolations;
                totalBadPts += sm.badPointCount;
                totalSpikes += sm.spacingSpikes;
                totalFolds += sm.hairpinFolds;
                totalHygieneViolations += sm.badPointCount + sm.spacingSpikes + sm.hairpinFolds;

                if (sp.wormIds.size() == 2) {
                    if (sm.degenerateArea) {
                        ++totalDegenerateSpans;
                        totalDegenerateResolved += sm.fullyResolvedFrames;
                    } else {
                        ++totalReal2WormSpans;
                        totalReal2WormFrames += sm.totalFrames;
                        totalReal2WormResolvedFrames += sm.fullyResolvedFrames;
                        weightedMaskCov += sm.meanMaskCoverage * sm.fullyResolvedFrames;
                        weightedInMask += sm.meanInMaskFrac * sm.fullyResolvedFrames;
                        weightedLenErr += sm.meanRelLenErr * sm.fullyResolvedFrames;
                    }
                } else {
                    ++totalMultiWorm3PlusSpans;
                }

                // Match against featured cases for extra annotation & optional PNG dump.
                const FeaturedCase* matched = nullptr;
                for (const FeaturedCase& fc : featuredCases) {
                    if (std::string(fc.dataset) == ds.name &&
                        fc.wormIds == sp.wormIds &&
                        std::abs(sp.fStart() - fc.approxStart) <= 3 &&
                        std::abs(sp.fEnd() - fc.approxEnd) <= 3) {
                        matched = &fc;
                        ++featuredFound;
                        if (fc.degenerateGuard) {
                            require(sm.fullyResolvedFrames == 0,
                                    std::string(fc.label) + ": degenerate ROI-edge merge must not be resolved");
                        } else if (sp.wormIds.size() == 2) {
                            const std::string lbl(fc.label);
                            require(sm.fullyResolvedFrames == sm.totalFrames,
                                    lbl + ": expected 100% resolved frames");
                            require(sm.meanInMaskFrac >= 0.96f,
                                    lbl + ": low in-mask fraction");
                            require(sm.meanRelLenErr <= 0.08f,
                                    lbl + ": length error too high");
                            if (lbl == "Tip->T-Contact" || lbl == "Tip->Hole-Loop" ||
                                lbl == "4-Tip X-Crossing" || lbl == "Pure Tip-to-Tip (Long)" ||
                                lbl == "Extra-Fat Parallel->T") {
                                require(sm.meanMaskCoverage >= 0.85f,
                                        lbl + ": union mask coverage below 0.85");
                                require(sm.entryMaxTipJumpNorm <= 0.22f && sm.exitMaxTipJumpNorm <= 0.25f,
                                        lbl + ": boundary anchor continuity jump too large");
                            }
                        }
                        break;
                    }
                }

                const std::string ancTag =
                    (sm.hasEntryAnchor && sm.hasExitAnchor) ? "BOTH"
                    : (sm.hasEntryAnchor ? "IN  " : (sm.hasExitAnchor ? "OUT " : "NONE"));

                std::cout << "  [" << std::setw(2) << i << "] w=" << std::setw(7) << formatWormIds(sp.wormIds)
                          << " f=" << std::setw(4) << sp.fStart() << "-" << std::setw(4) << sp.fEnd()
                          << " (n=" << std::setw(2) << sm.totalFrames << ")"
                          << " anc=" << ancTag
                          << " areaR=" << sm.areaRatio
                          << " res=" << std::setw(2) << sm.fullyResolvedFrames << "/" << std::setw(2) << sm.totalFrames;
                if (sm.resolvedWormFrames > 0) {
                    std::cout << " cov=" << sm.meanMaskCoverage
                              << " inM=" << sm.meanInMaskFrac
                              << " lenErr=" << sm.meanRelLenErr
                              << " jIn=" << sm.entryMaxTipJumpNorm
                              << " jOut=" << sm.exitMaxTipJumpNorm;
                }
                if (sm.degenerateArea) {
                    std::cout << " [DEGEN_AREA]";
                }
                if (matched) {
                    std::cout << "  <-- " << matched->label;
                }
                std::cout << "\n";

                if (matched && !debugPngDir.isEmpty()) {
                    const QString fname = QStringLiteral("%1_f%2-%3_w%4.png")
                                              .arg(QString::fromUtf8(ds.name))
                                              .arg(sp.fStart())
                                              .arg(sp.fEnd())
                                              .arg(QString::fromStdString(formatWormIds(sp.wormIds)));
                    dumpContactSheet(onRun, sp, matched->label, QDir(debugPngDir).filePath(fname));
                }
            }
        }

        const double aggMaskCov = totalReal2WormResolvedFrames > 0
                                      ? (weightedMaskCov / totalReal2WormResolvedFrames)
                                      : 0.0;
        const double aggInMask = totalReal2WormResolvedFrames > 0
                                     ? (weightedInMask / totalReal2WormResolvedFrames)
                                     : 0.0;
        const double aggLenErr = totalReal2WormResolvedFrames > 0
                                     ? (weightedLenErr / totalReal2WormResolvedFrames)
                                     : 0.0;

        std::cout << "\n--- Aggregate Merge Benchmark ---\n"
                  << "  real 2-worm spans     : " << totalReal2WormSpans
                  << " (" << totalReal2WormResolvedFrames << "/" << totalReal2WormFrames << " frames resolved)\n"
                  << "  mean mask coverage    : " << aggMaskCov << "\n"
                  << "  mean in-mask fraction : " << aggInMask << "\n"
                  << "  mean rel length error : " << aggLenErr << "\n"
                  << "  degenerate area spans : " << totalDegenerateSpans
                  << " (resolved=" << totalDegenerateResolved << ")\n"
                  << "  3+ worm spans         : " << totalMultiWorm3PlusSpans << "\n"
                  << "  featured cases matched: " << featuredFound << "/" << featuredCases.size() << "\n"
                  << "  hygiene violations    : " << totalHygieneViolations
                  << " (badPts=" << totalBadPts
                  << ", spikes=" << totalSpikes
                  << ", folds=" << totalFolds << ")\n"
                  << "  quality violations    : " << totalQualityViolations << "\n";

        // Phase M0 + M1 structural, contract & quality invariants:
        require(totalReal2WormSpans >= 30,
                "Expected at least 30 real 2-worm merge spans across test datasets");
        require(totalReal2WormResolvedFrames == totalReal2WormFrames,
                "Expected all real 2-worm merge frames to resolve");
        require(totalDegenerateSpans >= 1 && totalDegenerateResolved == 0,
                "Degenerate ROI-edge false merges must remain skipped");
        require(aggMaskCov >= 0.85,
                "Aggregate 2-worm union mask coverage dropped below 0.85");
        require(aggInMask >= 0.98,
                "Aggregate 2-worm in-mask fraction dropped below 0.98");
        require(aggLenErr <= 0.06,
                "Aggregate 2-worm relative length error exceeded 6%");
        require(featuredFound == static_cast<int>(featuredCases.size()),
                "Not all featured real merge cases were matched (" +
                    std::to_string(featuredFound) + "/" + std::to_string(featuredCases.size()) + ")");
        require(totalQualityViolations == 0,
                "Merged frames must preserve TrackPointQuality::Merged and TopologyState::Merged");
        require(totalHygieneViolations == 0,
                "Resolved merged centerlines must have zero point-count, spacing-spike, or hairpin violations");

        std::cout << "PASS: centerline_merge_regression\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "FAIL: " << ex.what() << "\n";
        return 1;
    }
}
