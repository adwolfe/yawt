#include "centerlinemerge.h"
#include "centerlinegeometry.h"
#include "centerlineroutes.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <bitset>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <utility>
#include <vector>

namespace Centerline {

namespace {

constexpr int   kMaxCheckpoints = 128;
constexpr int   kOverlapSamples = 12;
constexpr int   kMaxSingleStates = 28;
constexpr int   kMaxPairsPerFrame = 56;
constexpr float kTipConflictCost = 7.0f;
constexpr float kThickTipConflictCost = 1.5f;
constexpr float kJointUnusedTipCost = 1.6f;
constexpr float kCoverageTarget = 0.90f;
constexpr float kCoverageWeight = 2.0f;
constexpr float kMaxCoverageCost = 12.0f;
constexpr float kThinOverlapWeight = 8.0f;
constexpr float kMinShapeSigma = 3.0f;
constexpr float kMinTipSigma = 3.0f;
constexpr float kVanishCost = 2.5f;
constexpr float kAppearCost = 1.25f;
constexpr float kChiralityFlipCost = 4.5f;
constexpr float kFreeChiralityStep = 0.28f;
constexpr float kChiralityStepSigma = 0.16f;
constexpr float kSameSignChiralityScale = 0.25f;
constexpr float kChiralitySignRamp = 0.35f;
constexpr float kSkipFrameCost = 14.0f;
constexpr float kHighFrameCostThreshold = 18.0f;

struct BitSet128 {
    uint64_t lo = 0;
    uint64_t hi = 0;

    void set(int idx)
    {
        if (idx < 64) {
            lo |= (uint64_t(1) << idx);
        } else if (idx < 128) {
            hi |= (uint64_t(1) << (idx - 64));
        }
    }

    int unionCount(const BitSet128& other) const
    {
        return static_cast<int>(std::bitset<64>(lo | other.lo).count() +
                                std::bitset<64>(hi | other.hi).count());
    }
};

struct MotionScale {
    float shapeSigma = kMinShapeSigma;
    float tipSigma = kMinTipSigma;
};

struct MergeSpan {
    std::vector<int> wormIds;
    std::vector<int> frames;
    int fStart() const { return frames.front(); }
    int fEnd() const { return frames.back(); }
};

struct SingleState {
    std::vector<cv::Point2f> pts;  // head -> tail, length == nPts, video coords
    RouteEndKind frontKind = RouteEndKind::Hidden;
    RouteEndKind backKind = RouteEndKind::Hidden;
    int frontGraphIdx = -1;
    int backGraphIdx = -1;
    float unary = 0.f;
    float chirality = 0.f;
    bool overlap = false;
    BitSet128 coverage;
    cv::Point2f samples[kOverlapSamples];
    float sampleDt[kOverlapSamples];
};

struct JointPair {
    int idxA = -1;
    int idxB = -1;
    float pairUnary = 0.f;
};

enum class MergeFrameShape {
    TipToTip,
    Crossing,
    Parallel,
    ComplexKnot
};

struct FrameCandidates {
    int frame = -1;
    Tracking::DetectedBlob repBlob;
    cv::Rect localBounds;
    cv::Mat mask;
    cv::Mat dt;
    float skelLen = 0.f;
    float medianSkelDt = 0.f;
    float p85SkelDt = 0.f;
    MergeFrameShape shape = MergeFrameShape::ComplexKnot;
    std::vector<int> realTipGraphIndices;
    std::vector<SingleState> statesA;
    std::vector<SingleState> statesB;
    std::vector<JointPair> pairs;
};

bool visibleEnd(RouteEndKind k)
{
    return k != RouteEndKind::Hidden;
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

float medianOf(std::vector<float> values)
{
    if (values.empty()) {
        return 0.f;
    }
    const size_t mid = values.size() / 2;
    std::nth_element(values.begin(), values.begin() + mid, values.end());
    return values[mid];
}

float meanCurveDistance(const std::vector<cv::Point2f>& a, const std::vector<cv::Point2f>& b)
{
    if (a.size() != b.size() || a.empty()) {
        return std::numeric_limits<float>::infinity();
    }
    float total = 0.f;
    for (size_t i = 0; i < a.size(); ++i) {
        total += static_cast<float>(cv::norm(a[i] - b[i]));
    }
    return total / static_cast<float>(a.size());
}

std::vector<cv::Point2f> reversedCopy(std::vector<cv::Point2f> pts)
{
    std::reverse(pts.begin(), pts.end());
    return pts;
}

std::vector<cv::Point2f> resamplePolylineVec(const std::vector<cv::Point2f>& pts, int n)
{
    if (pts.size() < 2 || n < 2) {
        return pts;
    }
    std::vector<float> cum(pts.size(), 0.f);
    for (size_t i = 1; i < pts.size(); ++i) {
        cum[i] = cum[i - 1] + static_cast<float>(cv::norm(pts[i] - pts[i - 1]));
    }
    const float total = cum.back();
    if (total <= 1e-6f) {
        return std::vector<cv::Point2f>(static_cast<size_t>(n), pts.front());
    }
    std::vector<cv::Point2f> out;
    out.reserve(static_cast<size_t>(n));
    size_t seg = 1;
    for (int k = 0; k < n; ++k) {
        const float target = total * static_cast<float>(k) / static_cast<float>(n - 1);
        while (seg + 1 < pts.size() && cum[seg] < target) {
            ++seg;
        }
        const float span = cum[seg] - cum[seg - 1];
        const float t = span > 1e-6f ? (target - cum[seg - 1]) / span : 0.f;
        out.push_back(pts[seg - 1] + (pts[seg] - pts[seg - 1]) * t);
    }
    return out;
}

float sampleDtAt(const cv::Mat& dt, const cv::Rect& bounds, const cv::Point2f& videoPt)
{
    if (dt.empty()) {
        return 0.f;
    }
    const int x = std::clamp(static_cast<int>(std::lround(videoPt.x)) - bounds.x, 0, dt.cols - 1);
    const int y = std::clamp(static_cast<int>(std::lround(videoPt.y)) - bounds.y, 0, dt.rows - 1);
    return dt.at<float>(y, x);
}

// Project a degree-1 skeleton endpoint outward along its branch onto the blob
// outer contour so routes reach the true tip caps and match clean body lengths.
cv::Point2f projectSkeletonTipToContour(const SkeletonGraph& graph,
                                        int epIdx,
                                        const cv::Mat& dt,
                                        const cv::Rect& localBounds,
                                        const std::vector<cv::Point>& outerContour)
{
    const cv::Point2f epLocal(static_cast<float>(graph.points[epIdx].x),
                              static_cast<float>(graph.points[epIdx].y));
    const cv::Point2f offset(static_cast<float>(localBounds.x),
                             static_cast<float>(localBounds.y));
    if (outerContour.size() < 3 || graph.adjacency[epIdx].empty()) {
        return epLocal + offset;
    }

    int cur = graph.adjacency[epIdx].front();
    std::vector<int> visited{epIdx, cur};
    cv::Point inner = graph.points[cur];
    for (int step = 1; step < 6; ++step) {
        int next = -1;
        for (int nb : graph.adjacency[cur]) {
            if (std::find(visited.begin(), visited.end(), nb) == visited.end()) {
                next = nb;
                break;
            }
        }
        if (next < 0) {
            break;
        }
        cur = next;
        visited.push_back(cur);
        inner = graph.points[cur];
    }

    cv::Point2f dir(epLocal.x - static_cast<float>(inner.x),
                    epLocal.y - static_cast<float>(inner.y));
    const float dNorm = std::hypot(dir.x, dir.y);
    const float dtVal = dt.at<float>(graph.points[epIdx].y, graph.points[epIdx].x);
    const float maxForward = std::clamp(1.25f + 2.0f * dtVal, 3.0f, 7.0f);
    const float maxSide = std::clamp(1.0f + 1.5f * dtVal, 2.5f, 5.0f);

    if (dNorm < 1e-3f) {
        int bestIdx = 0;
        float bestSq = std::numeric_limits<float>::max();
        for (size_t i = 0; i < outerContour.size(); ++i) {
            const cv::Point2f q(static_cast<float>(outerContour[i].x) - offset.x,
                                static_cast<float>(outerContour[i].y) - offset.y);
            const cv::Point2f diff = q - epLocal;
            const float sq = diff.x * diff.x + diff.y * diff.y;
            if (sq < bestSq) {
                bestSq = sq;
                bestIdx = static_cast<int>(i);
            }
        }
        return cv::Point2f(static_cast<float>(outerContour[bestIdx].x),
                           static_cast<float>(outerContour[bestIdx].y));
    }

    dir *= (1.f / dNorm);
    const cv::Point2f perp(-dir.y, dir.x);

    int bestIdx = -1;
    float bestScore = -std::numeric_limits<float>::max();
    for (size_t i = 0; i < outerContour.size(); ++i) {
        const cv::Point2f q(static_cast<float>(outerContour[i].x) - offset.x,
                            static_cast<float>(outerContour[i].y) - offset.y);
        const cv::Point2f rel = q - epLocal;
        const float fwd = rel.x * dir.x + rel.y * dir.y;
        const float side = std::abs(rel.x * perp.x + rel.y * perp.y);
        if (fwd < -0.5f || fwd > maxForward || side > maxSide) {
            continue;
        }
        const float score = fwd - 1.25f * side;
        if (score > bestScore) {
            bestScore = score;
            bestIdx = static_cast<int>(i);
        }
    }
    if (bestIdx >= 0) {
        return cv::Point2f(static_cast<float>(outerContour[bestIdx].x),
                           static_cast<float>(outerContour[bestIdx].y));
    }
    return epLocal + offset;
}

float endpointBranchLength(const SkeletonGraph& graph, int epIdx)
{
    int cur = epIdx;
    int prev = -1;
    float len = 0.f;
    while (true) {
        int next = -1;
        for (int nb : graph.adjacency[cur]) {
            if (nb != prev) {
                next = nb;
                break;
            }
        }
        if (next < 0) {
            break;
        }
        len += static_cast<float>(cv::norm(graph.points[next] - graph.points[cur]));
        prev = cur;
        cur = next;
        if (graph.adjacency[cur].size() != 2) {
            break;
        }
    }
    return len;
}

float chiralityStepCost(float czA, float czB, int frames)
{
    const float k = std::sqrt(static_cast<float>(std::max(1, frames)));
    const float dCz = std::abs(czB - czA);
    const float freeStep = kFreeChiralityStep * k;
    if (dCz <= freeStep) {
        return 0.f;
    }
    const float excess = (dCz - freeStep) / (kChiralityStepSigma * k);
    const float base = std::min(kChiralityFlipCost, 0.5f * excess * excess);
    float signScale = kSameSignChiralityScale;
    if (czA * czB < 0.f) {
        const float minAbs = std::min(std::abs(czA), std::abs(czB));
        const float flipFrac = std::min(1.f, minAbs / kChiralitySignRamp);
        signScale = kSameSignChiralityScale + (1.f - kSameSignChiralityScale) * flipFrac;
    }
    return signScale * base;
}

float singleTransitionCost(const SingleState& a,
                           const SingleState& b,
                           int frames,
                           const MotionScale& scale)
{
    const float k = std::sqrt(static_cast<float>(std::max(1, frames)));
    const float shape = meanCurveDistance(a.pts, b.pts) / (scale.shapeSigma * k);
    float cost = 0.5f * shape * shape;

    auto endCost = [&](const cv::Point2f& p, RouteEndKind pk,
                       const cv::Point2f& q, RouteEndKind qk) {
        const int hidden = (visibleEnd(pk) ? 0 : 1) + (visibleEnd(qk) ? 0 : 1);
        const float sigma = scale.tipSigma * static_cast<float>(1 + hidden) * k;
        const float d = static_cast<float>(cv::norm(p - q)) / sigma;
        return 0.5f * d * d;
    };
    cost += endCost(a.pts.front(), a.frontKind, b.pts.front(), b.frontKind);
    cost += endCost(a.pts.back(), a.backKind, b.pts.back(), b.backKind);

    auto visCost = [](RouteEndKind from, RouteEndKind to) {
        if (visibleEnd(from) && !visibleEnd(to)) {
            return kVanishCost;
        }
        if (!visibleEnd(from) && visibleEnd(to)) {
            return kAppearCost;
        }
        return 0.f;
    };
    cost += visCost(a.frontKind, b.frontKind) + visCost(a.backKind, b.backKind);
    cost += chiralityStepCost(a.chirality, b.chirality, frames);
    return cost;
}

MotionScale calibrateMotionScale(const MergeWormInfo& info,
                                 const std::map<int, Tracking::DetectedBlob>& cleanBlobs,
                                 double fps)
{
    MotionScale scale;
    const float refL = std::max(12.f, info.refLength);
    // Fallback floor scales gently with body length and frame interval.
    const float dtScale = static_cast<float>(25.0 / std::max(5.0, fps));
    scale.shapeSigma = std::max(kMinShapeSigma, 0.08f * refL * dtScale);
    scale.tipSigma = std::max(kMinTipSigma, 0.11f * refL * dtScale);

    std::vector<float> shapeSteps;
    std::vector<float> tipSteps;
    const Tracking::DetectedBlob* prevBlob = nullptr;
    int prevFrame = -999999;
    for (const auto& [f, blob] : cleanBlobs) {
        if (blob.centerline.topology != Tracking::TopologyState::Clean ||
            blob.centerline.points.size() < 4) {
            prevBlob = nullptr;
            continue;
        }
        if (prevBlob && f == prevFrame + 1 &&
            prevBlob->centerline.points.size() == blob.centerline.points.size()) {
            const auto& p0 = prevBlob->centerline.points;
            const auto& p1 = blob.centerline.points;
            shapeSteps.push_back(meanCurveDistance(p0, p1));
            tipSteps.push_back(static_cast<float>(cv::norm(p1.front() - p0.front())));
            tipSteps.push_back(static_cast<float>(cv::norm(p1.back() - p0.back())));
        }
        prevBlob = &blob;
        prevFrame = f;
    }

    if (shapeSteps.size() >= 8) {
        const float medShape = medianOf(shapeSteps);
        const float medTip = medianOf(tipSteps);
        scale.shapeSigma = std::clamp(2.2f * medShape, kMinShapeSigma, 0.30f * refL);
        scale.tipSigma = std::clamp(2.2f * medTip, kMinTipSigma, 0.35f * refL);
    }
    return scale;
}

std::vector<cv::Point2f> buildCheckpoints(const cv::Mat& mask, const cv::Rect& bounds)
{
    std::vector<cv::Point2f> fg;
    for (int y = 0; y < mask.rows; ++y) {
        const uchar* row = mask.ptr<uchar>(y);
        for (int x = 0; x < mask.cols; ++x) {
            if (row[x] > 0) {
                fg.emplace_back(static_cast<float>(x + bounds.x),
                                static_cast<float>(y + bounds.y));
            }
        }
    }
    if (static_cast<int>(fg.size()) <= kMaxCheckpoints) {
        return fg;
    }
    std::vector<cv::Point2f> sampled;
    sampled.reserve(kMaxCheckpoints);
    for (int i = 0; i < kMaxCheckpoints; ++i) {
        const size_t idx = static_cast<size_t>(
            std::lround(static_cast<double>(i) * static_cast<double>(fg.size() - 1) /
                        static_cast<double>(kMaxCheckpoints - 1)));
        sampled.push_back(fg[idx]);
    }
    return sampled;
}

BitSet128 computeCoverageMask(const std::vector<cv::Point2f>& pts,
                              const std::vector<cv::Point2f>& checkpoints,
                              float coverRadius)
{
    BitSet128 bits;
    const float rSq = coverRadius * coverRadius;
    // Subsample polyline at ~16 points (spacing ~2.5 px <= coverRadius) for fast coverage test.
    std::vector<cv::Point2f> probe;
    const int stride = std::max(1, static_cast<int>(pts.size()) / 18);
    for (size_t i = 0; i < pts.size(); i += static_cast<size_t>(stride)) {
        probe.push_back(pts[i]);
    }
    if (!pts.empty() && probe.back() != pts.back()) {
        probe.push_back(pts.back());
    }

    for (size_t c = 0; c < checkpoints.size(); ++c) {
        const cv::Point2f& cp = checkpoints[c];
        for (const cv::Point2f& p : probe) {
            const float dx = cp.x - p.x;
            const float dy = cp.y - p.y;
            if (dx * dx + dy * dy <= rSq) {
                bits.set(static_cast<int>(c));
                break;
            }
        }
    }
    return bits;
}

void fillOverlapSamples(SingleState& s, const cv::Mat& dt, const cv::Rect& bounds)
{
    const size_t n = s.pts.size();
    for (int i = 0; i < kOverlapSamples; ++i) {
        const size_t idx = (n <= 1)
                               ? 0
                               : static_cast<size_t>(std::lround(
                                     static_cast<double>(i) * static_cast<double>(n - 1) /
                                     static_cast<double>(kOverlapSamples - 1)));
        s.samples[i] = s.pts[idx];
        s.sampleDt[i] = sampleDtAt(dt, bounds, s.samples[i]);
    }
}

std::vector<SingleState> buildSingleStatesForWorm(
    const SkeletonGraph& graph,
    const cv::Mat& dt,
    const cv::Rect& localBounds,
    const std::vector<std::pair<int, cv::Point2f>>& observedTips,
    const std::vector<cv::Point2f>& hintPoints,
    const std::vector<cv::Point2f>& checkpoints,
    float bodyLength,
    float halfWidth,
    int nPts)
{
    RouteSelectionInput input;
    input.graph = &graph;
    input.distTransform = dt;
    input.localBounds = localBounds;
    input.observedTips = observedTips;
    input.bodyLength = bodyLength;
    input.nPoints = nPts;
    input.hintPoints = hintPoints;

    const RouteEnumeration en = enumerateSelfCrossedRoutes(input);
    const float coverRadius = std::max(2.2f, 1.30f * halfWidth);

    std::vector<SingleState> raw;
    raw.reserve(en.options.size() * 2);
    // Reject 180-deg fold-back retraces (~) in multi-worm merges: a worm
    // should not U-turn back onto the exact same skeleton edge; if a rare
    // frame has no non-folding route, the span DP skips and interpolates it.
    for (const RouteOption& opt : en.options) {
        if (opt.points.size() < 2 || opt.retrace) {
            continue;
        }
        // Individual unusedTipCost is omitted here because the OTHER worm uses
        // the remaining tips; joint unused real tips are scored per pair.
        const float baseUnary =
            opt.lengthCost + opt.junctionCost +
            routeEndCost(opt.startKind) + routeEndCost(opt.endKind) +
            (opt.retrace ? routeRetraceCost() : 0.f) +
            (opt.overlap ? routeOverlapCost() : 0.f);

        const BitSet128 cov = computeCoverageMask(opt.points, checkpoints, coverRadius);

        SingleState fwd;
        fwd.pts = opt.points;
        fwd.frontKind = opt.startKind;
        fwd.backKind = opt.endKind;
        fwd.frontGraphIdx = opt.startGraphIndex;
        fwd.backGraphIdx = opt.endGraphIndex;
        fwd.unary = baseUnary;
        fwd.chirality = rightHandChirality(fwd.pts);
        fwd.overlap = opt.overlap;
        fwd.coverage = cov;
        fillOverlapSamples(fwd, dt, localBounds);

        SingleState rev = fwd;
        rev.pts = reversedCopy(opt.points);
        rev.frontKind = opt.endKind;
        rev.backKind = opt.startKind;
        rev.frontGraphIdx = opt.endGraphIndex;
        rev.backGraphIdx = opt.startGraphIndex;
        rev.chirality = -fwd.chirality;
        fillOverlapSamples(rev, dt, localBounds);

        raw.push_back(std::move(fwd));
        raw.push_back(std::move(rev));
    }

    // Sort deterministically by unary cost (with geometric tie-break).
    std::stable_sort(raw.begin(), raw.end(), [](const SingleState& a, const SingleState& b) {
        if (std::abs(a.unary - b.unary) > 1e-4f) {
            return a.unary < b.unary;
        }
        if (a.frontGraphIdx != b.frontGraphIdx) {
            return a.frontGraphIdx < b.frontGraphIdx;
        }
        return a.backGraphIdx < b.backGraphIdx;
    });

    // Deduplicate near-identical oriented curves sharing the same endpoint kinds
    // and tip indices, keeping up to kMaxSingleStates diverse candidates.
    const float dedupDist = std::max(1.5f, 0.045f * bodyLength);
    std::vector<SingleState> kept;
    kept.reserve(kMaxSingleStates);
    for (SingleState& s : raw) {
        bool dup = false;
        for (const SingleState& k : kept) {
            if (s.frontKind == k.frontKind && s.backKind == k.backKind &&
                s.frontGraphIdx == k.frontGraphIdx && s.backGraphIdx == k.backGraphIdx &&
                meanCurveDistance(s.pts, k.pts) < dedupDist) {
                dup = true;
                break;
            }
        }
        if (!dup) {
            kept.push_back(std::move(s));
            if (static_cast<int>(kept.size()) >= kMaxSingleStates) {
                break;
            }
        }
    }
    return kept;
}

float computeThinOverlapFraction(const SingleState& a,
                                 const SingleState& b,
                                 float meanR)
{
    const float nearSq = (1.15f * meanR) * (1.15f * meanR);
    const float thinDtThresh = 1.32f * meanR;
    int thinHits = 0;
    for (int i = 0; i < kOverlapSamples; ++i) {
        if (a.sampleDt[i] >= thinDtThresh) {
            continue;
        }
        for (int j = 0; j < kOverlapSamples; ++j) {
            const float dx = a.samples[i].x - b.samples[j].x;
            const float dy = a.samples[i].y - b.samples[j].y;
            if (dx * dx + dy * dy <= nearSq) {
                ++thinHits;
                break;
            }
        }
    }
    for (int j = 0; j < kOverlapSamples; ++j) {
        if (b.sampleDt[j] >= thinDtThresh) {
            continue;
        }
        for (int i = 0; i < kOverlapSamples; ++i) {
            const float dx = b.samples[j].x - a.samples[i].x;
            const float dy = b.samples[j].y - a.samples[i].y;
            if (dx * dx + dy * dy <= nearSq) {
                ++thinHits;
                break;
            }
        }
    }
    return static_cast<float>(thinHits) / static_cast<float>(2 * kOverlapSamples);
}

FrameCandidates buildFrameCandidates(int frame,
                                     const Tracking::DetectedBlob& repBlob,
                                     const MergeWormInfo& infoA,
                                     const MergeWormInfo& infoB,
                                     const std::vector<cv::Point2f>& hintPoints,
                                     int nPts)
{
    FrameCandidates fc;
    fc.frame = frame;
    fc.repBlob = repBlob;
    fc.localBounds = buildCenterlineMask(repBlob, fc.mask);
    if (fc.mask.empty()) {
        return fc;
    }

    cv::distanceTransform(fc.mask, fc.dt, cv::DIST_L2, 5);
    const SkeletonGraph graph = buildSkeletonGraph(fc.mask);
    if (graph.points.size() < 2) {
        return fc;
    }

    const float meanR = 0.5f * (infoA.halfWidth + infoB.halfWidth);
    const float sumL = std::max(20.f, infoA.refLength + infoB.refLength);

    // Compute total skeleton arc length and median DT along skeleton pixels.
    std::vector<float> skelDts;
    skelDts.reserve(graph.points.size());
    float totalSkelLen = 0.f;
    for (size_t i = 0; i < graph.points.size(); ++i) {
        skelDts.push_back(fc.dt.at<float>(graph.points[i].y, graph.points[i].x));
        for (int nb : graph.adjacency[i]) {
            if (nb > static_cast<int>(i)) {
                totalSkelLen += static_cast<float>(cv::norm(graph.points[nb] - graph.points[i]));
            }
        }
    }
    fc.skelLen = totalSkelLen;
    fc.medianSkelDt = medianOf(skelDts);
    if (!skelDts.empty()) {
        std::vector<float> sortedDts = skelDts;
        std::sort(sortedDts.begin(), sortedDts.end());
        const size_t idx85 = std::min(sortedDts.size() - 1,
                                      static_cast<size_t>(std::floor(0.85 * static_cast<double>(sortedDts.size()))));
        fc.p85SkelDt = sortedDts[idx85];
    }

    // Collect every degree-1 skeleton tip projected onto the outer contour.
    const float realTipMinBranch = std::max(3.5f, meanR + 1.0f);
    std::vector<std::pair<int, cv::Point2f>> observedTips;
    for (size_t i = 0; i < graph.points.size(); ++i) {
        if (graph.adjacency[i].size() == 1) {
            const int idx = static_cast<int>(i);
            const cv::Point2f projected = projectSkeletonTipToContour(
                graph, idx, fc.dt, fc.localBounds, repBlob.contourPoints);
            observedTips.emplace_back(idx, projected);
            if (endpointBranchLength(graph, idx) >= realTipMinBranch) {
                fc.realTipGraphIndices.push_back(idx);
            }
        }
    }

    // Self-calibrated per-frame merge shape classification.
    const int nRealTips = static_cast<int>(fc.realTipGraphIndices.size());
    if (nRealTips >= 3) {
        fc.shape = MergeFrameShape::Crossing;
    } else if (nRealTips == 2 && fc.skelLen >= 0.78f * sumL && fc.medianSkelDt < 1.25f * meanR) {
        fc.shape = MergeFrameShape::TipToTip;
    } else if (fc.medianSkelDt >= 1.25f * meanR || fc.p85SkelDt >= 1.48f * meanR) {
        fc.shape = MergeFrameShape::Parallel;
    } else {
        fc.shape = MergeFrameShape::ComplexKnot;
    }

    const std::vector<cv::Point2f> checkpoints = buildCheckpoints(fc.mask, fc.localBounds);
    const int nCheckpoints = static_cast<int>(checkpoints.size());

    fc.statesA = buildSingleStatesForWorm(
        graph, fc.dt, fc.localBounds, observedTips, hintPoints, checkpoints,
        infoA.refLength, infoA.halfWidth, nPts);
    fc.statesB = buildSingleStatesForWorm(
        graph, fc.dt, fc.localBounds, observedTips, hintPoints, checkpoints,
        infoB.refLength, infoB.halfWidth, nPts);

    if (fc.statesA.empty() || fc.statesB.empty()) {
        return fc;
    }

    // Determine whether this frame is a compact/thick parallel merge where
    // sharing a fat end is physically plausible rather than a hard conflict.
    const bool compactThickBlob = (fc.skelLen < 0.78f * sumL) &&
                                  (fc.medianSkelDt >= 1.25f * meanR);
    const float conflictPenalty = compactThickBlob ? kThickTipConflictCost : kTipConflictCost;
    const float tipNearSq = (1.5f * meanR) * (1.5f * meanR);

    std::vector<JointPair> allPairs;
    allPairs.reserve(fc.statesA.size() * fc.statesB.size());

    for (size_t i = 0; i < fc.statesA.size(); ++i) {
        const SingleState& sA = fc.statesA[i];
        const int hiddenA = (visibleEnd(sA.frontKind) ? 0 : 1) + (visibleEnd(sA.backKind) ? 0 : 1);
        for (size_t j = 0; j < fc.statesB.size(); ++j) {
            const SingleState& sB = fc.statesB[j];
            const int hiddenB = (visibleEnd(sB.frontKind) ? 0 : 1) + (visibleEnd(sB.backKind) ? 0 : 1);

            float cost = sA.unary + sB.unary;

            // 1. Tip exclusivity: two worms cannot both claim the same real tip
            //    (softened only on compact thick parallel ribbons).
            int conflicts = 0;
            auto checkConflict = [&](int g1, RouteEndKind k1, const cv::Point2f& p1,
                                     int g2, RouteEndKind k2, const cv::Point2f& p2) {
                if (g1 >= 0 && g1 == g2) {
                    ++conflicts;
                    return;
                }
                if (visibleEnd(k1) && visibleEnd(k2)) {
                    const float dx = p1.x - p2.x;
                    const float dy = p1.y - p2.y;
                    if (dx * dx + dy * dy <= tipNearSq) {
                        ++conflicts;
                    }
                }
            };
            checkConflict(sA.frontGraphIdx, sA.frontKind, sA.pts.front(),
                          sB.frontGraphIdx, sB.frontKind, sB.pts.front());
            checkConflict(sA.frontGraphIdx, sA.frontKind, sA.pts.front(),
                          sB.backGraphIdx, sB.backKind, sB.pts.back());
            checkConflict(sA.backGraphIdx, sA.backKind, sA.pts.back(),
                          sB.frontGraphIdx, sB.frontKind, sB.pts.front());
            checkConflict(sA.backGraphIdx, sA.backKind, sA.pts.back(),
                          sB.backGraphIdx, sB.backKind, sB.pts.back());
            cost += conflictPenalty * static_cast<float>(conflicts);

            // 2. Joint unexplained real tips: penalize leaving real observed
            //    tips unused when either worm invented a hidden end.
            int unusedRealTips = 0;
            for (int tipIdx : fc.realTipGraphIndices) {
                if (tipIdx != sA.frontGraphIdx && tipIdx != sA.backGraphIdx &&
                    tipIdx != sB.frontGraphIdx && tipIdx != sB.backGraphIdx) {
                    ++unusedRealTips;
                }
            }
            const int hiddenTotal = hiddenA + hiddenB;
            cost += kJointUnusedTipCost * static_cast<float>(std::min(unusedRealTips, hiddenTotal));

            // 3. Union mask coverage: Route A U Route B must explain the merged mask.
            if (nCheckpoints > 0) {
                const float covFrac =
                    static_cast<float>(sA.coverage.unionCount(sB.coverage)) /
                    static_cast<float>(nCheckpoints);
                const float uncov = std::max(0.f, kCoverageTarget - covFrac);
                const float covNorm = uncov / 0.15f;
                cost += std::min(kMaxCoverageCost, kCoverageWeight * covNorm * covNorm);
            }

            // 4. DT-aware overlap: sharing thin single-worm arms is expensive;
            //    sharing thick crossing cores / parallel ribbons is cheap.
            const float thinOverlap = computeThinOverlapFraction(sA, sB, meanR);
            cost += kThinOverlapWeight * thinOverlap;

            allPairs.push_back({static_cast<int>(i), static_cast<int>(j), cost});
        }
    }

    std::stable_sort(allPairs.begin(), allPairs.end(),
                     [](const JointPair& a, const JointPair& b) {
                         if (std::abs(a.pairUnary - b.pairUnary) > 1e-4f) {
                             return a.pairUnary < b.pairUnary;
                         }
                         if (a.idxA != b.idxA) {
                             return a.idxA < b.idxA;
                         }
                         return a.idxB < b.idxB;
                     });

    if (static_cast<int>(allPairs.size()) > kMaxPairsPerFrame) {
        allPairs.resize(kMaxPairsPerFrame);
    }
    fc.pairs = std::move(allPairs);
    return fc;
}

SingleState makeAnchorState(const std::vector<cv::Point2f>& pts,
                            const cv::Mat& dummyDt = cv::Mat(),
                            const cv::Rect& dummyBounds = cv::Rect())
{
    SingleState s;
    s.pts = pts;
    s.frontKind = RouteEndKind::ObservedTip;
    s.backKind = RouteEndKind::ObservedTip;
    s.chirality = rightHandChirality(pts);
    fillOverlapSamples(s, dummyDt, dummyBounds);
    return s;
}

std::vector<MergeSpan> extractTrueMergeSpans(
    const std::vector<MergeWormInfo>& worms,
    CenterlineFrameIo& io)
{
    // Index track points by (wormId -> frame -> quality).
    std::map<int, std::map<int, Tracking::TrackPointQuality>> qualityByWF;
    std::set<int> candidateFrames;
    for (const MergeWormInfo& w : worms) {
        if (!w.sortedPoints) {
            continue;
        }
        for (const Tracking::TrackPoint& tp : *w.sortedPoints) {
            qualityByWF[w.wormId][tp.frameNumber] = tp.quality;
            if (tp.quality == Tracking::TrackPointQuality::Merged) {
                candidateFrames.insert(tp.frameNumber);
            }
        }
    }

    std::map<std::vector<int>, MergeSpan> active;
    std::vector<MergeSpan> spans;

    for (int f : candidateFrames) {
        const QMap<int, Tracking::DetectedBlob> frameBlobs = io.getDetectedBlobsForFrame(f);
        std::vector<int> mergedWorms;
        for (const MergeWormInfo& w : worms) {
            auto qIt = qualityByWF[w.wormId].find(f);
            if (qIt == qualityByWF[w.wormId].end() ||
                qIt->second != Tracking::TrackPointQuality::Merged) {
                continue;
            }
            const auto bIt = frameBlobs.constFind(w.wormId);
            if (bIt != frameBlobs.constEnd() && bIt->isValid && bIt->contourPoints.size() >= 3) {
                mergedWorms.push_back(w.wormId);
            }
        }
        std::sort(mergedWorms.begin(), mergedWorms.end());

        std::vector<bool> visited(mergedWorms.size(), false);
        std::set<std::vector<int>> curGroups;
        for (size_t i = 0; i < mergedWorms.size(); ++i) {
            if (visited[i]) {
                continue;
            }
            visited[i] = true;
            std::vector<int> grp = {mergedWorms[i]};
            const auto& bi = frameBlobs.value(mergedWorms[i]);
            for (size_t j = i + 1; j < mergedWorms.size(); ++j) {
                if (visited[j]) {
                    continue;
                }
                const auto& bj = frameBlobs.value(mergedWorms[j]);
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

bool loadAnchor(CenterlineFrameIo& io,
                const std::map<int, Tracking::TrackPointQuality>& qMap,
                int wormId,
                int frame,
                int nPts,
                SingleState& outState)
{
    auto qIt = qMap.find(frame);
    if (qIt == qMap.end() ||
        qIt->second == Tracking::TrackPointQuality::Merged ||
        qIt->second == Tracking::TrackPointQuality::Lost) {
        return false;
    }
    const QMap<int, Tracking::DetectedBlob> blobs = io.getDetectedBlobsForFrame(frame);
    const auto bIt = blobs.constFind(wormId);
    if (bIt == blobs.constEnd() || !bIt->isValid || bIt->centerline.points.size() < 4) {
        return false;
    }
    std::vector<cv::Point2f> pts = bIt->centerline.points;
    if (static_cast<int>(pts.size()) != nPts) {
        pts = resamplePolylineVec(pts, nPts);
    }
    outState = makeAnchorState(pts);
    return true;
}

// Clamp an interpolated curve gently into the merged mask so any skipped gap
// frame still satisfies mask-containment and equal-arc-length hygiene.
std::vector<cv::Point2f> interpolateAndClamp(const std::vector<cv::Point2f>& a,
                                             const std::vector<cv::Point2f>& b,
                                             float alpha,
                                             const cv::Mat& mask,
                                             const cv::Rect& bounds,
                                             int nPts)
{
    const size_t n = std::min(a.size(), b.size());
    std::vector<cv::Point2f> out(n);
    for (size_t i = 0; i < n; ++i) {
        cv::Point2f p = a[i] * (1.f - alpha) + b[i] * alpha;
        // If p falls outside the merged mask, snap to nearest foreground pixel.
        if (!mask.empty()) {
            const int lx = static_cast<int>(std::lround(p.x)) - bounds.x;
            const int ly = static_cast<int>(std::lround(p.y)) - bounds.y;
            const bool inside = (lx >= 0 && ly >= 0 && lx < mask.cols && ly < mask.rows &&
                                 mask.at<uchar>(ly, lx) > 0);
            if (!inside) {
                float bestSq = std::numeric_limits<float>::max();
                cv::Point2f bestPt = p;
                for (int y = 0; y < mask.rows; ++y) {
                    const uchar* row = mask.ptr<uchar>(y);
                    for (int x = 0; x < mask.cols; ++x) {
                        if (row[x] == 0) {
                            continue;
                        }
                        const float vx = static_cast<float>(x + bounds.x);
                        const float vy = static_cast<float>(y + bounds.y);
                        const float dx = vx - p.x;
                        const float dy = vy - p.y;
                        const float sq = dx * dx + dy * dy;
                        if (sq < bestSq) {
                            bestSq = sq;
                            bestPt = cv::Point2f(vx, vy);
                        }
                    }
                }
                p = bestPt;
            }
        }
        out[i] = p;
    }
    return resamplePolylineVec(out, nPts);
}

bool hasSharpFold(const std::vector<cv::Point2f>& pts, float cosThreshold = -0.5f)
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
            return true;
        }
        if ((v1.x * v2.x + v1.y * v2.y) / (n1 * n2) < cosThreshold) {
            return true;
        }
    }
    return false;
}

float curveSpacingRatio(const std::vector<cv::Point2f>& pts)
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
    return (minSeg > 1e-5f) ? (maxSeg / minSeg) : std::numeric_limits<float>::infinity();
}

// Light endpoint-pinned Taubin smoothing followed by equal-arc-length
// resampling: removes 1-pixel Guo-Hall staircase kinks and guarantees uniform
// vertex spacing without shrinking body length.
std::vector<cv::Point2f> polishMergedCurve(const std::vector<cv::Point2f>& pts, int nPts)
{
    if (pts.size() < 3) {
        return resamplePolylineVec(pts, nPts);
    }
    std::vector<cv::Point2f> cur = resamplePolylineVec(pts, nPts);
    const size_t n = cur.size();
    constexpr float kLambda = 0.45f;
    constexpr float kMu = -0.47f;
    std::vector<cv::Point2f> next(n);
    for (int iter = 0; iter < 3; ++iter) {
        next.front() = cur.front();
        next.back() = cur.back();
        for (size_t i = 1; i + 1 < n; ++i) {
            const cv::Point2f lap = 0.5f * (cur[i - 1] + cur[i + 1]) - cur[i];
            next[i] = cur[i] + kLambda * lap;
        }
        cur.swap(next);
        next.front() = cur.front();
        next.back() = cur.back();
        for (size_t i = 1; i + 1 < n; ++i) {
            const cv::Point2f lap = 0.5f * (cur[i - 1] + cur[i + 1]) - cur[i];
            next[i] = cur[i] + kMu * lap;
        }
        cur.swap(next);
    }
    cur = resamplePolylineVec(cur, nPts);
    // If a sharp junction kink or clamped interpolation jump still leaves a
    // local fold or spacing spike, relax it gently and re-resample.
    for (int extra = 0; extra < 6 && (hasSharpFold(cur) || curveSpacingRatio(cur) > 2.0f); ++extra) {
        next.front() = cur.front();
        next.back() = cur.back();
        for (size_t i = 1; i + 1 < n; ++i) {
            next[i] = 0.25f * cur[i - 1] + 0.5f * cur[i] + 0.25f * cur[i + 1];
        }
        cur = resamplePolylineVec(next, nPts);
    }
    return cur;
}

std::vector<cv::Point2f> unitTangents(const std::vector<cv::Point2f>& pts)
{
    const size_t n = pts.size();
    std::vector<cv::Point2f> tang(n, cv::Point2f(1.f, 0.f));
    if (n < 2) {
        return tang;
    }
    for (size_t i = 0; i < n; ++i) {
        const cv::Point2f d = (i == 0)
                                  ? (pts[1] - pts[0])
                                  : ((i + 1 == n) ? (pts[n - 1] - pts[n - 2]) : (pts[i + 1] - pts[i - 1]));
        const float len = std::hypot(d.x, d.y);
        if (len > 1e-5f) {
            tang[i] = d * (1.f / len);
        } else if (i > 0) {
            tang[i] = tang[i - 1];
        }
    }
    return tang;
}

cv::Point2f curveCentroid(const std::vector<cv::Point2f>& pts)
{
    if (pts.empty()) {
        return cv::Point2f(0.f, 0.f);
    }
    cv::Point2f sum(0.f, 0.f);
    for (const cv::Point2f& p : pts) {
        sum += p;
    }
    return sum * (1.f / static_cast<float>(pts.size()));
}

// Phase M2: Dual-ridge lateral separation for parallel/side-by-side overlap
// segments inside thick merged ribbons (DT > 1.15 * meanR). Uses temporally
// consistent left-vs-right side voting from non-overlapping flanks and
// entry/exit anchors, then clamps every offset strictly inside the blob mask.
void separateParallelOverlaps(const std::vector<FrameCandidates>& frames,
                              std::vector<std::vector<cv::Point2f>>& outA,
                              std::vector<std::vector<cv::Point2f>>& outB,
                              bool hasIn,
                              const std::vector<cv::Point2f>& anchorInA,
                              const std::vector<cv::Point2f>& anchorInB,
                              bool hasOut,
                              const std::vector<cv::Point2f>& anchorOutA,
                              const std::vector<cv::Point2f>& anchorOutB,
                              float meanR)
{
    const int T = static_cast<int>(frames.size());
    if (T <= 0 || meanR <= 0.5f) {
        return;
    }

    const float overlapDistThresh = 1.45f * meanR;
    const float minDtForSplit = 1.15f * meanR;
    const float maxOffset = 0.85f * meanR;
    constexpr float kMinCosAlign = 0.65f;
    constexpr int kMinOverlapVerts = 4;

    struct FrameOverlapData {
        bool active = false;
        std::vector<cv::Point2f> nA;
        std::vector<float> magA;
        std::vector<cv::Point2f> dirB;
        std::vector<float> magB;
        float rawSideVote = 0.f;
    };

    std::vector<FrameOverlapData> perFrame(static_cast<size_t>(T));
    const cv::Point2f inDiff = hasIn ? (curveCentroid(anchorInA) - curveCentroid(anchorInB)) : cv::Point2f(0.f, 0.f);
    const cv::Point2f outDiff = hasOut ? (curveCentroid(anchorOutA) - curveCentroid(anchorOutB)) : cv::Point2f(0.f, 0.f);

    for (int t = 0; t < T; ++t) {
        const auto& ptsA = outA[static_cast<size_t>(t)];
        const auto& ptsB = outB[static_cast<size_t>(t)];
        const auto& fc = frames[static_cast<size_t>(t)];
        if (ptsA.size() < 4 || ptsB.size() < 4 || fc.dt.empty() || fc.mask.empty()) {
            continue;
        }

        const size_t nA = ptsA.size();
        const size_t nB = ptsB.size();
        const auto tangA = unitTangents(ptsA);
        const auto tangB = unitTangents(ptsB);

        FrameOverlapData fd;
        fd.nA.resize(nA);
        fd.magA.assign(nA, 0.f);
        fd.dirB.assign(nB, cv::Point2f(0.f, 0.f));
        fd.magB.assign(nB, 0.f);

        for (size_t i = 0; i < nA; ++i) {
            fd.nA[i] = cv::Point2f(-tangA[i].y, tangA[i].x);
        }

        int overlapCount = 0;
        cv::Point2f sumOverlapNormal(0.f, 0.f);
        float flankVote = 0.f;

        for (size_t i = 0; i < nA; ++i) {
            size_t bestJ = 0;
            float bestDist = std::numeric_limits<float>::max();
            for (size_t j = 0; j < nB; ++j) {
                const float d = static_cast<float>(cv::norm(ptsA[i] - ptsB[j]));
                if (d < bestDist) {
                    bestDist = d;
                    bestJ = j;
                }
            }
            const float cosAlign = std::abs(tangA[i].x * tangB[bestJ].x + tangA[i].y * tangB[bestJ].y);
            const float dtVal = sampleDtAt(fc.dt, fc.localBounds, ptsA[i]);
            if (bestDist < overlapDistThresh && cosAlign >= kMinCosAlign && dtVal > minDtForSplit) {
                const float alignW = std::clamp((cosAlign - kMinCosAlign) / (1.f - kMinCosAlign), 0.f, 1.f);
                const float proxW = std::clamp((overlapDistThresh - bestDist) / (0.65f * meanR), 0.f, 1.f);
                const float target = std::clamp(0.65f * (dtVal - meanR), 0.f, maxOffset);
                fd.magA[i] = target * alignW * proxW;
                if (fd.magA[i] > 0.15f) {
                    ++overlapCount;
                    sumOverlapNormal += fd.nA[i];
                }
            }
            // Vertices where A and B already have lateral separation vote for
            // which side (+nA vs -nA) Worm A naturally occupies.
            if (bestDist > 0.75f * meanR) {
                const cv::Point2f rel = ptsA[i] - ptsB[bestJ];
                const float signedSide = (rel.x * fd.nA[i].x + rel.y * fd.nA[i].y) / std::max(1.f, bestDist);
                flankVote += signedSide;
            }
        }

        if (overlapCount < kMinOverlapVerts) {
            continue;
        }

        // Compute symmetric push directions on B pointing opposite to A's normal.
        for (size_t j = 0; j < nB; ++j) {
            size_t bestI = 0;
            float bestDist = std::numeric_limits<float>::max();
            for (size_t i = 0; i < nA; ++i) {
                const float d = static_cast<float>(cv::norm(ptsB[j] - ptsA[i]));
                if (d < bestDist) {
                    bestDist = d;
                    bestI = i;
                }
            }
            const float cosAlign = std::abs(tangB[j].x * tangA[bestI].x + tangB[j].y * tangA[bestI].y);
            const float dtVal = sampleDtAt(fc.dt, fc.localBounds, ptsB[j]);
            if (bestDist < overlapDistThresh && cosAlign >= kMinCosAlign && dtVal > minDtForSplit) {
                const float alignW = std::clamp((cosAlign - kMinCosAlign) / (1.f - kMinCosAlign), 0.f, 1.f);
                const float proxW = std::clamp((overlapDistThresh - bestDist) / (0.65f * meanR), 0.f, 1.f);
                const float target = std::clamp(0.65f * (dtVal - meanR), 0.f, maxOffset);
                fd.dirB[j] = -fd.nA[bestI];
                fd.magB[j] = target * alignW * proxW;
            }
        }

        // Combine flank vote with boundary anchor side votes projected onto the
        // overlap zone's mean normal so fully collinear frames inherit consistent sides.
        float totalVote = flankVote;
        const float nNorm = std::hypot(sumOverlapNormal.x, sumOverlapNormal.y);
        if (nNorm > 1e-3f) {
            const cv::Point2f meanN = sumOverlapNormal * (1.f / nNorm);
            if (hasIn) {
                const float wIn = 6.0f / static_cast<float>(1 + t);
                const float dIn = std::max(1.f, static_cast<float>(cv::norm(inDiff)));
                totalVote += wIn * (inDiff.x * meanN.x + inDiff.y * meanN.y) / dIn;
            }
            if (hasOut) {
                const float wOut = 6.0f / static_cast<float>(1 + (T - 1 - t));
                const float dOut = std::max(1.f, static_cast<float>(cv::norm(outDiff)));
                totalVote += wOut * (outDiff.x * meanN.x + outDiff.y * meanN.y) / dOut;
            }
        }

        fd.active = true;
        fd.rawSideVote = totalVote;
        perFrame[static_cast<size_t>(t)] = std::move(fd);
    }

    // Temporally diffuse side votes across neighboring frames so side assignment
    // never chatters mid-slide.
    std::vector<float> smoothVote(static_cast<size_t>(T), 0.f);
    for (int t = 0; t < T; ++t) {
        smoothVote[static_cast<size_t>(t)] = perFrame[static_cast<size_t>(t)].rawSideVote;
    }
    for (int pass = 0; pass < 4; ++pass) {
        std::vector<float> next = smoothVote;
        for (int t = 0; t < T; ++t) {
            float acc = 0.5f * smoothVote[static_cast<size_t>(t)];
            float w = 0.5f;
            if (t > 0) {
                acc += 0.25f * smoothVote[static_cast<size_t>(t - 1)];
                w += 0.25f;
            }
            if (t + 1 < T) {
                acc += 0.25f * smoothVote[static_cast<size_t>(t + 1)];
                w += 0.25f;
            }
            next[static_cast<size_t>(t)] = acc / w;
        }
        smoothVote.swap(next);
    }

    auto applyClampedShift = [](std::vector<cv::Point2f>& pts,
                                const std::vector<cv::Point2f>& dirs,
                                const std::vector<float>& mags,
                                float sideSign,
                                const cv::Mat& dt,
                                const cv::Rect& bounds) {
        const size_t n = pts.size();
        // Smooth magnitudes along the curve for silky entry/exit taper.
        std::vector<float> sm = mags;
        for (int s = 0; s < 2; ++s) {
            std::vector<float> nxt = sm;
            for (size_t i = 1; i + 1 < n; ++i) {
                nxt[i] = 0.25f * sm[i - 1] + 0.5f * sm[i] + 0.25f * sm[i + 1];
            }
            sm.swap(nxt);
        }
        for (size_t i = 0; i < n; ++i) {
            if (sm[i] <= 0.1f) {
                continue;
            }
            const cv::Point2f delta = dirs[i] * (sideSign * sm[i]);
            // Binary-scale shift down until strictly inside the mask boundary.
            for (float scale : {1.0f, 0.75f, 0.5f, 0.25f}) {
                const cv::Point2f cand = pts[i] + delta * scale;
                if (sampleDtAt(dt, bounds, cand) >= 0.65f) {
                    pts[i] = cand;
                    break;
                }
            }
        }
    };

    for (int t = 0; t < T; ++t) {
        const auto& fd = perFrame[static_cast<size_t>(t)];
        if (!fd.active) {
            continue;
        }
        const float sideSign = (smoothVote[static_cast<size_t>(t)] >= 0.f) ? 1.f : -1.f;
        const auto& fc = frames[static_cast<size_t>(t)];
        applyClampedShift(outA[static_cast<size_t>(t)], fd.nA, fd.magA, sideSign, fc.dt, fc.localBounds);
        applyClampedShift(outB[static_cast<size_t>(t)], fd.dirB, fd.magB, sideSign, fc.dt, fc.localBounds);
    }
}

void writeMergedCenterline(CenterlineFrameIo& io,
                           int frame,
                           int wormId,
                           const std::vector<cv::Point2f>& pts,
                           bool needsReview,
                           const QString& reviewReason)
{
    QMap<int, Tracking::DetectedBlob> frameBlobs = io.getDetectedBlobsForFrame(frame);
    auto bIt = frameBlobs.find(wormId);
    if (bIt == frameBlobs.end() || !bIt->isValid) {
        return;
    }
    Tracking::DetectedBlob blob = bIt.value();
    blob.centerline.points = pts;
    blob.centerline.topology = Tracking::TopologyState::Merged;
    blob.centerline.hasCutPoint = false;
    blob.centerline.tipCandidates.clear();
    if (pts.size() >= 2) {
        Tracking::TipCandidate headTip;
        headTip.point = pts.front();
        headTip.source = Tracking::TipCandidate::Source::SkeletonEndpoint;
        Tracking::TipCandidate tailTip;
        tailTip.point = pts.back();
        tailTip.source = Tracking::TipCandidate::Source::SkeletonEndpoint;
        blob.centerline.tipCandidates = {headTip, tailTip};
        blob.centerline.headTipIdx = 0;
        blob.centerline.tailTipIdx = 1;
    } else {
        blob.centerline.headTipIdx = -1;
        blob.centerline.tailTipIdx = -1;
    }
    blob.centerline.needsReview = needsReview;
    blob.centerline.reviewReason = needsReview ? reviewReason : QString();
    io.setDetectedBlobForFrame(frame, wormId, blob);
}

} // namespace

MergePassResult resolveMergedCenterlines(
    const std::vector<MergeWormInfo>& worms,
    CenterlineFrameIo& io,
    const MergePassConfig& config)
{
    MergePassResult result;
    if (worms.size() < 2) {
        return result;
    }

    const int nPts = std::max(4, config.nPts);

    std::map<int, MergeWormInfo> infoById;
    std::map<int, std::map<int, Tracking::TrackPointQuality>> qualityByWF;
    std::map<int, MotionScale> scaleById;

    for (const MergeWormInfo& w : worms) {
        infoById[w.wormId] = w;
        if (!w.sortedPoints) {
            continue;
        }
        std::map<int, Tracking::DetectedBlob> cleanBlobs;
        for (const Tracking::TrackPoint& tp : *w.sortedPoints) {
            qualityByWF[w.wormId][tp.frameNumber] = tp.quality;
            if (tp.quality == Tracking::TrackPointQuality::Single) {
                const QMap<int, Tracking::DetectedBlob> fb = io.getDetectedBlobsForFrame(tp.frameNumber);
                const auto bIt = fb.constFind(w.wormId);
                if (bIt != fb.constEnd() && bIt->isValid) {
                    cleanBlobs[tp.frameNumber] = bIt.value();
                }
            }
        }
        scaleById[w.wormId] = calibrateMotionScale(w, cleanBlobs, config.fps);
    }

    const std::vector<MergeSpan> spans = extractTrueMergeSpans(worms, io);

    for (const MergeSpan& span : spans) {
        ++result.spansProcessed;

        if (span.wormIds.size() > 2) {
            // Phase M3: 3+ worm pileup fallback. Estimate each worm that has
            // both settled entry and exit anchors via mask-clamped bidirectional
            // interpolation and mark every frame for review.
            std::vector<int> anchoredWorms;
            std::map<int, SingleState> inAnchors;
            std::map<int, SingleState> outAnchors;
            float anchoredAreaSum = 0.f;
            for (int wid : span.wormIds) {
                SingleState inS, outS;
                if (loadAnchor(io, qualityByWF[wid], wid, span.fStart() - 1, nPts, inS) &&
                    loadAnchor(io, qualityByWF[wid], wid, span.fEnd() + 1, nPts, outS)) {
                    anchoredWorms.push_back(wid);
                    inAnchors[wid] = std::move(inS);
                    outAnchors[wid] = std::move(outS);
                    anchoredAreaSum += infoById[wid].refArea;
                }
            }
            if (anchoredWorms.empty()) {
                ++result.spansSkippedUnsupported;
                result.log << QStringLiteral("Pass 4: skipped %1-worm merge f=%2-%3 (no two-sided worm anchors)")
                                  .arg(span.wormIds.size()).arg(span.fStart()).arg(span.fEnd());
                continue;
            }
            std::vector<float> pileupAreaRatios;
            std::vector<Tracking::DetectedBlob> pileupBlobs;
            pileupBlobs.reserve(span.frames.size());
            for (int f : span.frames) {
                const QMap<int, Tracking::DetectedBlob> fb = io.getDetectedBlobsForFrame(f);
                const Tracking::DetectedBlob b = fb.value(span.wormIds[0]);
                pileupBlobs.push_back(b);
                if (anchoredAreaSum > 1.f && b.isValid) {
                    pileupAreaRatios.push_back(static_cast<float>(b.area) / anchoredAreaSum);
                }
            }
            const float medPileupAreaRatio = medianOf(pileupAreaRatios);
            if (anchoredAreaSum > 1.f && medPileupAreaRatio < config.minAreaRatio) {
                ++result.spansSkippedDegenerate;
                continue;
            }
            const int T3 = static_cast<int>(span.frames.size());
            const QString pileupReason = QStringLiteral("merge estimate interpolated (%1-worm pileup)")
                                             .arg(span.wormIds.size());
            for (int t = 0; t < T3; ++t) {
                const int f = span.frames[static_cast<size_t>(t)];
                cv::Mat mask;
                const cv::Rect bounds = buildCenterlineMask(pileupBlobs[static_cast<size_t>(t)], mask);
                if (mask.empty()) {
                    continue;
                }
                const float alpha = static_cast<float>(t + 1) / static_cast<float>(T3 + 1);
                for (int wid : anchoredWorms) {
                    const auto est = polishMergedCurve(
                        interpolateAndClamp(inAnchors[wid].pts, outAnchors[wid].pts, alpha, mask, bounds, nPts),
                        nPts);
                    writeMergedCenterline(io, f, wid, est, /*needsReview=*/true, pileupReason);
                    result.reviewByWorm[wid].emplace_back(f, pileupReason);
                }
                ++result.framesResolved;
            }
            ++result.spansResolvedMultiWorm;
            result.log << QStringLiteral("Pass 4: interpolated %1/%2 anchored worms in %3-worm pileup f=%4-%5 (%6 frames)")
                              .arg(anchoredWorms.size()).arg(span.wormIds.size())
                              .arg(span.wormIds.size()).arg(span.fStart()).arg(span.fEnd()).arg(T3);
            continue;
        }

        if (span.wormIds.size() != 2) {
            ++result.spansSkippedUnsupported;
            continue;
        }

        const int wA = span.wormIds[0];
        const int wB = span.wormIds[1];
        const MergeWormInfo& infoA = infoById[wA];
        const MergeWormInfo& infoB = infoById[wB];

        if (infoA.refLength <= 5.f || infoB.refLength <= 5.f) {
            ++result.spansSkippedDegenerate;
            continue;
        }

        // Check self-calibrated area ratio guard against ROI-edge single-worm false merges.
        const float sumArea = infoA.refArea + infoB.refArea;
        std::vector<float> areaRatios;
        areaRatios.reserve(span.frames.size());
        std::vector<Tracking::DetectedBlob> spanBlobs;
        spanBlobs.reserve(span.frames.size());
        for (int f : span.frames) {
            const QMap<int, Tracking::DetectedBlob> fb = io.getDetectedBlobsForFrame(f);
            const Tracking::DetectedBlob b = fb.value(wA);
            spanBlobs.push_back(b);
            if (sumArea > 1.f && b.isValid) {
                areaRatios.push_back(static_cast<float>(b.area) / sumArea);
            }
        }
        const float medAreaRatio = medianOf(areaRatios);
        if (sumArea > 1.f && medAreaRatio < config.minAreaRatio) {
            ++result.spansSkippedDegenerate;
            result.log << QStringLiteral("Pass 4: skipped degenerate merge [%1,%2] f=%3-%4 (areaRatio=%5 < %6)")
                              .arg(wA).arg(wB).arg(span.fStart()).arg(span.fEnd())
                              .arg(medAreaRatio, 0, 'f', 2).arg(config.minAreaRatio, 0, 'f', 2);
            continue;
        }

        SingleState anchorInA, anchorInB, anchorOutA, anchorOutB;
        const bool hasIn = loadAnchor(io, qualityByWF[wA], wA, span.fStart() - 1, nPts, anchorInA) &&
                           loadAnchor(io, qualityByWF[wB], wB, span.fStart() - 1, nPts, anchorInB);
        const bool hasOut = loadAnchor(io, qualityByWF[wA], wA, span.fEnd() + 1, nPts, anchorOutA) &&
                            loadAnchor(io, qualityByWF[wB], wB, span.fEnd() + 1, nPts, anchorOutB);
        if (!hasIn && !hasOut) {
            ++result.spansSkippedUnsupported;
            result.log << QStringLiteral("Pass 4: skipped unanchored merge [%1,%2] f=%3-%4")
                              .arg(wA).arg(wB).arg(span.fStart()).arg(span.fEnd());
            continue;
        }

        const int T = static_cast<int>(span.frames.size());
        std::vector<FrameCandidates> frames;
        frames.reserve(static_cast<size_t>(T));

        for (int t = 0; t < T; ++t) {
            // Build per-frame hint points from available entry/exit anchors so
            // hidden ends near contact/split boundaries have skeleton forced nodes.
            std::vector<cv::Point2f> hints;
            if (hasIn && (t < 6 || !hasOut)) {
                hints.push_back(anchorInA.pts.front());
                hints.push_back(anchorInA.pts.back());
                hints.push_back(anchorInB.pts.front());
                hints.push_back(anchorInB.pts.back());
            }
            if (hasOut && (T - 1 - t < 6 || !hasIn)) {
                hints.push_back(anchorOutA.pts.front());
                hints.push_back(anchorOutA.pts.back());
                hints.push_back(anchorOutB.pts.front());
                hints.push_back(anchorOutB.pts.back());
            }
            if (hasIn && hasOut) {
                const float alpha = static_cast<float>(t + 1) / static_cast<float>(T + 1);
                hints.push_back(anchorInA.pts.front() * (1.f - alpha) + anchorOutA.pts.front() * alpha);
                hints.push_back(anchorInA.pts.back() * (1.f - alpha) + anchorOutA.pts.back() * alpha);
                hints.push_back(anchorInB.pts.front() * (1.f - alpha) + anchorOutB.pts.front() * alpha);
                hints.push_back(anchorInB.pts.back() * (1.f - alpha) + anchorOutB.pts.back() * alpha);
            }
            frames.push_back(buildFrameCandidates(
                span.frames[static_cast<size_t>(t)], spanBlobs[static_cast<size_t>(t)],
                infoA, infoB, hints, nPts));
        }

        const MotionScale& scaleA = scaleById[wA];
        const MotionScale& scaleB = scaleById[wB];
        const int maxSkip = std::max(0, config.maxSkipFrames);

        auto jointTrans = [&](const SingleState& a1, const SingleState& b1,
                              const SingleState& a2, const SingleState& b2,
                              int dtFrames) -> float {
            return singleTransitionCost(a1, a2, dtFrames, scaleA) +
                   singleTransitionCost(b1, b2, dtFrames, scaleB);
        };

        // Viterbi DP across t = 0 .. T-1 with optional frame skips up to maxSkip.
        constexpr float kInf = std::numeric_limits<float>::infinity();
        std::vector<std::vector<float>> dp(static_cast<size_t>(T));
        std::vector<std::vector<int>> prevT(static_cast<size_t>(T));
        std::vector<std::vector<int>> prevP(static_cast<size_t>(T));

        for (int t = 0; t < T; ++t) {
            const size_t nP = frames[static_cast<size_t>(t)].pairs.size();
            dp[static_cast<size_t>(t)].assign(nP, kInf);
            prevT[static_cast<size_t>(t)].assign(nP, -1);
            prevP[static_cast<size_t>(t)].assign(nP, -1);

            for (size_t p = 0; p < nP; ++p) {
                const JointPair& jp = frames[static_cast<size_t>(t)].pairs[p];
                const SingleState& sA = frames[static_cast<size_t>(t)].statesA[static_cast<size_t>(jp.idxA)];
                const SingleState& sB = frames[static_cast<size_t>(t)].statesB[static_cast<size_t>(jp.idxB)];

                float bestCost = kInf;
                int bestPT = -1;
                int bestPP = -1;

                // Option 1: enter directly from left anchor (t == 0 or skipping 0..t-1).
                if (t <= maxSkip) {
                    const float skipPen = kSkipFrameCost * static_cast<float>(t);
                    const float entryCost = hasIn
                        ? jointTrans(anchorInA, anchorInB, sA, sB, t + 1)
                        : 0.f;
                    const float cand = skipPen + entryCost + jp.pairUnary;
                    if (cand < bestCost) {
                        bestCost = cand;
                        bestPT = -1;
                        bestPP = -1;
                    }
                }

                // Option 2: transition from an earlier resolved frame pt in [t-1-maxSkip .. t-1].
                const int minPt = std::max(0, t - 1 - maxSkip);
                for (int pt = minPt; pt < t; ++pt) {
                    const int dtFrames = t - pt;
                    const float skipPen = kSkipFrameCost * static_cast<float>(dtFrames - 1);
                    const auto& prevFrame = frames[static_cast<size_t>(pt)];
                    const auto& prevDp = dp[static_cast<size_t>(pt)];
                    for (size_t pp = 0; pp < prevFrame.pairs.size(); ++pp) {
                        if (!std::isfinite(prevDp[pp])) {
                            continue;
                        }
                        const JointPair& pjp = prevFrame.pairs[pp];
                        const SingleState& pA = prevFrame.statesA[static_cast<size_t>(pjp.idxA)];
                        const SingleState& pB = prevFrame.statesB[static_cast<size_t>(pjp.idxB)];
                        const float cand = prevDp[pp] + skipPen +
                                           jointTrans(pA, pB, sA, sB, dtFrames) + jp.pairUnary;
                        if (cand < bestCost) {
                            bestCost = cand;
                            bestPT = pt;
                            bestPP = static_cast<int>(pp);
                        }
                    }
                }

                dp[static_cast<size_t>(t)][p] = bestCost;
                prevT[static_cast<size_t>(t)][p] = bestPT;
                prevP[static_cast<size_t>(t)][p] = bestPP;
            }
        }

        // Terminate at right anchor (allowing up to maxSkip trailing skipped frames).
        float bestTotal = kInf;
        int endT = -1;
        int endP = -1;
        const int minEndT = std::max(0, T - 1 - maxSkip);
        for (int t = minEndT; t < T; ++t) {
            const int tailSkips = (T - 1) - t;
            const float skipPen = kSkipFrameCost * static_cast<float>(tailSkips);
            const auto& fc = frames[static_cast<size_t>(t)];
            for (size_t p = 0; p < fc.pairs.size(); ++p) {
                if (!std::isfinite(dp[static_cast<size_t>(t)][p])) {
                    continue;
                }
                const JointPair& jp = fc.pairs[p];
                const SingleState& sA = fc.statesA[static_cast<size_t>(jp.idxA)];
                const SingleState& sB = fc.statesB[static_cast<size_t>(jp.idxB)];
                const float exitCost = hasOut
                    ? jointTrans(sA, sB, anchorOutA, anchorOutB, tailSkips + 1)
                    : 0.f;
                const float total = dp[static_cast<size_t>(t)][p] + skipPen + exitCost;
                if (total < bestTotal) {
                    bestTotal = total;
                    endT = t;
                    endP = static_cast<int>(p);
                }
            }
        }

        if (!std::isfinite(bestTotal) || endT < 0) {
            result.log << QStringLiteral("Pass 4: DP failed for [%1,%2] f=%3-%4 (no feasible chain)")
                              .arg(wA).arg(wB).arg(span.fStart()).arg(span.fEnd());
            continue;
        }

        // Phase M3: Non-destructive tracker ID-swap check when both anchors exist.
        // Reuses the already-computed DP terminal states against the swapped exit
        // pairing (A_in -> B_out, B_in -> A_out) without mutating worm identities.
        bool suspectedSwap = false;
        QString swapReviewReason;
        if (hasIn && hasOut) {
            float bestSwappedTotal = kInf;
            float bestSwappedExit = kInf;
            float chosenNormalExit = kInf;
            {
                const int tailSkips = (T - 1) - endT;
                const auto& fc = frames[static_cast<size_t>(endT)];
                const JointPair& jp = fc.pairs[static_cast<size_t>(endP)];
                const SingleState& sA = fc.statesA[static_cast<size_t>(jp.idxA)];
                const SingleState& sB = fc.statesB[static_cast<size_t>(jp.idxB)];
                chosenNormalExit = jointTrans(sA, sB, anchorOutA, anchorOutB, tailSkips + 1);
            }
            for (int t = minEndT; t < T; ++t) {
                const int tailSkips = (T - 1) - t;
                const float skipPen = kSkipFrameCost * static_cast<float>(tailSkips);
                const auto& fc = frames[static_cast<size_t>(t)];
                for (size_t p = 0; p < fc.pairs.size(); ++p) {
                    if (!std::isfinite(dp[static_cast<size_t>(t)][p])) {
                        continue;
                    }
                    const JointPair& jp = fc.pairs[p];
                    const SingleState& sA = fc.statesA[static_cast<size_t>(jp.idxA)];
                    const SingleState& sB = fc.statesB[static_cast<size_t>(jp.idxB)];
                    const float exitSwapped = jointTrans(sA, sB, anchorOutB, anchorOutA, tailSkips + 1);
                    const float totalSwapped = dp[static_cast<size_t>(t)][p] + skipPen + exitSwapped;
                    if (totalSwapped < bestSwappedTotal) {
                        bestSwappedTotal = totalSwapped;
                        bestSwappedExit = exitSwapped;
                    }
                }
            }
            constexpr float kMinSwapMargin = 12.0f;
            if (std::isfinite(bestSwappedTotal) &&
                bestSwappedTotal + kMinSwapMargin < bestTotal &&
                (bestTotal - bestSwappedTotal) > 0.20f * bestTotal &&
                bestSwappedExit < 0.60f * chosenNormalExit) {
                suspectedSwap = true;
                result.suspectedIdSwaps.push_back(
                    {wA, wB, span.fStart(), span.fEnd(), bestTotal, bestSwappedTotal});
                swapReviewReason = QStringLiteral(
                    "potential tracker ID swap across merge [%1,%2] f=%3-%4 (swapped cost %5 vs normal %6)")
                    .arg(wA).arg(wB).arg(span.fStart()).arg(span.fEnd())
                    .arg(bestSwappedTotal, 0, 'f', 1).arg(bestTotal, 0, 'f', 1);
                result.log << QStringLiteral("Pass 4: ") + swapReviewReason;
            }
        }

        // Backtrack chosen pair index per frame (-1 for skipped frames).
        std::vector<int> chosenPair(static_cast<size_t>(T), -1);
        int curT = endT;
        int curP = endP;
        while (curT >= 0 && curP >= 0) {
            chosenPair[static_cast<size_t>(curT)] = curP;
            const int nt = prevT[static_cast<size_t>(curT)][static_cast<size_t>(curP)];
            const int np = prevP[static_cast<size_t>(curT)][static_cast<size_t>(curP)];
            curT = nt;
            curP = np;
        }

        // Extract curves for resolved frames, then fill any skipped interior frames
        // via mask-clamped linear interpolation between nearest resolved neighbors.
        std::vector<std::vector<cv::Point2f>> outA(static_cast<size_t>(T));
        std::vector<std::vector<cv::Point2f>> outB(static_cast<size_t>(T));
        std::vector<bool> wasSkipped(static_cast<size_t>(T), false);
        std::vector<float> stepCosts(static_cast<size_t>(T), 0.f);

        for (int t = 0; t < T; ++t) {
            const int p = chosenPair[static_cast<size_t>(t)];
            if (p >= 0) {
                const JointPair& jp = frames[static_cast<size_t>(t)].pairs[static_cast<size_t>(p)];
                outA[static_cast<size_t>(t)] = frames[static_cast<size_t>(t)].statesA[static_cast<size_t>(jp.idxA)].pts;
                outB[static_cast<size_t>(t)] = frames[static_cast<size_t>(t)].statesB[static_cast<size_t>(jp.idxB)].pts;
                stepCosts[static_cast<size_t>(t)] = jp.pairUnary;
            } else {
                wasSkipped[static_cast<size_t>(t)] = true;
            }
        }

        for (int t = 0; t < T; ++t) {
            if (!wasSkipped[static_cast<size_t>(t)]) {
                continue;
            }
            int l = t - 1;
            while (l >= 0 && wasSkipped[static_cast<size_t>(l)]) {
                --l;
            }
            int r = t + 1;
            while (r < T && wasSkipped[static_cast<size_t>(r)]) {
                ++r;
            }
            const std::vector<cv::Point2f>* leftA = (l >= 0) ? &outA[static_cast<size_t>(l)] : (hasIn ? &anchorInA.pts : nullptr);
            const std::vector<cv::Point2f>* leftB = (l >= 0) ? &outB[static_cast<size_t>(l)] : (hasIn ? &anchorInB.pts : nullptr);
            const std::vector<cv::Point2f>* rightA = (r < T) ? &outA[static_cast<size_t>(r)] : (hasOut ? &anchorOutA.pts : nullptr);
            const std::vector<cv::Point2f>* rightB = (r < T) ? &outB[static_cast<size_t>(r)] : (hasOut ? &anchorOutB.pts : nullptr);

            const auto& fc = frames[static_cast<size_t>(t)];
            if (leftA && rightA && leftB && rightB) {
                const int leftPos = (l >= 0) ? l : -1;
                const int rightPos = (r < T) ? r : T;
                const float alpha = static_cast<float>(t - leftPos) / static_cast<float>(rightPos - leftPos);
                outA[static_cast<size_t>(t)] = interpolateAndClamp(*leftA, *rightA, alpha, fc.mask, fc.localBounds, nPts);
                outB[static_cast<size_t>(t)] = interpolateAndClamp(*leftB, *rightB, alpha, fc.mask, fc.localBounds, nPts);
            } else if (leftA && leftB) {
                outA[static_cast<size_t>(t)] = interpolateAndClamp(*leftA, *leftA, 0.f, fc.mask, fc.localBounds, nPts);
                outB[static_cast<size_t>(t)] = interpolateAndClamp(*leftB, *leftB, 0.f, fc.mask, fc.localBounds, nPts);
            } else if (rightA && rightB) {
                outA[static_cast<size_t>(t)] = interpolateAndClamp(*rightA, *rightA, 0.f, fc.mask, fc.localBounds, nPts);
                outB[static_cast<size_t>(t)] = interpolateAndClamp(*rightB, *rightB, 0.f, fc.mask, fc.localBounds, nPts);
            }
        }

        // Phase M2: separate parallel side-by-side overlapping segments along
        // local normals inside thick regions of the merged mask.
        const float spanMeanR = 0.5f * (infoA.halfWidth + infoB.halfWidth);
        separateParallelOverlaps(frames, outA, outB,
                                 hasIn, anchorInA.pts, anchorInB.pts,
                                 hasOut, anchorOutA.pts, anchorOutB.pts,
                                 spanMeanR);

        // Write resolved centerlines back to storage, preserving TopologyState::Merged.
        int resolvedInSpan = 0;
        const int deepInteriorFrames = std::max(8, static_cast<int>(std::lround(config.fps * 3.0)));
        for (int t = 0; t < T; ++t) {
            if (outA[static_cast<size_t>(t)].size() < 2 || outB[static_cast<size_t>(t)].size() < 2) {
                continue;
            }
            const int f = span.frames[static_cast<size_t>(t)];
            const int distFromAnchor = std::min(hasIn ? (t + 1) : T, hasOut ? (T - t) : T);
            bool flagReview = false;
            QString reason;
            if (suspectedSwap && t == T - 1) {
                flagReview = true;
                reason = swapReviewReason;
            } else if (wasSkipped[static_cast<size_t>(t)]) {
                flagReview = true;
                reason = QStringLiteral("merge estimate interpolated across skipped frame");
            } else if (stepCosts[static_cast<size_t>(t)] > kHighFrameCostThreshold) {
                flagReview = true;
                reason = QStringLiteral("merge estimate high joint cost (%1)")
                             .arg(stepCosts[static_cast<size_t>(t)], 0, 'f', 1);
            } else if (distFromAnchor > deepInteriorFrames &&
                       stepCosts[static_cast<size_t>(t)] > 0.70f * kHighFrameCostThreshold) {
                flagReview = true;
                reason = QStringLiteral("merge estimate low confidence (deep interior of long merge)");
            }

            writeMergedCenterline(io, f, wA, polishMergedCurve(outA[static_cast<size_t>(t)], nPts), flagReview, reason);
            writeMergedCenterline(io, f, wB, polishMergedCurve(outB[static_cast<size_t>(t)], nPts), flagReview, reason);
            if (flagReview) {
                result.reviewByWorm[wA].emplace_back(f, reason);
                result.reviewByWorm[wB].emplace_back(f, reason);
            }
            ++resolvedInSpan;
        }

        if (resolvedInSpan > 0) {
            ++result.spansResolved;
            result.framesResolved += resolvedInSpan;
            result.log << QStringLiteral("Pass 4: resolved merge [%1,%2] f=%3-%4 (%5/%6 frames, totalCost=%7)")
                              .arg(wA).arg(wB).arg(span.fStart()).arg(span.fEnd())
                              .arg(resolvedInSpan).arg(T).arg(bestTotal, 0, 'f', 1);
        }
    }

    return result;
}

} // namespace Centerline
