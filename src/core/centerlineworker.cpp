#include "centerlineworker.h"
#include "centerlinemerge.h"
#include "centerlineprocessor.h"
#include "centerlinetrack.h"
#include "../debug/debugdatastore.h"
#include "../debug/debugrecords.h"
#include "../data/trackingcommon.h"
#include "../utils/debugutils.h"
#include "../utils/loggingcategories.h"
#include <QDebug>
#include <QMutexLocker>
#include <QSet>
#include <algorithm>
#include <cmath>
#include <functional>
#include <map>

// Clean frames an island needs, in seconds, before it anchors a contact bridge.
static constexpr double kMinIslandSeconds = 1.0;

// ── Pass 3: name head and tail once per continuity chain ────────────────────
//
// processTrackContinuity() leaves each chain internally consistent: its clean
// frames, bridged contacts and short clean runs all agree on which physical end
// is which. These passes only decide which end of a chain is the head, using
// the chain's clean frames as evidence, and flip the whole chain as a unit, so
// a contact frame can never disagree with its neighbours afterwards.

namespace {

struct ChainDecision {
    bool decided = false;      // head/tail naming settled
    bool flipped = false;      // reversed since processTrackContinuity
    QStringList notes;
};

struct CleanFrame {
    int frame;
    cv::Point2f centroid;
    const Tracking::DetectedBlob* blob;   // valid while `store` below lives
};

// Clean frames of one chain with a usable centerline and both roles assigned.
std::vector<CleanFrame> cleanFramesOf(const std::vector<int>& chain,
                                      const std::map<int, Tracking::DetectedBlob>& store,
                                      const std::map<int, cv::Point2f>& centroids)
{
    std::vector<CleanFrame> out;
    for (int f : chain) {
        auto it = store.find(f);
        if (it == store.end()) continue;
        const auto& cl = it->second.centerline;
        if (cl.topology != Tracking::TopologyState::Clean || cl.points.size() < 4) continue;
        if (cl.headTipIdx < 0 || cl.tailTipIdx < 0) continue;
        auto c = centroids.find(f);
        if (c == centroids.end()) continue;
        out.push_back({f, c->second, &it->second});
    }
    return out;
}

void flipChain(Centerline::CenterlineFrameIo& io, int wormId, const std::vector<int>& chain,
               const QString& reason, QList<int>& flipped)
{
    for (int f : chain) {
        Centerline::reverseStoredFrame(io, wormId, f, reason);
        flipped.append(f);
    }
}

std::map<int, Tracking::DetectedBlob> loadChainBlobs(Centerline::CenterlineFrameIo& io, int wormId,
                                                    const std::vector<std::vector<int>>& chains)
{
    std::map<int, Tracking::DetectedBlob> store;
    for (const auto& chain : chains)
        for (int f : chain) {
            const QMap<int, Tracking::DetectedBlob> blobs = io.getDetectedBlobsForFrame(f);
            if (blobs.contains(wormId)) store[f] = blobs[wormId];
        }
    return store;
}

} // namespace

// Motion: over consecutive clean frames, a crawling worm advances tangentially
// along its own body curve toward the head (even when bent in a C/S/U posture).
// Accumulate distance-weighted tangential advance along interior centerline
// vertices; gate by at least 1 s of clean frames, meaningful net travel
// (>= 0.5 body lengths), and minority direction <= maxReversalFraction.
static QList<int> refineChainsByMotion(Centerline::CenterlineFrameIo& io,
                                       int wormId,
                                       const std::map<int, cv::Point2f>& centroids,
                                       const std::vector<std::vector<int>>& chains,
                                       double fps,
                                       float refLength,
                                       float maxReversalFraction,
                                       std::vector<ChainDecision>& decisions)
{
    QList<int> flipped;
    static constexpr double kMinChainSeconds = 1.0;
    const int minFrames = std::max(3, static_cast<int>(std::lround(fps * kMinChainSeconds)));
    const std::map<int, Tracking::DetectedBlob> store = loadChainBlobs(io, wormId, chains);

    for (size_t c = 0; c < chains.size(); ++c) {
        const std::vector<CleanFrame> clean = cleanFramesOf(chains[c], store, centroids);
        if (static_cast<int>(clean.size()) < minFrames) {
            decisions[c].notes << QStringLiteral("motion: %1 clean frames, need %2")
                                      .arg(clean.size()).arg(minFrames);
            continue;
        }
        float chainLen = refLength;
        if (chainLen <= 1e-3f) {
            std::vector<float> lens;
            lens.reserve(clean.size());
            for (const CleanFrame& cf : clean) {
                lens.push_back(Centerline::arcLength(cf.blob->centerline.points));
            }
            std::nth_element(lens.begin(), lens.begin() + lens.size() / 2, lens.end());
            chainLen = std::max(10.f, lens[lens.size() / 2]);
        }
        const float minStepPx = std::max(0.25f, 0.008f * chainLen);
        float fwdDist = 0.f, revDist = 0.f;
        for (size_t i = 1; i < clean.size(); ++i) {
            if (clean[i].frame != clean[i - 1].frame + 1) continue;
            const auto& prevPts = clean[i - 1].blob->centerline.points;
            const auto& curPts  = clean[i].blob->centerline.points;
            float tanStep = 0.f;
            if (prevPts.size() == curPts.size() && prevPts.size() >= 4) {
                // Tangential crawling velocity averaged along the body interior:
                // forward tangent at k points from k+1 toward k-1 (toward front=head).
                float sumTan = 0.f;
                int count = 0;
                for (size_t k = 1; k + 1 < prevPts.size(); ++k) {
                    const cv::Point2f tang = prevPts[k - 1] - prevPts[k + 1];
                    const float tLen = std::hypot(tang.x, tang.y);
                    if (tLen < 1e-3f) continue;
                    const cv::Point2f disp = curPts[k] - prevPts[k];
                    sumTan += (disp.x * tang.x + disp.y * tang.y) / tLen;
                    ++count;
                }
                if (count > 0) tanStep = sumTan / static_cast<float>(count);
            } else {
                const cv::Point2f motion = clean[i].centroid - clean[i - 1].centroid;
                const cv::Point2f axis = prevPts.front() - prevPts.back();
                const float aLen = std::hypot(axis.x, axis.y);
                if (aLen >= 2.f) {
                    tanStep = (motion.x * axis.x + motion.y * axis.y) / aLen;
                }
            }
            if (std::abs(tanStep) < minStepPx) continue;
            if (tanStep > 0.f) fwdDist += tanStep; else revDist -= tanStep;
        }
        const float totalDist = fwdDist + revDist;
        const float minTravelPx = 0.5f * chainLen;
        if (totalDist < minTravelPx) {
            decisions[c].notes << QStringLiteral("motion: travel %1 px < %2 px (0.5 L)")
                                      .arg(totalDist, 0, 'f', 1).arg(minTravelPx, 0, 'f', 1);
            continue;
        }
        const float minority = std::min(fwdDist, revDist) / totalDist;
        const float netDist = std::abs(fwdDist - revDist);
        const int longChainMinFrames = std::max(minFrames, static_cast<int>(std::lround(fps * 5.0)));
        // Long chains (>= 5 s with >= 3 L travel and >= 1.5 L net progress) often
        // contain normal chemotaxis reversal bouts (25-35%); allow a slightly wider
        // minority ceiling when cumulative forward dominance is overwhelming.
        const float effectiveMaxRev =
            (static_cast<int>(clean.size()) >= longChainMinFrames &&
             totalDist >= 3.0f * chainLen &&
             netDist >= 1.5f * chainLen)
                ? std::max(maxReversalFraction, 0.38f)
                : maxReversalFraction;
        if (minority > effectiveMaxRev) {
            decisions[c].notes << QStringLiteral("motion: reversal fraction %1 > %2")
                                      .arg(minority, 0, 'f', 2).arg(effectiveMaxRev, 0, 'f', 2);
            continue;
        }
        decisions[c].decided = true;
        const bool flip = fwdDist < revDist;
        decisions[c].flipped = flip;
        if (flip) flipChain(io, wormId, chains[c], QStringLiteral("motion: chain's back end leads"), flipped);
        YAWT_INFO(lcCoreCenterlineWorker)
            << QStringLiteral("Worm %1 chain [%2–%3] (%4 clean frames): motion net=%5 px travel=%6 px reversalFrac=%7 flip=%8")
                   .arg(wormId).arg(chains[c].front()).arg(chains[c].back()).arg(clean.size())
                   .arg(fwdDist - revDist, 0, 'f', 1).arg(totalDist, 0, 'f', 1)
                   .arg(minority, 0, 'f', 3).arg(flip ? "yes" : "no");
    }
    return flipped;
}

// ── Geometry & foraging-based head/tail naming ──────────────────────────────
//
// Five per-tip statistics:
//   A – contour asymmetry at the tip apex (head tends to be more symmetric)
//   B – local centerline curvature variance near the tip (head is more flexible)
//   C – |signed tip curvature| from TipCandidate
//   D – local perpendicular tip width/taper (blunter head vs tapered tail)
//   E – lateral tip sweep / foraging amplitude perpendicular to body axis
//       relative to body midpoint on consecutive clean frames
//
// Cohen's d (threshold 0.35, min 15 frames) over motion-decided chains selects
// which statistics distinguish this worm's head from its tail; undecided chains
// are then scored by a Cohen's-d-weighted standardized difference so stronger
// discriminators outweigh marginal ones and ties are avoided.

struct TipGeomFeatures {
    float asymmetry    = 0.f;
    float curvVar      = 0.f;
    float curvature    = 0.f;
    float width        = 0.f;
    float lateralSweep = 0.f;
    bool  hasSweep     = false;
    cv::Point2f bodyAxis{0.f, 0.f};
    bool  valid        = false;
};

static TipGeomFeatures computeTipGeomFeatures(
    const Tracking::DetectedBlob& blob,
    int tipIdx,
    bool isFront)
{
    TipGeomFeatures result;
    if (tipIdx < 0 || tipIdx >= static_cast<int>(blob.centerline.tipCandidates.size())) return result;
    if (blob.centerline.points.size() < 4) return result;
    if (blob.contourPoints.size() < 6)    return result;

    const cv::Point2f tipPoint = blob.centerline.tipCandidates[tipIdx].point;
    const auto& cl     = blob.centerline.points;
    const auto& contour = blob.contourPoints;
    const int   N      = static_cast<int>(contour.size());

    // Features C & D
    result.curvature = std::abs(blob.centerline.tipCandidates[tipIdx].curvature);
    result.width     = blob.centerline.tipCandidates[tipIdx].width;

    // Inward body axis from tip (averaged over a few points to smooth noise)
    cv::Point2f bodyAxis;
    if (isFront) {
        bodyAxis = cl[std::min(3, static_cast<int>(cl.size()) - 1)] - cl[0];
    } else {
        int last = static_cast<int>(cl.size()) - 1;
        bodyAxis = cl[std::max(0, last - 3)] - cl[last];
    }
    const float axisLen = std::hypot(bodyAxis.x, bodyAxis.y);
    if (axisLen < 1.f) return result;
    bodyAxis.x /= axisLen;
    bodyAxis.y /= axisLen;
    result.bodyAxis = bodyAxis;

    // Feature A: contour asymmetry – sample K arc-length-spaced points on each
    // side of the tip apex so the measurement is invariant to CHAIN_APPROX_SIMPLE
    // vertex compression and video magnification.
    std::vector<float> cumArc(N + 1, 0.f);
    for (int i = 0; i < N; ++i) {
        const cv::Point& a = contour[i];
        const cv::Point& b = contour[(i + 1) % N];
        cumArc[i + 1] = cumArc[i] + std::hypot(static_cast<float>(b.x - a.x),
                                               static_cast<float>(b.y - a.y));
    }
    const float perimeter = cumArc.back();
    if (perimeter > 4.f) {
        int tipContourIdx = 0;
        float minDist2 = 1e9f;
        for (int i = 0; i < N; ++i) {
            const float dx = contour[i].x - tipPoint.x;
            const float dy = contour[i].y - tipPoint.y;
            const float d2 = dx * dx + dy * dy;
            if (d2 < minDist2) { minDist2 = d2; tipContourIdx = i; }
        }
        auto sampleContourArc = [&](float s) -> cv::Point2f {
            s = std::fmod(s, perimeter);
            if (s < 0.f) s += perimeter;
            auto it = std::upper_bound(cumArc.begin(), cumArc.end() - 1, s);
            const int idx = std::clamp(static_cast<int>(std::distance(cumArc.begin(), it)) - 1, 0, N - 1);
            const float segLen = cumArc[idx + 1] - cumArc[idx];
            const float t = (segLen > 1e-6f) ? (s - cumArc[idx]) / segLen : 0.f;
            const cv::Point& p0 = contour[idx];
            const cv::Point& p1 = contour[(idx + 1) % N];
            return cv::Point2f(p0.x + t * (p1.x - p0.x), p0.y + t * (p1.y - p0.y));
        };
        const float tipS = cumArc[tipContourIdx];
        const float bodyLen = Centerline::arcLength(cl);
        const float stepArc = std::clamp(0.03f * bodyLen, 1.0f, 4.0f);
        const int K = std::min(8, static_cast<int>((0.25f * perimeter) / stepArc));
        if (K >= 2) {
            auto meanAngleFromAxis = [&](bool leftSide) -> float {
                float sumAngle = 0.f;
                int   count   = 0;
                for (int k = 1; k <= K; ++k) {
                    const float s = leftSide ? (tipS - k * stepArc) : (tipS + k * stepArc);
                    const cv::Point2f pt = sampleContourArc(s);
                    cv::Point2f v(pt.x - tipPoint.x, pt.y - tipPoint.y);
                    const float len = std::hypot(v.x, v.y);
                    if (len < 0.5f) continue;
                    v.x /= len; v.y /= len;
                    const float dot = std::clamp(v.x * bodyAxis.x + v.y * bodyAxis.y,
                                                 -1.f, 1.f);
                    sumAngle += std::acos(dot);
                    ++count;
                }
                return count > 0 ? sumAngle / count : 0.f;
            };
            result.asymmetry = std::abs(meanAngleFromAxis(true) - meanAngleFromAxis(false));
        }
    }

    // Feature B: centerline curvature variance in the first/last 20% of points
    {
        const int Kcl     = std::max(2, static_cast<int>(cl.size()) / 5);
        const int startCl = isFront ? 0 : static_cast<int>(cl.size()) - Kcl;
        const int endCl   = isFront ? Kcl : static_cast<int>(cl.size());
        std::vector<float> angles;
        for (int i = startCl + 1; i < endCl - 1; ++i) {
            if (i < 1 || i >= static_cast<int>(cl.size()) - 1) continue;
            cv::Point2f v1 = cl[i] - cl[i - 1];
            cv::Point2f v2 = cl[i + 1] - cl[i];
            const float l1 = std::hypot(v1.x, v1.y);
            const float l2 = std::hypot(v2.x, v2.y);
            if (l1 < 0.5f || l2 < 0.5f) continue;
            v1.x /= l1; v1.y /= l1;
            v2.x /= l2; v2.y /= l2;
            angles.push_back(std::acos(std::clamp(v1.x*v2.x + v1.y*v2.y, -1.f, 1.f)));
        }
        if (angles.size() >= 2) {
            float mean = 0.f;
            for (float a : angles) mean += a;
            mean /= angles.size();
            float var = 0.f;
            for (float a : angles) var += (a - mean) * (a - mean);
            result.curvVar = var / angles.size();
        }
    }

    result.valid = true;
    return result;
}

static QList<int> refineChainsByGeometry(Centerline::CenterlineFrameIo& io,
                                         int wormId,
                                         const std::map<int, cv::Point2f>& centroids,
                                         const std::vector<std::vector<int>>& chains,
                                         double fps,
                                         std::vector<ChainDecision>& decisions)
{
    QList<int> flipped;
    static constexpr double kMinSegSeconds  = 1.0;
    const int minSegFrames = std::max(3, static_cast<int>(std::lround(fps * kMinSegSeconds)));
    static constexpr int   kMinSamples      = 15;
    static constexpr float kCohensThreshold = 0.40f;
    static constexpr float kMinWeightedScore = 0.25f;
    const std::map<int, Tracking::DetectedBlob> store = loadChainBlobs(io, wormId, chains);

    struct FrameGeom { TipGeomFeatures head, tail; };
    std::vector<std::vector<FrameGeom>> perChain(chains.size());
    for (size_t c = 0; c < chains.size(); ++c) {
        const std::vector<CleanFrame> clean = cleanFramesOf(chains[c], store, centroids);
        for (size_t i = 0; i < clean.size(); ++i) {
            const CleanFrame& cf = clean[i];
            FrameGeom fg{computeTipGeomFeatures(*cf.blob, cf.blob->centerline.headTipIdx, true),
                         computeTipGeomFeatures(*cf.blob, cf.blob->centerline.tailTipIdx, false)};
            if (!fg.head.valid || !fg.tail.valid) continue;
            // Feature E: lateral tip sweep (foraging) relative to body midpoint
            // perpendicular to the tip's local inward body axis.
            if (i > 0 && clean[i].frame == clean[i - 1].frame + 1) {
                const auto& prevCl = clean[i - 1].blob->centerline.points;
                const auto& curCl  = cf.blob->centerline.points;
                const cv::Point2f midDelta =
                    curCl[curCl.size() / 2] - prevCl[prevCl.size() / 2];
                auto lateralOf = [&](const cv::Point2f& prevTip,
                                     const cv::Point2f& curTip,
                                     const cv::Point2f& axis) {
                    const cv::Point2f rel = (curTip - prevTip) - midDelta;
                    const float along = rel.x * axis.x + rel.y * axis.y;
                    const cv::Point2f perp = rel - along * axis;
                    return std::hypot(perp.x, perp.y);
                };
                fg.head.lateralSweep = lateralOf(prevCl.front(), curCl.front(), fg.head.bodyAxis);
                fg.tail.lateralSweep = lateralOf(prevCl.back(), curCl.back(), fg.tail.bodyAxis);
                fg.head.hasSweep = fg.tail.hasSweep = true;
            }
            perChain[c].push_back(fg);
        }
    }

    // Learn which statistics separate head from tail on chains motion named;
    // fall back to every chain only when motion named none.
    bool anyDecided = false;
    for (const auto& d : decisions) anyDecided |= d.decided;
    std::vector<float> headA, tailA, headB, tailB, headC, tailC, headD, tailD, headE, tailE;
    for (size_t c = 0; c < chains.size(); ++c) {
        if (anyDecided && !decisions[c].decided) continue;
        for (const FrameGeom& fg : perChain[c]) {
            headA.push_back(fg.head.asymmetry);  tailA.push_back(fg.tail.asymmetry);
            headB.push_back(fg.head.curvVar);    tailB.push_back(fg.tail.curvVar);
            headC.push_back(fg.head.curvature);  tailC.push_back(fg.tail.curvature);
            if (fg.head.width > 0.f && fg.tail.width > 0.f) {
                headD.push_back(fg.head.width);  tailD.push_back(fg.tail.width);
            }
            if (fg.head.hasSweep && fg.tail.hasSweep) {
                headE.push_back(fg.head.lateralSweep); tailE.push_back(fg.tail.lateralSweep);
            }
        }
    }
    if (static_cast<int>(headA.size()) < kMinSamples) {
        for (auto& d : decisions)
            if (!d.decided) d.notes << QStringLiteral("geometry: %1 reference frames, need %2")
                                           .arg(headA.size()).arg(kMinSamples);
        return flipped;
    }

    struct FeatureStat {
        float d = 0.f;
        float pooledStd = 0.f;
        bool sig = false;
    };
    auto computeStat = [&](const std::vector<float>& h, const std::vector<float>& t) -> FeatureStat {
        FeatureStat st;
        if (static_cast<int>(h.size()) < kMinSamples || h.size() != t.size()) return st;
        float mH = 0.f, mT = 0.f;
        for (float v : h) mH += v;
        for (float v : t) mT += v;
        mH /= h.size(); mT /= t.size();
        float vH = 0.f, vT = 0.f;
        for (float v : h) vH += (v - mH) * (v - mH);
        for (float v : t) vT += (v - mT) * (v - mT);
        vH /= (h.size() - 1); vT /= (t.size() - 1);
        st.pooledStd = std::sqrt((vH + vT) / 2.f);
        if (st.pooledStd >= 1e-9f) {
            st.d = (mH - mT) / st.pooledStd;
            st.sig = std::abs(st.d) >= kCohensThreshold;
        }
        return st;
    };
    const FeatureStat statA = computeStat(headA, tailA);
    const FeatureStat statB = computeStat(headB, tailB);
    const FeatureStat statC = computeStat(headC, tailC);
    const FeatureStat statD = computeStat(headD, tailD);
    const FeatureStat statE = computeStat(headE, tailE);
    YAWT_INFO(lcCoreCenterlineWorker)
        << QStringLiteral("Worm %1 geometry: Cohen's d  A=%2  B=%3  C=%4  D(width)=%5  E(sweep)=%6  (threshold ±%7, n=%8)")
               .arg(wormId).arg(statA.d, 0, 'f', 3).arg(statB.d, 0, 'f', 3).arg(statC.d, 0, 'f', 3)
               .arg(statD.d, 0, 'f', 3).arg(statE.d, 0, 'f', 3)
               .arg(kCohensThreshold, 0, 'f', 2).arg(headA.size());
    if (!statA.sig && !statB.sig && !statC.sig && !statD.sig && !statE.sig) {
        for (auto& d : decisions)
            if (!d.decided) d.notes << QStringLiteral("geometry: no statistic separates head from tail");
        return flipped;
    }

    auto median = [](std::vector<float> v) {
        std::sort(v.begin(), v.end());
        return v[v.size() / 2];
    };
    for (size_t c = 0; c < chains.size(); ++c) {
        if (decisions[c].decided) continue;
        const auto& seg = perChain[c];
        if (static_cast<int>(seg.size()) < minSegFrames) {
            decisions[c].notes << QStringLiteral("geometry: %1 clean frames, need %2")
                                      .arg(seg.size()).arg(minSegFrames);
            continue;
        }
        float weightedScore = 0.f;
        int usedFeatures = 0;
        auto scoreFeature = [&](const FeatureStat& st, auto pred, auto headOf, auto tailOf) {
            if (!st.sig || st.pooledStd < 1e-9f) return;
            std::vector<float> hv, tv;
            for (const FrameGeom& fg : seg) {
                if (!pred(fg)) continue;
                hv.push_back(headOf(fg));
                tv.push_back(tailOf(fg));
            }
            if (static_cast<int>(hv.size()) < 2) return;
            const float z = std::clamp((median(hv) - median(tv)) / st.pooledStd, -3.f, 3.f);
            weightedScore += st.d * z;
            ++usedFeatures;
        };
        const auto always = [](const FrameGeom&) { return true; };
        scoreFeature(statA, always,
                     [](const FrameGeom& f) { return f.head.asymmetry; },
                     [](const FrameGeom& f) { return f.tail.asymmetry; });
        scoreFeature(statB, always,
                     [](const FrameGeom& f) { return f.head.curvVar; },
                     [](const FrameGeom& f) { return f.tail.curvVar; });
        scoreFeature(statC, always,
                     [](const FrameGeom& f) { return f.head.curvature; },
                     [](const FrameGeom& f) { return f.tail.curvature; });
        scoreFeature(statD,
                     [](const FrameGeom& f) { return f.head.width > 0.f && f.tail.width > 0.f; },
                     [](const FrameGeom& f) { return f.head.width; },
                     [](const FrameGeom& f) { return f.tail.width; });
        scoreFeature(statE,
                     [](const FrameGeom& f) { return f.head.hasSweep && f.tail.hasSweep; },
                     [](const FrameGeom& f) { return f.head.lateralSweep; },
                     [](const FrameGeom& f) { return f.tail.lateralSweep; });
        if (usedFeatures == 0 || std::abs(weightedScore) < kMinWeightedScore) {
            decisions[c].notes << QStringLiteral("geometry: inconclusive weighted score %1")
                                      .arg(weightedScore, 0, 'f', 2);
            continue;
        }
        const bool flip = weightedScore < 0.f;
        decisions[c].decided = true;
        decisions[c].flipped = flip;
        if (flip)
            flipChain(io, wormId, chains[c], QStringLiteral("geometry: tip statistics favour the other end"), flipped);
        YAWT_INFO(lcCoreCenterlineWorker)
            << QStringLiteral("Worm %1 chain [%2–%3]: geometry score=%4 features=%5 flip=%6")
                   .arg(wormId).arg(chains[c].front()).arg(chains[c].back())
                   .arg(weightedScore, 0, 'f', 2).arg(usedFeatures).arg(flip ? "yes" : "no");
    }
    return flipped;
}

// ── CenterlineWorker ────────────────────────────────────────────────────────

CenterlineWorker::CenterlineWorker(TrackingDataStorage* storage,
                                   Debug::DebugDataStore* debugStore,
                                   QObject* parent)
    : QObject(parent), m_storage(storage), m_debugStore(debugStore) {}

void CenterlineWorker::setSnakeParams(const Centerline::CenterlineSnakeParams& params)
{
    m_snakeParams = params;
}

void CenterlineWorker::setWormIds(const QList<int>& wormIds)
{
    m_wormIds = wormIds;
}

void CenterlineWorker::setClearBaselinesAtStart(bool clearAtStart)
{
    m_clearBaselinesAtStart = clearAtStart;
}

void CenterlineWorker::setSharedStorageMutex(const QSharedPointer<QMutex>& mutex)
{
    m_sharedStorageMutex = mutex;
}

void CenterlineWorker::setSkipMergedFrames(bool skip)
{
    m_skipMergedFrames = skip;
}

void CenterlineWorker::setEstimateMergedCenterlines(bool enable)
{
    m_estimateMergedCenterlines = enable;
}

bool CenterlineWorker::estimateMergedCenterlines() const
{
    return m_estimateMergedCenterlines;
}

void CenterlineWorker::setMergePassOnly(bool mergeOnly)
{
    m_mergePassOnly = mergeOnly;
}

void CenterlineWorker::setFps(double fps)
{
    m_fps = fps > 0.0 ? fps : 25.0;
}

void CenterlineWorker::setMaxReversalFraction(float fraction)
{
    m_maxReversalFraction = qBound(0.f, fraction, 1.f);
}

void CenterlineWorker::setSmoothCenterline(bool smooth)
{
    m_smoothCenterline = smooth;
}

void CenterlineWorker::setSgHalfWindow(int halfWindow)
{
    // Degree-2 Savitzky-Golay requires h >= 2 (h == 1 is the identity filter).
    m_sgHalfWindowOverride = std::max(2, halfWindow);
}

void CenterlineWorker::setSgWindowSeconds(double seconds)
{
    m_sgWindowSeconds = std::clamp(seconds, 0.05, 2.0);
    m_sgHalfWindowOverride = -1;
}

int CenterlineWorker::effectiveSgHalfWindow() const
{
    if (m_sgHalfWindowOverride >= 2) {
        return m_sgHalfWindowOverride;
    }
    const int derived = static_cast<int>(std::lround(0.5 * (m_sgWindowSeconds * m_fps - 1.0)));
    return std::clamp(derived, 2, 15);
}

QMap<int, Tracking::DetectedBlob> CenterlineWorker::getDetectedBlobsForFrame(int frameNumber) const
{
    QMutexLocker locker(m_sharedStorageMutex.data());
    return m_storage->getDetectedBlobsForFrame(frameNumber);
}

QList<Tracking::MergeGroup> CenterlineWorker::getMergeGroupsForFrame(int frameNumber) const
{
    QMutexLocker locker(m_sharedStorageMutex.data());
    return m_storage->getMergeGroupsForFrame(frameNumber);
}

Centerline::TipFeatureBaseline CenterlineWorker::getTipBaseline(int wormId) const
{
    QMutexLocker locker(m_sharedStorageMutex.data());
    return m_storage->getTipBaseline(wormId);
}

void CenterlineWorker::setDetectedBlobForFrame(int frameNumber, int wormId,
                                               const Tracking::DetectedBlob& blob)
{
    QMutexLocker locker(m_sharedStorageMutex.data());
    m_storage->setDetectedBlobForFrame(frameNumber, wormId, blob);
}

void CenterlineWorker::recordTipFeatureSample(int wormId, float curvatureMagnitude, float width)
{
    QMutexLocker locker(m_sharedStorageMutex.data());
    m_storage->recordTipFeatureSample(wormId, curvatureMagnitude, width);
}

void CenterlineWorker::recordBodyLengthSample(int wormId, float length)
{
    QMutexLocker locker(m_sharedStorageMutex.data());
    m_storage->recordBodyLengthSample(wormId, length);
}

void CenterlineWorker::setCenterlineDebugFrame(const Debug::CenterlineFrameDebug& record)
{
    if (!m_debugStore) {
        return;
    }
    QMutexLocker locker(m_sharedStorageMutex.data());
    m_debugStore->setCenterlineFrame(record);
}

// Degree-2 Savitzky-Golay smoothing over a 1-D float sequence.
// Half-window h means we look h samples on each side; boundary samples are unchanged.
// Formula: c[k] = 3h(h+1) - 1 - 5k^2,  norm = (2h-1)(2h+1)(2h+3)/3
static std::vector<float> savitzkyGolay(const std::vector<float>& y, int h)
{
    const int n = static_cast<int>(y.size());
    if (n < 2 * h + 1 || h < 1) return y;

    const double norm = (2.0 * h - 1) * (2.0 * h + 1) * (2.0 * h + 3) / 3.0;
    std::vector<float> out(y);
    for (int i = h; i < n - h; ++i) {
        double sum = 0.0;
        for (int k = -h; k <= h; ++k)
            sum += (3.0 * h * (h + 1) - 1.0 - 5.0 * k * k) * y[i + k];
        out[i] = static_cast<float>(sum / norm);
    }
    return out;
}

// Apply S-G smoothing to the trace midpoint and re-relax the centerline for one worm.
// sortedPoints must be in frame order and already written to storage.
static void smoothMidpointsAndRelaxCenterlines(
    TrackingDataStorage* storage,
    QMutex* storageMutex,
    int wormId,
    const Tracking::Track& sortedPoints,
    int sgHalfWindow,
    int nPts,
    const Centerline::CenterlineSnakeParams& snakeParams)
{
    // Gather centerline midpoints for frames with valid, clean-topology blobs.
    struct FrameEntry {
        int frame;
        cv::Point2f midpoint;
    };
    // Split into consecutive runs of valid frames; merged/lost breaks a run.
    // We process each run independently so S-G never bridges a gap.
    std::vector<std::vector<FrameEntry>> runs;
    std::vector<FrameEntry> current;

    for (const auto& tp : sortedPoints) {
        if (!current.empty() && tp.frameNumber != current.back().frame + 1) {
            runs.push_back(std::move(current));
            current.clear();
        }
        if (tp.quality == Tracking::TrackPointQuality::Merged ||
            tp.quality == Tracking::TrackPointQuality::Lost) {
            if (!current.empty()) { runs.push_back(std::move(current)); current.clear(); }
            continue;
        }
        QMap<int, Tracking::DetectedBlob> frameBlobs;
        {
            QMutexLocker lk(storageMutex);
            frameBlobs = storage->getDetectedBlobsForFrame(tp.frameNumber);
        }
        if (!frameBlobs.contains(wormId)) {
            if (!current.empty()) { runs.push_back(std::move(current)); current.clear(); }
            continue;
        }
        const Tracking::DetectedBlob& blob = frameBlobs[wormId];
        if (blob.centerline.topology != Tracking::TopologyState::Clean) {
            if (!current.empty()) { runs.push_back(std::move(current)); current.clear(); }
            continue;
        }
        const int hIdx = blob.centerline.headTipIdx;
        const int tIdx = blob.centerline.tailTipIdx;
        if (hIdx < 0 || tIdx < 0 ||
            hIdx >= static_cast<int>(blob.centerline.tipCandidates.size()) ||
            tIdx >= static_cast<int>(blob.centerline.tipCandidates.size()) ||
            blob.centerline.points.empty()) {
            if (!current.empty()) { runs.push_back(std::move(current)); current.clear(); }
            continue;
        }
        current.push_back({tp.frameNumber,
                           blob.centerline.points[blob.centerline.points.size() / 2]});
    }
    if (!current.empty()) runs.push_back(std::move(current));

    for (auto& run : runs) {
        const int sz = static_cast<int>(run.size());
        if (sz < 2 * sgHalfWindow + 1) continue;

        // Build the two midpoint-coordinate time series.
        std::vector<float> mx(sz), my(sz);
        for (int i = 0; i < sz; ++i) {
            mx[i] = run[i].midpoint.x;
            my[i] = run[i].midpoint.y;
        }
        const auto smx = savitzkyGolay(mx, sgHalfWindow);
        const auto smy = savitzkyGolay(my, sgHalfWindow);

        for (int i = 0; i < sz; ++i) {
            const cv::Point2f target(smx[i], smy[i]);
            if (target == run[i].midpoint) continue;

            QMap<int, Tracking::DetectedBlob> frameBlobs;
            {
                QMutexLocker lk(storageMutex);
                frameBlobs = storage->getDetectedBlobsForFrame(run[i].frame);
            }
            if (!frameBlobs.contains(wormId)) continue;
            Tracking::DetectedBlob blob = frameBlobs[wormId];

            if (!Centerline::relaxCenterlineToSmoothedMidpoint(
                    blob, target, nPts, snakeParams)) continue;

            QMutexLocker lk(storageMutex);
            storage->setDetectedBlobForFrame(run[i].frame, wormId, blob);
        }
    }
}

// Per worm (docs/centerline_pipeline.md defines the vocabulary):
//
//   Sweep 0 — read-only walk over all non-merged, non-lost frames; build a
//             throwaway skeleton centerline per frame; refLength = median of
//             resampled lengths (the baseline measure).
//   Pass 1  — every clean frame on its own (processFrame); consecutive clean
//             frames are linked into islands by matching whole centerlines.
//   Pass 2  — each gap between anchoring islands is bridged from both sides
//             (processTrackContinuity), forming continuity chains.
//   Pass 3  — motion, then geometry, names head and tail once per chain.
//   Pass 4  — frames that could not be settled are flagged for review.
//   Then optional midpoint smoothing of clean frames.
void CenterlineWorker::doWork()
{
    if (!m_storage) {
        emit failed("No storage provided to CenterlineWorker");
        return;
    }

    if (m_sharedStorageMutex.isNull()) {
        m_sharedStorageMutex = QSharedPointer<QMutex>::create();
    }

    const Tracking::AllWormTracks& tracks = m_storage->getAllTracks();
    std::vector<std::pair<int, Tracking::Track>> assignedTracks;
    assignedTracks.reserve(m_wormIds.isEmpty()
                               ? tracks.size()
                               : static_cast<size_t>(m_wormIds.size()));
    QSet<int> assignedIds;
    for (int wormId : m_wormIds) {
        assignedIds.insert(wormId);
    }
    for (auto it = tracks.begin(); it != tracks.end(); ++it) {
        if (!assignedIds.isEmpty() && !assignedIds.contains(it->first)) {
            continue;
        }
        assignedTracks.push_back(*it);
    }

    const int totalWorms = static_cast<int>(assignedTracks.size());
    if (totalWorms == 0) {
        emit progress(100);
        emit finished();
        return;
    }

    // A rerun reads the same clean frames, so re-accumulating into existing
    // baseline counts would inflate the sample count without new info.
    if (m_clearBaselinesAtStart && !m_mergePassOnly) {
        QMutexLocker locker(m_sharedStorageMutex.data());
        m_storage->clearAllTipBaselines();
    }

    const int nPts = std::max(4, m_snakeParams.nPoints);
    int processedWorms = 0;

    // Shared IO callbacks used by per-worm passes and optional Pass 4 merge pass.
    Centerline::CenterlineFrameIo sharedIo;
    sharedIo.getDetectedBlobsForFrame = [this](int frameNumber) {
        return getDetectedBlobsForFrame(frameNumber);
    };
    sharedIo.getMergeGroupsForFrame = [this](int frameNumber) {
        return getMergeGroupsForFrame(frameNumber);
    };
    sharedIo.getTipBaseline = [this](int id) {
        return getTipBaseline(id);
    };
    sharedIo.setDetectedBlobForFrame = [this](int frameNumber, int id,
                                              const Tracking::DetectedBlob& blob) {
        setDetectedBlobForFrame(frameNumber, id, blob);
    };
    sharedIo.recordTipFeatureSample = [this](int id, float curvatureMagnitude, float width) {
        recordTipFeatureSample(id, curvatureMagnitude, width);
    };
    sharedIo.recordBodyLengthSample = [this](int id, float length) {
        recordBodyLengthSample(id, length);
    };
    sharedIo.setCenterlineDebugFrame = [this](const Debug::CenterlineFrameDebug& record) {
        setCenterlineDebugFrame(record);
    };
    sharedIo.getCenterlineDebugFrame = [this](int id, int frameNumber, Debug::CenterlineFrameDebug& out) {
        if (!m_debugStore) return false;
        QMutexLocker locker(m_sharedStorageMutex.data());
        return m_debugStore->getCenterlineFrame(id, frameNumber, out);
    };

    // Kept alive across the per-worm loop so Pass 4 can read sorted tracks
    // and self-calibrated worm geometry baselines after Passes 1-3 settle.
    std::vector<Tracking::Track> sortedTracksByIdx;
    sortedTracksByIdx.reserve(assignedTracks.size());
    std::vector<Centerline::MergeWormInfo> mergeWormInfos;
    mergeWormInfos.reserve(assignedTracks.size());
    std::map<int, QSet<int>> pendingReviewByWorm;

    if (m_mergePassOnly) {
        auto medianVec = [](std::vector<float>& v) -> float {
            if (v.empty()) return 0.f;
            std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
            return v[v.size() / 2];
        };
        for (const auto& trackEntry : assignedTracks) {
            const int wormId = trackEntry.first;
            sortedTracksByIdx.push_back(trackEntry.second);
            Tracking::Track& sortedPoints = sortedTracksByIdx.back();
            std::sort(sortedPoints.begin(), sortedPoints.end(),
                      [](const Tracking::TrackPoint& a, const Tracking::TrackPoint& b) {
                          return a.frameNumber < b.frameNumber;
                      });
            std::vector<float> validLengths;
            std::vector<float> validAreas;
            std::vector<float> validHalfWidths;
            for (const Tracking::TrackPoint& tp : sortedPoints) {
                if (tp.quality == Tracking::TrackPointQuality::Merged ||
                    tp.quality == Tracking::TrackPointQuality::Lost) continue;
                const QMap<int, Tracking::DetectedBlob> fb = getDetectedBlobsForFrame(tp.frameNumber);
                const auto bIt = fb.constFind(wormId);
                if (bIt == fb.constEnd() || !bIt->isValid) continue;
                if (bIt->area > 0.0) {
                    validAreas.push_back(static_cast<float>(bIt->area));
                }
                if (bIt->centerline.topology == Tracking::TopologyState::Clean &&
                    bIt->centerline.points.size() >= 4) {
                    const float len = Centerline::arcLength(bIt->centerline.points);
                    if (len > 5.f) {
                        validLengths.push_back(len);
                        if (bIt->area > 0.0) {
                            validHalfWidths.push_back(static_cast<float>(bIt->area) / (2.f * len));
                        }
                    }
                }
            }
            Centerline::MergeWormInfo mwi;
            mwi.wormId = wormId;
            mwi.sortedPoints = &sortedPoints;
            mwi.refLength = medianVec(validLengths);
            mwi.refArea = medianVec(validAreas);
            mwi.halfWidth = validHalfWidths.empty()
                                ? 2.2f
                                : std::clamp(medianVec(validHalfWidths), 1.2f, 8.0f);
            mergeWormInfos.push_back(mwi);
        }
        Centerline::MergePassConfig mergeCfg;
        mergeCfg.nPts = nPts;
        mergeCfg.fps = m_fps;
        const Centerline::MergePassResult mergeResult =
            Centerline::resolveMergedCenterlines(mergeWormInfos, sharedIo, mergeCfg);
        for (const QString& line : mergeResult.log) {
            YAWT_INFO(lcCoreCenterlineWorker) << line;
        }
        for (const auto& [wid, entries] : mergeResult.reviewByWorm) {
            QSet<int> frames;
            for (const auto& [frame, reason] : entries) {
                (void)reason;
                frames.insert(frame);
            }
            QList<int> sortedFrames(frames.begin(), frames.end());
            std::sort(sortedFrames.begin(), sortedFrames.end());
            emit centerlineReviewEvent(wid, sortedFrames);
        }
        emit progress(100);
        emit finished();
        return;
    }

    for (const auto& trackEntry : assignedTracks) {
        const int wormId = trackEntry.first;

        sortedTracksByIdx.push_back(trackEntry.second);
        Tracking::Track& sortedPoints = sortedTracksByIdx.back();
        std::sort(sortedPoints.begin(), sortedPoints.end(),
                  [](const Tracking::TrackPoint& a,
                     const Tracking::TrackPoint& b) {
                      return a.frameNumber < b.frameNumber;
                  });

        // ── Sweep 0 — body length & width baseline learning ──────────────
        // Read-only: skeleton on a TEMPORARY blob copy so storage stays
        // untouched. Only non-ring, non-merged, non-lost frames contribute.
        std::vector<float> validLengths;
        std::vector<float> validAreas;
        std::vector<float> validHalfWidths;
        validLengths.reserve(sortedPoints.size());
        validAreas.reserve(sortedPoints.size());
        validHalfWidths.reserve(sortedPoints.size());
        for (const Tracking::TrackPoint& tp : sortedPoints) {
            if (tp.quality == Tracking::TrackPointQuality::Merged ||
                tp.quality == Tracking::TrackPointQuality::Lost) continue;
            QMap<int, Tracking::DetectedBlob> frameBlobs =
                getDetectedBlobsForFrame(tp.frameNumber);
            if (!frameBlobs.contains(wormId)) continue;
            Tracking::DetectedBlob temp = frameBlobs[wormId];
            if (!temp.isValid || temp.contourPoints.empty()) continue;
            if (temp.area > 0.0) {
                validAreas.push_back(static_cast<float>(temp.area));
            }
            if (!temp.holeContourPoints.empty()) continue;
            if (Centerline::populateCenterlineFromContour(temp) &&
                temp.centerline.points.size() >= 2) {
                std::vector<cv::Point2f> p(temp.centerline.points.begin(),
                                           temp.centerline.points.end());
                // Same measure as the clean-frame baseline, so the two agree.
                const float len = Centerline::resampledArcLength(p, nPts);
                validLengths.push_back(len);
                if (temp.area > 0.0 && len > 5.f) {
                    validHalfWidths.push_back(static_cast<float>(temp.area) / (2.f * len));
                }
            }
        }

        auto medianVec = [](std::vector<float>& v) -> float {
            if (v.empty()) return 0.f;
            std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
            return v[v.size() / 2];
        };

        const float refLength = medianVec(validLengths);
        const float refArea = medianVec(validAreas);
        const float halfWidth = validHalfWidths.empty()
                                    ? 2.2f
                                    : std::clamp(medianVec(validHalfWidths), 1.2f, 8.0f);

        Centerline::MergeWormInfo mwi;
        mwi.wormId = wormId;
        mwi.sortedPoints = &sortedPoints;
        mwi.refLength = refLength;
        mwi.refArea = refArea;
        mwi.halfWidth = halfWidth;
        mergeWormInfos.push_back(mwi);

        Centerline::CenterlineFrameContext context;
        context.wormId = wormId;
        context.sortedPoints = &sortedPoints;
        context.nPts = nPts;
        context.refLength = refLength;
        context.snakeParams = m_snakeParams;
        context.captureDebug = m_debugStore && DebugUtils::isDebugCaptureEnabled();

        Centerline::CenterlineFrameIo& io = sharedIo;

        // ── Passes 1-2: clean islands and two-sided contact bridges ────────
        Centerline::TrackPassConfig passConfig;
        passConfig.skipMergedFrames = m_skipMergedFrames;
        passConfig.minIslandFrames = std::max(3, static_cast<int>(std::lround(m_fps * kMinIslandSeconds)));
        const Centerline::TrackPassResult continuity =
            Centerline::processTrackContinuity(context, io, passConfig);
        for (const QString& line : continuity.log)
            YAWT_INFO(lcCoreCenterlineWorker) << line;

        // ── Pass 3: name head and tail once per chain ────────────────────
        std::map<int, cv::Point2f> centroids;
        for (const Tracking::TrackPoint& tp : sortedPoints)
            centroids[tp.frameNumber] = tp.position;
        // Direct evidence first (motion, then geometry/foraging trained solely on
        // motion-decided chains); only after direct evidence is exhausted do we
        // propagate across weak bridges in descending-margin order.
        std::vector<ChainDecision> decisions(continuity.chains.size());
        auto propagate = [&]() {
            std::vector<bool> decided(decisions.size()), flipped(decisions.size());
            for (size_t c = 0; c < decisions.size(); ++c) {
                decided[c] = decisions[c].decided;
                flipped[c] = decisions[c].flipped;
            }
            const QList<int> frames = Centerline::propagateAcrossWeakLinks(io, wormId, continuity, decided, flipped);
            for (size_t c = 0; c < decisions.size(); ++c) {
                if (decided[c] && !decisions[c].decided)
                    decisions[c].notes << QStringLiteral("named by continuity across a weak bridge");
                decisions[c].decided = decided[c];
                decisions[c].flipped = flipped[c];
            }
            return frames;
        };
        QList<int> motionSwapped = refineChainsByMotion(
            io, wormId, centroids, continuity.chains, m_fps, refLength, m_maxReversalFraction, decisions);
        std::sort(motionSwapped.begin(), motionSwapped.end());
        emit headTailMotionSwapEvent(wormId, motionSwapped);
        QList<int> geoSwapped = refineChainsByGeometry(
            io, wormId, centroids, continuity.chains, m_fps, decisions);
        std::sort(geoSwapped.begin(), geoSwapped.end());
        emit headTailGeometrySwapEvent(wormId, geoSwapped);
        QList<int> linkSwapped = propagate();

        // XOR: a frame flipped an even number of times is unchanged.
        QSet<int> netSet;
        for (const QList<int>* list : std::initializer_list<const QList<int>*>{&motionSwapped, &linkSwapped, &geoSwapped})
            for (int f : *list) {
                if (netSet.contains(f)) netSet.remove(f);
                else netSet.insert(f);
            }
        QList<int> netSwapped(netSet.begin(), netSet.end());
        std::sort(netSwapped.begin(), netSwapped.end());
        emit headTailSwapEvent(wormId, netSwapped);

        // ── Flag single-worm frames that could not be settled ────────────
        QSet<int> reviewFrames;
        for (const auto& [frame, reason] : continuity.review) reviewFrames.insert(frame);
        for (size_t c = 0; c < continuity.chains.size(); ++c) {
            if (decisions[c].decided) continue;
            const QString reason = QStringLiteral("head/tail naming undetermined for chain %1-%2 (%3)")
                .arg(continuity.chains[c].front()).arg(continuity.chains[c].back())
                .arg(decisions[c].notes.join(QStringLiteral("; ")));
            for (int f : continuity.chains[c]) {
                Centerline::flagStoredFrame(io, wormId, f, reason);
                reviewFrames.insert(f);
            }
        }

        if (m_smoothCenterline) {
            smoothMidpointsAndRelaxCenterlines(
                m_storage, m_sharedStorageMutex.data(),
                wormId, sortedPoints,
                effectiveSgHalfWindow(), nPts, m_snakeParams);
        }

        if (m_estimateMergedCenterlines) {
            pendingReviewByWorm[wormId] = reviewFrames;
        } else {
            QList<int> sortedReviewFrames(reviewFrames.begin(), reviewFrames.end());
            std::sort(sortedReviewFrames.begin(), sortedReviewFrames.end());
            emit centerlineReviewEvent(wormId, sortedReviewFrames);
        }

        ++processedWorms;
        const int maxPerWormPct = m_estimateMergedCenterlines ? 85 : 100;
        emit progress(processedWorms * maxPerWormPct / totalWorms);
    }

    // ── Pass 4 (opt-in): multi-worm merge centerline estimation ──────────
    if (m_estimateMergedCenterlines) {
        Centerline::MergePassConfig mergeCfg;
        mergeCfg.nPts = nPts;
        mergeCfg.fps = m_fps;
        const Centerline::MergePassResult mergeResult =
            Centerline::resolveMergedCenterlines(mergeWormInfos, sharedIo, mergeCfg);
        for (const QString& line : mergeResult.log) {
            YAWT_INFO(lcCoreCenterlineWorker) << line;
        }
        for (const auto& [wid, entries] : mergeResult.reviewByWorm) {
            for (const auto& [frame, reason] : entries) {
                (void)reason;
                pendingReviewByWorm[wid].insert(frame);
            }
        }
        for (const auto& [wid, reviewFrames] : pendingReviewByWorm) {
            QList<int> sortedReviewFrames(reviewFrames.begin(), reviewFrames.end());
            std::sort(sortedReviewFrames.begin(), sortedReviewFrames.end());
            emit centerlineReviewEvent(wid, sortedReviewFrames);
        }
        emit progress(100);
    }

    emit finished();
}
