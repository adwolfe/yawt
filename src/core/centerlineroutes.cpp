#include "centerlineroutes.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <numeric>

namespace Centerline {

namespace {

constexpr float kBaseRoleSigma = 3.f;        // px; spread of a prediction observed last frame
constexpr float kRoleSigmaPerFrame = 1.5f;   // px added per frame since last observation
constexpr float kLengthSigmaFraction = 0.08f;
constexpr float kShortBranchCost = 1.5f;
constexpr float kHiddenEndCost = 1.5f;         // an end that was already hidden or is unknown
constexpr float kVanishingEndCost = 4.f;       // an end observed last frame now claimed hidden
constexpr float kRetraceCost = 2.5f;           // 180-deg U-turn fold-back along the same branch
constexpr float kOverlapCost = 0.5f;           // sliding forward over an overlapping body segment
constexpr float kUnusedTipCost = 1.5f;         // leaving a real observed tip unused by a route
constexpr float kOrientationMismatchCost = 6.f;
// Right-hand chirality thresholds for standalone route selection:
// |C_z| ~ 0.35 corresponds to a moderate ~40-deg bend; ~0.55 to a deep curl/loop.
constexpr float kOrientationMinChirality = 0.50f;
constexpr float kOrientationMinReferenceChirality = 0.35f;
constexpr float kJunctionTurnWeight = 1.f;
constexpr float kLabelingMargin = 1.f;          // continuity margin that fixes the head/tail labeling
constexpr float kForcedNodeMinSeparation = 4.f;  // px from an observed endpoint
constexpr int   kMaxCandidates = 4000;
constexpr int   kRankedKept = 8;

float polylineLength(const std::vector<cv::Point2f>& pts)
{
    float total = 0.f;
    for (size_t i = 1; i < pts.size(); ++i) total += cv::norm(pts[i] - pts[i - 1]);
    return total;
}

std::vector<cv::Point2f> resamplePolyline(const std::vector<cv::Point2f>& pts, int n)
{
    if (pts.size() < 2 || n < 2) return pts;
    std::vector<float> cumulative(pts.size(), 0.f);
    for (size_t i = 1; i < pts.size(); ++i)
        cumulative[i] = cumulative[i - 1] + cv::norm(pts[i] - pts[i - 1]);
    const float total = cumulative.back();
    if (total <= 1e-6f) return std::vector<cv::Point2f>(n, pts.front());
    std::vector<cv::Point2f> out;
    out.reserve(n);
    size_t seg = 1;
    for (int k = 0; k < n; ++k) {
        const float target = total * static_cast<float>(k) / static_cast<float>(n - 1);
        while (seg < pts.size() - 1 && cumulative[seg] < target) ++seg;
        const float span = cumulative[seg] - cumulative[seg - 1];
        const float t = span > 1e-6f ? (target - cumulative[seg - 1]) / span : 0.f;
        out.push_back(pts[seg - 1] + (pts[seg] - pts[seg - 1]) * t);
    }
    return out;
}

// Cut a polyline at the given arc length.
std::vector<cv::Point2f> truncatePolyline(const std::vector<cv::Point2f>& pts, float length)
{
    std::vector<cv::Point2f> out;
    if (pts.empty()) return out;
    out.push_back(pts.front());
    float walked = 0.f;
    for (size_t i = 1; i < pts.size(); ++i) {
        const float seg = cv::norm(pts[i] - pts[i - 1]);
        if (walked + seg >= length) {
            const float t = seg > 1e-6f ? (length - walked) / seg : 0.f;
            out.push_back(pts[i - 1] + (pts[i] - pts[i - 1]) * t);
            return out;
        }
        walked += seg;
        out.push_back(pts[i]);
    }
    return out;
}

// Junction-compressed view of the skeleton pixel graph.
struct RouteGraph {
    enum class NodeKind { Endpoint, Junction, Forced };
    struct Node {
        NodeKind kind = NodeKind::Junction;
        int rep = -1;               // representative skeleton pixel
        std::vector<int> pixels;
    };
    struct Edge {
        int a = -1, b = -1;
        std::vector<int> pixels;    // ordered a → b, both node boundary pixels included
    };
    std::vector<Node> nodes;
    std::vector<Edge> edges;
    std::vector<std::vector<int>> incident;
    std::vector<int> nodeOf;
};

RouteGraph buildRouteGraph(const SkeletonGraph& graph, const std::vector<int>& forcedPixels)
{
    RouteGraph rg;
    const int n = static_cast<int>(graph.points.size());
    rg.nodeOf.assign(n, -1);
    auto degree = [&](int i) { return static_cast<int>(graph.adjacency[i].size()); };

    for (int i = 0; i < n; ++i) {
        if (degree(i) == 1) {
            rg.nodeOf[i] = static_cast<int>(rg.nodes.size());
            rg.nodes.push_back({RouteGraph::NodeKind::Endpoint, i, {i}});
        }
    }
    for (int i = 0; i < n; ++i) {
        if (degree(i) < 3 || rg.nodeOf[i] >= 0) continue;
        const int id = static_cast<int>(rg.nodes.size());
        RouteGraph::Node node;
        std::vector<int> stack{i};
        rg.nodeOf[i] = id;
        while (!stack.empty()) {
            const int cur = stack.back();
            stack.pop_back();
            node.pixels.push_back(cur);
            for (int nb : graph.adjacency[cur]) {
                if (degree(nb) >= 3 && rg.nodeOf[nb] < 0) {
                    rg.nodeOf[nb] = id;
                    stack.push_back(nb);
                }
            }
        }
        cv::Point2f centroid(0.f, 0.f);
        for (int p : node.pixels) centroid += cv::Point2f(graph.points[p]);
        centroid *= 1.f / static_cast<float>(node.pixels.size());
        node.rep = node.pixels.front();
        for (int p : node.pixels)
            if (cv::norm(cv::Point2f(graph.points[p]) - centroid) <
                cv::norm(cv::Point2f(graph.points[node.rep]) - centroid))
                node.rep = p;
        rg.nodes.push_back(node);
    }
    std::vector<int> forced = forcedPixels;
    if (rg.nodes.empty() && forced.empty() && n > 0) forced.push_back(0);  // plain ring
    for (int p : forced) {
        if (p < 0 || p >= n || rg.nodeOf[p] >= 0) continue;
        rg.nodeOf[p] = static_cast<int>(rg.nodes.size());
        rg.nodes.push_back({RouteGraph::NodeKind::Forced, p, {p}});
    }

    rg.incident.assign(rg.nodes.size(), {});
    std::vector<char> chainVisited(n, 0);
    std::vector<std::pair<int, int>> directPairs;
    for (int nodeId = 0; nodeId < static_cast<int>(rg.nodes.size()); ++nodeId) {
        for (int p : rg.nodes[nodeId].pixels) {
            for (int q : graph.adjacency[p]) {
                const int qNode = rg.nodeOf[q];
                if (qNode == nodeId) continue;
                RouteGraph::Edge edge;
                edge.a = nodeId;
                edge.pixels.push_back(p);
                if (qNode >= 0) {
                    const auto key = std::minmax(nodeId, qNode);
                    if (std::find(directPairs.begin(), directPairs.end(), key) != directPairs.end())
                        continue;
                    directPairs.push_back(key);
                    edge.pixels.push_back(q);
                    edge.b = qNode;
                } else {
                    if (chainVisited[q]) continue;
                    int prev = p, cur = q;
                    while (true) {
                        chainVisited[cur] = 1;
                        edge.pixels.push_back(cur);
                        int next = -1;
                        for (int nb : graph.adjacency[cur]) {
                            if (nb == prev) continue;
                            if (rg.nodeOf[nb] >= 0 && nb != p) { next = nb; break; }
                            if (rg.nodeOf[nb] < 0 && !chainVisited[nb]) { next = nb; }
                        }
                        if (next < 0) {
                            // The chain closed on its starting node through a pixel
                            // adjacent to p; finish there.
                            next = p;
                        }
                        if (rg.nodeOf[next] >= 0) {
                            edge.pixels.push_back(next);
                            edge.b = rg.nodeOf[next];
                            break;
                        }
                        prev = cur;
                        cur = next;
                    }
                }
                // Pixel triangles at a junction produce tiny self-loops that
                // are not body; drop them.
                if (edge.a == edge.b && edge.pixels.size() < 5) continue;
                const int edgeId = static_cast<int>(rg.edges.size());
                rg.edges.push_back(std::move(edge));
                rg.incident[rg.edges.back().a].push_back(edgeId);
                if (rg.edges.back().b != rg.edges.back().a)
                    rg.incident[rg.edges.back().b].push_back(edgeId);
            }
        }
    }
    return rg;
}

struct WalkEnd {
    RouteEndKind kind = RouteEndKind::Hidden;
    int graphIndex = -1;            // skeleton index when the end is an endpoint
};

struct RawRoute {
    std::vector<cv::Point2f> points;          // start → end, video coords
    std::vector<int> junctionPointIndices;    // pass-through positions in `points`
    WalkEnd start;
    WalkEnd end;
    bool retrace = false;
    bool overlap = false;
    QString path;
};

float angleBetween(const cv::Point2f& a, const cv::Point2f& b)
{
    return std::atan2(a.x * b.y - a.y * b.x, a.x * b.x + a.y * b.y);
}

} // namespace

RolePrediction predictRole(bool known, const cv::Point2f& last, const cv::Point2f& velocity, int age)
{
    RolePrediction rp;
    rp.valid = known;
    rp.position = last + 0.5f * velocity;
    rp.age = age;
    rp.extraSigma = 0.5f * static_cast<float>(cv::norm(velocity));
    return rp;
}

float roleSigma(const RolePrediction& prediction, float bodyLength)
{
    const float cap = std::max(kBaseRoleSigma, 0.5f * bodyLength);
    return std::min(kBaseRoleSigma + prediction.extraSigma +
                    kRoleSigmaPerFrame * static_cast<float>(std::max(0, prediction.age)), cap);
}

float roleCost(const cv::Point2f& point, const RolePrediction& prediction, float bodyLength)
{
    if (!prediction.valid)
        return 0.5f + std::log(std::max(kBaseRoleSigma, 0.5f * bodyLength));
    const float sigma = roleSigma(prediction, bodyLength);
    const float d = static_cast<float>(cv::norm(point - prediction.position)) / sigma;
    return 0.5f * d * d + std::log(sigma);
}

float signedTurning(const std::vector<cv::Point2f>& points)
{
    float total = 0.f;
    for (size_t i = 2; i < points.size(); ++i) {
        const cv::Point2f v1 = points[i - 1] - points[i - 2];
        const cv::Point2f v2 = points[i] - points[i - 1];
        if (cv::norm(v1) < 1e-6 || cv::norm(v2) < 1e-6) continue;
        total += angleBetween(v1, v2);
    }
    return total;
}

float rightHandChirality(const std::vector<cv::Point2f>& points)
{
    // Dimensionless 3D right-hand-rule chirality: sum of the z-components of
    // consecutive unit-tangent cross products (the binormal / thumb vector
    // t_{i-1} x t_i = sin(dtheta)), normalized by 2*pi so a smooth 360-deg CCW
    // loop is ~+1.0, 180-deg ~+0.5, straight/S-curve ~0.0, and CW is negative.
    // Smooth, scale-invariant, exact-antisymmetric under reversal, and free of
    // +-pi branch-cut jumps at sharp skeleton kinks or 180-deg retraces.
    const size_t n = points.size();
    if (n < 3) return 0.f;
    double crossSum = 0.0;
    for (size_t i = 2; i < n; ++i) {
        const cv::Point2f v1 = points[i - 1] - points[i - 2];
        const cv::Point2f v2 = points[i] - points[i - 1];
        const double l1 = cv::norm(v1);
        const double l2 = cv::norm(v2);
        if (l1 < 1e-6 || l2 < 1e-6) continue;
        crossSum += (static_cast<double>(v1.x) * static_cast<double>(v2.y) -
                     static_cast<double>(v1.y) * static_cast<double>(v2.x)) / (l1 * l2);
    }
    return static_cast<float>(crossSum / (2.0 * CV_PI));
}

RouteEnumeration enumerateSelfCrossedRoutes(const RouteSelectionInput& input)
{
    RouteEnumeration result;
    if (!input.graph || input.graph->points.size() < 2 || input.bodyLength <= 0.f) {
        result.decisions << QStringLiteral("route selection skipped: missing skeleton or body length");
        return result;
    }
    const SkeletonGraph& graph = *input.graph;
    const cv::Point2f origin(static_cast<float>(input.localBounds.x),
                             static_cast<float>(input.localBounds.y));
    auto video = [&](int idx) { return cv::Point2f(graph.points[idx]) + origin; };
    const float L = input.bodyLength;
    const float minLength = kRouteMinLengthFraction * L;
    const float maxLength = kRouteMaxLengthFraction * L;

    // Hidden ends may lie anywhere; give each predicted end that is not already
    // explained by a visible endpoint its own node so routes can stop there.
    std::vector<int> forcedPixels;
    std::vector<int> endpointPixels;
    for (int i = 0; i < static_cast<int>(graph.points.size()); ++i)
        if (graph.adjacency[i].size() == 1) endpointPixels.push_back(i);
    std::vector<cv::Point2f> hints = input.hintPoints;
    for (const RolePrediction* role : {&input.head, &input.tail})
        if (role->valid) hints.push_back(role->position);
    const float forcedMinSep = std::max(kForcedNodeMinSeparation, 0.08f * L);
    for (const cv::Point2f& hint : hints) {
        bool explained = false;
        for (int e : endpointPixels)
            explained |= cv::norm(video(e) - hint) <= forcedMinSep;
        if (explained) continue;
        int nearest = -1;
        float best = std::numeric_limits<float>::max();
        for (int i = 0; i < static_cast<int>(graph.points.size()); ++i) {
            const float d = cv::norm(video(i) - hint);
            if (d < best) { best = d; nearest = i; }
        }
        if (nearest >= 0 && best <= 0.5f * L &&
            std::find(forcedPixels.begin(), forcedPixels.end(), nearest) == forcedPixels.end())
            forcedPixels.push_back(nearest);
    }
    // On a 0-tip closed ring, also seed a candidate cut/start node at the
    // thickest skeleton pixel (DT maximum) where head and tail overlap, so
    // rings that translate away from static anchor hints still find a route.
    if (endpointPixels.empty() && !input.distTransform.empty()) {
        int dtMaxIdx = -1;
        float dtMaxVal = -1.f;
        for (int i = 0; i < static_cast<int>(graph.points.size()); ++i) {
            const cv::Point& p = graph.points[i];
            if (p.y < 0 || p.y >= input.distTransform.rows ||
                p.x < 0 || p.x >= input.distTransform.cols) continue;
            const float d = input.distTransform.at<float>(p.y, p.x);
            if (d > dtMaxVal) {
                dtMaxVal = d;
                dtMaxIdx = i;
            }
        }
        if (dtMaxIdx >= 0) {
            bool nearExisting = false;
            for (int f : forcedPixels)
                nearExisting |= cv::norm(video(f) - video(dtMaxIdx)) <= forcedMinSep;
            if (!nearExisting) forcedPixels.push_back(dtMaxIdx);
        }
    }
    const RouteGraph rg = buildRouteGraph(graph, forcedPixels);

    auto tipPoint = [&](int graphIndex) -> cv::Point2f {
        for (const auto& [idx, point] : input.observedTips)
            if (idx == graphIndex) return point;
        return video(graphIndex);
    };
    auto endpointKind = [&](int nodeId) -> RouteEndKind {
        const auto& node = rg.nodes[nodeId];
        if (node.kind != RouteGraph::NodeKind::Endpoint) return RouteEndKind::Hidden;
        if (rg.incident[nodeId].empty()) return RouteEndKind::ObservedTip;
        const auto& edge = rg.edges[rg.incident[nodeId].front()];
        std::vector<cv::Point2f> pts;
        for (int p : edge.pixels) pts.push_back(video(p));
        const int other = edge.a == nodeId ? edge.b : edge.a;
        float halfWidth = 0.f;
        if (!input.distTransform.empty() && other >= 0) {
            const cv::Point& rp = graph.points[rg.nodes[other].rep];
            halfWidth = input.distTransform.at<float>(rp.y, rp.x);
        }
        const bool leadsToJunction = other >= 0 && rg.nodes[other].kind == RouteGraph::NodeKind::Junction;
        return leadsToJunction && polylineLength(pts) <= std::max(3.f, halfWidth + 1.f)
            ? RouteEndKind::ShortBranch : RouteEndKind::ObservedTip;
    };
    auto edgePoints = [&](int edgeId, int fromNode, bool reverseSelfLoop = false) {
        const auto& edge = rg.edges[edgeId];
        std::vector<cv::Point2f> pts;
        const bool isSelfLoop = (edge.a == edge.b);
        const bool forward = isSelfLoop ? !reverseSelfLoop : (edge.a == fromNode);
        for (int k = 0; k < static_cast<int>(edge.pixels.size()); ++k) {
            const int p = forward ? edge.pixels[k] : edge.pixels[edge.pixels.size() - 1 - k];
            pts.push_back(video(p));
        }
        const int toNode = forward ? edge.b : edge.a;
        pts.insert(pts.begin(), video(rg.nodes[fromNode].rep));
        pts.push_back(video(rg.nodes[toNode].rep));
        return std::make_pair(pts, toNode);
    };
    auto append = [](std::vector<cv::Point2f>& dst, const std::vector<cv::Point2f>& src) {
        for (const auto& p : src)
            if (dst.empty() || cv::norm(dst.back() - p) > 1e-4) dst.push_back(p);
    };

    // Count real observed endpoints (excluding tiny short-branch stubs) so
    // routes that invent hidden ends while ignoring genuine visible tips pay a penalty.
    std::vector<int> realObservedGraphIndices;
    for (int id = 0; id < static_cast<int>(rg.nodes.size()); ++id) {
        if (rg.nodes[id].kind == RouteGraph::NodeKind::Endpoint &&
            endpointKind(id) == RouteEndKind::ObservedTip) {
            realObservedGraphIndices.push_back(rg.nodes[id].rep);
        }
    }

    std::vector<RawRoute> raw;
    std::vector<int> starts;
    for (int id = 0; id < static_cast<int>(rg.nodes.size()); ++id)
        if (rg.nodes[id].kind == RouteGraph::NodeKind::Endpoint) starts.push_back(id);
    if (starts.empty())
        for (int id = 0; id < static_cast<int>(rg.nodes.size()); ++id)
            if (rg.nodes[id].kind == RouteGraph::NodeKind::Forced) starts.push_back(id);

    // Truncating at L measures raw pixel length, which runs a few percent
    // longer than the resampled curve compared against L.
    const float truncateAt = 1.04f * L;
    for (int start : starts) {
        WalkEnd startEnd;
        startEnd.kind = rg.nodes[start].kind == RouteGraph::NodeKind::Endpoint
            ? endpointKind(start) : RouteEndKind::Hidden;
        startEnd.graphIndex = rg.nodes[start].kind == RouteGraph::NodeKind::Endpoint
            ? rg.nodes[start].rep : -1;
        std::vector<cv::Point2f> initial;
        initial.push_back(startEnd.graphIndex >= 0 ? tipPoint(startEnd.graphIndex)
                                                   : video(rg.nodes[start].rep));
        std::vector<char> used(rg.edges.size(), 0);
        std::vector<int> junctions;
        QString path = QString::number(start);

        std::function<void(int, std::vector<cv::Point2f>&, int, bool, bool)> walk =
            [&](int node, std::vector<cv::Point2f>& pts, int lastEdge, bool lastSelfLoopRev, bool usedOverlap) {
            if (static_cast<int>(raw.size()) >= kMaxCandidates) return;
            const float len = polylineLength(pts);
            const auto kind = rg.nodes[node].kind;
            // A walk may close on a hidden start (a ring whose two ends touch).
            const bool closedOnHiddenStart = node == start && kind != RouteGraph::NodeKind::Endpoint;
            if ((node != start || closedOnHiddenStart) && lastEdge >= 0) {
                RawRoute r{pts, junctions, startEnd, {}, false, usedOverlap, path};
                if (kind == RouteGraph::NodeKind::Endpoint) {
                    r.end.kind = endpointKind(node);
                    r.end.graphIndex = rg.nodes[node].rep;
                    r.points.back() = tipPoint(r.end.graphIndex);
                }
                raw.push_back(r);
                if (kind == RouteGraph::NodeKind::Endpoint || closedOnHiddenStart) return;
                if (kind == RouteGraph::NodeKind::Junction && len < truncateAt - 2.f && !usedOverlap) {
                    const float rem = truncateAt - len;
                    // 1. Continue in the SAME direction around a self-loop
                    // (tighter coiling past the junction) up to exact body length L.
                    const bool lastSelfLoop = (rg.edges[lastEdge].a == rg.edges[lastEdge].b);
                    if (lastSelfLoop) {
                        const int junctionPtIdx = static_cast<int>(pts.size()) - 1;
                        auto [cont, unused] = edgePoints(lastEdge, node, lastSelfLoopRev);
                        (void)unused;
                        RawRoute slid{pts, junctions, startEnd, {}, false, true,
                                      path + QStringLiteral("+%1|").arg(lastEdge)};
                        slid.junctionPointIndices.push_back(junctionPtIdx);
                        append(slid.points, truncatePolyline(cont, rem));
                        raw.push_back(std::move(slid));
                    }
                    // 2. Last-resort 180-deg fold-back along a non-loop branch
                    // (collapsed parallel hairpin with no loop). Avoid folding
                    // back inside a self-loop where a U-turn artificially cancels
                    // the loop's signed turning angle.
                    if (!lastSelfLoop) {
                        auto [back, unused] = edgePoints(lastEdge, node, false);
                        (void)unused;
                        RawRoute folded{pts, junctions, startEnd, {}, true, false,
                                        path + QStringLiteral("~")};
                        append(folded.points, truncatePolyline(back, rem));
                        raw.push_back(std::move(folded));
                    }
                }
            }
            for (int edgeId : rg.incident[node]) {
                const bool isSelfLoop = (rg.edges[edgeId].a == rg.edges[edgeId].b);
                const bool isReuse = (used[edgeId] != 0);
                if (isReuse) {
                    // Allow crossing AT MOST ONE already-used non-loop edge at
                    // a junction (never immediately U-turning along lastEdge):
                    // this lets an omega turn cross a fused shared neck between
                    // the loop and an unused visible tip, and lets an extended
                    // teardrop slide parallel along a shared stalk to length L.
                    if (usedOverlap || used[edgeId] > 1 || isSelfLoop || edgeId == lastEdge ||
                        kind != RouteGraph::NodeKind::Junction) {
                        continue;
                    }
                }
                // Traverse self-loop edges in BOTH directions (clockwise and
                // counter-clockwise) so loop orientation never depends on
                // arbitrary skeleton pixel scan order.
                const int dirCount = isSelfLoop ? 2 : 1;
                for (int d = 0; d < dirCount; ++d) {
                    const bool revLoop = (d == 1);
                    auto [seg, next] = edgePoints(edgeId, node, revLoop);
                    std::vector<cv::Point2f> extended = pts;
                    const bool passThrough = lastEdge >= 0 && kind != RouteGraph::NodeKind::Endpoint;
                    if (passThrough) junctions.push_back(static_cast<int>(extended.size()) - 1);
                    append(extended, seg);
                    const float newLen = polylineLength(extended);
                    const bool nextOverlap = usedOverlap || isReuse;
                    if (len < truncateAt && newLen >= truncateAt) {
                        RawRoute cut{truncatePolyline(extended, truncateAt), junctions, startEnd, {},
                                     false, nextOverlap,
                                     path + QStringLiteral("%1%2%3|")
                                         .arg(isReuse ? QStringLiteral("+") : QStringLiteral(">"))
                                         .arg(edgeId)
                                         .arg(revLoop ? QStringLiteral("r") : QString())};
                        raw.push_back(std::move(cut));
                    }
                    if (newLen <= 1.04f * maxLength) {
                        ++used[edgeId];
                        const QString savedPath = path;
                        path += QStringLiteral("%1%2%3")
                            .arg(isReuse ? QStringLiteral("+") : QStringLiteral(">"))
                            .arg(next)
                            .arg(revLoop ? QStringLiteral("r") : QString());
                        walk(next, extended, edgeId, revLoop, nextOverlap);
                        path = savedPath;
                        --used[edgeId];
                    }
                    if (passThrough) junctions.pop_back();
                }
            }
        };
        walk(start, initial, -1, false, false);
    }
    result.generated = static_cast<int>(raw.size());
    result.nodes = static_cast<int>(rg.nodes.size());
    result.edges = static_cast<int>(rg.edges.size());
    for (const RawRoute& r : raw) {
        if (r.points.size() < 2) continue;
        RouteOption o;
        o.points = resamplePolyline(r.points, input.nPoints);
        o.length = polylineLength(o.points);
        if (o.length < minLength || o.length > maxLength) {
            ++result.rejectedByLength;
            continue;
        }
        for (int j : r.junctionPointIndices) {
            const int back = std::max(0, j - 4);
            const int ahead = std::min(static_cast<int>(r.points.size()) - 1, j + 4);
            if (back == j || ahead == j) continue;
            const float turn = std::abs(angleBetween(r.points[j] - r.points[back],
                                                     r.points[ahead] - r.points[j]));
            const float excess = std::max(0.f, turn - 0.25f * static_cast<float>(CV_PI)) /
                                 (0.5f * static_cast<float>(CV_PI));
            o.junctionCost += kJunctionTurnWeight * excess * excess;
        }
        const float lengthDev = (o.length - L) / (kLengthSigmaFraction * L);
        o.lengthCost = 0.5f * lengthDev * lengthDev;
        o.startKind = r.start.kind;
        o.endKind = r.end.kind;
        o.startGraphIndex = r.start.graphIndex;
        o.endGraphIndex = r.end.graphIndex;
        o.retrace = r.retrace;
        o.overlap = r.overlap;
        // Penalize routes that leave real observed degree-1 tips unexplained
        // while inventing hidden ends instead (e.g., ignoring a visible tail
        // notch during an omega crossover).
        int unusedRealTips = 0;
        for (int tipGraphIdx : realObservedGraphIndices) {
            if (tipGraphIdx != o.startGraphIndex && tipGraphIdx != o.endGraphIndex) {
                ++unusedRealTips;
            }
        }
        const int hiddenEnds = (o.startKind == RouteEndKind::Hidden ? 1 : 0) +
                               (o.endKind == RouteEndKind::Hidden ? 1 : 0);
        o.unusedTipCost = kUnusedTipCost * static_cast<float>(std::min(unusedRealTips, hiddenEnds));
        o.path = r.path;
        result.options.push_back(std::move(o));
    }
    return result;
}

float routeEndCost(RouteEndKind kind)
{
    switch (kind) {
    case RouteEndKind::ObservedTip: return 0.f;
    case RouteEndKind::ShortBranch: return kShortBranchCost;
    case RouteEndKind::Hidden:
    default: return kHiddenEndCost;
    }
}

float routeRetraceCost() { return kRetraceCost; }
float routeOverlapCost() { return kOverlapCost; }

QString routeEndKindName(RouteEndKind kind)
{
    switch (kind) {
    case RouteEndKind::ObservedTip: return QStringLiteral("tip");
    case RouteEndKind::ShortBranch: return QStringLiteral("short");
    case RouteEndKind::Hidden:
    default: return QStringLiteral("hidden");
    }
}

RouteSelectionResult selectSelfCrossedRoute(const RouteSelectionInput& input)
{
    RouteSelectionResult result;
    const RouteEnumeration routes = enumerateSelfCrossedRoutes(input);
    result.generated = routes.generated;
    result.rejectedByLength = routes.rejectedByLength;
    result.decisions << routes.decisions;
    if (!input.graph || input.bodyLength <= 0.f) return result;
    const float L = input.bodyLength;

    // An end seen in the previous frame rarely disappears in the next, while an
    // end that is already hidden usually stays hidden.
    auto endCost = [](RouteEndKind kind, const RolePrediction& role) {
        if (kind == RouteEndKind::Hidden && role.valid && role.age == 0) return kVanishingEndCost;
        return routeEndCost(kind);
    };

    std::vector<RouteCandidate> scored;
    for (const RouteOption& o : routes.options) {
        const float shared = o.lengthCost + o.junctionCost + o.unusedTipCost +
                             (o.retrace ? kRetraceCost : 0.f) +
                             (o.overlap ? kOverlapCost : 0.f);
        for (int assignment = 0; assignment < 2; ++assignment) {
            RouteCandidate c;
            c.points = o.points;
            c.headKind = o.startKind;
            c.tailKind = o.endKind;
            if (assignment == 1) {
                std::reverse(c.points.begin(), c.points.end());
                std::swap(c.headKind, c.tailKind);
            }
            c.length = o.length;
            c.turning = rightHandChirality(c.points);
            const float headCost = roleCost(c.points.front(), input.head, L);
            const float tailCost = roleCost(c.points.back(), input.tail, L);
            float orientationCost = 0.f;
            if (input.hasOrientationReference &&
                std::abs(input.orientationReference) >= kOrientationMinReferenceChirality &&
                std::abs(c.turning) >= kOrientationMinChirality &&
                c.turning * input.orientationReference < 0.f) {
                orientationCost = kOrientationMismatchCost;
            }
            const float endsCost = endCost(c.headKind, input.head) + endCost(c.tailKind, input.tail) +
                                   (o.retrace ? kRetraceCost : 0.f);
            c.score = shared + endCost(c.headKind, input.head) + endCost(c.tailKind, input.tail) +
                      headCost + tailCost + orientationCost;
            c.orientationCost = orientationCost;
            const int startKey = o.startKind == RouteEndKind::Hidden ? -1 : o.startGraphIndex;
            const int endKey = o.endKind == RouteEndKind::Hidden ? -1 : o.endGraphIndex;
            c.labeling = assignment == 0 ? std::make_pair(startKey, endKey) : std::make_pair(endKey, startKey);
            c.summary = QStringLiteral("route %1%2 len=%3 head=%4(%5,%6) tail=%7(%8,%9) "
                                       "cost: length=%10 ends=%11 headPred=%12 tailPred=%13 "
                                       "junction=%14 orient=%15 turning=%16 total=%17")
                .arg(o.path, assignment == 1 ? QStringLiteral(" reversed") : QString())
                .arg(o.length, 0, 'f', 1)
                .arg(routeEndKindName(c.headKind))
                .arg(c.points.front().x, 0, 'f', 1).arg(c.points.front().y, 0, 'f', 1)
                .arg(routeEndKindName(c.tailKind))
                .arg(c.points.back().x, 0, 'f', 1).arg(c.points.back().y, 0, 'f', 1)
                .arg(o.lengthCost, 0, 'f', 2)
                .arg(endsCost, 0, 'f', 2)
                .arg(headCost, 0, 'f', 2)
                .arg(tailCost, 0, 'f', 2)
                .arg(o.junctionCost, 0, 'f', 2)
                .arg(orientationCost, 0, 'f', 1)
                .arg(c.turning, 0, 'f', 2)
                .arg(c.score, 0, 'f', 2);
            scored.push_back(std::move(c));
        }
    }

    // Continuity decides which visible end is head and which is tail; loop
    // orientation only chooses among routes with that labeling, unless the
    // continuity evidence for the labeling is itself close.
    std::map<std::pair<int, int>, float> bestByLabeling;
    for (const RouteCandidate& c : scored) {
        const float base = c.score - c.orientationCost;
        auto it = bestByLabeling.find(c.labeling);
        if (it == bestByLabeling.end() || base < it->second) bestByLabeling[c.labeling] = base;
    }
    if (bestByLabeling.size() > 1) {
        std::vector<std::pair<float, std::pair<int, int>>> order;
        for (const auto& [key, base] : bestByLabeling) order.push_back({base, key});
        std::sort(order.begin(), order.end());
        if (order[1].first - order[0].first >= kLabelingMargin) {
            const auto keep = order[0].second;
            scored.erase(std::remove_if(scored.begin(), scored.end(),
                                        [&](const RouteCandidate& c) { return c.labeling != keep; }),
                         scored.end());
        }
    }
    std::sort(scored.begin(), scored.end(),
              [](const RouteCandidate& a, const RouteCandidate& b) { return a.score < b.score; });
    result.decisions << QStringLiteral("route selection: bodyLength=%1 window=[%2,%3] nodes=%4 edges=%5 "
                                       "generated=%6 rejectedByLength=%7 scored=%8 orientationRef=%9")
        .arg(L, 0, 'f', 1)
        .arg(kRouteMinLengthFraction * L, 0, 'f', 1).arg(kRouteMaxLengthFraction * L, 0, 'f', 1)
        .arg(routes.nodes).arg(routes.edges)
        .arg(result.generated).arg(result.rejectedByLength).arg(scored.size())
        .arg(input.hasOrientationReference ? QString::number(input.orientationReference, 'f', 2)
                                           : QStringLiteral("none"));
    if (scored.empty()) {
        result.decisions << QStringLiteral("route selection: no route within the body-length window; frame unresolved");
        return result;
    }
    for (int i = 0; i < std::min(kRankedKept, static_cast<int>(scored.size())); ++i) {
        result.decisions << QStringLiteral("  #%1 %2").arg(i).arg(scored[i].summary);
        result.ranked.push_back(scored[i]);
    }
    result.best = scored.front();
    result.found = true;
    return result;
}

} // namespace Centerline
