#include "bezier.h"

#include <cmath>

namespace {

// de Casteljau on n points (in place); returns the final point.
Vec2 casteljau(Vec2* q, int n, float t) {
    for (int level = n - 1; level > 0; level--)
        for (int i = 0; i < level; i++) q[i] = q[i] + (q[i + 1] - q[i]) * t;
    return q[0];
}

// Evaluates the curve whose control points are the k-th forward differences of P.
Vec2 differenceCurve(const std::vector<Vec2>& P, int k, float t) {
    int n = (int)P.size() - k;
    if (n <= 0) return {0, 0};
    std::vector<Vec2> heap;
    Vec2 stack[kMaxBezierPoints];
    Vec2* q = stack;
    if ((int)P.size() > kMaxBezierPoints) {
        heap.resize(P.size());
        q = heap.data();
    }
    for (int i = 0; i < (int)P.size(); i++) q[i] = P[i];
    for (int d = 0; d < k; d++)
        for (int i = 0; i + d + 1 < (int)P.size(); i++) q[i] = q[i + 1] - q[i];
    return casteljau(q, n, t);
}

void flattenRange(const std::vector<Vec2>& P, float t0, Vec2 a, float t1, Vec2 b, float tol, float maxSeg, int depth,
                  std::vector<Vec2>& pts, std::vector<float>* ts) {
    // a high-degree curve can loop back between two samples, so always subdivide
    // a few times before trusting the flatness test
    const int minDepth = 4, maxDepth = 14;
    float tm = 0.5f * (t0 + t1);
    Vec2 m = bezierPoint(P, tm);
    bool flat = depth >= minDepth;
    if (flat && depth < maxDepth) {
        if (lengthSq(b - a) > maxSeg * maxSeg) {
            flat = false;
        } else {
            // distance of three interior samples from the chord a-b
            Vec2 d = b - a;
            float len = length(d);
            const float probes[3] = {0.25f, 0.5f, 0.75f};
            for (float f : probes) {
                Vec2 q = f == 0.5f ? m : bezierPoint(P, t0 + (t1 - t0) * f);
                float dist = len > 1e-6f ? std::fabs(cross(d, q - a)) / len : length(q - a);
                if (dist > tol) {
                    flat = false;
                    break;
                }
            }
        }
    }
    if (flat || depth >= maxDepth) {
        pts.push_back(b);
        if (ts) ts->push_back(t1);
        return;
    }
    flattenRange(P, t0, a, tm, m, tol, maxSeg, depth + 1, pts, ts);
    flattenRange(P, tm, m, t1, b, tol, maxSeg, depth + 1, pts, ts);
}

}  // namespace

Vec2 bezierPoint(const std::vector<Vec2>& P, float t) { return differenceCurve(P, 0, t); }

void bezierLevels(const std::vector<Vec2>& P, float t, std::vector<std::vector<Vec2>>& levels) {
    levels.clear();
    if (P.empty()) return;
    levels.push_back(P);
    while (levels.back().size() > 1) {
        const std::vector<Vec2>& prev = levels.back();
        std::vector<Vec2> next(prev.size() - 1);
        for (size_t i = 0; i + 1 < prev.size(); i++) next[i] = prev[i] + (prev[i + 1] - prev[i]) * t;
        levels.push_back(std::move(next));
    }
}

Vec2 bezierDerivative(const std::vector<Vec2>& P, float t) {
    int n = (int)P.size() - 1;  // degree
    if (n < 1) return {0, 0};
    return differenceCurve(P, 1, t) * (float)n;
}

Vec2 bezierSecondDerivative(const std::vector<Vec2>& P, float t) {
    int n = (int)P.size() - 1;
    if (n < 2) return {0, 0};
    return differenceCurve(P, 2, t) * (float)(n * (n - 1));
}

float bezierCurvature(const std::vector<Vec2>& P, float t) {
    Vec2 d1 = bezierDerivative(P, t), d2 = bezierSecondDerivative(P, t);
    float s = length(d1);
    if (s < 1e-6f) return 0;
    return cross(d1, d2) / (s * s * s);
}

void bernsteinWeights(int n, float t, std::vector<float>& out) {
    out.assign(std::max(n, 0), 0.0f);
    if (n <= 0) return;
    // de Casteljau run on the unit vectors: start with a single 1 and spread it
    out[0] = 1;
    for (int k = 1; k < n; k++) {
        // raise the degree of the basis from k-1 to k: B_{i,k} = (1-t) B_{i,k-1} + t B_{i-1,k-1}
        for (int i = k; i >= 0; i--) out[i] = (1 - t) * (i < k ? out[i] : 0.0f) + t * (i > 0 ? out[i - 1] : 0.0f);
    }
}

void bezierSplit(const std::vector<Vec2>& P, float t, std::vector<Vec2>& left, std::vector<Vec2>& right) {
    std::vector<std::vector<Vec2>> levels;
    bezierLevels(P, t, levels);
    left.clear();
    right.clear();
    for (const auto& l : levels) left.push_back(l.front());
    for (auto it = levels.rbegin(); it != levels.rend(); ++it) right.push_back(it->back());
}

std::vector<Vec2> bezierElevate(const std::vector<Vec2>& P) {
    int n = (int)P.size();  // old point count = degree + 1
    if (n == 0) return {};
    std::vector<Vec2> Q(n + 1);
    Q[0] = P[0];
    Q[n] = P[n - 1];
    for (int i = 1; i < n; i++) {
        float a = (float)i / n;
        Q[i] = P[i - 1] * a + P[i] * (1 - a);
    }
    return Q;
}

void bezierFlatten(const std::vector<Vec2>& P, float tolerance, float maxSegment, std::vector<Vec2>& pts,
                   std::vector<float>* ts) {
    pts.clear();
    if (ts) ts->clear();
    if (P.empty()) return;
    Vec2 a = P.front(), b = P.back();
    pts.push_back(a);
    if (ts) ts->push_back(0);
    if (P.size() == 1) return;
    flattenRange(P, 0, a, 1, b, std::max(tolerance, 1e-3f), std::max(maxSegment, 0.5f), 0, pts, ts);
}

float bezierLength(const std::vector<Vec2>& P) {
    std::vector<Vec2> pts;
    bezierFlatten(P, 0.05f, 8, pts);
    float len = 0;
    for (size_t i = 1; i < pts.size(); i++) len += length(pts[i] - pts[i - 1]);
    return len;
}
