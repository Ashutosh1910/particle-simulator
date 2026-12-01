// Bezier curve colliders: each curve is flattened into a polyline and turned
// into a strip of thin static convex pieces, which the rigid-body code already
// collides with particles and polygons. A curve that is reshaped while time
// runs is moved over the substeps with a velocity, so it pushes (and carries)
// what it touches instead of teleporting through it.
#include <cmath>

#include "world.h"

namespace {

constexpr float kPi = 3.14159265f;

bool isConvexQuad(const Vec2 v[4]) {
    float sign = 0;
    for (int i = 0; i < 4; i++) {
        float c = cross(v[(i + 1) % 4] - v[i], v[(i + 2) % 4] - v[(i + 1) % 4]);
        if (std::fabs(c) < 1e-4f) return false;
        if (sign == 0) sign = c;
        else if ((c > 0) != (sign > 0)) return false;
    }
    return true;
}

}  // namespace

void World::buildCurveCollider(const std::vector<Vec2>& ctrl, float thickness, uint32_t color,
                               const std::vector<Vec2>* velocityCtrl, std::vector<Body>& out) {
    if (ctrl.size() < 2) return;
    const float hw = 0.5f * std::max(thickness, 2.0f);
    auto velocityAt = [&](float t) {
        return velocityCtrl && velocityCtrl->size() == ctrl.size() ? bezierPoint(*velocityCtrl, t) : Vec2{0, 0};
    };
    auto cap = [&](Vec2 c, float t) {
        Body b = makeRegularPolygonBody(c, hw, 8, kPi / 8, 0, color);
        b.vel = velocityAt(t);
        out.push_back(std::move(b));
    };

    std::vector<Vec2> raw;
    std::vector<float> rawT;
    bezierFlatten(ctrl, 0.5f, std::max(24.0f, 3 * hw), raw, &rawT);
    // drop near-duplicate points (coincident control points, cusps)
    std::vector<Vec2> pts;
    std::vector<float> ts;
    for (size_t i = 0; i < raw.size(); i++) {
        if (!pts.empty() && lengthSq(raw[i] - pts.back()) < 0.25f) {
            if (i + 1 == raw.size()) {  // keep the true end point
                pts.back() = raw[i];
                ts.back() = rawT[i];
            }
            continue;
        }
        pts.push_back(raw[i]);
        ts.push_back(rawT[i]);
    }
    if (pts.size() < 2) {  // all control points (nearly) coincide
        cap(ctrl.front(), 0);
        return;
    }

    const int segs = (int)pts.size() - 1;
    std::vector<Vec2> normal(segs);
    for (int k = 0; k < segs; k++) {
        Vec2 d = normalize(pts[k + 1] - pts[k]);
        normal[k] = {-d.y, d.x};
    }
    // offset of joint j as seen from segment k (mitred when the turn is gentle)
    std::vector<bool> sharp(pts.size(), false);
    std::vector<Vec2> mitre(pts.size());
    for (int j = 0; j < (int)pts.size(); j++) {
        if (j == 0 || j == segs) continue;
        Vec2 m = normal[j - 1] + normal[j];
        float ml = length(m);
        if (ml < 1e-3f) {
            sharp[j] = true;
            continue;
        }
        m = m / ml;
        float c = dot(m, normal[j]);  // cos(half the turn angle)
        if (c < 0.7f) sharp[j] = true;  // turns over ~90 degrees get a round joint instead
        else mitre[j] = m * (hw / c);
    }
    auto offset = [&](int j, int k) { return j == 0 || j == segs || sharp[j] ? normal[k] * hw : mitre[j]; };

    cap(pts.front(), ts.front());
    for (int k = 0; k < segs; k++) {
        Vec2 a = pts[k], b = pts[k + 1];
        Vec2 oa = offset(k, k), ob = offset(k + 1, k);
        Vec2 v[4] = {a + oa, b + ob, b - ob, a - oa};
        if (!isConvexQuad(v)) {
            // very short piece in a tight bend: plain rectangle plus round joints
            Vec2 n = normal[k] * hw;
            Vec2 r[4] = {a + n, b + n, b - n, a - n};
            for (int i = 0; i < 4; i++) v[i] = r[i];
            if (k > 0) sharp[k] = true;
            if (k + 1 < segs) sharp[k + 1] = true;
        }
        Body body = makePolygonBody({v[0], v[1], v[2], v[3]}, 0, color);
        // edges 1 and 3 are the piece's ends (in either winding); inside the curve
        // they are glued to the neighbours and must not act as contact faces
        if (k + 1 < segs) body.internalEdges |= 1u << 1;
        if (k > 0) body.internalEdges |= 1u << 3;
        body.vel = velocityAt(0.5f * (ts[k] + ts[k + 1]));
        out.push_back(std::move(body));
    }
    for (int j = 1; j < segs; j++)
        if (sharp[j]) cap(pts[j], ts[j]);
    cap(pts.back(), ts.back());
}

void World::snapCurves() {
    curvePlaced_.clear();
    for (const Curve& c : curves) curvePlaced_.push_back({c.ctrl, c.thickness});
    placeCurves(1, 0);
}

bool World::beginCurveStep() {
    bool structural = curvePlaced_.size() != curves.size();
    bool moving = false;
    for (size_t i = 0; i < curves.size() && !structural; i++) {
        const CurveState& was = curvePlaced_[i];
        const Curve& now = curves[i];
        if (was.ctrl.size() != now.ctrl.size() || was.thickness != now.thickness) structural = true;
        else
            for (size_t k = 0; k < now.ctrl.size() && !moving; k++)
                moving = now.ctrl[k].x != was.ctrl[k].x || now.ctrl[k].y != was.ctrl[k].y;
    }
    if (structural) {
        snapCurves();
        return false;
    }
    return moving;
}

void World::placeCurves(float s, float frameDt) {
    curveBodies_.clear();
    std::vector<Vec2> blend, vel;
    for (size_t i = 0; i < curves.size(); i++) {
        const Curve& c = curves[i];
        const std::vector<Vec2>& from = i < curvePlaced_.size() && curvePlaced_[i].ctrl.size() == c.ctrl.size()
                                            ? curvePlaced_[i].ctrl
                                            : c.ctrl;
        blend.resize(c.ctrl.size());
        vel.resize(c.ctrl.size());
        for (size_t k = 0; k < c.ctrl.size(); k++) {
            blend[k] = from[k] + (c.ctrl[k] - from[k]) * s;
            vel[k] = frameDt > 0 ? (c.ctrl[k] - from[k]) / frameDt : Vec2{0, 0};
        }
        buildCurveCollider(blend, c.thickness, c.color, frameDt > 0 ? &vel : nullptr, curveBodies_);
    }
}
