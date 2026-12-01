#include <cmath>
#include <random>

#include "../src/physics/world.h"
#include "test_framework.h"

namespace {

bool near(Vec2 a, Vec2 b, float eps) { return length(a - b) <= eps; }

// distance from q to the polyline
float polylineDistance(const std::vector<Vec2>& pts, Vec2 q) {
    float best = 1e30f;
    for (size_t i = 0; i + 1 < pts.size(); i++) {
        Vec2 a = pts[i], d = pts[i + 1] - a;
        float t = lengthSq(d) > 0 ? std::clamp(dot(q - a, d) / lengthSq(d), 0.0f, 1.0f) : 0.0f;
        best = std::min(best, length(q - (a + d * t)));
    }
    return best;
}

std::vector<Vec2> randomCurve(std::mt19937& rng, int n) {
    std::uniform_real_distribution<float> u(0, 800);
    std::vector<Vec2> P(n);
    for (Vec2& p : P) p = {u(rng), u(rng)};
    return P;
}

}  // namespace

TEST(bezier_evaluation_matches_bernstein_form) {
    // parabola y = x^2 for x in [-1, 1]
    std::vector<Vec2> Q = {{-1, 1}, {0, -1}, {1, 1}};
    for (float t = 0; t <= 1.0001f; t += 0.125f) {
        float x = 2 * t - 1;
        CHECK(near(bezierPoint(Q, t), {x, x * x}, 1e-5f));
    }
    CHECK(std::fabs(std::fabs(bezierCurvature(Q, 0.5f)) - 2.0f) < 1e-4f);

    std::mt19937 rng(3);
    for (int n : {1, 2, 3, 4, 7, 12, 30}) {
        std::vector<Vec2> P = randomCurve(rng, n);
        CHECK(near(bezierPoint(P, 0), P.front(), 1e-3f));
        CHECK(near(bezierPoint(P, 1), P.back(), 1e-3f));
        std::vector<float> w;
        for (float t : {0.0f, 0.13f, 0.5f, 0.77f, 1.0f}) {
            bernsteinWeights(n, t, w);
            Vec2 sum{0, 0};
            float total = 0;
            for (int i = 0; i < n; i++) {
                sum += P[i] * w[i];
                total += w[i];
                CHECK(w[i] >= 0);
            }
            CHECK(std::fabs(total - 1) < 1e-5f);
            CHECK_MSG(near(sum, bezierPoint(P, t), 2e-2f), "n=%d t=%.2f", n, t);
            // the last de Casteljau level is the point itself
            std::vector<std::vector<Vec2>> levels;
            bezierLevels(P, t, levels);
            CHECK((int)levels.size() == n && levels.back().size() == 1);
            CHECK(near(levels.back()[0], bezierPoint(P, t), 1e-3f));
        }
    }
}

TEST(bezier_derivatives_match_finite_differences) {
    std::mt19937 rng(5);
    for (int n : {2, 3, 5, 9}) {
        std::vector<Vec2> P = randomCurve(rng, n);
        for (float t : {0.1f, 0.4f, 0.9f}) {
            const float e = 1e-3f;
            Vec2 fd = (bezierPoint(P, t + e) - bezierPoint(P, t - e)) / (2 * e);
            Vec2 d = bezierDerivative(P, t);
            CHECK_MSG(length(fd - d) <= 2e-2f * std::max(1.0f, length(d)), "n=%d t=%.1f", n, t);
            Vec2 fd2 = (bezierDerivative(P, t + e) - bezierDerivative(P, t - e)) / (2 * e);
            Vec2 d2 = bezierSecondDerivative(P, t);
            CHECK_MSG(length(fd2 - d2) <= 2e-2f * std::max(1.0f, length(d2)), "n=%d t=%.1f (2nd)", n, t);
        }
    }
}

TEST(bezier_elevate_and_split_keep_the_curve) {
    std::mt19937 rng(9);
    for (int n : {2, 4, 8}) {
        std::vector<Vec2> P = randomCurve(rng, n);
        std::vector<Vec2> E = bezierElevate(P);
        CHECK(E.size() == P.size() + 1);
        for (float t = 0; t <= 1.0001f; t += 0.1f) CHECK(near(bezierPoint(E, t), bezierPoint(P, t), 1e-2f));

        std::vector<Vec2> L, R;
        const float s = 0.3f;
        bezierSplit(P, s, L, R);
        CHECK(L.size() == P.size() && R.size() == P.size());
        for (float t = 0; t <= 1.0001f; t += 0.1f) {
            CHECK(near(bezierPoint(L, t), bezierPoint(P, s * t), 1e-2f));
            CHECK(near(bezierPoint(R, t), bezierPoint(P, s + (1 - s) * t), 1e-2f));
        }
    }
}

TEST(bezier_flatten_respects_tolerance) {
    std::mt19937 rng(11);
    for (int n : {2, 3, 6, 20, 64}) {
        std::vector<Vec2> P = randomCurve(rng, n);
        std::vector<Vec2> pts;
        std::vector<float> ts;
        bezierFlatten(P, 0.5f, 30, pts, &ts);
        CHECK(pts.size() == ts.size() && pts.size() >= 2);
        CHECK(near(pts.front(), P.front(), 1e-3f) && near(pts.back(), P.back(), 1e-3f));
        for (size_t i = 1; i < ts.size(); i++) CHECK(ts[i] > ts[i - 1]);
        float worst = 0;
        for (int k = 0; k <= 2000; k++) worst = std::max(worst, polylineDistance(pts, bezierPoint(P, k / 2000.0f)));
        CHECK_MSG(worst < 0.75f, "n=%d: curve %.2f px from its polyline", n, worst);
    }
    CHECK(std::fabs(bezierLength({{0, 0}, {100, 0}, {300, 0}}) - 300) < 0.5f);
}

TEST(balls_rest_on_a_bezier_curve) {
    World w;
    w.bounds = {0, 0, 1000, 800};
    // a valley across the world
    w.curves.push_back({{{50, 250}, {300, 900}, {700, 900}, {950, 250}}, 12, 0});
    for (int i = 0; i < 250; i++) w.addParticle({200.0f + (i % 25) * 24, 60.0f + (i / 25) * 18}, {0, 0}, 6, 0);
    for (int s = 0; s < 500; s++) w.step();
    CHECK(!w.curveColliders().empty());
    int inside = 0, below = 0;
    for (int i = 0; i < w.p.size(); i++) {
        Vec2 q{w.p.x[i], w.p.y[i]};
        for (const Body& b : w.curveColliders()) inside += pointInBody(b, q);
        below += q.y > 790 - 6;  // fell through to the floor
    }
    CHECK_MSG(inside == 0, "%d balls inside the curve", inside);
    CHECK_MSG(below == 0, "%d balls fell through the curve", below);
}

TEST(moving_curve_pushes_balls_instead_of_passing_through) {
    for (Integrator integ : {Integrator::SymplecticEuler, Integrator::Verlet}) {
        World w;
        w.bounds = {0, 0, 1000, 1000};
        w.params.integrator = integ;
        w.curves.push_back({{{100, 600}, {500, 1000}, {900, 600}}, 10, 0});  // valley, bottom at y = 800
        for (int i = 0; i < 40; i++) w.addParticle({270.0f + i * 12, 600}, {0, 0}, 5, 0);
        for (int s = 0; s < 200; s++) w.step();  // settle on the curve
        // lift the whole curve by 400 px over one second (fast enough to tunnel if it teleported)
        for (int s = 0; s < 60; s++) {
            for (Vec2& c : w.curves[0].ctrl) c.y -= 400.0f / 60;
            w.step();
        }
        for (int s = 0; s < 30; s++) w.step();
        int fallen = 0;
        for (int i = 0; i < w.p.size(); i++) fallen += w.p.y[i] > 410;  // the lifted valley's bottom is at y = 400
        CHECK_MSG(fallen == 0, "%s: %d of %d balls went through the rising curve",
                  integ == Integrator::Verlet ? "Verlet" : "Euler", fallen, w.p.size());
        // the colliders follow the control points exactly once the motion stops
        std::vector<Body> expect;
        World::buildCurveCollider(w.curves[0].ctrl, 10, 0, nullptr, expect);
        CHECK(expect.size() == w.curveColliders().size());
        for (size_t k = 0; k < expect.size() && k < w.curveColliders().size(); k++) {
            CHECK(near(expect[k].pos, w.curveColliders()[k].pos, 1e-3f));
            CHECK(length(w.curveColliders()[k].vel) == 0);
        }
    }
}

TEST(curve_colliders_are_convex_for_wild_curves) {
    std::mt19937 rng(21);
    for (int trial = 0; trial < 50; trial++) {
        std::vector<Vec2> P = randomCurve(rng, 2 + trial % 12);
        if (trial % 7 == 0) P[1] = P[0];  // coincident control points / cusps
        std::vector<Body> out;
        World::buildCurveCollider(P, 4 + trial % 20, 0, nullptr, out);
        CHECK(!out.empty());
        for (const Body& b : out) {
            size_t n = b.world.size();
            for (size_t i = 0; i < n; i++) {
                float c = cross(b.world[(i + 1) % n] - b.world[i], b.world[(i + 2) % n] - b.world[(i + 1) % n]);
                CHECK_MSG(c > 0 && std::isfinite(c), "trial %d: piece not convex", trial);
            }
            // internal (joint) edges are the ends of a quad: across the strip, not along it
            if (n == 4 && b.internalEdges) {
                Vec2 along = normalize(b.world[1] - b.world[0]);  // edge 0 is a side
                for (size_t i = 0; i < 4; i++)
                    if (b.isInternalEdge(i)) CHECK_MSG(std::fabs(dot(b.normals[i], along)) > 0.5f, "trial %d: internal edge %zu", trial, i);
            }
        }
    }
}

TEST(deep_pile_of_small_balls_stays_on_a_thin_curve) {
    World w;
    w.bounds = {0, 0, 1000, 800};
    w.setThreads(2);
    // ends touch the side walls, so the only way below is through the curve
    w.curves.push_back({{{6, 250}, {200, 950}, {800, 950}, {994, 250}}, 12, 0});
    std::mt19937 rng(4);
    std::uniform_real_distribution<float> u(0, 1);
    for (int i = 0; i < 1000; i++) w.addParticle({150 + 700 * u(rng), 20 + 280 * u(rng)}, {0, 0}, 2.2f + 0.8f * u(rng), 0);
    for (int s = 0; s < 700; s++) w.step();
    int below = 0;
    for (int i = 0; i < w.p.size(); i++) below += w.p.y[i] > 790;
    CHECK_MSG(below == 0, "%d small balls were squeezed through the curve", below);
}

TEST(box_slides_down_a_curve_like_down_a_wall) {
    // the curve is a straight 30 degree incline made of many joined pieces; a
    // frictionless box must slide down it as fast as down a single wall piece
    auto slide = [](bool curve, bool ball) {
        World w;
        w.bounds = {0, 0, 1200, 900};
        w.params.friction = 0;
        w.params.restitution = 0;
        Vec2 a{100, 200}, b{100 + 900 * 0.866f, 200 + 900 * 0.5f};
        if (curve) w.curves.push_back({{a, a + (b - a) * 0.3f, a + (b - a) * 0.7f, b}, 12, 0});
        else w.bodies.push_back(makeWallBody(a, b, 12, 0));
        Vec2 d = normalize(b - a), n{d.y, -d.x};  // n points up, away from the incline
        Vec2 start = a + d * 120 + n * (6 + 15 + 1);
        if (ball) w.addParticle(start, {0, 0}, 8, 0);
        else w.bodies.push_back(makeBoxBody(start, 30, 30, std::atan2(d.y, d.x), kDefaultDensity, 0));
        for (int s = 0; s < 45; s++) w.step();
        return ball ? Vec2{w.p.vx[0], w.p.vy[0]} : w.bodies.back().vel;
    };
    for (bool ball : {false, true}) {
        Vec2 onWall = slide(false, ball), onCurve = slide(true, ball);
        CHECK_MSG(length(onWall) > 100, "%s on the wall: %.1f px/s", ball ? "ball" : "box", length(onWall));
        CHECK_MSG(std::fabs(length(onCurve) - length(onWall)) < 0.05f * length(onWall), "%s: curve %.1f vs wall %.1f px/s",
                  ball ? "ball" : "box", length(onCurve), length(onWall));
    }
}
