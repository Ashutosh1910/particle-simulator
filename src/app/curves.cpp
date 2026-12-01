// Bezier curves in the app: editing (Curve tool, handle dragging, erasing),
// drawing (solid strip, control polygon, de Casteljau construction) and the
// curve's panel controls and info card.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "app.h"
#include "raygui.h"
#include "rlgl.h"

namespace {

const Color kText{220, 224, 232, 255};
const Color kDim{150, 156, 170, 255};
constexpr float kHandleReach = 11;  // px: how close the cursor must be to grab a handle
constexpr float kEdgeReach = 8;     // px: clicking this close to a control-polygon edge inserts a point

Color unpack(uint32_t c) {
    Color out;
    std::memcpy(&out, &c, 4);
    return out;
}

// colour of control point i of n; the info card uses the same colours for the Bernstein weights
Color handleColor(int i, int n) { return ColorFromHSV(n > 1 ? 280.0f * i / (n - 1) : 0.0f, 0.55f, 1.0f); }

uint32_t curveColor(int k) {
    static const uint32_t colors[] = {packRGBA(98, 118, 150), packRGBA(140, 110, 150), packRGBA(100, 140, 120),
                                      packRGBA(150, 125, 95)};
    return colors[k % 4];
}

std::string fmt(const char* f, double v) {
    char buf[64];
    std::snprintf(buf, sizeof buf, f, v);
    return buf;
}

void fillPolygon(const std::vector<Vec2>& v, Vec2 c, Color col) {
    rlBegin(RL_TRIANGLES);
    rlColor4ub(col.r, col.g, col.b, col.a);
    for (size_t i = 0; i < v.size(); i++) {
        rlCheckRenderBatchLimit(3);
        const Vec2 &a = v[i], &b = v[(i + 1) % v.size()];
        rlVertex2f(c.x, c.y);
        rlVertex2f(a.x, a.y);
        rlVertex2f(b.x, b.y);
    }
    rlEnd();
}

void polyline(const std::vector<Vec2>& pts, float thick, Color c) {
    for (size_t i = 0; i + 1 < pts.size(); i++) DrawLineEx({pts[i].x, pts[i].y}, {pts[i + 1].x, pts[i + 1].y}, thick, c);
}

void dashedLine(Vec2 a, Vec2 b, float thick, Color c) {
    float len = length(b - a);
    if (len < 1e-3f) return;
    Vec2 d = (b - a) / len;
    for (float s = 0; s < len; s += 11) {
        Vec2 p = a + d * s, q = a + d * std::min(s + 6, len);
        DrawLineEx({p.x, p.y}, {q.x, q.y}, thick, c);
    }
}

float segmentDistance(Vec2 p, Vec2 a, Vec2 b, Vec2* closest) {
    Vec2 d = b - a;
    float t = lengthSq(d) > 0 ? std::clamp(dot(p - a, d) / lengthSq(d), 0.0f, 1.0f) : 0.0f;
    Vec2 c = a + d * t;
    if (closest) *closest = c;
    return length(p - c);
}

}  // namespace

// ---------------------------------------------------------------------------
// editing
// ---------------------------------------------------------------------------

App::CurveHandle App::pickCurveHandle(Vec2 pos) const {
    CurveHandle best;
    float bestD = kHandleReach;
    for (int c = 0; c < (int)world_.curves.size(); c++) {
        const auto& ctrl = world_.curves[c].ctrl;
        for (int k = 0; k < (int)ctrl.size(); k++) {
            float d = length(ctrl[k] - pos);
            // on a tie (stacked points) prefer the selected curve
            if (d < bestD || (d == bestD && c == selectedCurve_)) {
                bestD = d;
                best = {c, k};
            }
        }
    }
    return best;
}

int App::pickControlEdge(Vec2 pos, Vec2* at) const {
    if (!hasSelectedCurve()) return -1;
    const auto& ctrl = world_.curves[selectedCurve_].ctrl;
    int best = -1;
    float bestD = kEdgeReach;
    for (int k = 0; k + 1 < (int)ctrl.size(); k++) {
        Vec2 c;
        float d = segmentDistance(pos, ctrl[k], ctrl[k + 1], &c);
        if (d < bestD) {
            bestD = d;
            best = k;
            if (at) *at = c;
        }
    }
    return best;
}

void App::curveToolPress(Vec2 pos) {
    CurveHandle h = pickCurveHandle(pos);
    if (h.valid()) {  // drag an existing point (and select its curve)
        curveDrag_ = h;
        selectedCurve_ = h.curve;
        return;
    }
    if (hasSelectedCurve()) {
        Curve& c = world_.curves[selectedCurve_];
        if ((int)c.ctrl.size() >= kMaxBezierPoints) {
            toast("A curve can have at most " + std::to_string(kMaxBezierPoints) + " control points");
            return;
        }
        Vec2 at;
        int edge = pickControlEdge(pos, &at);
        int index;
        if (edge >= 0) {
            index = edge + 1;  // insert between the edge's two points
        } else {
            // extend the curve from whichever end is closer
            bool front = c.ctrl.size() >= 2 && lengthSq(pos - c.ctrl.front()) < lengthSq(pos - c.ctrl.back());
            index = front ? 0 : (int)c.ctrl.size();
        }
        c.ctrl.insert(c.ctrl.begin() + index, pos);
        curveDrag_ = {selectedCurve_, index};
    } else {
        Curve c;
        c.ctrl = {pos};
        c.thickness = curveThickness_;
        c.color = curveColor((int)world_.curves.size());
        world_.curves.push_back(c);
        selectedCurve_ = (int)world_.curves.size() - 1;
        curveDrag_ = {selectedCurve_, 0};
        toast("New curve: click again to add control points");
    }
    curvesEdited();
}

void App::deleteCurvePoint(CurveHandle h) {
    if (h.curve < 0 || h.curve >= (int)world_.curves.size()) return;
    auto& ctrl = world_.curves[h.curve].ctrl;
    if (h.point < 0 || h.point >= (int)ctrl.size()) return;
    ctrl.erase(ctrl.begin() + h.point);
    if (ctrl.empty()) {
        world_.curves.erase(world_.curves.begin() + h.curve);
        if (selectedCurve_ == h.curve) selectedCurve_ = -1;
        else if (selectedCurve_ > h.curve) selectedCurve_--;
    }
    curveDrag_ = {};
    curvesEdited();
}

void App::eraseCurvePoints(Vec2 pos, float radius) {
    bool changed = false;
    for (int c = (int)world_.curves.size() - 1; c >= 0; c--) {
        auto& ctrl = world_.curves[c].ctrl;
        size_t before = ctrl.size();
        ctrl.erase(std::remove_if(ctrl.begin(), ctrl.end(), [&](Vec2 q) { return length(q - pos) < radius; }), ctrl.end());
        if (ctrl.size() == before) continue;
        changed = true;
        if (ctrl.size() < 2) {  // a single point is no curve: remove it
            world_.curves.erase(world_.curves.begin() + c);
            if (selectedCurve_ == c) selectedCurve_ = -1;
            else if (selectedCurve_ > c) selectedCurve_--;
        }
    }
    if (changed) {
        curveDrag_ = {};
        curvesEdited();
    }
}

void App::moveCurveHandle(Vec2 pos) {
    const CurveHandle& h = curveDrag_;
    if (h.curve < 0 || h.curve >= (int)world_.curves.size()) return;
    auto& ctrl = world_.curves[h.curve].ctrl;
    if (h.point < 0 || h.point >= (int)ctrl.size()) return;
    if (ctrl[h.point].x == pos.x && ctrl[h.point].y == pos.y) return;
    ctrl[h.point] = pos;
    curvesEdited();
}

void App::curvesEdited() {
    // While running, the next step sweeps the curve to its new shape so it pushes
    // what it touches; while frozen, the colliders jump there right away.
    if (state_ != RunState::Running) world_.snapCurves();
    gpuDirty_ = true;
    world_.invalidate();
}

// ---------------------------------------------------------------------------
// drawing (world space, inside the world's scissor)
// ---------------------------------------------------------------------------

void App::drawCurves() {
    for (const Body& b : world_.curveColliders()) fillPolygon(b.world, b.pos, unpack(b.color));
    std::vector<Vec2> pts;
    for (const Curve& c : world_.curves) {
        if (c.ctrl.size() < 2) continue;
        bezierFlatten(c.ctrl, 0.5f, 40, pts);
        Color line = unpack(c.color);
        line = {(unsigned char)std::min(255, line.r + 70), (unsigned char)std::min(255, line.g + 70),
                (unsigned char)std::min(255, line.b + 70), 200};
        polyline(pts, 1.5f, line);
    }
}

void App::drawCurveHandles() {
    if (world_.curves.empty()) return;
    const bool interactive = tool_ == Tool::Grab || tool_ == Tool::Curve || tool_ == Tool::Erase;
    Vector2 m = GetMousePosition();
    CurveHandle hover;
    if (interactive && CheckCollisionPointRec(m, worldRect_) && !curveDrag_.valid() && !showHelp_ && !dropdownOpen_ &&
        press_ != Press::World)
        hover = pickCurveHandle({m.x, m.y});
    for (int c = 0; c < (int)world_.curves.size(); c++) {
        const auto& ctrl = world_.curves[c].ctrl;
        const bool selected = c == selectedCurve_;
        const int n = (int)ctrl.size();
        unsigned char alpha = interactive || selected ? 255 : 140;
        Color poly = selected ? Color{200, 210, 230, (unsigned char)(alpha * 0.7f)} : Color{150, 158, 175, (unsigned char)(alpha * 0.5f)};
        for (int k = 0; k + 1 < n; k++) dashedLine(ctrl[k], ctrl[k + 1], 1.2f, poly);
        for (int k = 0; k < n; k++) {
            Vector2 q{ctrl[k].x, ctrl[k].y};
            bool active = (hover.curve == c && hover.point == k) || (curveDrag_.curve == c && curveDrag_.point == k);
            Color fill = selected ? handleColor(k, n) : Color{170, 176, 190, 255};
            fill.a = alpha;
            float r = selected ? 6.5f : 5.0f;
            DrawCircleV(q, r + 1.5f, Color{15, 17, 22, alpha});
            DrawCircleV(q, r, fill);
            if (active) DrawCircleLinesV(q, kHandleReach, Color{255, 230, 120, 255});
            if (selected && n <= 24) {
                std::string label = "P" + std::to_string(k);
                text(label, q.x + 9, q.y - 20, 13, Color{fill.r, fill.g, fill.b, 230});
            }
        }
    }
}

void App::drawCurveConstruction() {
    if (!showConstruction_ || !hasSelectedCurve()) return;
    const auto& ctrl = world_.curves[selectedCurve_].ctrl;
    const int n = (int)ctrl.size();
    if (n < 2) return;
    const float t = curveT_;

    // the part of the curve traced so far (0..t)
    std::vector<Vec2> left, right, pts;
    bezierSplit(ctrl, t, left, right);
    bezierFlatten(left, 0.5f, 30, pts);
    polyline(pts, 3.5f, Color{255, 214, 102, 230});

    // de Casteljau: each level interpolates the previous one at t
    std::vector<std::vector<Vec2>> levels;
    bezierLevels(ctrl, t, levels);
    for (int k = 1; k + 1 < (int)levels.size(); k++) {
        const auto& L = levels[k];
        bool tangent = L.size() == 2;  // the last segment is tangent to the curve
        Color c = tangent ? Color{255, 214, 102, 255} : ColorFromHSV(170.0f + 140.0f * k / std::max(1, n - 2), 0.45f, 0.95f);
        if (!tangent) c.a = 190;
        for (size_t i = 0; i + 1 < L.size(); i++) DrawLineEx({L[i].x, L[i].y}, {L[i + 1].x, L[i + 1].y}, tangent ? 2.2f : 1.4f, c);
        for (Vec2 q : L) DrawCircleV({q.x, q.y}, 3, c);
    }

    // osculating circle (radius = 1 / curvature)
    Vec2 B = levels.back()[0];
    float kappa = bezierCurvature(ctrl, t);
    Vec2 d1 = bezierDerivative(ctrl, t);
    if (std::fabs(kappa) > 1.0f / 600 && lengthSq(d1) > 0) {  // skip nearly straight parts (huge circles)
        Vec2 nrm = normalize(Vec2{-d1.y, d1.x});
        Vec2 centre = B + nrm * (1.0f / kappa);
        DrawCircleLinesV({centre.x, centre.y}, 1.0f / std::fabs(kappa), Color{255, 140, 160, 110});
        DrawCircleV({centre.x, centre.y}, 2.5f, Color{255, 140, 160, 160});
    }
    DrawCircleV({B.x, B.y}, 8, Color{15, 17, 22, 255});
    DrawCircleV({B.x, B.y}, 6, Color{255, 236, 170, 255});
}

// ---------------------------------------------------------------------------
// info card (screen space, top-right of the world)
// ---------------------------------------------------------------------------

void App::drawCurveCard() {
    if (!showCurveCard_ || !hasSelectedCurve()) return;
    const auto& ctrl = world_.curves[selectedCurve_].ctrl;
    const int n = (int)ctrl.size();
    if (n < 2) return;
    const float t = curveT_;
    const float w = 300, chartH = 96, pad = 12;
    const float h = pad + 22 + 3 * 19 + 8 + chartH + 22 + pad;
    const float x = worldRect_.x + worldRect_.width - w - 10, y = worldRect_.y + 10;
    DrawRectangleRounded({x, y, w, h}, 0.06f, 6, Color{14, 16, 22, 225});
    DrawRectangleRoundedLinesEx({x, y, w, h}, 0.06f, 6, 1, Color{80, 88, 105, 255});

    float ty = y + pad;
    text("Bezier curve, degree " + std::to_string(n - 1), x + pad, ty, 16, WHITE, true);
    ty += 24;
    Vec2 B = bezierPoint(ctrl, t);
    text("t = " + fmt("%.3f", t) + "     B(t) = (" + fmt("%.0f", B.x) + ", " + fmt("%.0f", B.y) + ")", x + pad, ty, 14, kText);
    ty += 19;
    float kappa = bezierCurvature(ctrl, t);
    std::string curv = std::fabs(kappa) > 1e-6f ? "radius of curvature " + fmt("%.0f px", 1.0f / std::fabs(kappa)) : "straight here";
    text(std::to_string(n) + " control points     " + curv, x + pad, ty, 14, kText);
    ty += 19;
    // arc length only changes with the control points: recompute it when they do
    static std::vector<Vec2> lengthFor;
    static float cachedLength = 0;
    if (lengthFor.size() != ctrl.size() || !std::equal(ctrl.begin(), ctrl.end(), lengthFor.begin(),
                                                       [](Vec2 a, Vec2 b) { return a.x == b.x && a.y == b.y; })) {
        lengthFor = ctrl;
        cachedLength = bezierLength(ctrl);
    }
    text("length " + fmt("%.0f px", cachedLength) + "     speed |B'(t)| " + fmt("%.0f", length(bezierDerivative(ctrl, t))),
         x + pad, ty, 14, kText);
    ty += 27;

    // Bernstein weights: how much each control point pulls on B(t)
    Rectangle chart{x + pad, ty, w - 2 * pad, chartH};
    DrawRectangleRec(chart, Color{24, 27, 34, 255});
    auto px = [&](float tt, float b) { return Vector2{chart.x + tt * chart.width, chart.y + (1 - b) * chart.height}; };
    std::vector<float> wt, prev;
    const int samples = 48;
    bernsteinWeights(n, 0, prev);
    for (int s = 1; s <= samples; s++) {
        float tt = (float)s / samples;
        bernsteinWeights(n, tt, wt);
        for (int i = 0; i < n; i++) DrawLineEx(px(tt - 1.0f / samples, prev[i]), px(tt, wt[i]), 1.5f, handleColor(i, n));
        prev = wt;
    }
    DrawLineEx(px(t, 0), px(t, 1), 1, Color{255, 214, 102, 200});
    bernsteinWeights(n, t, wt);
    for (int i = 0; i < n; i++) DrawCircleV(px(t, wt[i]), 3, handleColor(i, n));
    text("Bernstein weights B_i(t): pull of each P_i", x + pad, chart.y + chart.height + 4, 13, kDim);
}

// ---------------------------------------------------------------------------
// panel
// ---------------------------------------------------------------------------

float App::drawCurveToolSection(float y) {
    const float bw = (panelW_ - 12) / 3;
    const bool sel = hasSelectedCurve();
    const bool canElevate = sel && world_.curves[selectedCurve_].ctrl.size() >= 2 &&
                            (int)world_.curves[selectedCurve_].ctrl.size() < kMaxBezierPoints;
    // draw all three buttons first, act afterwards (an action may change the selection)
    if (!sel) GuiDisable();
    bool newCurve = GuiButton({panelX_, y, bw, 26}, "New curve");
    if (!canElevate) GuiDisable();
    bool elevate = GuiButton({panelX_ + bw + 6, y, bw, 26}, "Degree +1");
    if (sel) GuiEnable();
    applyGuiLock();
    bool remove = GuiButton({panelX_ + 2 * (bw + 6), y, bw, 26}, "Delete curve");
    GuiEnable();
    applyGuiLock();
    if (sel && newCurve) {
        selectedCurve_ = -1;
        toast("Click in the world to start a new curve");
    } else if (canElevate && elevate) {
        auto& ctrl = world_.curves[selectedCurve_].ctrl;
        ctrl = bezierElevate(ctrl);
        curvesEdited();
        toast("Degree raised to " + std::to_string(ctrl.size() - 1) + ": same curve, one more control point");
    } else if (sel && remove) {
        world_.curves.erase(world_.curves.begin() + selectedCurve_);
        selectedCurve_ = -1;
        curveDrag_ = {};
        curvesEdited();
        toast("Curve deleted");
    }
    y += 30;
    const bool selNow = hasSelectedCurve();
    if (selNow) curveThickness_ = world_.curves[selectedCurve_].thickness;  // the slider shows the selected curve
    float before = curveThickness_;
    y = sliderRow(y, "Thickness", &curveThickness_, 4, 40, "%.0f px");
    if (selNow && curveThickness_ != before) {
        world_.curves[selectedCurve_].thickness = curveThickness_;
        curvesEdited();
    }
    if (selNow) {
        int n = (int)world_.curves[selectedCurve_].ctrl.size();
        y = noteRow(y, "Editing: degree " + std::to_string(std::max(0, n - 1)) + " (" + std::to_string(n) +
                           " points). Esc finishes it.",
                    kDim);
    } else {
        y = noteRow(y, "No curve selected: click to start a new one.", kDim);
    }
    return y;
}

float App::drawCurveViewGroup(float y) {
    const bool any = !world_.curves.empty();
    DrawLineEx({panelX_, y}, {panelX_ + panelW_, y}, 1, Color{55, 60, 72, 255});
    y += 8;
    text("Bezier curves", panelX_, y, 15, WHITE, true);
    if (!any) text("none yet: Curve tool (B)", panelX_ + 128, y + 1, 14, kDim);
    y += 24;
    y = checkRow(y, "Show de Casteljau construction", &showConstruction_, any);
    // animate checkbox and a t slider on one row
    if (!any) GuiDisable();
    GuiCheckBox({panelX_, y + 3, 16, 16}, "Animate t", &animateT_);
    float t = curveT_;
    GuiSliderBar({panelX_ + 128, y + 2, panelW_ - 128 - 50, 18}, nullptr, nullptr, &t, 0, 1);
    GuiEnable();
    applyGuiLock();
    if (t != curveT_) {
        curveT_ = t;
        animateT_ = false;  // dragging t takes over from the animation
    }
    std::string v = fmt("%.2f", curveT_);
    text(v, panelX_ + panelW_ - textWidth(v, 15), y + 3, 15, any ? kText : kDim);
    y += 26;
    y = checkRow(y, "Info card (Bernstein weights)", &showCurveCard_, any);
    return y;
}
