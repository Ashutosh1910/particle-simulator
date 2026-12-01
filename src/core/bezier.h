#pragma once
// Bezier curves of any degree. A curve with n control points P0..P(n-1) has
// degree n-1:  B(t) = sum_i C(n-1, i) t^i (1-t)^(n-1-i) P_i,  t in [0, 1].
// Everything here evaluates with de Casteljau's algorithm (repeated linear
// interpolation), which stays numerically stable for high degrees.
#include <vector>

#include "math2.h"

constexpr int kMaxBezierPoints = 64;

// Point on the curve at parameter t. Empty input gives (0, 0).
Vec2 bezierPoint(const std::vector<Vec2>& P, float t);

// All de Casteljau levels at t: levels[0] = P, levels[k] has n-k points and
// levels[n-1] holds the single point B(t). The last two levels span the tangent.
void bezierLevels(const std::vector<Vec2>& P, float t, std::vector<std::vector<Vec2>>& levels);

// First and second derivatives dB/dt and d2B/dt2 (zero below degree 1 / 2).
Vec2 bezierDerivative(const std::vector<Vec2>& P, float t);
Vec2 bezierSecondDerivative(const std::vector<Vec2>& P, float t);

// Signed curvature (1/radius; > 0 turns towards +y-cross, i.e. clockwise on screen).
// Returns 0 where the curve is degenerate (zero speed).
float bezierCurvature(const std::vector<Vec2>& P, float t);

// Bernstein weights of every control point at t (they sum to 1).
void bernsteinWeights(int n, float t, std::vector<float>& out);

// Splits the curve at t into two curves of the same degree that together trace it.
void bezierSplit(const std::vector<Vec2>& P, float t, std::vector<Vec2>& left, std::vector<Vec2>& right);

// Same curve, one degree higher (one more control point).
std::vector<Vec2> bezierElevate(const std::vector<Vec2>& P);

// Polyline approximation: consecutive points are at most `maxSegment` apart and
// the curve deviates from each chord by at most `tolerance`. `ts` (optional)
// receives the parameter of every point. Always starts at P0 and ends at P(n-1).
void bezierFlatten(const std::vector<Vec2>& P, float tolerance, float maxSegment, std::vector<Vec2>& pts,
                   std::vector<float>* ts = nullptr);

// Arc length (from a fine flattening).
float bezierLength(const std::vector<Vec2>& P);
