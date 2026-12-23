/**
 * @file correspondence.h
 * @brief Header-only full-auto & semi-auto mesh correspondence engine for NWayBlender
 * @section LICENSE The MIT License
 * @section requirements: Eigen 3 (optional OpenMP)
 * @version 0.30
 * @date 2026
 * @author Shizuo KAJI
 *
 * Supports:
 *   - Exact two-sided closest-point-on-triangle and iterative median-split TriangleBVH (3D & 2D UV)
 *   - Area-weighted surface centroid / covariance / RMS radius (tessellation-invariant)
 *   - Proper-rotation SO(3) Umeyama / PCA+trimmed-ICP pre-alignment
 *   - Scale-invariant, stiffness-annealed ARAP Non-Rigid ICP with reverse coverage pull
 *     and open-boundary protection
 *   - Semi-auto landmark parsing:
 *       baseVtx:targetVtx
 *       baseVtx:TtriIdx:u:v
 *       baseVtx:@x:y:z
 *   - Fold-safe barycentric binding with local orthonormal offset frame for live surface tracking
 */

#pragma once

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <numeric>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SVD>

#include "deformerConst.h"

namespace NWayCorrespondence {

using Eigen::Matrix3d;
using Eigen::MatrixXd;
using Eigen::Vector2d;
using Eigen::Vector3d;

// ---------------------------------------------------------------------------
// Basic geometry & orthonormal frame helpers
// ---------------------------------------------------------------------------

inline Vector3d safeNormalize(const Vector3d& v, const Vector3d& fallback = Vector3d(0.0, 0.0, 1.0)) {
    const double n = v.norm();
    if (n > 1e-15 && std::isfinite(n)) {
        return v / n;
    }
    return fallback;
}

inline Vector3d triangleNormal(const Vector3d& a, const Vector3d& b, const Vector3d& c) {
    return safeNormalize((b - a).cross(c - a), Vector3d::Zero());
}

inline bool triangleFrame(const Vector3d& a, const Vector3d& b, const Vector3d& c,
                          Vector3d& e1, Vector3d& e2, Vector3d& n) {
    const Vector3d ab = b - a;
    const Vector3d ac = c - a;
    const Vector3d cross = ab.cross(ac);
    const double cn = cross.norm();
    if (cn < 1e-15 || !std::isfinite(cn)) {
        e1 = Vector3d::UnitX();
        e2 = Vector3d::UnitY();
        n = Vector3d::UnitZ();
        return false;
    }
    n = cross / cn;
    e1 = safeNormalize(ab, Vector3d::UnitX());
    e2 = safeNormalize(n.cross(e1), Vector3d::UnitY());
    return true;
}

inline Vector3d closestPointOnSegment(const Vector3d& p, const Vector3d& a, const Vector3d& b, double& tOut) {
    const Vector3d ab = b - a;
    const double len2 = ab.squaredNorm();
    if (len2 < 1e-24 || !std::isfinite(len2)) {
        tOut = 0.0;
        return a;
    }
    double t = (p - a).dot(ab) / len2;
    t = std::max(0.0, std::min(1.0, t));
    tOut = t;
    return a + t * ab;
}

/**
 * @brief Exact two-sided Euclidean closest point on triangle (a, b, c).
 *        Uses Ericson's 7-Voronoi-region method. Never returns HUGE_VAL.
 */
inline Vector3d closestPointOnTriangle(const Vector3d& p,
                                       const Vector3d& a,
                                       const Vector3d& b,
                                       const Vector3d& c,
                                       Vector3d& baryOut) {
    const Vector3d ab = b - a;
    const Vector3d ac = c - a;
    const double area2 = ab.cross(ac).squaredNorm();
    if (area2 < 1e-24 || !std::isfinite(area2)) {
        // Degenerate triangle: pick closest of the three edges
        double t0, t1, t2;
        const Vector3d q0 = closestPointOnSegment(p, a, b, t0);
        const Vector3d q1 = closestPointOnSegment(p, b, c, t1);
        const Vector3d q2 = closestPointOnSegment(p, c, a, t2);
        const double d0 = (p - q0).squaredNorm();
        const double d1 = (p - q1).squaredNorm();
        const double d2 = (p - q2).squaredNorm();
        if (d0 <= d1 && d0 <= d2) {
            baryOut << 1.0 - t0, t0, 0.0;
            return q0;
        }
        if (d1 <= d2) {
            baryOut << 0.0, 1.0 - t1, t1;
            return q1;
        }
        baryOut << t2, 0.0, 1.0 - t2;
        return q2;
    }

    // Vertex region outside A
    const Vector3d ap = p - a;
    const double d1 = ab.dot(ap);
    const double d2 = ac.dot(ap);
    if (d1 <= 0.0 && d2 <= 0.0) {
        baryOut << 1.0, 0.0, 0.0;
        return a;
    }

    // Vertex region outside B
    const Vector3d bp = p - b;
    const double d3 = ab.dot(bp);
    const double d4 = ac.dot(bp);
    if (d3 >= 0.0 && d4 <= d3) {
        baryOut << 0.0, 1.0, 0.0;
        return b;
    }

    // Edge region of AB
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        const double denom = d1 - d3;
        const double v = (std::abs(denom) > 1e-24) ? (d1 / denom) : 0.0;
        baryOut << 1.0 - v, v, 0.0;
        return a + v * ab;
    }

    // Vertex region outside C
    const Vector3d cp = p - c;
    const double d5 = ab.dot(cp);
    const double d6 = ac.dot(cp);
    if (d6 >= 0.0 && d5 <= d6) {
        baryOut << 0.0, 0.0, 1.0;
        return c;
    }

    // Edge region of AC
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        const double denom = d2 - d6;
        const double w = (std::abs(denom) > 1e-24) ? (d2 / denom) : 0.0;
        baryOut << 1.0 - w, 0.0, w;
        return a + w * ac;
    }

    // Edge region of BC
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        const double denom = (d4 - d3) + (d5 - d6);
        const double w = (std::abs(denom) > 1e-24) ? ((d4 - d3) / denom) : 0.0;
        baryOut << 0.0, 1.0 - w, w;
        return b + w * (c - b);
    }

    // Inside face region
    const double sum = va + vb + vc;
    const double denom = (std::abs(sum) > 1e-24) ? (1.0 / sum) : 0.0;
    const double v = vb * denom;
    const double w = vc * denom;
    const double u = 1.0 - v - w;
    baryOut << std::max(0.0, u), std::max(0.0, v), std::max(0.0, w);
    const double bsum = baryOut.sum();
    if (bsum > 1e-24) baryOut /= bsum;
    return baryOut[0] * a + baryOut[1] * b + baryOut[2] * c;
}

inline void computeBoundingBox(const std::vector<Vector3d>& pts, Vector3d& bmin, Vector3d& bmax) {
    if (pts.empty()) {
        bmin.setZero();
        bmax.setZero();
        return;
    }
    bmin = pts[0];
    bmax = pts[0];
    for (size_t i = 1; i < pts.size(); i++) {
        bmin = bmin.cwiseMin(pts[i]);
        bmax = bmax.cwiseMax(pts[i]);
    }
}

inline double computeBoundingDiagonal(const std::vector<Vector3d>& pts) {
    Vector3d bmin, bmax;
    computeBoundingBox(pts, bmin, bmax);
    return std::max((bmax - bmin).norm(), 1e-6);
}

inline void computeVertexNormals(const std::vector<Vector3d>& pts,
                                 const std::vector<int>& tris,
                                 std::vector<Vector3d>& normalsOut) {
    const size_t nPts = pts.size();
    normalsOut.assign(nPts, Vector3d::Zero());
    const size_t nTri = tris.size() / 3;
    for (size_t f = 0; f < nTri; f++) {
        const int i0 = tris[3 * f];
        const int i1 = tris[3 * f + 1];
        const int i2 = tris[3 * f + 2];
        if (i0 < 0 || i1 < 0 || i2 < 0 ||
            static_cast<size_t>(i0) >= nPts ||
            static_cast<size_t>(i1) >= nPts ||
            static_cast<size_t>(i2) >= nPts) {
            continue;
        }
        const Vector3d fn = (pts[i1] - pts[i0]).cross(pts[i2] - pts[i0]);
        normalsOut[i0] += fn;
        normalsOut[i1] += fn;
        normalsOut[i2] += fn;
    }
    for (size_t i = 0; i < nPts; i++) {
        normalsOut[i] = safeNormalize(normalsOut[i], Vector3d::Zero());
    }
}

inline uint64_t packEdgeKey(int a, int b) {
    if (a > b) std::swap(a, b);
    return (static_cast<uint64_t>(static_cast<uint32_t>(a)) << 32) |
           static_cast<uint64_t>(static_cast<uint32_t>(b));
}

inline void detectBoundaryVertices(size_t numPts,
                                   const std::vector<int>& tris,
                                   std::vector<uint8_t>& isBoundaryOut) {
    isBoundaryOut.assign(numPts, 0);
    std::unordered_map<uint64_t, int> edgeCounts;
    const size_t nTri = tris.size() / 3;
    edgeCounts.reserve(nTri * 2);
    for (size_t f = 0; f < nTri; f++) {
        const int idx[3] = { tris[3 * f], tris[3 * f + 1], tris[3 * f + 2] };
        for (int k = 0; k < 3; k++) {
            const int a = idx[k];
            const int b = idx[(k + 1) % 3];
            if (a >= 0 && b >= 0 &&
                static_cast<size_t>(a) < numPts &&
                static_cast<size_t>(b) < numPts) {
                edgeCounts[packEdgeKey(a, b)]++;
            }
        }
    }
    for (const auto& kv : edgeCounts) {
        if (kv.second == 1) {
            const int a = static_cast<int>(kv.first >> 32);
            const int b = static_cast<int>(kv.first & 0xFFFFFFFFULL);
            isBoundaryOut[a] = 1;
            isBoundaryOut[b] = 1;
        }
    }
}

// ---------------------------------------------------------------------------
// Iterative median-split TriangleBVH (3D surface & 2D UV space)
// ---------------------------------------------------------------------------

struct AABB {
    Vector3d bmin;
    Vector3d bmax;

    AABB()
        : bmin(Vector3d::Constant(std::numeric_limits<double>::infinity())),
          bmax(Vector3d::Constant(-std::numeric_limits<double>::infinity())) {}

    void expand(const Vector3d& p) {
        bmin = bmin.cwiseMin(p);
        bmax = bmax.cwiseMax(p);
    }

    void expand(const AABB& o) {
        bmin = bmin.cwiseMin(o.bmin);
        bmax = bmax.cwiseMax(o.bmax);
    }

    double distSq(const Vector3d& p) const {
        double d2 = 0.0;
        for (int k = 0; k < 3; k++) {
            if (p[k] < bmin[k]) {
                const double diff = bmin[k] - p[k];
                d2 += diff * diff;
            } else if (p[k] > bmax[k]) {
                const double diff = p[k] - bmax[k];
                d2 += diff * diff;
            }
        }
        return d2;
    }
};

class TriangleBVH {
public:
    void buildFromIndexed(const std::vector<Vector3d>& pts, const std::vector<int>& tris) {
        const size_t nTri = tris.size() / 3;
        triV0.clear();
        triV1.clear();
        triV2.clear();
        triNormals.clear();
        triV0.reserve(nTri);
        triV1.reserve(nTri);
        triV2.reserve(nTri);
        triNormals.reserve(nTri);
        for (size_t f = 0; f < nTri; f++) {
            const int i0 = tris[3 * f];
            const int i1 = tris[3 * f + 1];
            const int i2 = tris[3 * f + 2];
            if (i0 < 0 || i1 < 0 || i2 < 0 ||
                static_cast<size_t>(i0) >= pts.size() ||
                static_cast<size_t>(i1) >= pts.size() ||
                static_cast<size_t>(i2) >= pts.size()) {
                triV0.push_back(Vector3d::Zero());
                triV1.push_back(Vector3d::Zero());
                triV2.push_back(Vector3d::Zero());
                triNormals.push_back(Vector3d::Zero());
                continue;
            }
            const Vector3d& a = pts[i0];
            const Vector3d& b = pts[i1];
            const Vector3d& c = pts[i2];
            triV0.push_back(a);
            triV1.push_back(b);
            triV2.push_back(c);
            triNormals.push_back(triangleNormal(a, b, c));
        }
        buildTree();
    }

    void buildFromTriangles(const std::vector<Vector3d>& v0,
                            const std::vector<Vector3d>& v1,
                            const std::vector<Vector3d>& v2) {
        triV0 = v0;
        triV1 = v1;
        triV2 = v2;
        triNormals.resize(v0.size());
        for (size_t f = 0; f < v0.size(); f++) {
            triNormals[f] = triangleNormal(v0[f], v1[f], v2[f]);
        }
        buildTree();
    }

    bool empty() const { return nodes.empty() || triV0.empty(); }
    size_t numTriangles() const { return triV0.size(); }

    const Vector3d& getNormal(int triIdx) const { return triNormals[triIdx]; }

    /**
     * @brief Closest triangle query with optional normal compatibility filter.
     *        If queryNormal != nullptr and no triangle meets minNormalDot,
     *        falls back to the unfiltered closest triangle.
     */
    bool query(const Vector3d& p,
               const Vector3d* queryNormal,
               double minNormalDot,
               int& bestTri,
               Vector3d& bestBary,
               Vector3d& bestPt) const {
        if (empty()) {
            bestTri = -1;
            bestBary << 1.0, 0.0, 0.0;
            bestPt = p;
            return false;
        }
        const bool useNormalFilter =
            (queryNormal != nullptr && queryNormal->squaredNorm() > 0.25 && minNormalDot > -0.9999);
        double bestDistSq = std::numeric_limits<double>::infinity();
        bestTri = -1;
        queryImpl(p, useNormalFilter ? queryNormal : nullptr, minNormalDot, bestTri, bestBary, bestPt, bestDistSq);
        if (bestTri < 0 && useNormalFilter) {
            bestDistSq = std::numeric_limits<double>::infinity();
            queryImpl(p, nullptr, -2.0, bestTri, bestBary, bestPt, bestDistSq);
        }
        return bestTri >= 0;
    }

private:
    struct Node {
        AABB box;
        int left = -1;
        int right = -1;
        int start = 0;
        int count = 0;
    };

    std::vector<Vector3d> triV0, triV1, triV2, triNormals;
    std::vector<int> triOrder;
    std::vector<Node> nodes;

    void buildTree() {
        nodes.clear();
        const int nTri = static_cast<int>(triV0.size());
        if (nTri == 0) return;

        triOrder.resize(nTri);
        std::iota(triOrder.begin(), triOrder.end(), 0);
        std::vector<Vector3d> centroids(nTri);
        std::vector<AABB> triBoxes(nTri);
        for (int i = 0; i < nTri; i++) {
            triBoxes[i].expand(triV0[i]);
            triBoxes[i].expand(triV1[i]);
            triBoxes[i].expand(triV2[i]);
            centroids[i] = (triV0[i] + triV1[i] + triV2[i]) / 3.0;
        }

        nodes.reserve(static_cast<size_t>(nTri) * 2);
        nodes.push_back(Node());
        buildNode(0, 0, nTri, centroids, triBoxes, 0);
    }

    void buildNode(int nodeIdx, int start, int count,
                   const std::vector<Vector3d>& centroids,
                   const std::vector<AABB>& triBoxes,
                   int depth) {
        AABB box;
        AABB cbox;
        for (int i = start; i < start + count; i++) {
            const int t = triOrder[i];
            box.expand(triBoxes[t]);
            cbox.expand(centroids[t]);
        }
        nodes[nodeIdx].box = box;

        if (count <= 4 || depth >= 48) {
            nodes[nodeIdx].start = start;
            nodes[nodeIdx].count = count;
            nodes[nodeIdx].left = -1;
            nodes[nodeIdx].right = -1;
            return;
        }

        const Vector3d extent = cbox.bmax - cbox.bmin;
        int axis = 0;
        if (extent[1] > extent[axis]) axis = 1;
        if (extent[2] > extent[axis]) axis = 2;
        if (extent[axis] < 1e-18) {
            nodes[nodeIdx].start = start;
            nodes[nodeIdx].count = count;
            nodes[nodeIdx].left = -1;
            nodes[nodeIdx].right = -1;
            return;
        }

        const int mid = start + count / 2;
        std::nth_element(triOrder.begin() + start, triOrder.begin() + mid, triOrder.begin() + start + count,
                         [&](int a, int b) { return centroids[a][axis] < centroids[b][axis]; });

        const int leftIdx = static_cast<int>(nodes.size());
        nodes.push_back(Node());
        const int rightIdx = static_cast<int>(nodes.size());
        nodes.push_back(Node());
        nodes[nodeIdx].left = leftIdx;
        nodes[nodeIdx].right = rightIdx;
        nodes[nodeIdx].start = 0;
        nodes[nodeIdx].count = 0;

        buildNode(leftIdx, start, mid - start, centroids, triBoxes, depth + 1);
        buildNode(rightIdx, mid, start + count - mid, centroids, triBoxes, depth + 1);
    }

    void queryImpl(const Vector3d& p,
                   const Vector3d* queryNormal,
                   double minNormalDot,
                   int& bestTri,
                   Vector3d& bestBary,
                   Vector3d& bestPt,
                   double& bestDistSq) const {
        int stack[64];
        int top = 0;
        stack[top++] = 0;

        while (top > 0) {
            const int idx = stack[--top];
            const Node& node = nodes[idx];
            if (node.box.distSq(p) >= bestDistSq) continue;

            if (node.left < 0) {
                for (int i = node.start; i < node.start + node.count; i++) {
                    const int t = triOrder[i];
                    if (queryNormal != nullptr) {
                        const Vector3d& tn = triNormals[t];
                        if (tn.squaredNorm() > 0.25 && tn.dot(*queryNormal) < minNormalDot) {
                            continue;
                        }
                    }
                    Vector3d bary;
                    const Vector3d q = closestPointOnTriangle(p, triV0[t], triV1[t], triV2[t], bary);
                    const double d2 = (p - q).squaredNorm();
                    if (d2 < bestDistSq) {
                        bestDistSq = d2;
                        bestTri = t;
                        bestBary = bary;
                        bestPt = q;
                    }
                }
            } else {
                const double dl = nodes[node.left].box.distSq(p);
                const double dr = nodes[node.right].box.distSq(p);
                // Push farther child first so nearer child is popped first
                if (dl < dr) {
                    if (dr < bestDistSq && top < 64) stack[top++] = node.right;
                    if (dl < bestDistSq && top < 64) stack[top++] = node.left;
                } else {
                    if (dl < bestDistSq && top < 64) stack[top++] = node.left;
                    if (dr < bestDistSq && top < 64) stack[top++] = node.right;
                }
            }
        }
    }
};

// ---------------------------------------------------------------------------
// Iterative median-split PointKDTree for reverse coverage pull (target -> base)
// ---------------------------------------------------------------------------

class PointKDTree {
public:
    void build(const std::vector<Vector3d>& points) {
        pts = &points;
        nodes.clear();
        const int n = static_cast<int>(points.size());
        if (n == 0) return;
        order.resize(n);
        std::iota(order.begin(), order.end(), 0);
        nodes.reserve(static_cast<size_t>(n) * 2);
        nodes.push_back(Node());
        buildNode(0, 0, n, 0);
    }

    bool nearestCompatible(const Vector3d& q,
                           const Vector3d& qNormal,
                           const std::vector<Vector3d>& xNormals,
                           double minDot,
                           int& bestIdx,
                           double& bestDistSq) const {
        if (!pts || nodes.empty()) {
            bestIdx = -1;
            bestDistSq = std::numeric_limits<double>::infinity();
            return false;
        }
        const bool useFilter = (qNormal.squaredNorm() > 0.25 && minDot > -0.9999);
        bestIdx = -1;
        bestDistSq = std::numeric_limits<double>::infinity();
        queryImpl(q, useFilter ? &qNormal : nullptr, &xNormals, minDot, bestIdx, bestDistSq);
        if (bestIdx < 0 && useFilter) {
            bestDistSq = std::numeric_limits<double>::infinity();
            queryImpl(q, nullptr, nullptr, -2.0, bestIdx, bestDistSq);
        }
        return bestIdx >= 0;
    }

private:
    struct Node {
        int axis = 0;
        double splitVal = 0.0;
        int left = -1;
        int right = -1;
        int start = 0;
        int count = 0;
    };

    const std::vector<Vector3d>* pts = nullptr;
    std::vector<int> order;
    std::vector<Node> nodes;

    void buildNode(int nodeIdx, int start, int count, int depth) {
        if (count <= 8 || depth >= 48) {
            nodes[nodeIdx].left = -1;
            nodes[nodeIdx].right = -1;
            nodes[nodeIdx].start = start;
            nodes[nodeIdx].count = count;
            return;
        }
        Vector3d bmin = (*pts)[order[start]];
        Vector3d bmax = bmin;
        for (int i = start + 1; i < start + count; i++) {
            const Vector3d& p = (*pts)[order[i]];
            bmin = bmin.cwiseMin(p);
            bmax = bmax.cwiseMax(p);
        }
        const Vector3d ext = bmax - bmin;
        int axis = 0;
        if (ext[1] > ext[axis]) axis = 1;
        if (ext[2] > ext[axis]) axis = 2;

        const int mid = start + count / 2;
        std::nth_element(order.begin() + start, order.begin() + mid, order.begin() + start + count,
                         [&](int a, int b) { return (*pts)[a][axis] < (*pts)[b][axis]; });

        const int leftIdx = static_cast<int>(nodes.size());
        nodes.push_back(Node());
        const int rightIdx = static_cast<int>(nodes.size());
        nodes.push_back(Node());

        nodes[nodeIdx].axis = axis;
        nodes[nodeIdx].splitVal = (*pts)[order[mid]][axis];
        nodes[nodeIdx].left = leftIdx;
        nodes[nodeIdx].right = rightIdx;
        nodes[nodeIdx].start = 0;
        nodes[nodeIdx].count = 0;

        buildNode(leftIdx, start, mid - start, depth + 1);
        buildNode(rightIdx, mid, start + count - mid, depth + 1);
    }

    void queryImpl(const Vector3d& q,
                   const Vector3d* qNormal,
                   const std::vector<Vector3d>* xNormals,
                   double minDot,
                   int& bestIdx,
                   double& bestDistSq) const {
        struct StackEntry {
            int idx;
            double splitDistSq;
        };
        StackEntry stack[64];
        int top = 0;
        stack[top++] = { 0, 0.0 };

        while (top > 0) {
            const StackEntry entry = stack[--top];
            if (entry.splitDistSq >= bestDistSq) continue;
            const Node& node = nodes[entry.idx];
            if (node.left < 0) {
                for (int i = node.start; i < node.start + node.count; i++) {
                    const int pIdx = order[i];
                    if (qNormal != nullptr && xNormals != nullptr && static_cast<size_t>(pIdx) < xNormals->size()) {
                        const Vector3d& xn = (*xNormals)[pIdx];
                        if (xn.squaredNorm() > 0.25 && xn.dot(*qNormal) < minDot) {
                            continue;
                        }
                    }
                    const double d2 = (q - (*pts)[pIdx]).squaredNorm();
                    if (d2 < bestDistSq) {
                        bestDistSq = d2;
                        bestIdx = pIdx;
                    }
                }
            } else {
                const double diff = q[node.axis] - node.splitVal;
                const double d2Split = diff * diff;
                const int first = (diff <= 0.0) ? node.left : node.right;
                const int second = (diff <= 0.0) ? node.right : node.left;
                if (d2Split < bestDistSq && top < 64) {
                    stack[top++] = { second, d2Split };
                }
                if (top < 64) {
                    stack[top++] = { first, 0.0 };
                }
            }
        }
    }
};

// ---------------------------------------------------------------------------
// Tessellation-invariant surface moments & Umeyama alignment
// ---------------------------------------------------------------------------

inline void computeSurfaceMoments(const std::vector<Vector3d>& pts,
                                  const std::vector<int>& tris,
                                  Vector3d& centroidOut,
                                  double& rmsRadiusOut,
                                  Matrix3d& covOut) {
    centroidOut.setZero();
    covOut.setZero();
    rmsRadiusOut = 1.0;

    if (pts.empty()) return;

    const size_t nTri = tris.size() / 3;
    double totalArea = 0.0;
    Vector3d weightedSum = Vector3d::Zero();
    for (size_t f = 0; f < nTri; f++) {
        const int i0 = tris[3 * f];
        const int i1 = tris[3 * f + 1];
        const int i2 = tris[3 * f + 2];
        if (i0 < 0 || i1 < 0 || i2 < 0 ||
            static_cast<size_t>(i0) >= pts.size() ||
            static_cast<size_t>(i1) >= pts.size() ||
            static_cast<size_t>(i2) >= pts.size()) {
            continue;
        }
        const Vector3d& a = pts[i0];
        const Vector3d& b = pts[i1];
        const Vector3d& c = pts[i2];
        const double area = 0.5 * (b - a).cross(c - a).norm();
        if (area <= 1e-18 || !std::isfinite(area)) continue;
        totalArea += area;
        weightedSum += area * ((a + b + c) / 3.0);
    }

    if (totalArea > 1e-15) {
        centroidOut = weightedSum / totalArea;
        Matrix3d acc = Matrix3d::Zero();
        for (size_t f = 0; f < nTri; f++) {
            const int i0 = tris[3 * f];
            const int i1 = tris[3 * f + 1];
            const int i2 = tris[3 * f + 2];
            if (i0 < 0 || i1 < 0 || i2 < 0 ||
                static_cast<size_t>(i0) >= pts.size() ||
                static_cast<size_t>(i1) >= pts.size() ||
                static_cast<size_t>(i2) >= pts.size()) {
                continue;
            }
            const Vector3d a = pts[i0] - centroidOut;
            const Vector3d b = pts[i1] - centroidOut;
            const Vector3d c = pts[i2] - centroidOut;
            const double area = 0.5 * (b - a).cross(c - a).norm();
            if (area <= 1e-18 || !std::isfinite(area)) continue;
            const Vector3d m = (a + b + c) / 3.0;
            acc += (area / 12.0) * (a * a.transpose() + b * b.transpose() + c * c.transpose() + 9.0 * (m * m.transpose()));
        }
        covOut = acc / totalArea;
    } else {
        // Fallback to uniform vertex moments
        for (const Vector3d& p : pts) centroidOut += p;
        centroidOut /= static_cast<double>(pts.size());
        for (const Vector3d& p : pts) {
            const Vector3d d = p - centroidOut;
            covOut += d * d.transpose();
        }
        covOut /= static_cast<double>(pts.size());
    }

    const double tr = covOut.trace();
    rmsRadiusOut = (tr > 1e-18 && std::isfinite(tr)) ? std::sqrt(tr) : 1.0;
}

/**
 * @brief Umeyama similarity/rigid alignment: dst ~= s * R * src + t, det(R) = +1.
 */
inline bool umeyamaAlignment(const std::vector<Vector3d>& srcPts,
                             const std::vector<Vector3d>& dstPts,
                             bool allowScale,
                             double& sOut,
                             Matrix3d& ROut,
                             Vector3d& srcCenterOut,
                             Vector3d& dstCenterOut) {
    const size_t n = std::min(srcPts.size(), dstPts.size());
    sOut = 1.0;
    ROut = Matrix3d::Identity();
    srcCenterOut.setZero();
    dstCenterOut.setZero();
    if (n == 0) return false;

    for (size_t i = 0; i < n; i++) {
        srcCenterOut += srcPts[i];
        dstCenterOut += dstPts[i];
    }
    srcCenterOut /= static_cast<double>(n);
    dstCenterOut /= static_cast<double>(n);

    if (n < 2) return true;

    Matrix3d cov = Matrix3d::Zero();
    double varSrc = 0.0;
    for (size_t i = 0; i < n; i++) {
        const Vector3d xs = srcPts[i] - srcCenterOut;
        const Vector3d xd = dstPts[i] - dstCenterOut;
        cov += xd * xs.transpose();
        varSrc += xs.squaredNorm();
    }
    cov /= static_cast<double>(n);
    varSrc /= static_cast<double>(n);

    if (varSrc < 1e-18) return false;

    Eigen::JacobiSVD<Matrix3d> svd(cov, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const Matrix3d& U = svd.matrixU();
    const Matrix3d& V = svd.matrixV();
    Vector3d S = svd.singularValues();

    Vector3d signVec(1.0, 1.0, 1.0);
    if ((U * V.transpose()).determinant() < 0.0) {
        signVec[2] = -1.0;
    }
    ROut = U * signVec.asDiagonal() * V.transpose();

    if (allowScale) {
        const double num = S.dot(signVec);
        const double s = num / varSrc;
        if (s > 1e-6 && std::isfinite(s)) {
            sOut = s;
        }
    }
    return ROut.allFinite();
}

struct AlignmentTransform {
    double scale = 1.0;
    Matrix3d R = Matrix3d::Identity();
    Vector3d srcCenter = Vector3d::Zero(); // target mesh center
    Vector3d dstCenter = Vector3d::Zero(); // base mesh center

    Vector3d forward(const Vector3d& p) const {
        return scale * (R * (p - srcCenter)) + dstCenter;
    }

    Vector3d inverse(const Vector3d& p) const {
        const double invS = (std::abs(scale) > 1e-12) ? (1.0 / scale) : 1.0;
        return invS * (R.transpose() * (p - dstCenter)) + srcCenter;
    }
};

inline Matrix3d minimalRotationBetween(const Vector3d& fromUnit, const Vector3d& toUnit) {
    const double d = std::max(-1.0, std::min(1.0, fromUnit.dot(toUnit)));
    if (d > 1.0 - 1e-10) {
        return Matrix3d::Identity();
    }
    if (d < -1.0 + 1e-10) {
        Vector3d ortho = fromUnit.cross(Vector3d::UnitX());
        if (ortho.norm() < 1e-6) ortho = fromUnit.cross(Vector3d::UnitY());
        ortho.normalize();
        return Eigen::AngleAxisd(3.14159265358979323846, ortho).toRotationMatrix();
    }
    const Vector3d axis = fromUnit.cross(toUnit).normalized();
    return Eigen::AngleAxisd(std::acos(d), axis).toRotationMatrix();
}

inline Matrix3d properEigenvectorFrame(const Matrix3d& cov) {
    Eigen::SelfAdjointEigenSolver<Matrix3d> es(cov);
    Matrix3d U = es.eigenvectors();
    if (U.determinant() < 0.0) {
        U.col(0) = -U.col(0);
    }
    return U;
}

inline AlignmentTransform computePreAlignment(int preAlignMode,
                                              const std::vector<Vector3d>& basePts,
                                              const std::vector<int>& baseTris,
                                              const TriangleBVH& baseBVH,
                                              const std::vector<Vector3d>& tgtPts,
                                              const std::vector<int>& tgtTris,
                                              const TriangleBVH& tgtBVH) {
    AlignmentTransform align;
    if (preAlignMode == PA_NONE || basePts.empty() || tgtPts.empty()) {
        return align;
    }

    Vector3d baseC, tgtC;
    double baseR, tgtR;
    Matrix3d baseCov, tgtCov;
    computeSurfaceMoments(basePts, baseTris, baseC, baseR, baseCov);
    computeSurfaceMoments(tgtPts, tgtTris, tgtC, tgtR, tgtCov);

    align.srcCenter = tgtC;
    align.dstCenter = baseC;

    if (preAlignMode == PA_CENTROID) {
        return align;
    }

    const bool allowScale = (preAlignMode == PA_CENTROID_SCALE || preAlignMode == PA_SIMILARITY_ICP);
    if (allowScale && tgtR > 1e-12 && baseR > 1e-12) {
        align.scale = baseR / tgtR;
    }

    if (preAlignMode == PA_CENTROID_SCALE) {
        return align;
    }

    // PA_RIGID_ICP or PA_SIMILARITY_ICP: evaluate all 24 proper-rotation SO(3) PCA axis
    // permutation/sign candidates (+ Identity) by bidirectional surface distance, then
    // refine with trimmed Umeyama ICP so near-equal eigenvalues never trap ICP at 90 deg.
    const Matrix3d Ubase = properEigenvectorFrame(baseCov);
    const Matrix3d Utgt = properEigenvectorFrame(tgtCov);

    const std::array<std::array<int, 3>, 6> perms = {{
        {{0, 1, 2}}, {{0, 2, 1}}, {{1, 0, 2}},
        {{1, 2, 0}}, {{2, 0, 1}}, {{2, 1, 0}}
    }};
    const std::array<Vector3d, 4> flips = {{
        Vector3d(1.0, 1.0, 1.0),
        Vector3d(1.0, -1.0, -1.0),
        Vector3d(-1.0, 1.0, -1.0),
        Vector3d(-1.0, -1.0, 1.0)
    }};

    std::vector<Matrix3d> candidates;
    candidates.reserve(25);
    candidates.push_back(Matrix3d::Identity());
    for (int p = 0; p < 6; p++) {
        Matrix3d Uperm;
        Uperm.col(0) = Ubase.col(perms[p][0]);
        Uperm.col(1) = Ubase.col(perms[p][1]);
        Uperm.col(2) = Ubase.col(perms[p][2]);
        if (Uperm.determinant() < 0.0) {
            Uperm.col(2) = -Uperm.col(2);
        }
        for (int c = 0; c < 4; c++) {
            Matrix3d R = Uperm * flips[c].asDiagonal() * Utgt.transpose();
            if (R.determinant() < 0.0) {
                R.col(2) = -R.col(2);
            }
            candidates.push_back(R);
        }
    }

    // Subsample up to ~300 points on each mesh for fast scoring
    const size_t baseStride = std::max<size_t>(1, basePts.size() / 300);
    const size_t tgtStride = std::max<size_t>(1, tgtPts.size() / 300);
    std::vector<Vector3d> baseSub, tgtSub;
    for (size_t i = 0; i < basePts.size(); i += baseStride) baseSub.push_back(basePts[i]);
    for (size_t i = 0; i < tgtPts.size(); i += tgtStride) tgtSub.push_back(tgtPts[i]);

    double bestScore = std::numeric_limits<double>::infinity();
    Matrix3d bestR = Matrix3d::Identity();
    const double baseScale = align.scale;

    for (const Matrix3d& candR : candidates) {
        AlignmentTransform cand;
        cand.scale = baseScale;
        cand.R = candR;
        cand.srcCenter = tgtC;
        cand.dstCenter = baseC;

        double err = 0.0;
        Vector3d bary, q;
        int tri = -1;
        for (const Vector3d& tp : tgtSub) {
            const Vector3d ta = cand.forward(tp);
            if (baseBVH.query(ta, nullptr, -2.0, tri, bary, q)) {
                err += (ta - q).squaredNorm();
            }
        }
        const double errT2B = tgtSub.empty() ? 0.0 : (err / static_cast<double>(tgtSub.size()));

        double errB = 0.0;
        for (const Vector3d& bp : baseSub) {
            const Vector3d bi = cand.inverse(bp);
            if (tgtBVH.query(bi, nullptr, -2.0, tri, bary, q)) {
                const Vector3d qa = cand.forward(q);
                errB += (bp - qa).squaredNorm();
            }
        }
        const double errB2T = baseSub.empty() ? 0.0 : (errB / static_cast<double>(baseSub.size()));
        const double totalErr = errT2B + errB2T;
        if (totalErr < bestScore) {
            bestScore = totalErr;
            bestR = candR;
        }
    }

    align.R = bestR;

    // 15 trimmed rigid/similarity Umeyama ICP steps (trim top 15% farthest pairs)
    const int nIters = 15;
    std::vector<std::pair<double, std::pair<Vector3d, Vector3d>>> pairs;
    pairs.reserve(tgtSub.size() + baseSub.size());
    std::vector<Vector3d> srcMatched, dstMatched;
    for (int it = 0; it < nIters; it++) {
        pairs.clear();
        Vector3d bary, q;
        int tri = -1;
        for (const Vector3d& tp : tgtSub) {
            const Vector3d ta = align.forward(tp);
            if (baseBVH.query(ta, nullptr, -2.0, tri, bary, q)) {
                pairs.push_back(std::make_pair((ta - q).squaredNorm(), std::make_pair(tp, q)));
            }
        }
        for (const Vector3d& bp : baseSub) {
            const Vector3d bi = align.inverse(bp);
            if (tgtBVH.query(bi, nullptr, -2.0, tri, bary, q)) {
                const Vector3d qa = align.forward(q);
                pairs.push_back(std::make_pair((bp - qa).squaredNorm(), std::make_pair(q, bp)));
            }
        }
        if (pairs.size() < 4) break;
        const size_t keepCount = std::max<size_t>(4, static_cast<size_t>(pairs.size() * 0.85));
        std::nth_element(pairs.begin(), pairs.begin() + static_cast<ptrdiff_t>(keepCount), pairs.end(),
                         [](const auto& a, const auto& b) { return a.first < b.first; });
        srcMatched.clear();
        dstMatched.clear();
        srcMatched.reserve(keepCount);
        dstMatched.reserve(keepCount);
        for (size_t i = 0; i < keepCount; i++) {
            srcMatched.push_back(pairs[i].second.first);
            dstMatched.push_back(pairs[i].second.second);
        }
        double newS = align.scale;
        Matrix3d newR = align.R;
        Vector3d newSC = align.srcCenter;
        Vector3d newDC = align.dstCenter;
        if (umeyamaAlignment(srcMatched, dstMatched, allowScale, newS, newR, newSC, newDC)) {
            align.scale = newS;
            align.R = newR;
            align.srcCenter = newSC;
            align.dstCenter = newDC;
        }
    }

    return align;
}

// ---------------------------------------------------------------------------
// Semi-auto landmark parsing and alignment
// ---------------------------------------------------------------------------

struct Landmark {
    enum Kind { Vertex, TriBary, Point3D };
    int baseVtx = -1;
    Kind kind = Vertex;
    int targetVtx = -1;
    int targetTri = -1;
    double u = 0.0;
    double v = 0.0;
    Vector3d point = Vector3d::Zero();
};

inline bool parseStrictInt(const std::string& s, int& out) {
    if (s.empty()) return false;
    char* end = nullptr;
    const long val = std::strtol(s.c_str(), &end, 10);
    if (end == s.c_str() || *end != '\0') return false;
    out = static_cast<int>(val);
    return true;
}

inline bool parseStrictDouble(const std::string& s, double& out) {
    if (s.empty()) return false;
    char* end = nullptr;
    const double val = std::strtod(s.c_str(), &end);
    if (end == s.c_str() || *end != '\0' || !std::isfinite(val)) return false;
    out = val;
    return true;
}

inline std::vector<std::string> splitBy(const std::string& s, char delim) {
    std::vector<std::string> out;
    size_t start = 0;
    while (start <= s.size()) {
        const size_t pos = s.find(delim, start);
        if (pos == std::string::npos) {
            out.push_back(s.substr(start));
            break;
        }
        out.push_back(s.substr(start, pos - start));
        start = pos + 1;
    }
    return out;
}

/**
 * @brief Parse landmark string tokens separated by comma, semicolon, or whitespace.
 *        Formats:
 *          - baseVtx:targetVtx
 *          - baseVtx:TtriIdx:u:v
 *          - baseVtx:@x:y:z
 */
inline void parseLandmarks(const std::string& raw,
                           size_t numBasePts,
                           size_t numTgtPts,
                           size_t numTgtTris,
                           std::vector<Landmark>& out) {
    out.clear();
    if (raw.empty()) return;

    std::string token;
    auto flushToken = [&]() {
        if (token.empty()) return;
        const std::vector<std::string> parts = splitBy(token, ':');
        token.clear();
        if (parts.size() < 2) return;

        int baseIdx = -1;
        if (!parseStrictInt(parts[0], baseIdx) || baseIdx < 0 || static_cast<size_t>(baseIdx) >= numBasePts) {
            return;
        }

        if (parts.size() == 2) {
            int tgtIdx = -1;
            if (!parseStrictInt(parts[1], tgtIdx) || tgtIdx < 0 || static_cast<size_t>(tgtIdx) >= numTgtPts) {
                return;
            }
            Landmark lm;
            lm.baseVtx = baseIdx;
            lm.kind = Landmark::Vertex;
            lm.targetVtx = tgtIdx;
            out.push_back(lm);
        } else if (parts.size() == 4 && !parts[1].empty() && (parts[1][0] == 'T' || parts[1][0] == 't')) {
            int triIdx = -1;
            double u = 0.0, v = 0.0;
            if (!parseStrictInt(parts[1].substr(1), triIdx) || triIdx < 0 ||
                static_cast<size_t>(triIdx) >= numTgtTris) {
                return;
            }
            if (!parseStrictDouble(parts[2], u) || !parseStrictDouble(parts[3], v)) {
                return;
            }
            u = std::max(0.0, std::min(1.0, u));
            v = std::max(0.0, std::min(1.0, v));
            if (u + v > 1.0) {
                const double s = u + v;
                u /= s;
                v /= s;
            }
            Landmark lm;
            lm.baseVtx = baseIdx;
            lm.kind = Landmark::TriBary;
            lm.targetTri = triIdx;
            lm.u = u;
            lm.v = v;
            out.push_back(lm);
        } else if (parts.size() == 4 && !parts[1].empty() && parts[1][0] == '@') {
            double x = 0.0, y = 0.0, z = 0.0;
            if (!parseStrictDouble(parts[1].substr(1), x) ||
                !parseStrictDouble(parts[2], y) ||
                !parseStrictDouble(parts[3], z)) {
                return;
            }
            Landmark lm;
            lm.baseVtx = baseIdx;
            lm.kind = Landmark::Point3D;
            lm.point << x, y, z;
            out.push_back(lm);
        }
    };

    for (char c : raw) {
        if (c == ',' || c == ';' || std::isspace(static_cast<unsigned char>(c))) {
            flushToken();
        } else {
            token.push_back(c);
        }
    }
    flushToken();
}

inline Vector3d evaluateLandmarkTarget(const Landmark& lm,
                                       const std::vector<Vector3d>& tgtPts,
                                       const std::vector<int>& tgtTris) {
    if (lm.kind == Landmark::Vertex && lm.targetVtx >= 0 && static_cast<size_t>(lm.targetVtx) < tgtPts.size()) {
        return tgtPts[lm.targetVtx];
    }
    if (lm.kind == Landmark::TriBary && lm.targetTri >= 0 &&
        static_cast<size_t>(3 * lm.targetTri + 2) < tgtTris.size()) {
        const int i0 = tgtTris[3 * lm.targetTri];
        const int i1 = tgtTris[3 * lm.targetTri + 1];
        const int i2 = tgtTris[3 * lm.targetTri + 2];
        const double w = 1.0 - lm.u - lm.v;
        return w * tgtPts[i0] + lm.u * tgtPts[i1] + lm.v * tgtPts[i2];
    }
    return lm.point;
}

inline AlignmentTransform computeAlignmentFromLandmarks(int preAlignMode,
                                                        const std::vector<Landmark>& lms,
                                                        const std::vector<Vector3d>& basePts,
                                                        const std::vector<int>& baseTris,
                                                        const std::vector<Vector3d>& tgtPts,
                                                        const std::vector<int>& tgtTris) {
    AlignmentTransform align;
    if (preAlignMode == PA_NONE || lms.empty()) {
        return align;
    }
    std::vector<Vector3d> lmBase, lmTgt;
    lmBase.reserve(lms.size());
    lmTgt.reserve(lms.size());
    for (const Landmark& lm : lms) {
        lmBase.push_back(basePts[lm.baseVtx]);
        lmTgt.push_back(evaluateLandmarkTarget(lm, tgtPts, tgtTris));
    }

    const bool allowScale = (preAlignMode == PA_CENTROID_SCALE || preAlignMode == PA_SIMILARITY_ICP);
    const bool allowRot = (preAlignMode >= PA_RIGID_ICP);

    if (allowRot && lms.size() >= 3) {
        double s = 1.0;
        Matrix3d R = Matrix3d::Identity();
        Vector3d sc, dc;
        if (umeyamaAlignment(lmTgt, lmBase, allowScale, s, R, sc, dc)) {
            // Guard against near-collinear landmarks leaving roll undefined
            Vector3d tc = Vector3d::Zero();
            for (const Vector3d& p : lmTgt) tc += p;
            tc /= static_cast<double>(lmTgt.size());
            Matrix3d cov = Matrix3d::Zero();
            for (const Vector3d& p : lmTgt) {
                const Vector3d d = p - tc;
                cov += d * d.transpose();
            }
            Eigen::SelfAdjointEigenSolver<Matrix3d> es(cov);
            const Vector3d ev = es.eigenvalues();
            if (ev[2] > 1e-18 && ev[1] > 1e-9 * ev[2]) {
                align.scale = s;
                align.R = R;
                align.srcCenter = sc;
                align.dstCenter = dc;
                return align;
            }
        }
    }

    // Centroid alignment (and optional scale / minimal rotation for 2 or collinear landmarks)
    Vector3d bc = Vector3d::Zero(), tc = Vector3d::Zero();
    for (size_t i = 0; i < lms.size(); i++) {
        bc += lmBase[i];
        tc += lmTgt[i];
    }
    bc /= static_cast<double>(lms.size());
    tc /= static_cast<double>(lms.size());
    align.srcCenter = tc;
    align.dstCenter = bc;

    if (lms.size() >= 2) {
        const Vector3d vb = lmBase[1] - lmBase[0];
        const Vector3d vt = lmTgt[1] - lmTgt[0];
        const double nb = vb.norm();
        const double nt = vt.norm();
        if (allowScale && nb > 1e-12 && nt > 1e-12) {
            align.scale = nb / nt;
        }
        if (allowRot && nb > 1e-12 && nt > 1e-12) {
            align.R = minimalRotationBetween(vt / nt, vb / nb);
        }
    } else if (allowScale) {
        Vector3d c0, c1;
        double r0, r1;
        Matrix3d m0, m1;
        computeSurfaceMoments(basePts, baseTris, c0, r0, m0);
        computeSurfaceMoments(tgtPts, tgtTris, c1, r1, m1);
        if (r0 > 1e-12 && r1 > 1e-12) {
            align.scale = r0 / r1;
        }
    }
    return align;
}

// ---------------------------------------------------------------------------
// Binding structure for fast live surface tracking
// ---------------------------------------------------------------------------

struct CorrespondenceParams {
    int mode = CM_CORR_AUTO;
    int preAlignMode = PA_CENTROID;
    bool keepTargetPose = false;
    int iterations = 20;
    double stiffness = 1.0;
    double normalThreshold = -0.1;
    double landmarkWeight = 100.0;
};

struct BarycentricBinding {
    bool valid = false;
    bool isExactIndex = false;
    bool keepTargetPose = false;
    int usedMode = CM_CORR_AUTO;
    int numBasePts = 0;
    AlignmentTransform align;
    std::vector<int> triIdx;
    std::vector<Vector3d> bary;
    std::vector<Vector3d> localOffset; // offset in aligned target triangle frame (e1, e2, n)

    void reset() {
        valid = false;
        isExactIndex = false;
        keepTargetPose = false;
        numBasePts = 0;
        triIdx.clear();
        bary.clear();
        localOffset.clear();
    }

    bool evaluate(const std::vector<Vector3d>& tgtPts,
                  const std::vector<int>& tgtTris,
                  std::vector<Vector3d>& outPts) const {
        if (!valid) return false;
        if (isExactIndex) {
            if (static_cast<int>(tgtPts.size()) != numBasePts) return false;
            outPts = tgtPts;
            return true;
        }
        const size_t nTri = tgtTris.size() / 3;
        if (nTri == 0) return false;
        outPts.resize(static_cast<size_t>(numBasePts));
        for (int i = 0; i < numBasePts; i++) {
            int f = triIdx[i];
            if (f < 0 || static_cast<size_t>(f) >= nTri) {
                f = 0;
            }
            const Vector3d a = align.forward(tgtPts[tgtTris[3 * f]]);
            const Vector3d b = align.forward(tgtPts[tgtTris[3 * f + 1]]);
            const Vector3d c = align.forward(tgtPts[tgtTris[3 * f + 2]]);
            const Vector3d& w = bary[i];
            Vector3d p = w[0] * a + w[1] * b + w[2] * c;
            const Vector3d& off = localOffset[i];
            if (off.squaredNorm() > 1e-24) {
                Vector3d e1, e2, n;
                triangleFrame(a, b, c, e1, e2, n);
                p += off[0] * e1 + off[1] * e2 + off[2] * n;
            }
            outPts[i] = keepTargetPose ? align.inverse(p) : p;
        }
        return true;
    }
};

// ---------------------------------------------------------------------------
// Cotangent-blended symmetric edge graph & ARAP Non-Rigid ICP solver
// ---------------------------------------------------------------------------

struct WeightedEdge {
    int a;
    int b;
    double w;
};

inline void buildBaseLaplacianGraph(size_t numPts,
                                    const std::vector<Vector3d>& pts,
                                    const std::vector<int>& tris,
                                    std::vector<std::vector<std::pair<int, double>>>& adjOut,
                                    std::vector<WeightedEdge>& edgesOut,
                                    Eigen::SparseMatrix<double>& laplacianOut) {
    std::unordered_map<uint64_t, double> cotAccum;
    const size_t nTri = tris.size() / 3;
    cotAccum.reserve(nTri * 2);

    auto addCot = [&](int i, int j, double c) {
        if (i == j) return;
        const double clamped = std::max(0.05, std::min(10.0, c));
        cotAccum[packEdgeKey(i, j)] += 0.5 * clamped;
    };

    for (size_t f = 0; f < nTri; f++) {
        const int i0 = tris[3 * f];
        const int i1 = tris[3 * f + 1];
        const int i2 = tris[3 * f + 2];
        if (i0 < 0 || i1 < 0 || i2 < 0 ||
            static_cast<size_t>(i0) >= numPts ||
            static_cast<size_t>(i1) >= numPts ||
            static_cast<size_t>(i2) >= numPts) {
            continue;
        }
        const Vector3d& p0 = pts[i0];
        const Vector3d& p1 = pts[i1];
        const Vector3d& p2 = pts[i2];

        auto triCot = [](const Vector3d& u, const Vector3d& v) {
            const double area2 = u.cross(v).norm();
            if (area2 < 1e-15) return 1.0;
            return u.dot(v) / area2;
        };

        addCot(i1, i2, triCot(p1 - p0, p2 - p0));
        addCot(i2, i0, triCot(p2 - p1, p0 - p1));
        addCot(i0, i1, triCot(p0 - p2, p1 - p2));
    }

    edgesOut.clear();
    edgesOut.reserve(cotAccum.size());
    adjOut.assign(numPts, {});
    std::vector<Eigen::Triplet<double>> triplets;
    triplets.reserve(cotAccum.size() * 4 + numPts);

    std::vector<double> diag(numPts, 0.0);
    for (const auto& kv : cotAccum) {
        const int a = static_cast<int>(kv.first >> 32);
        const int b = static_cast<int>(kv.first & 0xFFFFFFFFULL);
        // Blend clamped cotangent weight with uniform floor for robustness
        const double w = 0.7 * kv.second + 0.3;
        edgesOut.push_back({ a, b, w });
        adjOut[a].push_back(std::make_pair(b, w));
        adjOut[b].push_back(std::make_pair(a, w));
        diag[a] += w;
        diag[b] += w;
        triplets.push_back(Eigen::Triplet<double>(a, b, -w));
        triplets.push_back(Eigen::Triplet<double>(b, a, -w));
    }
    for (size_t i = 0; i < numPts; i++) {
        triplets.push_back(Eigen::Triplet<double>(static_cast<int>(i), static_cast<int>(i), diag[i]));
    }
    laplacianOut.resize(static_cast<int>(numPts), static_cast<int>(numPts));
    laplacianOut.setFromTriplets(triplets.begin(), triplets.end());
    laplacianOut.makeCompressed();
}

inline Matrix3d closestSO3(const Matrix3d& S) {
    if (!S.allFinite() || S.squaredNorm() < 1e-24) {
        return Matrix3d::Identity();
    }
    Eigen::JacobiSVD<Matrix3d> svd(S, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const Matrix3d& U = svd.matrixU();
    const Matrix3d& V = svd.matrixV();
    Matrix3d R = V * U.transpose();
    if (R.determinant() < 0.0) {
        Matrix3d Vcorr = V;
        Vcorr.col(2) = -Vcorr.col(2);
        R = Vcorr * U.transpose();
    }
    return R.allFinite() ? R : Matrix3d::Identity();
}

inline void runARAPIterations(const std::vector<Vector3d>& restPts,
                              const std::vector<int>& baseTris,
                              const std::vector<std::vector<std::pair<int, double>>>& adj,
                              const Eigen::SparseMatrix<double>& laplacian,
                              Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>>& solver,
                              const std::vector<double>& diagWeights,
                              const std::vector<Vector3d>& rhsTargets,
                              double alpha,
                              std::vector<Vector3d>& X) {
    const int n = static_cast<int>(restPts.size());
    std::vector<Matrix3d> rot(n, Matrix3d::Identity());

    // Local step: per-vertex optimal SO(3) rotation
#ifdef _OPENMP
#pragma omp parallel for
#endif
    for (int i = 0; i < n; i++) {
        Matrix3d S = Matrix3d::Zero();
        for (const auto& nb : adj[i]) {
            const int k = nb.first;
            const double w = nb.second;
            S += w * (restPts[i] - restPts[k]) * (X[i] - X[k]).transpose();
        }
        rot[i] = closestSO3(S);
    }

    // Assemble RHS = alpha * b_ARAP + F
    MatrixXd rhs(n, 3);
#ifdef _OPENMP
#pragma omp parallel for
#endif
    for (int i = 0; i < n; i++) {
        Vector3d bArap = Vector3d::Zero();
        for (const auto& nb : adj[i]) {
            const int k = nb.first;
            const double w = nb.second;
            bArap += w * (0.5 * (rot[i] + rot[k])) * (restPts[i] - restPts[k]);
        }
        const Vector3d row = alpha * bArap + rhsTargets[i];
        rhs(i, 0) = row[0];
        rhs(i, 1) = row[1];
        rhs(i, 2) = row[2];
    }

    // Build M = alpha * L + diag(diagWeights + anchor_floor)
    Eigen::SparseMatrix<double> mat = alpha * laplacian;
    const double anchorFloor = 1e-4;
    for (int i = 0; i < n; i++) {
        mat.coeffRef(i, i) += diagWeights[i] + anchorFloor;
        // Compensate RHS for all vertices so anchorFloor never pulls geometry toward origin
        rhs(i, 0) += anchorFloor * X[i][0];
        rhs(i, 1) += anchorFloor * X[i][1];
        rhs(i, 2) += anchorFloor * X[i][2];
    }
    (void)baseTris;

    solver.factorize(mat);
    if (solver.info() != Eigen::Success) {
        solver.compute(mat);
    }
    if (solver.info() == Eigen::Success) {
        const MatrixXd sol = solver.solve(rhs);
        if (sol.allFinite()) {
            for (int i = 0; i < n; i++) {
                X[i] << sol(i, 0), sol(i, 1), sol(i, 2);
            }
        }
    }
}

inline void buildBindingFromAlignedX(const std::vector<Vector3d>& X,
                                     const std::vector<int>& baseTris,
                                     const std::vector<Vector3d>& tgtAligned,
                                     const std::vector<int>& tgtTris,
                                     const TriangleBVH& tgtBVH,
                                     const AlignmentTransform& align,
                                     bool keepTargetPose,
                                     int usedMode,
                                     BarycentricBinding& bindingOut,
                                     std::vector<Vector3d>& registeredOut,
                                     bool forceExactSnap = false) {
    const int n = static_cast<int>(X.size());
    const size_t nBaseTris = baseTris.size() / 3;

    // Precompute incident base triangles per vertex and their pre-snap normals
    std::vector<std::vector<int>> incTris(n);
    std::vector<Vector3d> preTriNormals(nBaseTris, Vector3d::Zero());
    for (size_t f = 0; f < nBaseTris; f++) {
        const int i0 = baseTris[3 * f];
        const int i1 = baseTris[3 * f + 1];
        const int i2 = baseTris[3 * f + 2];
        if (i0 < 0 || i1 < 0 || i2 < 0 || i0 >= n || i1 >= n || i2 >= n) continue;
        preTriNormals[f] = triangleNormal(X[i0], X[i1], X[i2]);
        incTris[i0].push_back(static_cast<int>(f));
        incTris[i1].push_back(static_cast<int>(f));
        incTris[i2].push_back(static_cast<int>(f));
    }

    bindingOut.valid = true;
    bindingOut.isExactIndex = false;
    bindingOut.keepTargetPose = keepTargetPose;
    bindingOut.usedMode = usedMode;
    bindingOut.numBasePts = n;
    bindingOut.align = align;
    bindingOut.triIdx.assign(n, 0);
    bindingOut.bary.assign(n, Vector3d(1.0, 0.0, 0.0));
    bindingOut.localOffset.assign(n, Vector3d::Zero());

    std::vector<Vector3d> snappedX = X;
    std::vector<Vector3d> xNormals;
    computeVertexNormals(X, baseTris, xNormals);

#ifdef _OPENMP
#pragma omp parallel for
#endif
    for (int i = 0; i < n; i++) {
        int tri = -1;
        Vector3d bary, surfPt;
        if (!tgtBVH.query(X[i], &xNormals[i], -0.25, tri, bary, surfPt)) {
            continue;
        }
        bindingOut.triIdx[i] = tri;
        bindingOut.bary[i] = bary;
        snappedX[i] = surfPt;
    }

    // Simultaneous monotone iterative fold-safe check:
    // keep unsnapping vertices of any flipped triangle until no triangle flips.
    std::vector<unsigned char> keep(n, 0);
    if (!forceExactSnap) {
        bool changed = true;
        while (changed) {
            changed = false;
            const size_t nBaseTris = baseTris.size() / 3;
            for (size_t f = 0; f < nBaseTris; f++) {
                const Vector3d& preN = preTriNormals[f];
                if (preN.squaredNorm() < 0.25) continue;
                const int i0 = baseTris[3 * f];
                const int i1 = baseTris[3 * f + 1];
                const int i2 = baseTris[3 * f + 2];
                const Vector3d& p0 = keep[i0] ? X[i0] : snappedX[i0];
                const Vector3d& p1 = keep[i1] ? X[i1] : snappedX[i1];
                const Vector3d& p2 = keep[i2] ? X[i2] : snappedX[i2];
                const Vector3d postN = triangleNormal(p0, p1, p2);
                if (postN.squaredNorm() > 0.25 && postN.dot(preN) <= 0.05) {
                    if (!keep[i0]) { keep[i0] = 1; changed = true; }
                    if (!keep[i1]) { keep[i1] = 1; changed = true; }
                    if (!keep[i2]) { keep[i2] = 1; changed = true; }
                }
            }
        }
    }
    for (int i = 0; i < n; i++) {
        if (keep[i]) {
            const int f = bindingOut.triIdx[i];
            const Vector3d& a = tgtAligned[tgtTris[3 * f]];
            const Vector3d& b = tgtAligned[tgtTris[3 * f + 1]];
            const Vector3d& c = tgtAligned[tgtTris[3 * f + 2]];
            Vector3d e1, e2, tn;
            triangleFrame(a, b, c, e1, e2, tn);
            const Vector3d delta = X[i] - snappedX[i];
            bindingOut.localOffset[i] << delta.dot(e1), delta.dot(e2), delta.dot(tn);
            snappedX[i] = X[i];
        }
    }

    registeredOut.resize(n);
    for (int i = 0; i < n; i++) {
        registeredOut[i] = keepTargetPose ? align.inverse(snappedX[i]) : snappedX[i];
    }
}

// ---------------------------------------------------------------------------
// Top-level correspondence dispatcher
// ---------------------------------------------------------------------------

/**
 * @brief Compute full-auto or semi-auto correspondence from Base to Target mesh.
 *
 * @param baseUVs        Per-base-vertex list of candidate UVs (seam-safe, may be empty).
 * @param tgtTriUVs      Flattened per-triangle UV array: length == tgtTris.size() (3 Vector2d per tri).
 * @param warningOut     Optional warning message for Maya console display.
 */
inline bool computeCorrespondence(const CorrespondenceParams& params,
                                  const std::vector<Vector3d>& basePts,
                                  const std::vector<int>& baseTris,
                                  const std::vector<std::vector<Vector2d>>& baseUVs,
                                  const std::vector<Vector3d>& tgtPts,
                                  const std::vector<int>& tgtTris,
                                  const std::vector<Vector2d>& tgtTriUVs,
                                  const std::string& landmarkRaw,
                                  BarycentricBinding& bindingOut,
                                  std::vector<Vector3d>& registeredOut,
                                  std::string* warningOut = nullptr) {
    bindingOut.reset();
    if (basePts.empty() || tgtPts.empty()) {
        if (warningOut) *warningOut = "nwayBlender: empty base or blend mesh.";
        return false;
    }

    std::vector<Landmark> landmarks;
    parseLandmarks(landmarkRaw, basePts.size(), tgtPts.size(), tgtTris.size() / 3, landmarks);

    // 1. Resolve effective mode (with undirected edge-set topology check)
    int effectiveMode = params.mode;
    std::string topoWarning;
    if (effectiveMode == CM_CORR_AUTO || effectiveMode == CM_CORR_AUTO_TOPOLOGY) {
        if (basePts.size() == tgtPts.size() && landmarks.empty()) {
            double edgeOverlap = 1.0;
            if (!baseTris.empty() && !tgtTris.empty()) {
                auto collectEdges = [](const std::vector<int>& tris) {
                    std::vector<uint64_t> edges;
                    edges.reserve(tris.size());
                    const size_t nf = tris.size() / 3;
                    for (size_t f = 0; f < nf; f++) {
                        for (int k = 0; k < 3; k++) {
                            int u = tris[3 * f + k];
                            int v = tris[3 * f + ((k + 1) % 3)];
                            if (u > v) std::swap(u, v);
                            if (u >= 0 && v >= 0) {
                                edges.push_back((static_cast<uint64_t>(u) << 32) | static_cast<uint64_t>(v));
                            }
                        }
                    }
                    std::sort(edges.begin(), edges.end());
                    edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
                    return edges;
                };
                const std::vector<uint64_t> eBase = collectEdges(baseTris);
                const std::vector<uint64_t> eTgt = collectEdges(tgtTris);
                const size_t denom = std::max(eBase.size(), eTgt.size());
                if (denom > 0) {
                    size_t inter = 0, ia = 0, ib = 0;
                    while (ia < eBase.size() && ib < eTgt.size()) {
                        if (eBase[ia] == eTgt[ib]) { ++inter; ++ia; ++ib; }
                        else if (eBase[ia] < eTgt[ib]) { ++ia; }
                        else { ++ib; }
                    }
                    edgeOverlap = static_cast<double>(inter) / static_cast<double>(denom);
                }
            }
            if (edgeOverlap < 0.5) {
                if (effectiveMode == CM_CORR_AUTO_TOPOLOGY) {
                    effectiveMode = CM_CORR_NRICP;
                    topoWarning = "nwayBlender: equal vertex counts with different topology detected; switched to nonRigidICP.";
                } else {
                    effectiveMode = CM_CORR_EXACT;
                    topoWarning = "nwayBlender: blend mesh has the same vertex count but low edge overlap with base topology. Consider correspondenceMode='autoTopology' or 'nonRigidICP'.";
                }
            } else {
                effectiveMode = CM_CORR_EXACT;
            }
        } else {
            effectiveMode = CM_CORR_NRICP;
        }
    }

    // 2. Exact 1:1 legacy fast path
    if (effectiveMode == CM_CORR_EXACT) {
        if (basePts.size() != tgtPts.size()) {
            if (warningOut) {
                *warningOut = "nwayBlender: incompatible blend mesh vertex count in exactIndex mode.";
            }
            return false;
        }
        bindingOut.valid = true;
        bindingOut.isExactIndex = true;
        bindingOut.keepTargetPose = params.keepTargetPose;
        bindingOut.usedMode = CM_CORR_EXACT;
        bindingOut.numBasePts = static_cast<int>(basePts.size());
        registeredOut = tgtPts;
        if (warningOut && !topoWarning.empty()) *warningOut = topoWarning;
        return true;
    }
    if (warningOut && !topoWarning.empty()) *warningOut = topoWarning;

    if (baseTris.empty() || tgtTris.empty()) {
        if (warningOut) *warningOut = "nwayBlender: base or blend mesh has no triangles.";
        return false;
    }

    // 3. Build BVHs and compute pre-alignment
    TriangleBVH baseBVH, tgtRawBVH;
    baseBVH.buildFromIndexed(basePts, baseTris);
    tgtRawBVH.buildFromIndexed(tgtPts, tgtTris);

    AlignmentTransform align;
    if (!landmarks.empty()) {
        align = computeAlignmentFromLandmarks(params.preAlignMode, landmarks, basePts, baseTris, tgtPts, tgtTris);
    } else {
        align = computePreAlignment(params.preAlignMode, basePts, baseTris, baseBVH, tgtPts, tgtTris, tgtRawBVH);
    }

    std::vector<Vector3d> tgtAligned(tgtPts.size());
    for (size_t i = 0; i < tgtPts.size(); i++) {
        tgtAligned[i] = align.forward(tgtPts[i]);
    }
    TriangleBVH tgtBVH;
    tgtBVH.buildFromIndexed(tgtAligned, tgtTris);

    // 4. UV-space correspondence (falls back to NRICP if UVs unavailable)
    if (effectiveMode == CM_CORR_UV) {
        const size_t nTgtTris = tgtTris.size() / 3;
        const bool hasBaseUV = (baseUVs.size() == basePts.size()) &&
                               std::any_of(baseUVs.begin(), baseUVs.end(),
                                           [](const std::vector<Vector2d>& v) { return !v.empty(); });
        const bool hasTgtUV = (tgtTriUVs.size() == nTgtTris * 3);
        if (hasBaseUV && hasTgtUV) {
            std::vector<Vector3d> uv0(nTgtTris), uv1(nTgtTris), uv2(nTgtTris);
            for (size_t f = 0; f < nTgtTris; f++) {
                uv0[f] << tgtTriUVs[3 * f].x(), tgtTriUVs[3 * f].y(), 0.0;
                uv1[f] << tgtTriUVs[3 * f + 1].x(), tgtTriUVs[3 * f + 1].y(), 0.0;
                uv2[f] << tgtTriUVs[3 * f + 2].x(), tgtTriUVs[3 * f + 2].y(), 0.0;
            }
            TriangleBVH uvBVH;
            uvBVH.buildFromTriangles(uv0, uv1, uv2);

            const int n = static_cast<int>(basePts.size());
            std::vector<Vector3d> uvMappedX = basePts;
            std::vector<uint8_t> hasUvHit(n, 0);

#ifdef _OPENMP
#pragma omp parallel for
#endif
            for (int i = 0; i < n; i++) {
                if (baseUVs[i].empty()) continue;
                double bestUvDistSq = std::numeric_limits<double>::infinity();
                int chosenTri = -1;
                Vector3d chosenBary(1.0, 0.0, 0.0);
                for (const Vector2d& uv : baseUVs[i]) {
                    const Vector3d q(uv.x(), uv.y(), 0.0);
                    int tri = -1;
                    Vector3d bary, uvPt;
                    if (uvBVH.query(q, nullptr, -2.0, tri, bary, uvPt)) {
                        const double d2 = (q - uvPt).squaredNorm();
                        if (d2 < bestUvDistSq) {
                            bestUvDistSq = d2;
                            chosenTri = tri;
                            chosenBary = bary;
                        }
                    }
                }
                if (chosenTri < 0) continue;
                hasUvHit[i] = 1;
                const Vector3d& a = tgtAligned[tgtTris[3 * chosenTri]];
                const Vector3d& b = tgtAligned[tgtTris[3 * chosenTri + 1]];
                const Vector3d& c = tgtAligned[tgtTris[3 * chosenTri + 2]];
                uvMappedX[i] = chosenBary[0] * a + chosenBary[1] * b + chosenBary[2] * c;
            }

            // Light ARAP smoothing for seam relief, landmark guidance, and missing-UV fill-in
            std::vector<std::vector<std::pair<int, double>>> adj;
            std::vector<WeightedEdge> edges;
            Eigen::SparseMatrix<double> L;
            buildBaseLaplacianGraph(basePts.size(), basePts, baseTris, adj, edges, L);
            Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
            solver.analyzePattern(L);

            std::vector<Vector3d> X = uvMappedX;
            std::vector<double> diagW(n, 0.0);
            std::vector<Vector3d> rhsT(n, Vector3d::Zero());
            for (int i = 0; i < n; i++) {
                if (hasUvHit[i]) {
                    diagW[i] = 5.0;
                    rhsT[i] = 5.0 * uvMappedX[i];
                }
            }
            if (!landmarks.empty() && params.landmarkWeight > 0.0) {
                for (const Landmark& lm : landmarks) {
                    const Vector3d t = align.forward(evaluateLandmarkTarget(lm, tgtPts, tgtTris));
                    diagW[lm.baseVtx] += params.landmarkWeight;
                    rhsT[lm.baseVtx] += params.landmarkWeight * t;
                }
            }
            runARAPIterations(basePts, baseTris, adj, L, solver, diagW, rhsT, 0.25, X);
            buildBindingFromAlignedX(X, baseTris, tgtAligned, tgtTris, tgtBVH, align,
                                     params.keepTargetPose, CM_CORR_UV, bindingOut, registeredOut);
            return true;
        } else {
            if (warningOut) {
                *warningOut = "nwayBlender: missing UVs on base or blend mesh; falling back to nonRigidICP.";
            }
            effectiveMode = CM_CORR_NRICP;
        }
    }

    // 5. Build Base Laplacian graph & analyze pattern once
    const int n = static_cast<int>(basePts.size());
    std::vector<std::vector<std::pair<int, double>>> adj;
    std::vector<WeightedEdge> edges;
    Eigen::SparseMatrix<double> L;
    buildBaseLaplacianGraph(basePts.size(), basePts, baseTris, adj, edges, L);
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
    solver.analyzePattern(L);

    std::vector<Vector3d> X = basePts;

    // 6. Fast closest-point mode (+ 2 light ARAP fairing passes)
    if (effectiveMode == CM_CORR_CLOSEST) {
        std::vector<Vector3d> bNorms;
        computeVertexNormals(basePts, baseTris, bNorms);
        std::vector<Vector3d> targets = basePts;
#ifdef _OPENMP
#pragma omp parallel for
#endif
        for (int i = 0; i < n; i++) {
            int tri = -1;
            Vector3d bary, surfPt;
            if (tgtBVH.query(basePts[i], &bNorms[i], params.normalThreshold, tri, bary, surfPt)) {
                targets[i] = surfPt;
            }
        }
        std::vector<double> diagW(n, 2.0);
        std::vector<Vector3d> rhsT(n);
        for (int i = 0; i < n; i++) rhsT[i] = 2.0 * targets[i];
        for (const Landmark& lm : landmarks) {
            const Vector3d t = align.forward(evaluateLandmarkTarget(lm, tgtPts, tgtTris));
            diagW[lm.baseVtx] += params.landmarkWeight;
            rhsT[lm.baseVtx] += params.landmarkWeight * t;
        }
        X = targets;
        for (int it = 0; it < 2; it++) {
            runARAPIterations(basePts, baseTris, adj, L, solver, diagW, rhsT, 0.5, X);
        }
        buildBindingFromAlignedX(X, baseTris, tgtAligned, tgtTris, tgtBVH, align,
                                 params.keepTargetPose, CM_CORR_CLOSEST, bindingOut, registeredOut);
        return true;
    }

    // 7. Scale-invariant, stiffness-annealed ARAP Non-Rigid ICP
    const double baseDiag = computeBoundingDiagonal(basePts);
    std::vector<uint8_t> baseIsBnd, tgtIsBnd;
    detectBoundaryVertices(basePts.size(), baseTris, baseIsBnd);
    detectBoundaryVertices(tgtAligned.size(), tgtTris, tgtIsBnd);

    // Pre-mark target triangles touching an open boundary
    const size_t nTgtTris = tgtTris.size() / 3;
    std::vector<uint8_t> tgtTriIsBnd(nTgtTris, 0);
    for (size_t f = 0; f < nTgtTris; f++) {
        if (tgtIsBnd[tgtTris[3 * f]] || tgtIsBnd[tgtTris[3 * f + 1]] || tgtIsBnd[tgtTris[3 * f + 2]]) {
            tgtTriIsBnd[f] = 1;
        }
    }

    // Pre-compute target normals and strided reverse-pull sample list (up to 2,000 points)
    std::vector<Vector3d> tgtNormals;
    computeVertexNormals(tgtAligned, tgtTris, tgtNormals);
    const size_t revStride = std::max<size_t>(1, tgtAligned.size() / 2000);
    std::vector<int> revSamples;
    revSamples.reserve(2048);
    for (size_t k = 0; k < tgtAligned.size(); k += revStride) {
        revSamples.push_back(static_cast<int>(k));
    }

    // Semi-auto landmark pre-warp (4 ARAP-harmonic iterations before closest-point search)
    if (!landmarks.empty() && params.landmarkWeight > 0.0) {
        std::vector<double> diagW(n, 0.0);
        std::vector<Vector3d> rhsT(n, Vector3d::Zero());
        for (const Landmark& lm : landmarks) {
            const Vector3d t = align.forward(evaluateLandmarkTarget(lm, tgtPts, tgtTris));
            diagW[lm.baseVtx] += params.landmarkWeight;
            rhsT[lm.baseVtx] += params.landmarkWeight * t;
        }
        const double preStiff = std::max(0.5, params.stiffness * 4.0);
        for (int it = 0; it < 4; it++) {
            runARAPIterations(basePts, baseTris, adj, L, solver, diagW, rhsT, preStiff, X);
        }
    }

    // 4-stage stiffness annealing
    const double stiffMult[4] = { 8.0, 2.5, 0.7, 0.15 };
    const double huberFrac[4] = { 0.25, 0.20, 0.15, 0.10 };
    const double revWeights[4] = { 0.5, 0.3, 0.12, 0.0 };
    const int totalIters = std::max(4, params.iterations);
    const int itersPerStage = std::max(1, totalIters / 4);

    std::vector<Vector3d> xNormals;
    std::vector<double> diagW(n, 0.0);
    std::vector<Vector3d> rhsT(n, Vector3d::Zero());
    PointKDTree xTree;

    for (int stage = 0; stage < 4; stage++) {
        const double alpha = std::max(1e-3, params.stiffness) * stiffMult[stage];
        const double huberDelta = std::max(1e-4, baseDiag * huberFrac[stage]);
        const double wRevBase = revWeights[stage];

        for (int it = 0; it < itersPerStage; it++) {
            computeVertexNormals(X, baseTris, xNormals);
            diagW.assign(n, 0.0);
            rhsT.assign(n, Vector3d::Zero());

            // Forward BVH matching: Base X -> Target surface
#ifdef _OPENMP
#pragma omp parallel for
#endif
            for (int i = 0; i < n; i++) {
                int tri = -1;
                Vector3d bary, surfPt;
                if (!tgtBVH.query(X[i], &xNormals[i], params.normalThreshold, tri, bary, surfPt)) {
                    continue;
                }
                const double dist = (surfPt - X[i]).norm();
                double w = (dist <= huberDelta) ? 1.0 : (huberDelta / dist);

                // Open-boundary protection: downweight interior base vertices snapping to target boundary
                if (!baseIsBnd[i] && tgtTriIsBnd[tri]) {
                    w *= 0.1;
                }

                diagW[i] = w;
                rhsT[i] = w * surfPt;
            }

            // Reverse coverage pull: Target samples -> Base X (stages 0..2)
            if (wRevBase > 0.0 && !revSamples.empty()) {
                xTree.build(X);
                for (int tIdx : revSamples) {
                    int bIdx = -1;
                    double d2 = 0.0;
                    if (!xTree.nearestCompatible(tgtAligned[tIdx], tgtNormals[tIdx], xNormals,
                                                 params.normalThreshold, bIdx, d2)) {
                        continue;
                    }
                    if (!baseIsBnd[bIdx] && tgtIsBnd[tIdx]) continue;
                    const double dist = std::sqrt(std::max(0.0, d2));
                    const double wHuber = (dist <= huberDelta) ? 1.0 : (huberDelta / dist);
                    const double wRev = wRevBase * wHuber;
                    diagW[bIdx] += wRev;
                    rhsT[bIdx] += wRev * tgtAligned[tIdx];
                }
            }

            // Semi-auto landmarks
            if (!landmarks.empty() && params.landmarkWeight > 0.0) {
                for (const Landmark& lm : landmarks) {
                    const Vector3d t = align.forward(evaluateLandmarkTarget(lm, tgtPts, tgtTris));
                    diagW[lm.baseVtx] += params.landmarkWeight;
                    rhsT[lm.baseVtx] += params.landmarkWeight * t;
                }
            }

            runARAPIterations(basePts, baseTris, adj, L, solver, diagW, rhsT, alpha, X);
        }
    }

    buildBindingFromAlignedX(X, baseTris, tgtAligned, tgtTris, tgtBVH, align,
                             params.keepTargetPose, CM_CORR_NRICP, bindingOut, registeredOut);
    return true;
}

}  // namespace NWayCorrespondence
