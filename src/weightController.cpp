/**
 * @file weightController.cpp
 * @brief Generalized barycentric coordinate weight controller plugin for Maya
 * @section LICENSE The MIT License
 * @section requirements: Eigen 3, Maya SDK
 * @section Based on Hormann & Floater (2006) mean value coordinates for arbitrary planar polygons
 * @version 0.30
 * @date 2026
 * @author Shizuo KAJI
 */

#include "mayaHeaders.h"
#include "weightController.h"

#include <algorithm>
#include <cmath>

#define WC_EPSILON 1e-6f

using namespace Eigen;

MTypeId weightControllerNode::id(0x00000400);
MString weightControllerNode::nodeName("weightController");
MObject weightControllerNode::aOutputs;
MObject weightControllerNode::aLocator;
MObject weightControllerNode::aVertices;

void* weightControllerNode::creator() { return new weightControllerNode; }

MStatus weightControllerNode::compute(const MPlug& plug, MDataBlock& dataBlock) {
    if (plug != aOutputs) {
        return MS::kUnknownParameter;
    }

    MStatus status;
    const float3& locRaw = dataBlock.inputValue(aLocator, &status).asFloat3();
    CHECK_MSTATUS_AND_RETURN_IT(status);
    Vector3f loc(locRaw[0], locRaw[1], locRaw[2]);

    MArrayDataHandle hVertices = dataBlock.inputArrayValue(aVertices, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    const unsigned int count = hVertices.elementCount();
    if (count == 0) {
        MArrayDataHandle outArr = dataBlock.outputArrayValue(aOutputs, &status);
        if (status) {
            MArrayDataBuilder emptyBuilder(aOutputs, 0, &status);
            if (status) {
                outArr.set(emptyBuilder);
                outArr.setAllClean();
            }
        }
        dataBlock.setClean(plug);
        return MS::kSuccess;
    }

    std::vector<unsigned int> logicalIndices;
    std::vector<Vector3f> pts;
    logicalIndices.reserve(count);
    pts.reserve(count);
    for (unsigned int i = 0; i < count; i++) {
        if (hVertices.jumpToArrayElement(i) != MS::kSuccess) continue;
        const float3& u = hVertices.inputValue().asFloat3();
        logicalIndices.push_back(hVertices.elementIndex());
        pts.push_back(Vector3f(u[0], u[1], u[2]));
    }

    const int num = static_cast<int>(pts.size());
    std::vector<float> w(num, 0.0f);

    if (num == 1) {
        w[0] = 1.0f;
    } else if (num == 2) {
        Vector3f edge = pts[1] - pts[0];
        float len2 = edge.squaredNorm();
        float t = (len2 > 1e-12f) ? ((loc - pts[0]).dot(edge) / len2) : 0.0f;
        w[0] = 1.0f - t;
        w[1] = t;
    } else {
        // Compute polygon normal using Newell's method
        Vector3f poly_n = Vector3f::Zero();
        for (int i = 0; i < num; i++) {
            const Vector3f& c = pts[i];
            const Vector3f& nxt = pts[(i + 1) % num];
            poly_n.x() += (c.y() - nxt.y()) * (c.z() + nxt.z());
            poly_n.y() += (c.z() - nxt.z()) * (c.x() + nxt.x());
            poly_n.z() += (c.x() - nxt.x()) * (c.y() + nxt.y());
        }
        if (poly_n.norm() < 1e-8f) {
            poly_n = Vector3f(0.0f, 0.0f, 1.0f);
        } else {
            poly_n.normalize();
        }

        // Project relative vectors onto the polygon plane
        Vector3f centroid = Vector3f::Zero();
        for (int i = 0; i < num; i++) centroid += pts[i];
        centroid /= static_cast<float>(num);

        std::vector<Vector3f> v(num);
        std::vector<float> r(num);
        for (int i = 0; i < num; i++) {
            Vector3f d = pts[i] - loc;
            v[i] = d - poly_n.dot(d) * poly_n;
            r[i] = v[i].norm();
        }

        // Signed triangle areas and dot products (Hormann & Floater 2006)
        std::vector<float> A(num), D(num);
        for (int i = 0; i < num; i++) {
            int j = (i + 1) % num;
            A[i] = poly_n.dot(v[i].cross(v[j]));
            D[i] = v[i].dot(v[j]);
        }

        bool interior = true;
        for (int i = 0; i < num; i++) {
            int j = (i + 1) % num;
            const float ri_rj = r[i] * r[j];
            if (r[i] < WC_EPSILON) {
                w[i] = 1.0f;
                interior = false;
                break;
            }
            if (ri_rj > 0.0f && std::fabs(A[i]) < WC_EPSILON * ri_rj && D[i] < 0.0f) {
                float denom = r[i] + r[j];
                if (denom > 1e-12f) {
                    w[i] = r[j] / denom;
                    w[j] = r[i] / denom;
                } else {
                    w[i] = 0.5f;
                    w[j] = 0.5f;
                }
                interior = false;
                break;
            }
        }

        if (interior) {
            // Cancellation-free tan(alpha_i / 2) for each edge (i, i+1)
            std::vector<float> t(num, 0.0f);
            for (int i = 0; i < num; i++) {
                int j = (i + 1) % num;
                float denom = r[i] * r[j] + D[i];
                if (std::fabs(denom) > 1e-12f * std::max(1.0f, r[i] * r[j])) {
                    t[i] = A[i] / denom;
                } else if (std::fabs(A[i]) > 1e-12f) {
                    t[i] = (r[i] * r[j] - D[i]) / A[i];
                }
            }
            for (int i = 0; i < num; i++) {
                int k = (i - 1 + num) % num;
                if (r[i] > 1e-12f) {
                    w[i] = (t[k] + t[i]) / r[i];
                }
            }
            float sum = 0.0f;
            for (int i = 0; i < num; i++) sum += w[i];
            if (std::fabs(sum) > 1e-12f) {
                for (int i = 0; i < num; i++) w[i] /= sum;
            } else {
                // Degenerate fallback: inverse distance
                sum = 0.0f;
                for (int i = 0; i < num; i++) {
                    w[i] = 1.0f / std::max(r[i], 1e-4f);
                    sum += w[i];
                }
                for (int i = 0; i < num; i++) w[i] /= sum;
            }
        }
    }

    // Evaluation-Manager-safe array output via MArrayDataHandle + MArrayDataBuilder
    MArrayDataHandle outArr = dataBlock.outputArrayValue(aOutputs, &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    MArrayDataBuilder builder(aOutputs, static_cast<unsigned int>(num), &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    for (int i = 0; i < num; i++) {
        MDataHandle hOut = builder.addElement(logicalIndices[i], &status);
        CHECK_MSTATUS_AND_RETURN_IT(status);
        hOut.setFloat(w[i]);
    }
    status = outArr.set(builder);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    outArr.setAllClean();
    dataBlock.setClean(plug);

    return MS::kSuccess;
}

MStatus weightControllerNode::initialize() {
    MFnNumericAttribute nAttr;

    aOutputs = nAttr.create("outputs", "out", MFnNumericData::kFloat, 0.0f);
    nAttr.setArray(true);
    nAttr.setWritable(false);
    nAttr.setStorable(false);
    nAttr.setUsesArrayDataBuilder(true);
    addAttribute(aOutputs);

    aLocator = nAttr.create("locator", "lc", MFnNumericData::k3Float);
    nAttr.setStorable(true);
    addAttribute(aLocator);
    attributeAffects(aLocator, aOutputs);

    aVertices = nAttr.create("vertices", "v", MFnNumericData::k3Float);
    nAttr.setArray(true);
    nAttr.setStorable(true);
    nAttr.setUsesArrayDataBuilder(true);
    nAttr.setDisconnectBehavior(MFnAttribute::kDelete);
    addAttribute(aVertices);
    attributeAffects(aVertices, aOutputs);

    return MS::kSuccess;
}

MStatus initializePlugin(MObject obj) {
    MStatus status;
    MFnPlugin plugin(obj, "Shizuo KAJI", "0.3", "Any");
    status = plugin.registerNode(weightControllerNode::nodeName, weightControllerNode::id,
                                 weightControllerNode::creator, weightControllerNode::initialize);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    return status;
}

MStatus uninitializePlugin(MObject obj) {
    MStatus status;
    MFnPlugin plugin(obj);
    status = plugin.deregisterNode(weightControllerNode::id);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    return status;
}
