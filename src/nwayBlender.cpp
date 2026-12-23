/**
 * @file nwayBlender.cpp
 * @brief N-Way shape blend deformer plugin for Maya
 * @section LICENSE The MIT License
 * @section requirements: Eigen 3, Maya SDK, AffineLib
 * @version 0.30
 * @date 2026
 * @author Shizuo KAJI
 */

#include "mayaHeaders.h"
#include "nwayBlender.h"

#include <maya/MFnDoubleArrayData.h>
#include <maya/MFnStringData.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <queue>
#include <set>

using namespace Eigen;
using namespace AffineLib;
using namespace Tetrise;
using namespace NWayCorrespondence;

MTypeId nwayDeformerNode::id(0x00000300);
MString nwayDeformerNode::nodeName("nwayBlender");
MObject nwayDeformerNode::aBlendMode;
MObject nwayDeformerNode::aTetMode;
MObject nwayDeformerNode::aBlendMesh;
MObject nwayDeformerNode::aWeight;
MObject nwayDeformerNode::aIteration;
MObject nwayDeformerNode::aRotationConsistency;
MObject nwayDeformerNode::aVisualiseEnergy;
MObject nwayDeformerNode::aVisualisationMultiplier;
MObject nwayDeformerNode::aEnergy;
MObject nwayDeformerNode::aInitRotation;
MObject nwayDeformerNode::aAreaWeighted;
MObject nwayDeformerNode::aARAP;

MObject nwayDeformerNode::aCorrespondenceMode;
MObject nwayDeformerNode::aPreAlignMode;
MObject nwayDeformerNode::aKeepTargetPose;
MObject nwayDeformerNode::aCorrespondenceIterations;
MObject nwayDeformerNode::aCorrespondenceStiffness;
MObject nwayDeformerNode::aNormalThreshold;
MObject nwayDeformerNode::aLandmarkWeight;
MObject nwayDeformerNode::aLandmarkData;
MObject nwayDeformerNode::aLiveSurfaceTracking;
MObject nwayDeformerNode::aRebindCorrespondence;
MObject nwayDeformerNode::aRegisteredPoints;
MObject nwayDeformerNode::aAnchorMode;

namespace {
uint64_t hashPoints(const MPointArray& arr) {
    uint64_t h = 1469598103934665603ULL;
    const unsigned int n = arr.length();
    for (unsigned int i = 0; i < n; i++) {
        double coords[3] = { arr[i].x, arr[i].y, arr[i].z };
        uint64_t bits[3];
        std::memcpy(bits, coords, sizeof(bits));
        for (int k = 0; k < 3; k++) {
            h ^= bits[k];
            h *= 1099511628211ULL;
        }
    }
    return h;
}

std::string readStringElementOrEmpty(MArrayDataHandle& handle, unsigned int logicalIdx) {
    if (handle.jumpToElement(logicalIdx) == MS::kSuccess) {
        MString s = handle.inputValue().asString();
        if (s.length() > 0) {
            return std::string(s.asChar());
        }
    }
    return std::string();
}

void extractMeshTrisAndUVs(const MObject& meshObj,
                           std::vector<int>& trisOut,
                           std::vector<std::vector<Eigen::Vector2d>>* perVertexUVsOut,
                           std::vector<Eigen::Vector2d>* triUVsOut) {
    trisOut.clear();
    if (perVertexUVsOut) perVertexUVsOut->clear();
    if (triUVsOut) triUVsOut->clear();
    if (meshObj.isNull()) return;

    MStatus status;
    MFnMesh fnMesh(meshObj, &status);
    if (!status) return;

    const int nVerts = fnMesh.numVertices();
    MIntArray triCounts, triIndices;
    if (fnMesh.getTriangles(triCounts, triIndices) != MS::kSuccess) {
        return;
    }
    const unsigned int nTriIdx = triIndices.length();
    trisOut.resize(nTriIdx);
    for (unsigned int i = 0; i < nTriIdx; i++) {
        trisOut[i] = triIndices[i];
    }

    const bool wantUV = (perVertexUVsOut != nullptr || triUVsOut != nullptr);
    if (!wantUV || fnMesh.numUVs() <= 0) {
        return;
    }

    if (perVertexUVsOut) {
        perVertexUVsOut->assign(static_cast<size_t>(std::max(0, nVerts)), {});
    }
    if (triUVsOut) {
        triUVsOut->reserve(nTriIdx);
    }

    unsigned int cursor = 0;
    const unsigned int nPolys = triCounts.length();
    MIntArray polyVerts;
    bool allTriUVsValid = true;

    for (unsigned int p = 0; p < nPolys; p++) {
        const unsigned int count = static_cast<unsigned int>(triCounts[p]);
        const bool gotPolyVerts = (fnMesh.getPolygonVertices(static_cast<int>(p), polyVerts) == MS::kSuccess);
        for (unsigned int t = 0; t < count; t++) {
            for (unsigned int k = 0; k < 3; k++) {
                if (cursor >= nTriIdx) {
                    allTriUVsValid = false;
                    break;
                }
                const int gv = triIndices[cursor++];
                bool found = false;
                float u = 0.0f, v = 0.0f;
                if (gotPolyVerts) {
                    for (unsigned int c = 0; c < polyVerts.length(); c++) {
                        if (polyVerts[c] == gv) {
                            if (fnMesh.getPolygonUV(static_cast<int>(p), static_cast<int>(c), u, v) == MS::kSuccess) {
                                found = true;
                            }
                            break;
                        }
                    }
                }
                if (found) {
                    const Eigen::Vector2d uv(static_cast<double>(u), static_cast<double>(v));
                    if (triUVsOut) triUVsOut->push_back(uv);
                    if (perVertexUVsOut && gv >= 0 && gv < nVerts) {
                        auto& list = (*perVertexUVsOut)[gv];
                        bool dup = false;
                        for (const auto& existing : list) {
                            if ((existing - uv).squaredNorm() < 1e-10) {
                                dup = true;
                                break;
                            }
                        }
                        if (!dup) list.push_back(uv);
                    }
                } else {
                    allTriUVsValid = false;
                    if (triUVsOut) triUVsOut->push_back(Eigen::Vector2d::Zero());
                }
            }
        }
    }
    if (triUVsOut && (!allTriUVsValid || triUVsOut->size() != nTriIdx)) {
        triUVsOut->clear();
    }
}

void writeRegisteredPointsAttr(MDataBlock& data,
                               MObject& attr,
                               unsigned int logicalIdx,
                               const std::vector<Vector3d>& mappedPts) {
    MStatus status;
    MArrayDataHandle hOut = data.outputArrayValue(attr, &status);
    if (!status) return;
    MArrayDataBuilder builder = hOut.builder(&status);
    if (!status) return;
    MDataHandle elem = builder.addElement(logicalIdx, &status);
    if (!status) return;
    MDoubleArray arr;
    arr.setLength(static_cast<unsigned int>(mappedPts.size() * 3));
    for (size_t i = 0; i < mappedPts.size(); i++) {
        arr[static_cast<unsigned int>(3 * i)]     = mappedPts[i][0];
        arr[static_cast<unsigned int>(3 * i + 1)] = mappedPts[i][1];
        arr[static_cast<unsigned int>(3 * i + 2)] = mappedPts[i][2];
    }
    MFnDoubleArrayData fnData;
    MObject dataObj = fnData.create(arr, &status);
    if (status) {
        elem.set(dataObj);
        hOut.set(builder);
        hOut.setAllClean();
        data.setClean(attr);
    }
}

template<typename MatT>
void blendMatList(const std::vector<std::vector<MatT>>& A, const std::vector<double>& weight, std::vector<MatT>& X) {
    size_t numMesh = A.size();
    if (numMesh == 0) return;
    size_t numTet = A[0].size();
    for (size_t i = 0; i < numTet; i++) {
        X[i].setZero();
        for (size_t j = 0; j < numMesh; j++) {
            X[i] += weight[j] * A[j][i];
        }
    }
}

template<typename MatT>
void blendMatLinList(const std::vector<std::vector<MatT>>& A, const std::vector<double>& weight, std::vector<MatT>& X) {
    size_t numMesh = A.size();
    if (numMesh == 0) return;
    size_t numTet = A[0].size();
    for (size_t i = 0; i < numTet; i++) {
        double sum = 0.0;
        X[i].setZero();
        for (size_t j = 0; j < numMesh; j++) {
            X[i] += weight[j] * A[j][i];
            sum += weight[j];
        }
        X[i] += (1.0 - sum) * MatT::Identity();
    }
}

void blendQuatList(const std::vector<std::vector<Vector4d>>& A, const std::vector<double>& weight,
                   std::vector<Vector4d>& X) {
    size_t numMesh = A.size();
    if (numMesh == 0) return;
    size_t numTet = A[0].size();
    const Vector4d I(0.0, 0.0, 0.0, 1.0);
    for (size_t i = 0; i < numTet; i++) {
        Vector4d ref = I;
        for (size_t j = 0; j < numMesh; j++) {
            if (std::abs(weight[j]) > 1e-12 && A[j][i].squaredNorm() > 1e-24) {
                ref = A[j][i];
                break;
            }
        }
        double sum = 0.0;
        X[i].setZero();
        for (size_t j = 0; j < numMesh; j++) {
            Vector4d qj = A[j][i];
            if (qj.dot(ref) < 0.0) qj = -qj;
            X[i] += weight[j] * qj;
            sum += weight[j];
        }
        Vector4d id_q = I;
        if (id_q.dot(ref) < 0.0) id_q = -id_q;
        X[i] += (1.0 - sum) * id_q;
        if (!X[i].allFinite() || X[i].squaredNorm() < 1e-24) {
            X[i] = I;
        } else {
            X[i].normalize();
        }
    }
}
}  // namespace

void* nwayDeformerNode::creator() { return new nwayDeformerNode; }

MStatus nwayDeformerNode::compute(const MPlug& plug, MDataBlock& data) {
    if (plug == aRegisteredPoints || (plug.isElement() && plug.array() == aRegisteredPoints)) {
        MStatus st;
        MArrayDataHandle hOut = data.outputArrayValue(outputGeom, &st);
        if (st && hOut.elementCount() > 0 && hOut.jumpToArrayElement(0) == MS::kSuccess) {
            // Pull outputGeom[0] so deform() populates registeredPoints for the requested slot
            (void)hOut.inputValue(&st).data();
        }
        data.setClean(plug);
        return MS::kSuccess;
    }
    return MPxDeformerNode::compute(plug, data);
}

MStatus nwayDeformerNode::deform(MDataBlock& data, MItGeometry& itGeo, const MMatrix& /*localToWorldMatrix*/, unsigned int mIndex) {
    MStatus status;
    syncMayaOpenMPThreads();

    float env = data.inputValue(envelope).asFloat();
    if (env <= 0.0f) {
        return MS::kSuccess;
    }

    short nblendMode = data.inputValue(aBlendMode).asShort();
    if (nblendMode == BM_OFF) {
        return MS::kSuccess;
    }

    short numIter = std::max<short>(1, data.inputValue(aIteration).asShort());
    short tetMode = data.inputValue(aTetMode).asShort();
    double visualisationMultiplier = data.inputValue(aVisualisationMultiplier).asDouble();
    bool visualiseEnergy = data.inputValue(aVisualiseEnergy).asBool();
    bool nrotationConsistency = data.inputValue(aRotationConsistency).asBool();
    double initAngle = data.inputValue(aInitRotation).asDouble();

    // Read correspondence settings
    short corrMode = data.inputValue(aCorrespondenceMode).asShort();
    short preAlignMode = data.inputValue(aPreAlignMode).asShort();
    bool keepTargetPose = data.inputValue(aKeepTargetPose).asBool();
    short corrIter = std::max<short>(1, data.inputValue(aCorrespondenceIterations).asShort());
    double corrStiff = std::max(1e-3, data.inputValue(aCorrespondenceStiffness).asDouble());
    double normalThresh = data.inputValue(aNormalThreshold).asDouble();
    double lmWeight = std::max(0.0, data.inputValue(aLandmarkWeight).asDouble());
    bool liveTracking = data.inputValue(aLiveSurfaceTracking).asBool();
    int rebindVal = data.inputValue(aRebindCorrespondence).asInt();

    if (!data.isClean(aARAP)) {
        ++arapGen;
        data.setClean(aARAP);
    }

    MPointArray Mpts;
    itGeo.allPositions(Mpts);
    MPointArray origLocalPts = Mpts;
    int numPts = static_cast<int>(Mpts.length());
    if (numPts == 0) {
        return MS::kSuccess;
    }

    auto& gsPtr = geomStates[mIndex];
    if (!gsPtr) {
        gsPtr.reset(new GeomState());
    }
    GeomState& gs = *gsPtr;
    Laplacian& mesh = gs.mesh;
    auto& GL = gs.GL;
    auto& logGL = gs.logGL;
    auto& R = gs.R;
    auto& logR = gs.logR;
    auto& S = gs.S;
    auto& logS = gs.logS;
    auto& quat = gs.quat;
    auto& L = gs.L;
    auto& cachedLogicalIndices = gs.cachedLogicalIndices;
    auto& cachedMeshHashes = gs.cachedMeshHashes;
    auto& cachedLandmarkStrings = gs.cachedLandmarkStrings;
    auto& cachedTargetVertCounts = gs.cachedTargetVertCounts;
    auto& cachedTargetTriCounts = gs.cachedTargetTriCounts;
    auto& cachedBindings = gs.cachedBindings;
    auto& baseRestPts = gs.baseRestPts;
    auto& baseTriList = gs.baseTriList;
    auto& baseUVs = gs.baseUVs;
    auto& adjacencyList = gs.adjacencyList;
    auto& edgeList = gs.edgeList;
    auto& vertexList = gs.vertexList;
    auto& faceList = gs.faceList;
    auto& pts = gs.pts;
    short& blendMode = gs.blendMode;
    short& isError = gs.isError;
    bool& rotationConsistency = gs.rotationConsistency;
    double& prevInitRotation = gs.prevInitRotation;
    int& prevNumPts = gs.prevNumPts;
    short& prevCorrMode = gs.prevCorrMode;
    short& prevPreAlignMode = gs.prevPreAlignMode;
    bool& prevKeepTargetPose = gs.prevKeepTargetPose;
    short& prevCorrIter = gs.prevCorrIter;
    double& prevCorrStiff = gs.prevCorrStiff;
    double& prevNormalThresh = gs.prevNormalThresh;
    double& prevLandmarkWeight = gs.prevLandmarkWeight;
    bool& prevLiveTracking = gs.prevLiveTracking;
    auto& Q = gs.Q;
    auto& dummy_weight = gs.dummy_weight;

    bool rebindReq = (rebindVal != gs.lastRebindVal);
    gs.lastRebindVal = rebindVal;

    short anchorMode = data.inputValue(aAnchorMode).asShort();
    std::vector<double> vWeights(numPts, static_cast<double>(env));
    for (int i = 0; !itGeo.isDone(); itGeo.next()) {
        vWeights[i++] = static_cast<double>(env) * static_cast<double>(weightValue(data, mIndex, itGeo.index()));
    }

    // Collect valid connected blend meshes by logical index
    MArrayDataHandle hBlendMesh = data.inputArrayValue(aBlendMesh);
    std::vector<unsigned int> activeLogical;
    std::vector<MObject> activeMeshObjs;
    for (unsigned int idx = 0; idx < hBlendMesh.elementCount(); idx++) {
        if (hBlendMesh.jumpToArrayElement(idx) != MS::kSuccess) continue;
        MObject mObj = hBlendMesh.inputValue().asMesh();
        if (mObj.isNull()) continue;
        activeLogical.push_back(hBlendMesh.elementIndex());
        activeMeshObjs.push_back(mObj);
    }

    bool arapRebuilt = false;
    if (gs.appliedArapGen != arapGen || numPts != prevNumPts) {
        gs.appliedArapGen = arapGen;
        isError = 0;
        prevNumPts = numPts;
        arapRebuilt = true;
        pts.resize(numPts);
        for (int i = 0; i < numPts; i++) {
            pts[i] << Mpts[i].x, Mpts[i].y, Mpts[i].z;
        }
        baseRestPts = pts;
        baseTriList.clear();
        baseUVs.clear();
        {
            MStatus geomStatus;
            MArrayDataHandle hIn = data.outputArrayValue(input, &geomStatus);
            if (geomStatus && hIn.jumpToElement(mIndex) == MS::kSuccess) {
                MObject oInGeom = hIn.outputValue().child(inputGeom).asMesh();
                extractMeshTrisAndUVs(oInGeom, baseTriList, &baseUVs, nullptr);
            }
        }
        int dim = getMeshData(data, input, inputGeom, mIndex, tetMode, pts, mesh.tetList, faceList, edgeList, vertexList, mesh.tetMatrix, mesh.tetWeight);
        if (dim <= 0) {
            isError = ERROR_ARAP_PRECOMPUTE;
            return MS::kFailure;
        }
        mesh.dim = removeDegenerate(tetMode, numPts, mesh.tetList, faceList, edgeList, vertexList, mesh.tetMatrix);
        makeTetMatrix(tetMode, pts, mesh.tetList, faceList, edgeList, vertexList, mesh.tetMatrix, mesh.tetWeight);
        makeAdjacencyList(tetMode, mesh.tetList, edgeList, vertexList, adjacencyList);
        mesh.numTet = static_cast<int>(mesh.tetList.size() / 4);
        mesh.computeTetMatrixInverse();
        if (mesh.numTet == 0) {
            isError = ERROR_ARAP_PRECOMPUTE;
            return MS::kFailure;
        }
        if (!data.inputValue(aAreaWeighted).asBool()) {
            mesh.tetWeight.assign(mesh.numTet, 1.0);
        }
        // Anchor one vertex per connected component of the tet graph so multi-shell meshes
        // (e.g. head + eyes + teeth) do not drift or become ill-conditioned.
        std::vector<int> ufParent(static_cast<size_t>(mesh.dim));
        for (int i = 0; i < mesh.dim; i++) ufParent[static_cast<size_t>(i)] = i;
        auto ufFind = [&](int x) {
            while (ufParent[static_cast<size_t>(x)] != x) {
                ufParent[static_cast<size_t>(x)] = ufParent[static_cast<size_t>(ufParent[static_cast<size_t>(x)])];
                x = ufParent[static_cast<size_t>(x)];
            }
            return x;
        };
        auto ufUnion = [&](int a, int b) {
            if (a < 0 || b < 0 || a >= mesh.dim || b >= mesh.dim) return;
            int ra = ufFind(a);
            int rb = ufFind(b);
            if (ra == rb) return;
            if (ra < rb) ufParent[static_cast<size_t>(rb)] = ra;
            else ufParent[static_cast<size_t>(ra)] = rb;
        };
        for (int i = 0; i < mesh.numTet; i++) {
            const int v0 = mesh.tetList[4 * i];
            for (int j = 1; j < 4; j++) {
                ufUnion(v0, mesh.tetList[4 * i + j]);
            }
        }
        std::vector<int> anchors;
        std::vector<unsigned char> seenComp(static_cast<size_t>(mesh.dim), 0);
        for (int i = 0; i < numPts && i < mesh.dim; i++) {
            const int root = ufFind(i);
            if (!seenComp[static_cast<size_t>(root)]) {
                seenComp[static_cast<size_t>(root)] = 1;
                anchors.push_back(i);
            }
        }
        if (anchors.empty() && numPts > 0) {
            anchors.push_back(0);
        }
        gs.anchors = anchors;
        gs.anchorTargets.clear();
        mesh.constraintWeight.resize(anchors.size());
        mesh.constraintVal.resize(static_cast<Eigen::Index>(anchors.size()), 3);
        for (size_t k = 0; k < anchors.size(); k++) {
            const int v = anchors[k];
            mesh.constraintWeight[k] = std::make_pair(v, 1.0);
            mesh.constraintVal(static_cast<Eigen::Index>(k), 0) = pts[v][0];
            mesh.constraintVal(static_cast<Eigen::Index>(k), 1) = pts[v][1];
            mesh.constraintVal(static_cast<Eigen::Index>(k), 2) = pts[v][2];
        }

        isError = static_cast<short>(mesh.ARAPprecompute());
    }
    if (isError > 0) return MS::kFailure;

    int numMesh = static_cast<int>(activeLogical.size());
    if (numMesh == 0) {
        cachedLogicalIndices.clear();
        cachedMeshHashes.clear();
        cachedLandmarkStrings.clear();
        cachedTargetVertCounts.clear();
        cachedTargetTriCounts.clear();
        cachedBindings.clear();
        gs.anchorTargets.clear();
        return MS::kSuccess;
    }

    bool corrParamsChanged = (corrMode != prevCorrMode) ||
                             (preAlignMode != prevPreAlignMode) ||
                             (keepTargetPose != prevKeepTargetPose) ||
                             (corrIter != prevCorrIter) ||
                             (std::abs(corrStiff - prevCorrStiff) > 1e-12) ||
                             (std::abs(normalThresh - prevNormalThresh) > 1e-12) ||
                             (std::abs(lmWeight - prevLandmarkWeight) > 1e-12) ||
                             (liveTracking != prevLiveTracking);

    bool topologyListChanged = (activeLogical != cachedLogicalIndices);
    bool invalidateAll = arapRebuilt ||
                         topologyListChanged ||
                         (nblendMode != blendMode) ||
                         (nrotationConsistency != rotationConsistency) ||
                         (nrotationConsistency && std::abs(initAngle - prevInitRotation) > 1e-12) ||
                         corrParamsChanged ||
                         rebindReq;

    bool forceRebindAll = arapRebuilt || topologyListChanged || corrParamsChanged || rebindReq;

    if (invalidateAll) {
        blendMode = nblendMode;
        rotationConsistency = nrotationConsistency;
        prevInitRotation = initAngle;
        prevCorrMode = corrMode;
        prevPreAlignMode = preAlignMode;
        prevKeepTargetPose = keepTargetPose;
        prevCorrIter = corrIter;
        prevCorrStiff = corrStiff;
        prevNormalThresh = normalThresh;
        prevLandmarkWeight = lmWeight;
        prevLiveTracking = liveTracking;
        cachedLogicalIndices = activeLogical;
        cachedMeshHashes.assign(numMesh, 0);
        if (forceRebindAll) {
            cachedLandmarkStrings.assign(numMesh, std::string());
            cachedTargetVertCounts.assign(numMesh, -1);
            cachedTargetTriCounts.assign(numMesh, -1);
            cachedBindings.assign(numMesh, BarycentricBinding());
        }
        logR.resize(numMesh);
        logS.resize(numMesh);
        R.resize(numMesh);
        S.resize(numMesh);
        GL.resize(numMesh);
        logGL.resize(numMesh);
        quat.resize(numMesh);
        L.resize(numMesh);
        gs.anchorTargets.resize(numMesh);
    }

    MArrayDataHandle hLandmarkData = data.inputArrayValue(aLandmarkData);
    CorrespondenceParams cparams;
    cparams.mode = corrMode;
    cparams.preAlignMode = preAlignMode;
    cparams.keepTargetPose = keepTargetPose;
    cparams.iterations = corrIter;
    cparams.stiffness = corrStiff;
    cparams.normalThreshold = normalThresh;
    cparams.landmarkWeight = lmWeight;

    for (int j = 0; j < numMesh; j++) {
        MFnMesh blendMesh(activeMeshObjs[j]);
        MPointArray Mbpts;
        blendMesh.getPoints(Mbpts);
        const int tgtVertCount = static_cast<int>(Mbpts.length());
        const unsigned int logicalIdx = activeLogical[j];
        const std::string lmStr = readStringElementOrEmpty(hLandmarkData, logicalIdx);

        uint64_t h = hashPoints(Mbpts);
        const bool lmChanged = (lmStr != cachedLandmarkStrings[j]);
        const bool meshChanged = (h != cachedMeshHashes[j]);
        if (!invalidateAll && !lmChanged && !meshChanged && cachedBindings[j].valid) {
            continue;
        }

        std::vector<Vector3d> tgtPts(tgtVertCount);
        for (int i = 0; i < tgtVertCount; i++) {
            tgtPts[i] << Mbpts[i].x, Mbpts[i].y, Mbpts[i].z;
        }

        std::vector<int> tgtTris;
        std::vector<Eigen::Vector2d> tgtTriUVs;
        const bool needUV = (corrMode == CM_CORR_UV);
        extractMeshTrisAndUVs(activeMeshObjs[j], tgtTris, nullptr, needUV ? &tgtTriUVs : nullptr);
        const int tgtTriCount = static_cast<int>(tgtTris.size() / 3);

        const bool targetTopoChanged = (tgtVertCount != cachedTargetVertCounts[j]) ||
                                       (tgtTriCount != cachedTargetTriCounts[j]);
        const bool needFullCorrespondence =
            !cachedBindings[j].valid ||
            forceRebindAll ||
            lmChanged ||
            targetTopoChanged ||
            (!liveTracking && meshChanged);

        std::vector<Vector3d> bpts;
        if (needFullCorrespondence) {
            std::string warnMsg;
            if (!computeCorrespondence(cparams, baseRestPts, baseTriList, baseUVs,
                                       tgtPts, tgtTris, tgtTriUVs, lmStr,
                                       cachedBindings[j], bpts, &warnMsg)) {
                if (!warnMsg.empty()) MGlobal::displayWarning(warnMsg.c_str());
                return MS::kFailure;
            }
            if (!warnMsg.empty()) {
                MGlobal::displayWarning(warnMsg.c_str());
            }
            cachedLandmarkStrings[j] = lmStr;
            cachedTargetVertCounts[j] = tgtVertCount;
            cachedTargetTriCounts[j] = tgtTriCount;
        } else {
            if (!cachedBindings[j].evaluate(tgtPts, tgtTris, bpts)) {
                std::string warnMsg;
                if (!computeCorrespondence(cparams, baseRestPts, baseTriList, baseUVs,
                                           tgtPts, tgtTris, tgtTriUVs, lmStr,
                                           cachedBindings[j], bpts, &warnMsg)) {
                    if (!warnMsg.empty()) MGlobal::displayWarning(warnMsg.c_str());
                    return MS::kFailure;
                }
                if (!warnMsg.empty()) MGlobal::displayWarning(warnMsg.c_str());
                cachedLandmarkStrings[j] = lmStr;
                cachedTargetVertCounts[j] = tgtVertCount;
                cachedTargetTriCounts[j] = tgtTriCount;
            }
        }

        if (static_cast<int>(bpts.size()) != numPts) {
            MGlobal::displayWarning("nwayBlender: correspondence produced invalid vertex count.");
            return MS::kFailure;
        }

        cachedMeshHashes[j] = h;
        writeRegisteredPointsAttr(data, aRegisteredPoints, logicalIdx, bpts);
        if (j < static_cast<int>(gs.anchorTargets.size())) {
            gs.anchorTargets[j].resize(gs.anchors.size());
            for (size_t ak = 0; ak < gs.anchors.size(); ak++) {
                const int av = gs.anchors[ak];
                gs.anchorTargets[j][ak] = (av >= 0 && av < numPts) ? bpts[av] : Vector3d::Zero();
            }
        }

        makeTetMatrix(tetMode, bpts, mesh.tetList, faceList, edgeList, vertexList, Q, dummy_weight);
        logR[j].resize(mesh.numTet);
        logS[j].resize(mesh.numTet);
        R[j].resize(mesh.numTet);
        S[j].resize(mesh.numTet);
        GL[j].resize(mesh.numTet);
        L[j].resize(mesh.numTet);
        for (int i = 0; i < mesh.numTet; i++) {
            Matrix4d aff = mesh.tetMatrixInverse[i] * Q[i];
            GL[j][i] = aff.block<3, 3>(0, 0);
            L[j][i] = transPart(aff);
            parametriseGL(GL[j][i], logS[j][i], R[j][i]);
        }
        if (blendMode == BM_LOG3) {
            logGL[j].resize(mesh.numTet);
            for (int i = 0; i < mesh.numTet; i++) {
                if (GL[j][i].determinant() > 1e-12) {
                    logGL[j][i] = GL[j][i].log();
                } else {
                    logGL[j][i] = logS[j][i] + logSO(R[j][i]);
                }
                if (!logGL[j][i].allFinite()) logGL[j][i].setZero();
            }
        } else if (blendMode == BM_SQL) {
            quat[j].resize(mesh.numTet);
            for (int i = 0; i < mesh.numTet; i++) {
                S[j][i] = expSym(logS[j][i]);
                Quaternion<double> q(R[j][i].transpose());
                q.normalize();
                quat[j][i] << q.x(), q.y(), q.z(), q.w();
            }
        } else if (blendMode == BM_SlRL) {
            for (int i = 0; i < mesh.numTet; i++) {
                S[j][i] = expSym(logS[j][i]);
            }
        }

        if (rotationConsistency) {
            std::set<int> remain;
            std::queue<int> later;
            Matrix3d initR;
            double rad = M_PI * initAngle / 180.0;
            initR << 0.0, rad, 0.0,
                     -rad, 0.0, 0.0,
                     0.0, 0.0, 0.0;
            std::vector<Matrix3d> prevSO(mesh.numTet, initR);
            for (int i = 0; i < mesh.numTet; i++) {
                remain.insert(remain.end(), i);
            }
            while (!remain.empty()) {
                int next;
                if (!later.empty()) {
                    next = later.front();
                    later.pop();
                    if (remain.erase(next) == 0) continue;
                } else {
                    next = *remain.begin();
                    remain.erase(remain.begin());
                }
                logR[j][next] = logSOc(R[j][next], prevSO[next]);
                for (size_t k = 0; k < adjacencyList[next].size(); k++) {
                    int f = adjacencyList[next][k];
                    if (remain.count(f) > 0) {
                        prevSO[f] = logR[j][next];
                        later.push(f);
                    }
                }
            }
        } else {
            for (int i = 0; i < mesh.numTet; i++) {
                logR[j][i] = logSO(R[j][i]);
            }
        }
    }

    // Load weights matched by logical index (missing weights default to 0.0)
    MArrayDataHandle hWeight = data.inputArrayValue(aWeight);
    std::vector<double> weight(numMesh, 0.0);
    for (int i = 0; i < numMesh; i++) {
        weight[i] = readDoubleElementOrDefault(hWeight, activeLogical[i], 0.0);
    }

    std::vector<Vector3d> new_pts(numPts);
    std::vector<Matrix4d> A(mesh.numTet);
    std::vector<Matrix3d> AR(mesh.numTet), AS(mesh.numTet);
    std::vector<Vector3d> AL(mesh.numTet);

    blendMatList(L, weight, AL);
    if (blendMode == BM_SRL) {
        blendMatList(logR, weight, AR);
        blendMatList(logS, weight, AS);
#pragma omp parallel for
        for (int i = 0; i < mesh.numTet; i++) {
            AR[i] = expSO(AR[i]);
            AS[i] = expSym(AS[i]);
        }
    } else if (blendMode == BM_LOG3) {
        blendMatList(logGL, weight, AR);
#pragma omp parallel for
        for (int i = 0; i < mesh.numTet; i++) {
            AR[i] = AR[i].exp();
            AS[i] = Matrix3d::Identity();
        }
    } else if (blendMode == BM_SQL) {
        std::vector<Vector4d> Aq(mesh.numTet);
        blendMatLinList(S, weight, AS);
        blendQuatList(quat, weight, Aq);
#pragma omp parallel for
        for (int i = 0; i < mesh.numTet; i++) {
            Quaternion<double> Qrot(Aq[i][3], Aq[i][0], Aq[i][1], Aq[i][2]);
            Qrot.normalize();
            AR[i] = Qrot.toRotationMatrix().transpose();
        }
    } else if (blendMode == BM_SlRL) {
        blendMatList(logR, weight, AR);
        blendMatLinList(S, weight, AS);
#pragma omp parallel for
        for (int i = 0; i < mesh.numTet; i++) {
            AR[i] = expSO(AR[i]);
        }
    } else if (blendMode == BM_AFF) {
        blendMatLinList(GL, weight, AR);
        for (int i = 0; i < mesh.numTet; i++) {
            AS[i] = Matrix3d::Identity();
        }
    } else {
        return MS::kSuccess;
    }

    if ((blendMode == BM_AFF || blendMode == BM_LOG3) && (numIter > 1 || visualiseEnergy)) {
#pragma omp parallel for
        for (int i = 0; i < mesh.numTet; i++) {
            Matrix3d M = AR[i];
            polarHigham(M, AS[i], AR[i]);
        }
    }

    // Update disconnected-shell anchors before solving (anchorMode 0 = base rest, 1 = follow targets)
    if (!gs.anchors.empty()) {
        mesh.constraintVal.resize(static_cast<Eigen::Index>(gs.anchors.size()), 3);
        for (size_t ak = 0; ak < gs.anchors.size(); ak++) {
            const int av = gs.anchors[ak];
            const Vector3d basePos = (av >= 0 && av < static_cast<int>(baseRestPts.size())) ? baseRestPts[av] : Vector3d::Zero();
            Vector3d targetPos = basePos;
            if (anchorMode == 1) {
                for (int j = 0; j < numMesh; j++) {
                    if (j < static_cast<int>(gs.anchorTargets.size()) && ak < gs.anchorTargets[j].size()) {
                        targetPos += weight[j] * (gs.anchorTargets[j][ak] - basePos);
                    }
                }
            }
            mesh.constraintVal.row(static_cast<Eigen::Index>(ak)) = targetPos.transpose();
        }
    }

    std::vector<double> tetEnergy(mesh.numTet, 0.0);
    for (int k = 0; k < numIter; k++) {
        for (int i = 0; i < mesh.numTet; i++) {
            A[i] = pad(AS[i] * AR[i], AL[i]);
        }
        mesh.ARAPSolve(A);
        for (int i = 0; i < numPts; i++) {
            new_pts[i] << mesh.Sol(i, 0), mesh.Sol(i, 1), mesh.Sol(i, 2);
        }
        if (k + 1 < numIter || visualiseEnergy) {
            makeTetMatrix(tetMode, new_pts, mesh.tetList, faceList, edgeList, vertexList, Q, dummy_weight);
#pragma omp parallel for
            for (int i = 0; i < mesh.numTet; i++) {
                Matrix3d S_cur;
                polarHigham((mesh.tetMatrixInverse[i] * Q[i]).block<3, 3>(0, 0), S_cur, AR[i]);
                tetEnergy[i] = (S_cur - AS[i]).squaredNorm();
            }
        }
    }

    for (int i = 0; i < numPts; i++) {
        MPoint dp(mesh.Sol(i, 0), mesh.Sol(i, 1), mesh.Sol(i, 2));
        double wv = vWeights[i];
        Mpts[i] = origLocalPts[i] + (dp - origLocalPts[i]) * wv;
    }
    itGeo.setAllPositions(Mpts);

    if (visualiseEnergy) {
        std::vector<double> ptsEnergy;
        makePtsWeightList(tetMode, numPts, mesh.tetList, faceList, edgeList, vertexList, tetEnergy, ptsEnergy);
        outputAttr(data, aEnergy, ptsEnergy);
        for (int i = 0; i < numPts; i++) {
            ptsEnergy[i] *= visualisationMultiplier;
        }
        visualise(data, outputGeom, ptsEnergy, mIndex);
    }

    return MS::kSuccess;
}

MStatus nwayDeformerNode::initialize() {
    MFnTypedAttribute tAttr;
    MFnNumericAttribute nAttr;
    MFnEnumAttribute eAttr;

    aARAP = nAttr.create("arap", "arap", MFnNumericData::kBoolean, true);
    nAttr.setStorable(false);
    nAttr.setKeyable(false);
    nAttr.setHidden(true);
    addAttribute(aARAP);

    aBlendMesh = tAttr.create("blendMesh", "mesh", MFnData::kMesh);
    tAttr.setArray(true);
    tAttr.setUsesArrayDataBuilder(true);
    tAttr.setDisconnectBehavior(MFnAttribute::kDelete);
    addAttribute(aBlendMesh);
    attributeAffects(aBlendMesh, outputGeom);

    aWeight = nAttr.create("blendWeight", "bw", MFnNumericData::kDouble, 0.0);
    nAttr.setArray(true);
    nAttr.setKeyable(true);
    nAttr.setStorable(true);
    nAttr.setUsesArrayDataBuilder(true);
    addAttribute(aWeight);
    attributeAffects(aWeight, outputGeom);

    aRotationConsistency = nAttr.create("rotationConsistency", "rc", MFnNumericData::kBoolean, true);
    nAttr.setStorable(true);
    addAttribute(aRotationConsistency);
    attributeAffects(aRotationConsistency, outputGeom);

    aInitRotation = nAttr.create("initRotation", "ir", MFnNumericData::kDouble, 0.0);
    nAttr.setStorable(true);
    addAttribute(aInitRotation);
    attributeAffects(aInitRotation, outputGeom);

    aVisualiseEnergy = nAttr.create("visualiseEnergy", "ve", MFnNumericData::kBoolean, false);
    nAttr.setStorable(true);
    addAttribute(aVisualiseEnergy);
    attributeAffects(aVisualiseEnergy, outputGeom);

    aAreaWeighted = nAttr.create("areaWeighted", "aw", MFnNumericData::kBoolean, true);
    nAttr.setStorable(true);
    addAttribute(aAreaWeighted);
    attributeAffects(aAreaWeighted, outputGeom);
    attributeAffects(aAreaWeighted, aARAP);

    aVisualisationMultiplier = nAttr.create("visualisationMultiplier", "vmp", MFnNumericData::kDouble, 1.0);
    nAttr.setStorable(true);
    addAttribute(aVisualisationMultiplier);
    attributeAffects(aVisualisationMultiplier, outputGeom);

    aBlendMode = eAttr.create("blendMode", "bm", BM_SRL);
    eAttr.addField("expSO+expSym", BM_SRL);
    eAttr.addField("logmatrix3", BM_LOG3);
    eAttr.addField("quat+linear", BM_SQL);
    eAttr.addField("expSO+linear", BM_SlRL);
    eAttr.addField("linear", BM_AFF);
    eAttr.addField("off", BM_OFF);
    eAttr.setStorable(true);
    addAttribute(aBlendMode);
    attributeAffects(aBlendMode, outputGeom);

    aTetMode = eAttr.create("tetMode", "tm", TM_FACE);
    eAttr.addField("face", TM_FACE);
    eAttr.addField("edge", TM_EDGE);
    eAttr.addField("vertex", TM_VERTEX);
    eAttr.addField("vface", TM_VFACE);
    eAttr.setStorable(true);
    addAttribute(aTetMode);
    attributeAffects(aTetMode, outputGeom);
    attributeAffects(aTetMode, aARAP);

    aIteration = nAttr.create("iteration", "it", MFnNumericData::kShort, 3);
    nAttr.setMin(1);
    nAttr.setStorable(true);
    addAttribute(aIteration);
    attributeAffects(aIteration, outputGeom);

    aEnergy = nAttr.create("energy", "energy", MFnNumericData::kDouble, 0.0);
    nAttr.setArray(true);
    nAttr.setKeyable(true);
    nAttr.setStorable(true);
    nAttr.setUsesArrayDataBuilder(true);
    addAttribute(aEnergy);

    // ---- Additive correspondence attributes (Maya 2014 - 2027) ----
    aRegisteredPoints = tAttr.create("registeredPoints", "rgp", MFnData::kDoubleArray);
    tAttr.setArray(true);
    tAttr.setUsesArrayDataBuilder(true);
    tAttr.setStorable(false);
    tAttr.setHidden(true);
    tAttr.setKeyable(false);
    addAttribute(aRegisteredPoints);

    aCorrespondenceMode = eAttr.create("correspondenceMode", "cmode", CM_CORR_AUTO);
    eAttr.addField("auto", CM_CORR_AUTO);
    eAttr.addField("nonRigidICP", CM_CORR_NRICP);
    eAttr.addField("closestPoint", CM_CORR_CLOSEST);
    eAttr.addField("uvSpace", CM_CORR_UV);
    eAttr.addField("exactIndex", CM_CORR_EXACT);
    eAttr.addField("autoTopology", CM_CORR_AUTO_TOPOLOGY);
    eAttr.setStorable(true);
    addAttribute(aCorrespondenceMode);
    attributeAffects(aCorrespondenceMode, outputGeom);
    attributeAffects(aCorrespondenceMode, aRegisteredPoints);

    aPreAlignMode = eAttr.create("preAlignMode", "pam", PA_CENTROID);
    eAttr.addField("none", PA_NONE);
    eAttr.addField("centroid", PA_CENTROID);
    eAttr.addField("centroid+scale", PA_CENTROID_SCALE);
    eAttr.addField("rigidICP", PA_RIGID_ICP);
    eAttr.addField("similarityICP", PA_SIMILARITY_ICP);
    eAttr.setStorable(true);
    addAttribute(aPreAlignMode);
    attributeAffects(aPreAlignMode, outputGeom);
    attributeAffects(aPreAlignMode, aRegisteredPoints);

    aKeepTargetPose = nAttr.create("keepTargetPose", "ktp", MFnNumericData::kBoolean, false);
    nAttr.setStorable(true);
    addAttribute(aKeepTargetPose);
    attributeAffects(aKeepTargetPose, outputGeom);
    attributeAffects(aKeepTargetPose, aRegisteredPoints);

    aCorrespondenceIterations = nAttr.create("correspondenceIterations", "cit", MFnNumericData::kShort, 20);
    nAttr.setMin(1);
    nAttr.setMax(200);
    nAttr.setStorable(true);
    addAttribute(aCorrespondenceIterations);
    attributeAffects(aCorrespondenceIterations, outputGeom);
    attributeAffects(aCorrespondenceIterations, aRegisteredPoints);

    aCorrespondenceStiffness = nAttr.create("correspondenceStiffness", "cst", MFnNumericData::kDouble, 1.0);
    nAttr.setMin(0.001);
    nAttr.setMax(1000.0);
    nAttr.setStorable(true);
    addAttribute(aCorrespondenceStiffness);
    attributeAffects(aCorrespondenceStiffness, outputGeom);
    attributeAffects(aCorrespondenceStiffness, aRegisteredPoints);

    aNormalThreshold = nAttr.create("normalThreshold", "nth", MFnNumericData::kDouble, -0.1);
    nAttr.setMin(-1.0);
    nAttr.setMax(0.95);
    nAttr.setStorable(true);
    addAttribute(aNormalThreshold);
    attributeAffects(aNormalThreshold, outputGeom);
    attributeAffects(aNormalThreshold, aRegisteredPoints);

    aLandmarkWeight = nAttr.create("landmarkWeight", "lmw", MFnNumericData::kDouble, 100.0);
    nAttr.setMin(0.0);
    nAttr.setMax(10000.0);
    nAttr.setStorable(true);
    addAttribute(aLandmarkWeight);
    attributeAffects(aLandmarkWeight, outputGeom);
    attributeAffects(aLandmarkWeight, aRegisteredPoints);

    aLandmarkData = tAttr.create("landmarkData", "lmd", MFnData::kString);
    tAttr.setArray(true);
    tAttr.setUsesArrayDataBuilder(true);
    tAttr.setStorable(true);
    addAttribute(aLandmarkData);
    attributeAffects(aLandmarkData, outputGeom);
    attributeAffects(aLandmarkData, aRegisteredPoints);

    aLiveSurfaceTracking = nAttr.create("liveSurfaceTracking", "lst", MFnNumericData::kBoolean, true);
    nAttr.setStorable(true);
    addAttribute(aLiveSurfaceTracking);
    attributeAffects(aLiveSurfaceTracking, outputGeom);
    attributeAffects(aLiveSurfaceTracking, aRegisteredPoints);

    aRebindCorrespondence = nAttr.create("rebindCorrespondence", "rbc", MFnNumericData::kInt, 0);
    nAttr.setStorable(false);
    nAttr.setKeyable(false);
    addAttribute(aRebindCorrespondence);
    attributeAffects(aRebindCorrespondence, outputGeom);
    attributeAffects(aRebindCorrespondence, aRegisteredPoints);

    attributeAffects(aBlendMesh, aRegisteredPoints);

    aAnchorMode = eAttr.create("anchorMode", "ancm", 1);
    eAttr.addField("rest", 0);
    eAttr.addField("followTargets", 1);
    eAttr.setStorable(true);
    addAttribute(aAnchorMode);
    attributeAffects(aAnchorMode, outputGeom);

    return MS::kSuccess;
}

void nwayDeformerNode::postConstructor() {
    setDeformationDetails(kDeformsColors);
}

MStatus initializePlugin(MObject obj) {
    MStatus status;
    MFnPlugin plugin(obj, "Shizuo KAJI", "0.3", "Any");
    status = plugin.registerNode(nwayDeformerNode::nodeName, nwayDeformerNode::id,
                                 nwayDeformerNode::creator, nwayDeformerNode::initialize,
                                 MPxNode::kDeformerNode);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    MGlobal::executeCommand("makePaintable -attrType multiFloat -sm deformer nwayBlender weights;");
    return status;
}

MStatus uninitializePlugin(MObject obj) {
    MStatus status;
    MFnPlugin plugin(obj);
    status = plugin.deregisterNode(nwayDeformerNode::id);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    return status;
}
