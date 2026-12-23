/**
 * @file nwayBlender.h
 * @brief N-Way shape blend deformer plugin for Maya
 * @section LICENSE The MIT License
 * @version 0.30
 * @date 2026
 * @author Shizuo KAJI
 */

#pragma once

#include <maya/MFnPlugin.h>

#include <cstdint>
#include <map>
#include <memory>
#include <numeric>
#include <string>
#include <vector>
#include <unsupported/Eigen/MatrixFunctions>

#include "affinelib.h"
#include "tetrise.h"
#include "MeshMaya.h"
#include "laplacian.h"
#include "deformerConst.h"
#include "blendAff.h"
#include "correspondence.h"

using namespace Eigen;

class nwayDeformerNode : public MPxDeformerNode {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    nwayDeformerNode() : arapGen(1) {}
    virtual MStatus compute(const MPlug& plug, MDataBlock& data);
    virtual MStatus deform(MDataBlock& data, MItGeometry& itGeo, const MMatrix& localToWorldMatrix, unsigned int mIndex);
    static void* creator();
    void postConstructor();
    static MStatus initialize();

    static MTypeId id;
    static MString nodeName;
    static MObject aTetMode;
    static MObject aBlendMode;
    static MObject aBlendMesh;
    static MObject aWeight;
    static MObject aIteration;
    static MObject aRotationConsistency;
    static MObject aVisualiseEnergy;
    static MObject aVisualisationMultiplier;
    static MObject aEnergy;
    static MObject aInitRotation;
    static MObject aAreaWeighted;
    static MObject aARAP;

    // Correspondence attributes (additive; 100% backward compatible)
    static MObject aCorrespondenceMode;
    static MObject aPreAlignMode;
    static MObject aKeepTargetPose;
    static MObject aCorrespondenceIterations;
    static MObject aCorrespondenceStiffness;
    static MObject aNormalThreshold;
    static MObject aLandmarkWeight;
    static MObject aLandmarkData;
    static MObject aLiveSurfaceTracking;
    static MObject aRebindCorrespondence;
    static MObject aRegisteredPoints;
    static MObject aAnchorMode;

private:
    uint64_t arapGen;

    struct GeomState {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        uint64_t appliedArapGen = 0;
        Laplacian mesh;
        std::vector<std::vector<Matrix3d>> GL, logGL, R, logR, S, logS;
        std::vector<std::vector<Vector4d>> quat;
        std::vector<std::vector<Vector3d>> L;
        std::vector<unsigned int> cachedLogicalIndices;
        std::vector<uint64_t> cachedMeshHashes;
        std::vector<std::string> cachedLandmarkStrings;
        std::vector<int> cachedTargetVertCounts;
        std::vector<int> cachedTargetTriCounts;
        std::vector<NWayCorrespondence::BarycentricBinding> cachedBindings;
        std::vector<Vector3d> baseRestPts;
        std::vector<int> anchors;
        std::vector<std::vector<Vector3d>> anchorTargets;
        std::vector<int> baseTriList;
        std::vector<std::vector<Eigen::Vector2d>> baseUVs;
        std::vector<std::vector<int>> adjacencyList;
        std::vector<edge> edgeList;
        std::vector<vertex> vertexList;
        std::vector<int> faceList;
        std::vector<Vector3d> pts;
        short blendMode = -1;
        short isError = 0;
        bool rotationConsistency = false;
        double prevInitRotation = 0.0;
        int prevNumPts = -1;
        short prevCorrMode = CM_CORR_AUTO;
        short prevPreAlignMode = PA_CENTROID;
        bool prevKeepTargetPose = false;
        short prevCorrIter = 20;
        double prevCorrStiff = 1.0;
        double prevNormalThresh = -0.1;
        double prevLandmarkWeight = 100.0;
        bool prevLiveTracking = true;
        int lastRebindVal = 0;
        std::vector<Matrix4d> Q;
        std::vector<double> dummy_weight;
    };
    std::map<unsigned int, std::unique_ptr<GeomState>> geomStates;
};
