/**
 * @file weightController.h
 * @brief Generalized barycentric coordinate weight controller plugin for Maya
 * @section LICENSE The MIT License
 * @version 0.30
 * @date 2026
 * @author Shizuo KAJI
 */

#pragma once

#include <maya/MFnPlugin.h>

#include <cmath>
#include <numeric>
#include <vector>
#include <Eigen/Dense>

class weightControllerNode : public MPxNode {
public:
    weightControllerNode() {}
    static void* creator();
    static MStatus initialize();
    virtual MStatus compute(const MPlug& plug, MDataBlock& dataBlock);

    static MTypeId id;
    static MString nodeName;
    static MObject aOutputs;
    static MObject aVertices;
    static MObject aLocator;
};
