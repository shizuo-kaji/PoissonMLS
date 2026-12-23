/**
 * @file PoissonMLS.h
 * @brief Poisson Moving Least Squares Deformer plugin for Maya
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
#include <vector>
#include <unsupported/Eigen/MatrixFunctions>
#include <Eigen/Geometry>

#include "affinelib.h"
#include "deformerConst.h"
#include "tetrise.h"
#include "MeshMaya.h"
#include "laplacian.h"
#include "blendAff.h"
#include "distance.h"

using namespace Eigen;

class MLSDeformerNode : public MPxDeformerNode {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    MLSDeformerNode() : arapGen(1), mlsGen(1) {}
    virtual MStatus deform(MDataBlock& data, MItGeometry& itGeo, const MMatrix& localToWorldMatrix, unsigned int mIndex);
    static void* creator();
    static MStatus initialize();

    static MTypeId id;
    static MString nodeName;
    static MObject aMLSMode;
    static MObject aNormExponent;
    static MObject aWeightMode;
    static MObject aEffectRadius;
    static MObject aNormaliseWeight;
    static MObject aAreaWeighted;
    static MObject aNeighbourWeighting;
    static MObject aPositiveWeight;
    static MObject aWeightSmoothness;
    static MObject aAlgorithmVersion;
    static MObject aCtlPoints;
    static MObject aInitCtlPoints;
    static MObject aRecompMLS;
    static MObject aRecompARAP;
    static MObject aPoisson;
    static MObject aCtlWeight;
    static MObject aTetMode;
    static MObject aIteration;
    static MObject aConstraintMode;
    static MObject aConstraintWeight;
    static MObject aConstraintRadius;

private:
    uint64_t arapGen;
    uint64_t mlsGen;

    struct GeomState {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        uint64_t appliedArapGen = 0;
        uint64_t appliedMlsGen = 0;
        Distance D;
        Laplacian mesh;
        std::vector<std::vector<double>> w;
        std::vector<double> mlsCoverage;
        std::vector<unsigned int> prevCtlIndices;
        MMatrix prevLocalToWorld;
        int numPrb = 0;
        int isError = 0;
        int prevNumPts = -1;
        bool prevPoisson = false;
        bool hasPrevTransform = false;
        std::vector<edge> edgeList;
        std::vector<vertex> vertexList;
        std::vector<int> faceList;
        std::vector<Vector3d> pts;
        std::vector<T> constraint;
        std::vector<Vector3d> icenter;
        std::vector<Vector3d> tetCenter;
        std::vector<MatrixXd> p;
        std::vector<Matrix3d> PPI;
        std::vector<Matrix3d> Pnull;
        std::vector<double> trPP;
        std::vector<Matrix4d> Q;
    };
    std::map<unsigned int, std::unique_ptr<GeomState>> geomStates;
};
