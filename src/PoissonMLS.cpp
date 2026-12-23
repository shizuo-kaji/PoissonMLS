/**
 * @file PoissonMLS.cpp
 * @brief Poisson Moving Least Squares Deformer plugin for Maya
 * @section LICENSE The MIT License
 * @section requirements: Eigen 3, Maya SDK, AffineLib
 * @version 0.30
 * @date 2026
 * @author Shizuo KAJI
 */

#include "mayaHeaders.h"
#include "PoissonMLS.h"

#include <algorithm>
#include <cmath>

using namespace Eigen;
using namespace AffineLib;
using namespace Tetrise;

MTypeId MLSDeformerNode::id(0x00000333);
MString MLSDeformerNode::nodeName("PoissonMLS");
MObject MLSDeformerNode::aMLSMode;
MObject MLSDeformerNode::aNormExponent;
MObject MLSDeformerNode::aWeightMode;
MObject MLSDeformerNode::aEffectRadius;
MObject MLSDeformerNode::aNormaliseWeight;
MObject MLSDeformerNode::aAreaWeighted;
MObject MLSDeformerNode::aNeighbourWeighting;
MObject MLSDeformerNode::aPositiveWeight;
MObject MLSDeformerNode::aWeightSmoothness;
MObject MLSDeformerNode::aAlgorithmVersion;
MObject MLSDeformerNode::aCtlPoints;
MObject MLSDeformerNode::aInitCtlPoints;
MObject MLSDeformerNode::aRecompMLS;
MObject MLSDeformerNode::aRecompARAP;
MObject MLSDeformerNode::aPoisson;
MObject MLSDeformerNode::aCtlWeight;
MObject MLSDeformerNode::aTetMode;
MObject MLSDeformerNode::aIteration;
MObject MLSDeformerNode::aConstraintMode;
MObject MLSDeformerNode::aConstraintWeight;
MObject MLSDeformerNode::aConstraintRadius;

void* MLSDeformerNode::creator() { return new MLSDeformerNode; }

MStatus MLSDeformerNode::deform(MDataBlock& data, MItGeometry& itGeo, const MMatrix& localToWorldMatrix, unsigned int mIndex) {
    MStatus status;
    syncMayaOpenMPThreads();

    float env = data.inputValue(envelope).asFloat();
    if (env <= 0.0f) {
        return MS::kSuccess;
    }

    short MLSMode = data.inputValue(aMLSMode).asShort();
    if (MLSMode == MLS_OFF) {
        return MS::kSuccess;
    }

    short weightMode = data.inputValue(aWeightMode).asShort();
    bool areaWeighted = data.inputValue(aAreaWeighted).asBool();
    double effectRadius = std::max(data.inputValue(aEffectRadius).asDouble(), 1e-8);
    double normExponent = data.inputValue(aNormExponent).asDouble();
    double weightSmoothness = std::max(0.0, data.inputValue(aWeightSmoothness).asDouble());
    short algorithmVersion = data.inputValue(aAlgorithmVersion).asShort();
    const bool modern = (algorithmVersion >= 1);
    bool poisson = data.inputValue(aPoisson).asBool();
    short tetMode = data.inputValue(aTetMode).asShort();
    short constraintMode = data.inputValue(aConstraintMode).asShort();
    short numIter = std::max<short>(1, data.inputValue(aIteration).asShort());

    MArrayDataHandle hCtlPoints = data.inputArrayValue(aCtlPoints);
    MArrayDataHandle hInitCtlPoints = data.inputArrayValue(aInitCtlPoints);

    if (!data.isClean(aRecompARAP)) {
        ++arapGen;
        data.setClean(aRecompARAP);
    }
    if (!data.isClean(aRecompMLS)) {
        ++mlsGen;
        data.setClean(aRecompMLS);
    }

    auto& gsPtr = geomStates[mIndex];
    if (!gsPtr) {
        gsPtr.reset(new GeomState());
    }
    GeomState& gs = *gsPtr;
    Distance& D = gs.D;
    Laplacian& mesh = gs.mesh;
    auto& w = gs.w;
    auto& mlsCoverage = gs.mlsCoverage;
    auto& prevCtlIndices = gs.prevCtlIndices;
    MMatrix& prevLocalToWorld = gs.prevLocalToWorld;
    int& numPrb = gs.numPrb;
    int& isError = gs.isError;
    int& prevNumPts = gs.prevNumPts;
    bool& prevPoisson = gs.prevPoisson;
    bool& hasPrevTransform = gs.hasPrevTransform;
    auto& edgeList = gs.edgeList;
    auto& vertexList = gs.vertexList;
    auto& faceList = gs.faceList;
    auto& pts = gs.pts;
    auto& constraint = gs.constraint;
    auto& icenter = gs.icenter;
    auto& tetCenter = gs.tetCenter;
    auto& p = gs.p;
    auto& PPI = gs.PPI;
    auto& Pnull = gs.Pnull;
    auto& trPP = gs.trPP;
    auto& Q = gs.Q;

    std::vector<unsigned int> activeIndices;
    getLogicalIndices(hCtlPoints, activeIndices);
    int curNumPrb = static_cast<int>(activeIndices.size());
    if (curNumPrb == 0) {
        numPrb = 0;
        prevCtlIndices.clear();
        return MS::kSuccess;
    }

    std::vector<Vector3d> initCtlPoints(curNumPrb), ctlPoints(curNumPrb);
    for (int i = 0; i < curNumPrb; i++) {
        unsigned int idx = activeIndices[i];
        ctlPoints[i] = readVectorElementOrDefault(hCtlPoints, idx, Vector3d::Zero());
        initCtlPoints[i] = readVectorElementOrDefault(hInitCtlPoints, idx, ctlPoints[i]);
    }

    MPointArray Mpts;
    itGeo.allPositions(Mpts);
    MPointArray origLocalPts = Mpts;
    int numPts = static_cast<int>(Mpts.length());
    if (numPts == 0) {
        return MS::kSuccess;
    }
    const MMatrix worldToLocal = localToWorldMatrix.inverse();
    pts.resize(numPts);
    for (int j = 0; j < numPts; j++) {
        MPoint wp = Mpts[j] * localToWorldMatrix;
        pts[j] << wp.x, wp.y, wp.z;
    }

    std::vector<double> vWeights(numPts, static_cast<double>(env));
    for (int i = 0; !itGeo.isDone(); itGeo.next()) {
        vWeights[i++] = static_cast<double>(env) * static_cast<double>(weightValue(data, mIndex, itGeo.index()));
    }

    bool transformChanged = !hasPrevTransform || !(prevLocalToWorld == localToWorldMatrix);
    bool probesChanged = (activeIndices != prevCtlIndices) || (numPrb != curNumPrb) || (numPts != prevNumPts) || (poisson != prevPoisson);
    numPrb = curNumPrb;
    prevNumPts = numPts;
    prevPoisson = poisson;
    prevCtlIndices = activeIndices;
    prevLocalToWorld = localToWorldMatrix;
    hasPrevTransform = true;

    bool recompARAP = (gs.appliedArapGen != arapGen) || probesChanged || transformChanged;
    bool recompMLS = (gs.appliedMlsGen != mlsGen) || probesChanged || transformChanged;

    int num = numPts;
    if (poisson) {
        if (recompARAP || mesh.numTet == 0) {
            isError = 0;
            int dim = getMeshData(data, input, inputGeom, mIndex, tetMode, pts, mesh.tetList, faceList, edgeList, vertexList, mesh.tetMatrix, mesh.tetWeight);
            if (dim <= 0) {
                isError = ERROR_ARAP_PRECOMPUTE;
                return MS::kFailure;
            }
            mesh.dim = removeDegenerate(tetMode, numPts, mesh.tetList, faceList, edgeList, vertexList, mesh.tetMatrix);
            makeTetMatrix(tetMode, pts, mesh.tetList, faceList, edgeList, vertexList, mesh.tetMatrix, mesh.tetWeight);
            makeTetCenterList(tetMode, pts, mesh.tetList, tetCenter);
            mesh.numTet = static_cast<int>(mesh.tetList.size() / 4);
            mesh.computeTetMatrixInverse();
            if (mesh.numTet == 0) {
                isError = ERROR_ARAP_PRECOMPUTE;
                return MS::kFailure;
            }
            if (!areaWeighted) {
                mesh.tetWeight.assign(mesh.numTet, 1.0);
            }
        }
        num = mesh.numTet;
    }

    if (recompMLS || recompARAP) {
        isError = 0;
        MArrayDataHandle hCtlWeight = data.inputArrayValue(aCtlWeight);
        std::vector<double> ctlWeight(numPrb, 1.0);
        for (int i = 0; i < numPrb; i++) {
            ctlWeight[i] = std::max(0.0, readDoubleElementOrDefault(hCtlWeight, activeIndices[i], 1.0));
        }

        D.setNum(numPrb, numPts, poisson ? mesh.numTet : 0);
        D.computeDistPts(pts, initCtlPoints);
        D.findClosestPts();
        if (poisson) {
            D.computeDistTet(tetCenter, initCtlPoints);
            D.findClosestTet();
        }

        const std::vector<std::vector<double>>& dist = poisson ? D.distTet : D.distPts;

        std::vector<double> sigmaPts, sigmaTet;
        Distance::computeSofteningRadii(pts, initCtlPoints, weightSmoothness, sigmaPts);
        if (poisson) {
            Distance::computeSofteningRadii(tetCenter, initCtlPoints, weightSmoothness, sigmaTet);
        }
        const std::vector<double>& sigmaDist = poisson ? sigmaTet : sigmaPts;

        if (poisson && recompARAP) {
            double constraintWeight = data.inputValue(aConstraintWeight).asDouble();
            constraint.clear();
            if (constraintMode == CONSTRAINT_NEIGHBOUR) {
                double constraintRadius = std::max(data.inputValue(aConstraintRadius).asDouble(), 1e-8);
                for (int i = 0; i < numPrb; i++) {
                    const int cp = D.closestPts[i];
                    if (cp < 0) continue;
                    double targetSum = constraintWeight * ctlWeight[i];
                    if (!modern) {
                        bool any = false;
                        for (int j = 0; j < numPts; j++) {
                            if (D.distPts[i][j] <= constraintRadius) {
                                double wv = targetSum * std::pow(1.0 - D.distPts[i][j] / constraintRadius, normExponent);
                                constraint.push_back(T(i, j, wv));
                                any = true;
                            }
                        }
                        if (!any) {
                            constraint.push_back(T(i, cp, targetSum));
                        }
                        continue;
                    }
                    double d_min = D.distPts[i][cp];
                    double r_sq = constraintRadius * constraintRadius;
                    std::vector<std::pair<int, double>> patch;
                    double patchSum = 0.0;
                    for (int j = 0; j < numPts; j++) {
                        double d = D.distPts[i][j];
                        double d2_ex = std::max(0.0, d * d - d_min * d_min);
                        if (d2_ex <= r_sq) {
                            double q = 1.0 - d2_ex / r_sq;
                            double phi = q * q;
                            if (phi > 1e-12) {
                                patch.push_back(std::make_pair(j, phi));
                                patchSum += phi;
                            }
                        }
                    }
                    if (patch.empty() || patchSum <= 1e-12) {
                        constraint.push_back(T(i, cp, targetSum));
                    } else {
                        for (size_t k = 0; k < patch.size(); ++k) {
                            constraint.push_back(T(i, patch[k].first, targetSum * (patch[k].second / patchSum)));
                        }
                    }
                }
            } else {
                for (int i = 0; i < numPrb; i++) {
                    if (D.closestPts[i] >= 0) {
                        constraint.push_back(T(i, D.closestPts[i], constraintWeight * ctlWeight[i]));
                    }
                }
            }
            int numConstraint = static_cast<int>(constraint.size());
            mesh.constraintWeight.resize(numConstraint);
            mesh.constraintVal.resize(numConstraint, numPrb);
            for (int cur = 0; cur < numConstraint; cur++) {
                mesh.constraintWeight[cur] = std::make_pair(constraint[cur].col(), constraint[cur].value());
            }
            isError = mesh.ARAPprecompute();
            if (isError > 0) return MS::kFailure;
            gs.appliedArapGen = arapGen;
        }

        w.resize(num);
        mlsCoverage.assign(num, 1.0);
        for (int j = 0; j < num; j++) {
            w[j].assign(numPrb, 0.0);
        }

        if (weightMode == WM_INV_DISTANCE) {
            for (int j = 0; j < num; j++) {
                for (int i = 0; i < numPrb; i++) {
                    double d = std::sqrt(dist[i][j] * dist[i][j] + sigmaDist[i] * sigmaDist[i]);
                    d = std::max(d, 1e-8);
                    w[j][i] = ctlWeight[i] / std::pow(d, normExponent);
                }
            }
        } else if (weightMode == WM_CUTOFF_DISTANCE) {
            const double p_exp = std::max(normExponent, 0.1);
            const std::vector<double> ones(numPrb, 1.0);
            std::vector<double> phiRow(numPrb, 0.0);
            for (int j = 0; j < num; j++) {
                for (int i = 0; i < numPrb; i++) {
                    if (dist[i][j] >= effectRadius) {
                        phiRow[i] = 0.0;
                        w[j][i] = 1e-12;
                    } else {
                        double u = dist[i][j] / effectRadius;
                        double phi = modern ? std::pow(1.0 - u * u, p_exp) : std::pow(1.0 - u, p_exp);
                        phiRow[i] = phi;
                        w[j][i] = 1e-12 + ctlWeight[i] * phi;
                    }
                }
                if (modern) {
                    std::vector<double> tmpW;
                    mlsCoverage[j] = Distance::normaliseCoverage(NM_LINEAR, phiRow, ctlWeight, ones, tmpW);
                }
            }
        } else if (weightMode == WM_GAUSSIAN) {
            const double g_exp = 2.0 * std::max(normExponent * 0.5, 0.1);
            for (int j = 0; j < num; j++) {
                for (int i = 0; i < numPrb; i++) {
                    double u = dist[i][j] / effectRadius;
                    w[j][i] = 1e-12 + ctlWeight[i] * std::exp(-g_exp * u * u);
                }
            }
        } else if (weightMode & WM_HARMONIC) {
            Laplacian harmonicWeighting;
            int hdim = makeFaceTet(data, input, inputGeom, mIndex, pts, harmonicWeighting.tetList, harmonicWeighting.tetMatrix, harmonicWeighting.tetWeight);
            if (hdim <= 0) return MS::kFailure;
            harmonicWeighting.numTet = static_cast<int>(harmonicWeighting.tetList.size() / 4);
            std::vector<T> weightConstraint;
            bool useNbrBand = data.inputValue(aNeighbourWeighting).asBool();
            for (int i = 0; i < numPrb; i++) {
                const int cp = D.closestPts[i];
                if (cp < 0) continue;
                double d_min = D.distPts[i][cp];
                if (!modern) {
                    if (useNbrBand && effectRadius > 1e-12) {
                        for (int j = 0; j < numPts; j++) {
                            if (D.distPts[i][j] <= effectRadius) {
                                weightConstraint.push_back(T(i, j, ctlWeight[i]));
                            }
                        }
                    } else {
                        weightConstraint.push_back(T(i, cp, ctlWeight[i]));
                    }
                    continue;
                }
                double r_band = useNbrBand ? std::max(effectRadius, 1e-8) : std::max(sigmaPts[i], 1e-8);
                double r_sq = r_band * r_band;
                std::vector<std::pair<int, double>> patch;
                double patchSum = 0.0;
                for (int j = 0; j < numPts; j++) {
                    double d = D.distPts[i][j];
                    double d2_ex = std::max(0.0, d * d - d_min * d_min);
                    if (d2_ex <= r_sq) {
                        double q = 1.0 - d2_ex / r_sq;
                        double w_pin = q * q;
                        if (w_pin > 1e-12) {
                            patch.push_back(std::make_pair(j, w_pin));
                            patchSum += w_pin;
                        }
                    }
                }
                if (patch.empty() || patchSum <= 1e-12) {
                    weightConstraint.push_back(T(i, cp, ctlWeight[i]));
                } else {
                    for (size_t k = 0; k < patch.size(); ++k) {
                        weightConstraint.push_back(T(i, patch[k].first, ctlWeight[i] * (patch[k].second / patchSum)));
                    }
                }
            }
            int numWC = static_cast<int>(weightConstraint.size());
            harmonicWeighting.constraintWeight.resize(numWC);
            harmonicWeighting.constraintVal.resize(numWC, numPrb);
            harmonicWeighting.constraintVal.setZero();
            for (int i = 0; i < numWC; i++) {
                harmonicWeighting.constraintVal(i, weightConstraint[i].row()) = 1.0;
                harmonicWeighting.constraintWeight[i] = std::make_pair(weightConstraint[i].col(), weightConstraint[i].value());
            }
            if (!areaWeighted) {
                harmonicWeighting.tetWeight.assign(harmonicWeighting.numTet, 1.0);
            }
            harmonicWeighting.dim = numPts;
            int wErr = harmonicWeighting.cotanPrecompute(areaWeighted);
            if (wErr > 0) return MS::kFailure;
            harmonicWeighting.harmonicSolve();
            if (poisson) {
                std::vector<std::vector<double>> w_tet(numPrb);
                for (int i = 0; i < numPrb; i++) {
                    makeTetWeightList(tetMode, mesh.tetList, faceList, edgeList, vertexList, harmonicWeighting.Sol.col(i), w_tet[i]);
                    for (int j = 0; j < mesh.numTet; j++) {
                        w[j][i] = w_tet[i][j];
                    }
                }
            } else {
                for (int i = 0; i < numPrb; i++) {
                    for (int j = 0; j < numPts; j++) {
                        w[j][i] = harmonicWeighting.Sol(j, i);
                    }
                }
            }
        }

        if (data.inputValue(aPositiveWeight).asBool()) {
            for (int j = 0; j < num; j++) {
                for (int i = 0; i < numPrb; i++) {
                    w[j][i] = std::max(w[j][i], 0.0);
                }
            }
        }
        short normaliseWeightMode = data.inputValue(aNormaliseWeight).asShort();
        for (int j = 0; j < num; j++) {
            D.normaliseWeight(normaliseWeightMode, w[j]);
        }

        // MLS precomputation with nullspace-preserving pseudo-inverse (handles 1-3, collinear, or coplanar control points!)
        icenter.resize(num);
        p.resize(num);
        trPP.resize(num);
        PPI.resize(num);
        Pnull.resize(num);
#pragma omp parallel for
        for (int j = 0; j < num; j++) {
            icenter[j] = Vector3d::Zero();
            for (int i = 0; i < numPrb; i++) {
                icenter[j] += w[j][i] * initCtlPoints[i];
            }
            p[j].resize(3, numPrb);
            for (int i = 0; i < numPrb; i++) {
                p[j].col(i) = w[j][i] * (initCtlPoints[i] - icenter[j]);
            }
            Matrix3d PP = p[j] * p[j].transpose();
            PP = 0.5 * (PP + PP.transpose());
            trPP[j] = PP.trace();
            SelfAdjointEigenSolver<Matrix3d> es(PP);
            Vector3d ev = es.eigenvalues();
            Matrix3d U = es.eigenvectors();
            double thresh = 1e-10 * std::max(ev.cwiseAbs().maxCoeff(), 1e-10);
            Vector3d ev_inv = Vector3d::Zero();
            Vector3d ev_null = Vector3d::Zero();
            for (int k = 0; k < 3; k++) {
                if (ev[k] > thresh) {
                    ev_inv[k] = 1.0 / ev[k];
                } else {
                    ev_null[k] = 1.0;
                }
            }
            PPI[j] = U * ev_inv.asDiagonal() * U.transpose();
            Pnull[j] = U * ev_null.asDiagonal() * U.transpose();
        }
        gs.appliedMlsGen = mlsGen;
        if (!poisson) gs.appliedArapGen = arapGen;
    }

    if (isError > 0) {
        return MS::kFailure;
    }

    std::vector<Matrix4d> A(num);
#pragma omp parallel for
    for (int j = 0; j < num; j++) {
        Vector3d center = Vector3d::Zero();
        for (int i = 0; i < numPrb; i++) {
            center += w[j][i] * ctlPoints[i];
        }
        MatrixXd q(3, numPrb);
        for (int i = 0; i < numPrb; i++) {
            q.col(i) = w[j][i] * (ctlPoints[i] - center);
        }
        Matrix3d PQ = p[j] * q.transpose();
        Matrix3d M = Matrix3d::Identity();
        if (numPrb > 1 && trPP[j] > 1e-15 && PQ.squaredNorm() > 1e-24) {
            if (MLSMode & MLS_SIM) {
                JacobiSVD<Matrix3d> svd(PQ, ComputeFullU | ComputeFullV);
                if (svd.singularValues()[1] < 1e-7 * svd.singularValues()[0]) {
                    M = rotationFromRank1SVD(svd.matrixU().col(0), svd.matrixV().col(0));
                    M *= svd.singularValues()[0] / trPP[j];
                } else {
                    Matrix3d sgn = Matrix3d::Identity();
                    const bool coplanar = (svd.singularValues()[2] < 1e-7 * svd.singularValues()[0]);
                    if ((svd.matrixU() * svd.matrixV().transpose()).determinant() < 0.0 && ((MLSMode & MLS_POSITIVE_DET) || coplanar)) {
                        sgn(2, 2) = -1.0;
                    }
                    M = svd.matrixU() * sgn * svd.matrixV().transpose();
                    M *= svd.singularValues().dot(sgn.diagonal()) / trPP[j];
                }
            } else if (MLSMode & MLS_RIGID) {
                JacobiSVD<Matrix3d> svd(PQ, ComputeFullU | ComputeFullV);
                if (svd.singularValues()[1] < 1e-7 * svd.singularValues()[0]) {
                    M = rotationFromRank1SVD(svd.matrixU().col(0), svd.matrixV().col(0));
                } else {
                    Matrix3d sgn = Matrix3d::Identity();
                    const bool coplanar = (svd.singularValues()[2] < 1e-7 * svd.singularValues()[0]);
                    if ((svd.matrixU() * svd.matrixV().transpose()).determinant() < 0.0 && ((MLSMode & MLS_POSITIVE_DET) || coplanar)) {
                        sgn(2, 2) = -1.0;
                    }
                    M = svd.matrixU() * sgn * svd.matrixV().transpose();
                }
            } else {
                // MLS_AFF with nullspace preservation (identity perpendicular to span of control points)
                M = PPI[j] * PQ + Pnull[j];
            }
        }
        // Row-vector action: (x - icenter) * M + center
        RowVector3d trans = center.transpose() - icenter[j].transpose() * M;
        Matrix4d Aj = pad(M, trans.transpose());
        const double cov = (modern && j < static_cast<int>(mlsCoverage.size())) ? mlsCoverage[j] : 1.0;
        if (cov < 1.0) {
            Aj = (1.0 - cov) * Matrix4d::Identity() + cov * Aj;
        }
        A[j] = Aj;
    }

    if (poisson) {
        int numConstraints = static_cast<int>(constraint.size());
        mesh.constraintVal.resize(numConstraints, 3);
        for (int cur = 0; cur < numConstraints; cur++) {
            Vector3d cv = pts[constraint[cur].col()] + ctlPoints[constraint[cur].row()] - initCtlPoints[constraint[cur].row()];
            mesh.constraintVal(cur, 0) = cv[0];
            mesh.constraintVal(cur, 1) = cv[1];
            mesh.constraintVal(cur, 2) = cv[2];
        }
        std::vector<Vector3d> curPts = pts;
        for (int k = 0; k < numIter; k++) {
            mesh.ARAPSolve(A);
            for (int i = 0; i < numPts; i++) {
                curPts[i] << mesh.Sol(i, 0), mesh.Sol(i, 1), mesh.Sol(i, 2);
            }
            if (k + 1 < numIter) {
                std::vector<double> dummy_weight;
                makeTetMatrix(tetMode, curPts, mesh.tetList, faceList, edgeList, vertexList, Q, dummy_weight);
#pragma omp parallel for
                for (int i = 0; i < mesh.numTet; i++) {
                    Matrix3d S, R, newS, newR;
                    polarHigham(A[i].block<3, 3>(0, 0), S, R);
                    polarHigham((mesh.tetMatrixInverse[i] * Q[i]).block<3, 3>(0, 0), newS, newR);
                    const Matrix3d Mold = A[i].block<3, 3>(0, 0);
                    const Matrix3d Mnew = S * newR;
                    if (modern && i < static_cast<int>(tetCenter.size())) {
                        A[i].block<1, 3>(3, 0) += tetCenter[i].transpose() * (Mold - Mnew);
                    }
                    A[i].block<3, 3>(0, 0) = Mnew;
                }
            }
        }
        for (int j = 0; j < numPts; j++) {
            MPoint dp(mesh.Sol(j, 0), mesh.Sol(j, 1), mesh.Sol(j, 2));
            dp *= worldToLocal;
            double wv = vWeights[j];
            Mpts[j] = origLocalPts[j] + (dp - origLocalPts[j]) * wv;
        }
    } else {
        for (int j = 0; j < numPts; j++) {
            RowVector4d v = pad(pts[j]) * A[j];
            MPoint dp(v[0], v[1], v[2]);
            dp *= worldToLocal;
            double wv = vWeights[j];
            Mpts[j] = origLocalPts[j] + (dp - origLocalPts[j]) * wv;
        }
    }

    itGeo.setAllPositions(Mpts);
    return MS::kSuccess;
}

MStatus MLSDeformerNode::initialize() {
    MFnNumericAttribute nAttr;
    MFnEnumAttribute eAttr;

    aRecompMLS = nAttr.create("recompMLS", "recompMLS", MFnNumericData::kBoolean, true);
    nAttr.setHidden(true);
    nAttr.setStorable(false);
    nAttr.setKeyable(false);
    addAttribute(aRecompMLS);

    aRecompARAP = nAttr.create("recompARAP", "recompARAP", MFnNumericData::kBoolean, true);
    nAttr.setHidden(true);
    nAttr.setStorable(false);
    nAttr.setKeyable(false);
    addAttribute(aRecompARAP);

    aMLSMode = eAttr.create("MLSMode", "mlsm", MLS_RIGID + MLS_POSITIVE_DET);
    eAttr.addField("MLS-AFF", MLS_AFF);
    eAttr.addField("MLS-SIM(positive)", MLS_SIM + MLS_POSITIVE_DET);
    eAttr.addField("MLS-RIGID(positive)", MLS_RIGID + MLS_POSITIVE_DET);
    eAttr.addField("MLS-SIM", MLS_SIM);
    eAttr.addField("MLS-RIGID", MLS_RIGID);
    eAttr.addField("OFF", MLS_OFF);
    eAttr.setStorable(true);
    addAttribute(aMLSMode);
    attributeAffects(aMLSMode, outputGeom);
    attributeAffects(aMLSMode, aRecompMLS);

    aNormaliseWeight = eAttr.create("normaliseWeight", "nw", NM_LINEAR);
    eAttr.addField("NONE", NM_NONE);
    eAttr.addField("Linear", NM_LINEAR);
    eAttr.addField("Softmax", NM_SOFTMAX);
    eAttr.setStorable(true);
    addAttribute(aNormaliseWeight);
    attributeAffects(aNormaliseWeight, outputGeom);
    attributeAffects(aNormaliseWeight, aRecompMLS);

    aAreaWeighted = nAttr.create("areaWeighted", "aw", MFnNumericData::kBoolean, true);
    nAttr.setStorable(true);
    addAttribute(aAreaWeighted);
    attributeAffects(aAreaWeighted, outputGeom);
    attributeAffects(aAreaWeighted, aRecompMLS);
    attributeAffects(aAreaWeighted, aRecompARAP);

    aPositiveWeight = nAttr.create("positiveWeight", "posw", MFnNumericData::kBoolean, true);
    nAttr.setStorable(true);
    addAttribute(aPositiveWeight);
    attributeAffects(aPositiveWeight, outputGeom);
    attributeAffects(aPositiveWeight, aRecompMLS);

    aWeightMode = eAttr.create("weightMode", "wtm", WM_INV_DISTANCE);
    eAttr.addField("inverse", WM_INV_DISTANCE);
    eAttr.addField("cut-off", WM_CUTOFF_DISTANCE);
    eAttr.addField("gaussian", WM_GAUSSIAN);
    eAttr.addField("harmonic-cotan", WM_HARMONIC_COTAN);
    eAttr.setStorable(true);
    addAttribute(aWeightMode);
    attributeAffects(aWeightMode, outputGeom);
    attributeAffects(aWeightMode, aRecompMLS);

    aEffectRadius = nAttr.create("effectRadius", "er", MFnNumericData::kDouble, 8.0);
    nAttr.setMin(1e-6);
    nAttr.setStorable(true);
    addAttribute(aEffectRadius);
    attributeAffects(aEffectRadius, outputGeom);
    attributeAffects(aEffectRadius, aRecompMLS);

    aNormExponent = nAttr.create("normExponent", "ne", MFnNumericData::kDouble, 2.0);
    nAttr.setStorable(true);
    addAttribute(aNormExponent);
    attributeAffects(aNormExponent, outputGeom);
    attributeAffects(aNormExponent, aRecompMLS);
    attributeAffects(aNormExponent, aRecompARAP);

    aWeightSmoothness = nAttr.create("weightSmoothness", "wsm", MFnNumericData::kDouble, 0.30);
    nAttr.setMin(0.0);
    nAttr.setMax(5.0);
    nAttr.setKeyable(true);
    nAttr.setStorable(true);
    addAttribute(aWeightSmoothness);
    attributeAffects(aWeightSmoothness, outputGeom);
    attributeAffects(aWeightSmoothness, aRecompMLS);

    aAlgorithmVersion = nAttr.create("algorithmVersion", "algv", MFnNumericData::kShort, 1);
    nAttr.setMin(0);
    nAttr.setMax(1);
    nAttr.setStorable(true);
    nAttr.setKeyable(false);
    addAttribute(aAlgorithmVersion);
    attributeAffects(aAlgorithmVersion, outputGeom);
    attributeAffects(aAlgorithmVersion, aRecompMLS);
    attributeAffects(aAlgorithmVersion, aRecompARAP);

    aNeighbourWeighting = nAttr.create("neighbourWeighting", "nghbrw", MFnNumericData::kBoolean, false);
    nAttr.setStorable(true);
    addAttribute(aNeighbourWeighting);
    attributeAffects(aNeighbourWeighting, outputGeom);
    attributeAffects(aNeighbourWeighting, aRecompMLS);

    aPoisson = nAttr.create("poisson", "poisson", MFnNumericData::kBoolean, false);
    nAttr.setStorable(true);
    addAttribute(aPoisson);
    attributeAffects(aPoisson, outputGeom);
    attributeAffects(aPoisson, aRecompARAP);
    attributeAffects(aPoisson, aRecompMLS);

    aCtlWeight = nAttr.create("ctlWeight", "ctlw", MFnNumericData::kDouble, 1.0);
    nAttr.setArray(true);
    nAttr.setStorable(true);
    nAttr.setUsesArrayDataBuilder(true);
    addAttribute(aCtlWeight);
    attributeAffects(aCtlWeight, outputGeom);
    attributeAffects(aCtlWeight, aRecompMLS);
    attributeAffects(aCtlWeight, aRecompARAP);

    aCtlPoints = nAttr.create("ctlPoints", "cp", MFnNumericData::k3Double);
    nAttr.setArray(true);
    nAttr.setUsesArrayDataBuilder(true);
    nAttr.setDisconnectBehavior(MFnAttribute::kDelete);
    addAttribute(aCtlPoints);
    attributeAffects(aCtlPoints, outputGeom);

    aInitCtlPoints = nAttr.create("initCtlPoints", "icp", MFnNumericData::k3Double);
    nAttr.setArray(true);
    nAttr.setStorable(true);
    nAttr.setUsesArrayDataBuilder(true);
    addAttribute(aInitCtlPoints);
    attributeAffects(aInitCtlPoints, outputGeom);
    attributeAffects(aInitCtlPoints, aRecompMLS);
    attributeAffects(aInitCtlPoints, aRecompARAP);

    aTetMode = eAttr.create("tetMode", "tm", TM_FACE);
    eAttr.addField("face", TM_FACE);
    eAttr.addField("edge", TM_EDGE);
    eAttr.addField("vertex", TM_VERTEX);
    eAttr.addField("vface", TM_VFACE);
    eAttr.setStorable(true);
    addAttribute(aTetMode);
    attributeAffects(aTetMode, outputGeom);
    attributeAffects(aTetMode, aRecompARAP);
    attributeAffects(aTetMode, aRecompMLS);

    aIteration = nAttr.create("iteration", "it", MFnNumericData::kShort, 3);
    nAttr.setMin(1);
    nAttr.setStorable(true);
    addAttribute(aIteration);
    attributeAffects(aIteration, outputGeom);

    aConstraintMode = eAttr.create("constraintMode", "ctm", CONSTRAINT_NEIGHBOUR);
    eAttr.addField("neighbour", CONSTRAINT_NEIGHBOUR);
    eAttr.addField("closestPt", CONSTRAINT_CLOSEST);
    eAttr.setStorable(true);
    addAttribute(aConstraintMode);
    attributeAffects(aConstraintMode, outputGeom);
    attributeAffects(aConstraintMode, aRecompMLS);
    attributeAffects(aConstraintMode, aRecompARAP);

    aConstraintWeight = nAttr.create("constraintWeight", "cw", MFnNumericData::kDouble, 0.02);
    nAttr.setStorable(true);
    addAttribute(aConstraintWeight);
    attributeAffects(aConstraintWeight, outputGeom);
    attributeAffects(aConstraintWeight, aRecompMLS);
    attributeAffects(aConstraintWeight, aRecompARAP);

    aConstraintRadius = nAttr.create("constraintRadius", "cr", MFnNumericData::kDouble, 2.0);
    nAttr.setMin(1e-6);
    nAttr.setStorable(true);
    addAttribute(aConstraintRadius);
    attributeAffects(aConstraintRadius, outputGeom);
    attributeAffects(aConstraintRadius, aRecompMLS);
    attributeAffects(aConstraintRadius, aRecompARAP);

    return MS::kSuccess;
}

MStatus initializePlugin(MObject obj) {
    MStatus status;
    MFnPlugin plugin(obj, "Shizuo KAJI", "0.3", "Any");
    status = plugin.registerNode(MLSDeformerNode::nodeName, MLSDeformerNode::id,
                                 MLSDeformerNode::creator, MLSDeformerNode::initialize,
                                 MPxNode::kDeformerNode);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    MGlobal::executeCommand("makePaintable -attrType multiFloat -sm deformer PoissonMLS weights;");
    return status;
}

MStatus uninitializePlugin(MObject obj) {
    MStatus status;
    MFnPlugin plugin(obj);
    status = plugin.deregisterNode(MLSDeformerNode::id);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    return status;
}
