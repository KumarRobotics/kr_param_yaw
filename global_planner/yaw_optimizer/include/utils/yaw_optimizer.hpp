// Adapted from GCOPTER (gcopter.hpp). Copyright (c) 2021 Zhepei Wang.
// MIT license and permission notice in yaw_optimizer/LICENSE.GCOPTER.

#ifndef GCOPTER_YAW_HPP
#define GCOPTER_YAW_HPP

#include "gcopter/minco.hpp"
#include "gcopter/flatness.hpp"
#include "gcopter/lbfgs.hpp"
#include "gcopter/geo_utils.hpp"
#include "gcopter/firi.hpp"
#include "yaw_planner/waypoint.hpp"

#include <Eigen/Eigen>

#include <cmath>
#include <cfloat>
#include <climits>
#include <algorithm>
#include <iostream>
#include <vector>

namespace gcopter
{

    class GCOPTER_YAW_PolytopeSFC
    {
    public:
        // MINCO owns raw band-matrix storage and cannot be shallow-copied.
        GCOPTER_YAW_PolytopeSFC() = default;
        GCOPTER_YAW_PolytopeSFC(const GCOPTER_YAW_PolytopeSFC &) = delete;
        GCOPTER_YAW_PolytopeSFC &operator=(const GCOPTER_YAW_PolytopeSFC &) = delete;

        typedef Eigen::Matrix3Xd PolyhedronV;
        typedef Eigen::MatrixX4d PolyhedronH;
        typedef std::vector<PolyhedronV> PolyhedraV;
        typedef std::vector<PolyhedronH> PolyhedraH;

    private:
        minco::MINCO_S3NU minco;
        flatness::FlatnessMap flatmap;

        double rho;

        PolyhedraV vPolytopes;
        PolyhedraH hPolytopes;
        Eigen::Matrix3Xd shortPath;

        Eigen::VectorXi pieceIdx;
        Eigen::VectorXi vPolyIdx;
        Eigen::VectorXi hPolyIdx;

        int polyN;
        int pieceN = 0;
        bool ready = false;

        int spatialDim;
        int temporalDim;

        double smoothEps;
        int integralRes;
        Eigen::VectorXd magnitudeBd;
        Eigen::VectorXd penaltyWt;
        Eigen::VectorXd physicalPm;
        Eigen::VectorXd yawPm;
        double allocSpeed;
        Eigen::VectorXd yawTimeSeed;
        static constexpr double minRadius = 1.0e-6;

        lbfgs::lbfgs_parameter_t lbfgs_params;

        Eigen::Matrix3Xd points;
        Eigen::VectorXd times;
        Eigen::Matrix3Xd gradByPoints;
        Eigen::VectorXd gradByTimes;
        Eigen::MatrixX3d partialGradByCoeffs;
        Eigen::VectorXd partialGradByTimes;

        //yaw related
        // GCOPTER solves each axis independently. Embed virtual yaw as (x, y, 0).
        minco::MINCO_S2NU yaw_minco;
        int yawDim;
        Eigen::VectorXd real_yaw_points;
        Eigen::Matrix3Xd yaw_points;
        Eigen::Matrix3Xd yaw_gradByPoints;
        Eigen::MatrixX3d yaw_partialGradByCoeffs;
        Eigen::VectorXd yawPartialTimes, yawGradTimes;

    private:
        // Positive durations with reciprocal symmetry about tau = 0.
        static double duration(double tau)
        {
            const double scale = 1.0 + std::abs(tau) + 0.5 * tau * tau;
            return tau >= 0.0 ? scale : 1.0 / scale;
        }

        static double timeCoordinate(double seconds)
        {
            const double scale = std::max(seconds, 1.0 / seconds);
            return std::copysign(std::sqrt(2.0 * scale - 1.0) - 1.0, seconds - 1.0);
        }

        /*** yaw gradients ***/
        static inline double getRfunction(const int index,
                                          const Eigen::VectorXd &params)
        {
            return params(0) * index + params(1);
        }

        static inline void virtual2yawD(const Eigen::Vector2d &virtual_yaw,
                                       const Eigen::Vector2d &virtual_yawD,
                                       double &yawD)
        {
            double h = (virtual_yaw(0) * virtual_yaw(0) + virtual_yaw(1) * virtual_yaw(1));
            yawD = (virtual_yaw(0) * virtual_yawD(1) - virtual_yaw(1) * virtual_yawD(0)) / h;
            return;
        }

        // Derivatives of atan2(y, x) and (x * dy - y * dx) / (x*x + y*y).
        static inline void yawGradients(const Eigen::Vector2d &p,
                                        const Eigen::Vector2d &v,
                                        double gradYaw, double gradYawRate,
                                        Eigen::Vector2d &gradP,
                                        Eigen::Vector2d &gradV)
        {
            const double h = p.squaredNorm();
            const double cross = p.x() * v.y() - p.y() * v.x();
            const Eigen::Vector2d tangent(-p.y(), p.x());
            gradP = gradYaw * tangent / h + gradYawRate *
                    (Eigen::Vector2d(v.y(), -v.x()) / h - 2.0 * cross * p / (h * h));
            gradV = gradYawRate * tangent / h;
        }

        static inline Eigen::Matrix<double, 3, 2> convertYaw(const Eigen::Vector2d &yawPV)
        {
            Eigen::Matrix<double, 3, 2> virtualyawPV = Eigen::Matrix<double, 3, 2>::Zero();

            virtualyawPV(0, 0) = std::cos(yawPV(0));
            virtualyawPV(1, 0) = std::sin(yawPV(0));

            virtualyawPV(0, 1) = - std::sin(yawPV(0)) * yawPV(1);
            virtualyawPV(1, 1) = std::cos(yawPV(0)) * yawPV(1);

            return virtualyawPV;
        }

        static inline void forwardYaw(Eigen::Ref<const Eigen::VectorXd> yaw_xi,
                                      Eigen::Matrix3Xd &virtual_yaw,
                                      const Eigen::VectorXd &params)
        {
            const int sizeYaw = yaw_xi.size();

            virtual_yaw.resize(3, sizeYaw);
            virtual_yaw.row(2).setZero();
            for (int i = 0; i < sizeYaw; i++)
            {

                virtual_yaw(0, i) = getRfunction(i+1, params) * std::cos(yaw_xi(i));
                virtual_yaw(1, i) = getRfunction(i+1, params) * std::sin(yaw_xi(i));
            }
            return;
        }

        using Waypoint = yaw_planner::Waypoint;

        bool updatePoints(Eigen::Ref<const Eigen::VectorXd> coordinates)
        {
            Eigen::Index offset = 0;
            for (int i = 0; i < vPolyIdx.size(); ++i)
            {
                const auto &vertices = vPolytopes[vPolyIdx[i]];
                if (!Waypoint::evaluate(vertices, coordinates.segment(offset, vertices.cols()),
                                        points.col(i))) return false;
                offset += vertices.cols();
            }
            return true;
        }

        struct Fit
        {
            const PolyhedronV &vertices;
            Eigen::Vector3d target;

            static double objective(void *context, const Eigen::VectorXd &q, Eigen::VectorXd &gradient)
            {
                const auto &fit = *static_cast<Fit *>(context);
                Eigen::Vector3d p;
                if (!Waypoint::evaluate(fit.vertices, q, p)) return INFINITY;
                const Eigen::Vector3d error = p - fit.target;
                return error.squaredNorm() +
                       Waypoint::differentiate(fit.vertices, q, p, 2.0 * error, gradient);
            }
        };

        void fitWaypoints(Eigen::Ref<Eigen::VectorXd> coordinates) const
        {
            lbfgs::lbfgs_parameter_t options;
            options.past = 0;
            options.g_epsilon = FLT_EPSILON;
            options.max_iterations = 128;
            Eigen::Index offset = 0;
            for (int i = 0; i < points.cols(); ++i)
            {
                Fit fit{vPolytopes[vPolyIdx[i]], points.col(i)};
                const auto n = fit.vertices.cols();
                Eigen::VectorXd q = Eigen::VectorXd::Constant(n, 1.0 / std::sqrt(n));
                double residual;
                lbfgs::lbfgs_optimize(q, residual, Fit::objective, nullptr, nullptr, &fit, options);
                coordinates.segment(offset, n) = q;
                offset += n;
            }
        }

        // magnitudeBounds = [v_max, omg_max, theta_max, thrust_min, thrust_max, yaw_deviation, yaw_rate]^T
        // penaltyWeights = [pos_weight, vel_weight, omg_weight, theta_weight, thrust_weight]^T
        // physicalParams = [vehicle_mass, gravitational_acceleration, horizontal_drag_coeff,
        //                   vertical_drag_coeff, parasitic_drag_coeff, speed_smooth_factor]^T
        static inline void attachPenaltyFunctional(const Eigen::VectorXd &T,
                                                   const Eigen::MatrixX3d &coeffs,
                                                   const Eigen::MatrixX3d &yaw_coeffs,
                                                   const Eigen::VectorXi &hIdx,
                                                   const PolyhedraH &hPolys,
                                                   const double &smoothFactor,
                                                   const int &integralResolution,
                                                   const Eigen::VectorXd &magnitudeBounds,
                                                   const Eigen::VectorXd &penaltyWeights,
                                                   const Eigen::VectorXd &yawPm,
                                                   flatness::FlatnessMap &flatMap,
                                                   double &cost,
                                                   Eigen::VectorXd &gradT,
                                                   Eigen::MatrixX3d &gradC,
                                                   Eigen::MatrixX3d &gradYawC)
        {
            const double velSqrMax = magnitudeBounds(0) * magnitudeBounds(0);
            const double omgSqrMax = magnitudeBounds(1) * magnitudeBounds(1);
            const double thetaMax = magnitudeBounds(2);
            const double thrustMean = 0.5 * (magnitudeBounds(3) + magnitudeBounds(4));
            const double thrustRadi = 0.5 * fabs(magnitudeBounds(4) - magnitudeBounds(3));
            const double thrustSqrRadi = thrustRadi * thrustRadi;
            const double yawRateSqrMax = magnitudeBounds(6) * magnitudeBounds(6);

            const double weightPos = penaltyWeights(0);
            const double weightVel = penaltyWeights(1);
            const double weightOmg = penaltyWeights(2);
            const double weightTheta = penaltyWeights(3);
            const double weightThrust = penaltyWeights(4);

            Eigen::Vector3d pos, vel, acc, jer, sna;
            Eigen::Vector3d totalGradPos, totalGradVel, totalGradAcc, totalGradJer;
            double totalGradPsi, totalGradPsiD;
            double thr, cos_theta;
            Eigen::Vector4d quat;
            Eigen::Vector3d omg;
            double gradThr;
            Eigen::Vector4d gradQuat;
            Eigen::Vector3d gradPos, gradVel, gradOmg;

            Eigen::Vector2d yaw_pos, yaw_vel, yaw_acc;
            double real_yawD;
            double violaYawD, violaYawDPena, violaYawDPenaD;

            double step, alpha;
            double s1, s2, s3, s4, s5;
            Eigen::Matrix<double, 6, 1> beta0, beta1, beta2, beta3, beta4;
            Eigen::Vector3d outerNormal;
            int K, L;
            double violaPos, violaVel, violaOmg, violaTheta, violaThrust;
            double violaPosPenaD, violaVelPenaD, violaOmgPenaD, violaThetaPenaD, violaThrustPenaD;
            double violaPosPena, violaVelPena, violaOmgPena, violaThetaPena, violaThrustPena;
            double node, pena;

            const int pieceNum = T.size();
            const double integralFrac = 1.0 / integralResolution;
            for (int i = 0; i < pieceNum; i++)
            {
                const Eigen::Matrix<double, 6, 3> &c = coeffs.block<6, 3>(i * 6, 0);
                const Eigen::Matrix<double, 4, 2> &yaw_c = yaw_coeffs.block<4, 2>(i * 4, 0);
                step = T(i) * integralFrac;

                for (int j = 0; j <= integralResolution; j++)
                {
                    s1 = j * step;
                    s2 = s1 * s1;
                    s3 = s2 * s1;
                    s4 = s2 * s2;
                    s5 = s4 * s1;
                    beta0(0) = 1.0, beta0(1) = s1, beta0(2) = s2, beta0(3) = s3, beta0(4) = s4, beta0(5) = s5;
                    beta1(0) = 0.0, beta1(1) = 1.0, beta1(2) = 2.0 * s1, beta1(3) = 3.0 * s2, beta1(4) = 4.0 * s3, beta1(5) = 5.0 * s4;
                    beta2(0) = 0.0, beta2(1) = 0.0, beta2(2) = 2.0, beta2(3) = 6.0 * s1, beta2(4) = 12.0 * s2, beta2(5) = 20.0 * s3;
                    beta3(0) = 0.0, beta3(1) = 0.0, beta3(2) = 0.0, beta3(3) = 6.0, beta3(4) = 24.0 * s1, beta3(5) = 60.0 * s2;
                    beta4(0) = 0.0, beta4(1) = 0.0, beta4(2) = 0.0, beta4(3) = 0.0, beta4(4) = 24.0, beta4(5) = 120.0 * s1;
                    pos = c.transpose() * beta0;
                    vel = c.transpose() * beta1;
                    acc = c.transpose() * beta2;
                    jer = c.transpose() * beta3;
                    sna = c.transpose() * beta4;

                    yaw_pos = yaw_c.transpose() * beta0.head(4);
                    yaw_vel = yaw_c.transpose() * beta1.head(4);
                    yaw_acc = yaw_c.transpose() * beta2.head(4);

                    // The angular parameterization is undefined at the origin.
                    const double radius = yaw_pos.norm();
                    if (radius < minRadius)
                    {
                        cost = INFINITY;
                        return;
                    }
                    const double real_yaw = std::atan2(yaw_pos.y(), yaw_pos.x());
                    virtual2yawD(yaw_pos, yaw_vel, real_yawD);
                    flatMap.forward(vel, acc, jer, real_yaw, real_yawD, thr, quat, omg);

                    violaVel = vel.squaredNorm() - velSqrMax;
                    violaOmg = omg.squaredNorm() - omgSqrMax;
                    cos_theta = std::max(-1.0, std::min(1.0, 1.0 - 2.0 * (quat(1) * quat(1) + quat(2) * quat(2))));
                    violaTheta = acos(cos_theta) - thetaMax;
                    violaThrust = (thr - thrustMean) * (thr - thrustMean) - thrustSqrRadi;

                    violaYawD = real_yawD * real_yawD - yawRateSqrMax;

                    gradThr = 0.0;
                    gradQuat.setZero();
                    gradPos.setZero(), gradVel.setZero(), gradOmg.setZero();
                    pena = 0.0;

                    L = hIdx(i);
                    K = hPolys[L].rows();
                    for (int k = 0; k < K; k++)
                    {
                        outerNormal = hPolys[L].block<1, 3>(k, 0);
                        violaPos = outerNormal.dot(pos) + hPolys[L](k, 3);
                        if (firi::smoothedL1(smoothFactor, violaPos, violaPosPena, violaPosPenaD))
                        {
                            gradPos += weightPos * violaPosPenaD * outerNormal;
                            pena += weightPos * violaPosPena;
                        }
                    }

                    if (firi::smoothedL1(smoothFactor, violaVel, violaVelPena, violaVelPenaD))
                    {
                        gradVel += weightVel * violaVelPenaD * 2.0 * vel;
                        pena += weightVel * violaVelPena;
                    }

                    if (firi::smoothedL1(smoothFactor, violaOmg, violaOmgPena, violaOmgPenaD))
                    {
                        gradOmg += weightOmg * violaOmgPenaD * 2.0 * omg;
                        pena += weightOmg * violaOmgPena;
                    }

                    if (firi::smoothedL1(smoothFactor, violaTheta, violaThetaPena, violaThetaPenaD))
                    {
                        gradQuat += weightTheta * violaThetaPenaD /
                                    sqrt(std::max(1.0e-12, 1.0 - cos_theta * cos_theta)) * 4.0 *
                                    Eigen::Vector4d(0, quat(1), quat(2), 0);
                        pena += weightTheta * violaThetaPena;
                    }

                    if (firi::smoothedL1(smoothFactor, violaThrust, violaThrustPena, violaThrustPenaD))
                    {
                        gradThr += weightThrust * violaThrustPenaD * 2.0 * (thr - thrustMean);
                        pena += weightThrust * violaThrustPena;
                    }

                    double directGradYawRate = 0.0;
                    if (firi::smoothedL1(smoothFactor, violaYawD, violaYawDPena, violaYawDPenaD))
                    {
                        directGradYawRate = weightOmg * violaYawDPenaD * 2.0 * real_yawD;
                        pena += weightOmg * violaYawDPena;
                    }

                    flatMap.backward(gradPos, gradVel, gradThr, gradQuat, gradOmg,
                                     totalGradPos, totalGradVel, totalGradAcc, totalGradJer,
                                     totalGradPsi, totalGradPsiD);
                    totalGradPsiD += directGradYawRate;
                    Eigen::Vector2d angularGradP, angularGradV;
                    yawGradients(yaw_pos, yaw_vel, totalGradPsi, totalGradPsiD,
                                 angularGradP, angularGradV);

                    double radiusPenalty, radiusDerivative;
                    if (firi::smoothedL1(smoothFactor, 0.3 * getRfunction(i, yawPm) - radius,
                                   radiusPenalty, radiusDerivative))
                    {
                        angularGradP -= weightPos * radiusDerivative * yaw_pos / radius;
                        pena += weightPos * radiusPenalty;
                    }

                    node = (j == 0 || j == integralResolution) ? 0.5 : 1.0;
                    alpha = j * integralFrac;
                    gradC.block<6, 3>(i * 6, 0) += (beta0 * totalGradPos.transpose() +
                                                    beta1 * totalGradVel.transpose() +
                                                    beta2 * totalGradAcc.transpose() +
                                                    beta3 * totalGradJer.transpose()) *
                                                   node * step;
                    gradT(i) += (totalGradPos.dot(vel) +
                                 totalGradVel.dot(acc) +
                                 totalGradAcc.dot(jer) +
                                 totalGradJer.dot(sna) +
                                 angularGradP.dot(yaw_vel) +
                                 angularGradV.dot(yaw_acc)) *
                                    alpha * node * step +
                                node * integralFrac * pena;

                    gradYawC.block<4, 2>(i * 4, 0) += (beta0.head(4) * angularGradP.transpose() +
                                                       beta1.head(4) * angularGradV.transpose()) *
                                                       node * step;

                    cost += node * step * pena;
                }
            }

            return;
        }

        // The cubic lies within its Bezier control polygon. Subdivide only
        // boxes near zero to detect singularities between quadrature nodes.
        static bool avoidsOrigin(const Eigen::Vector2d &a, const Eigen::Vector2d &b,
                                 const Eigen::Vector2d &c, const Eigen::Vector2d &d,
                                 int depth = 0)
        {
            for (int axis = 0; axis < 2; ++axis)
            {
                if (std::min({a(axis), b(axis), c(axis), d(axis)}) > minRadius ||
                    std::max({a(axis), b(axis), c(axis), d(axis)}) < -minRadius) return true;
            }
            if (depth >= 32) return false;
            const Eigen::Vector2d ab = (a + b) / 2, bc = (b + c) / 2, cd = (c + d) / 2;
            const Eigen::Vector2d left = (ab + bc) / 2, right = (bc + cd) / 2;
            const Eigen::Vector2d mid = (left + right) / 2;
            return avoidsOrigin(a, ab, left, mid, depth + 1) &&
                   avoidsOrigin(mid, right, cd, d, depth + 1);
        }

        static inline double costFunctional(void *ptr,
                                            const Eigen::VectorXd &x,
                                            Eigen::VectorXd &g)
        {
            GCOPTER_YAW_PolytopeSFC &obj = *(GCOPTER_YAW_PolytopeSFC *)ptr;
            const int dimTau = obj.temporalDim;
            const int dimXi = obj.spatialDim;
            const int dimYaw = obj.yawDim;

            const double weightT = obj.rho;
            Eigen::Map<const Eigen::VectorXd> tau(x.data(), dimTau);
            Eigen::Map<const Eigen::VectorXd> xi(x.data() + dimTau, dimXi);
            Eigen::Map<const Eigen::VectorXd> xi_yaw(x.data() + dimTau + dimXi, dimYaw);

            Eigen::Map<Eigen::VectorXd> gradTau(g.data(), dimTau);
            Eigen::Map<Eigen::VectorXd> gradXi(g.data() + dimTau, dimXi);
            Eigen::Map<Eigen::VectorXd> gradXi_yaw(g.data() + dimTau + dimXi, dimYaw);

            obj.times = tau.unaryExpr(&duration);
            if (!obj.times.allFinite() || (obj.times.array() <= 0.0).any() || !x.allFinite())
                return INFINITY;
            if (!obj.updatePoints(xi)) return INFINITY;
            forwardYaw(xi_yaw, obj.yaw_points, obj.yawPm);
            if (!obj.yaw_points.allFinite()) return INFINITY;

            double cost, cost_yaw;
            obj.minco.setParameters(obj.points, obj.times);
            obj.minco.getEnergy(cost);
            obj.minco.getEnergyPartialGradByCoeffs(obj.partialGradByCoeffs);
            obj.minco.getEnergyPartialGradByTimes(obj.partialGradByTimes);

            obj.yaw_minco.setParameters(obj.yaw_points, obj.times);
            obj.yaw_minco.getEnergy(cost_yaw);
            obj.yaw_minco.getEnergyPartialGradByCoeffs(obj.yaw_partialGradByCoeffs);
            constexpr double yawWeight = 10.0;
            obj.yaw_partialGradByCoeffs *= yawWeight;

            obj.yaw_minco.getEnergyPartialGradByTimes(obj.yawPartialTimes);
            obj.yawPartialTimes *= yawWeight;

            attachPenaltyFunctional(obj.times, obj.minco.getCoeffs(), obj.yaw_minco.getCoeffs(),
                                    obj.hPolyIdx, obj.hPolytopes,
                                    obj.smoothEps, obj.integralRes,
                                    obj.magnitudeBd, obj.penaltyWt, obj.yawPm,
                                    obj.flatmap,
                                    cost,
                                    obj.partialGradByTimes,
                                    obj.partialGradByCoeffs,
                                    obj.yaw_partialGradByCoeffs
                                    );
            if (!std::isfinite(cost) || !std::isfinite(cost_yaw)) return INFINITY;
            obj.minco.propogateGrad(obj.partialGradByCoeffs, obj.partialGradByTimes,
                                    obj.gradByPoints, obj.gradByTimes);

            obj.yaw_minco.propogateGrad(obj.yaw_partialGradByCoeffs, obj.yawPartialTimes,
                                        obj.yaw_gradByPoints, obj.yawGradTimes);
            cost += yawWeight * cost_yaw;
            obj.gradByTimes += obj.yawGradTimes;

            cost += weightT * obj.times.sum();
            obj.gradByTimes.array() += weightT;

            gradTau.array() = obj.gradByTimes.array() * (1.0 + tau.array().abs()) *
                              obj.times.array().min(1.0).square();
            Eigen::Index offset = 0;
            for (int i = 0; i < obj.vPolyIdx.size(); ++i)
            {
                const auto &vertices = obj.vPolytopes[obj.vPolyIdx[i]];
                const auto n = vertices.cols();
                cost += Waypoint::differentiate(vertices, xi.segment(offset, n), obj.points.col(i),
                                                obj.gradByPoints.col(i), gradXi.segment(offset, n));
                offset += n;
            }
            // Knot errors are discrete. Integrating them at a single sample would
            // make their weight depend on both duration and quadrature resolution.
            for (int i = 0; i < dimYaw; ++i)
            {
                const auto p = obj.yaw_points.col(i);
                const auto dp = obj.yaw_gradByPoints.col(i);
                gradXi_yaw(i) = p.x() * dp.y() - p.y() * dp.x();
                const double error = std::remainder(xi_yaw(i) - obj.real_yaw_points(i), 2.0 * M_PI);
                const double limit = obj.magnitudeBd(5);
                double penalty, derivative;
                if (firi::smoothedL1(obj.smoothEps, error * error - limit * limit, penalty, derivative))
                {
                    cost += obj.penaltyWt(0) * penalty;
                    gradXi_yaw(i) += 2.0 * obj.penaltyWt(0) * derivative * error;
                }
            }


            return g.allFinite() ? cost : INFINITY;
        }

        // The path seed has one free waypoint per corridor intersection.
        // Optimize its smoothed length before subdividing for yaw and distance.
        static double pathLength(void *context, const Eigen::VectorXd &q, Eigen::VectorXd &gradient)
        {
            auto &self = *static_cast<GCOPTER_YAW_PolytopeSFC *>(context);
            if (!self.updatePoints(q)) return INFINITY;
            auto &path = self.shortPath;
            path.middleCols(1, self.points.cols()) = self.points;
            Eigen::Matrix3Xd edges = path.rightCols(self.polyN) - path.leftCols(self.polyN);
            const Eigen::ArrayXd lengths =
                (edges.colwise().squaredNorm().transpose().array() + self.smoothEps).sqrt();
            edges.array().rowwise() /= lengths.transpose();
            double value = lengths.sum();
            Eigen::Index offset = 0;
            for (int i = 0; i < self.points.cols(); ++i)
            {
                const auto &vertices = self.vPolytopes[self.vPolyIdx[i]];
                const auto n = vertices.cols();
                value += Waypoint::differentiate(vertices, q.segment(offset, n), self.points.col(i),
                                                 edges.col(i) - edges.col(i + 1), gradient.segment(offset, n));
                offset += n;
            }
            return value;
        }

        bool seedPath(const Eigen::Vector3d &start, const Eigen::Vector3d &goal)
        {
            shortPath.resize(3, polyN + 1);
            shortPath.col(0) = start;
            shortPath.col(polyN) = goal;
            if (polyN == 1) return true;

            points.resize(3, polyN - 1);
            vPolyIdx.resize(polyN - 1);
            Eigen::Index size = 0;
            for (int i = 0; i < polyN - 1; ++i)
            {
                vPolyIdx[i] = 2 * i + 1;
                size += vPolytopes[vPolyIdx[i]].cols();
            }
            Eigen::VectorXd q(size);
            Eigen::Index offset = 0;
            for (int i = 0; i < polyN - 1; ++i)
            {
                const auto n = vPolytopes[vPolyIdx[i]].cols();
                q.segment(offset, n).setConstant(1.0 / std::sqrt(n));
                offset += n;
            }

            lbfgs::lbfgs_parameter_t options;
            options.max_iterations = 200;
            options.past = 3;
            options.delta = 1e-3;
            options.g_epsilon = 1e-5;
            double length;
            lbfgs::lbfgs_optimize(q, length, pathLength, nullptr, nullptr, this, options);
            // The final line-search trial can differ from the accepted iterate.
            if (!updatePoints(q)) return false;
            shortPath.middleCols(1, polyN - 1) = points;
            return true;
        }

        bool collectVertices()
        {
            // Even entries represent whole cells, odd entries their intersections.
            vPolytopes.resize(2 * hPolytopes.size() - 1);
            for (size_t i = 0; i < vPolytopes.size(); ++i)
            {
                const size_t cell = i / 2;
                PolyhedronH bounds = hPolytopes[cell];
                if (i % 2)
                {
                    const auto &next = hPolytopes[cell + 1];
                    bounds.conservativeResize(bounds.rows() + next.rows(), 4);
                    bounds.bottomRows(next.rows()) = next;
                }
                auto &vertices = vPolytopes[i];
                if (!geo_utils::enumerateVs(bounds, vertices) || vertices.cols() == 0 ||
                    !vertices.allFinite()) return false;
            }
            return true;
        }

        // Seed each piece from the slower of translation and heading change.
        void initializePieces()
        {
            int first = 0;
            for (int cell = 0; cell < polyN; ++cell)
            {
                const int count = pieceIdx(cell);
                const Eigen::Vector3d step =
                    (shortPath.col(cell + 1) - shortPath.col(cell)) / count;
                const double travel = std::max(1.0e-3, step.norm() / allocSpeed);
                for (int k = 0; k < count; ++k)
                {
                    const int piece = first + k;
                    times(piece) = std::max(travel, yawTimeSeed(piece));
                    if (piece > 0) points.col(piece - 1) = shortPath.col(cell) + k * step;
                }
                first += count;
            }
        }

    public:

        inline Eigen::Matrix3Xd getshortPath()
        {
            return shortPath;
        }
        // magnitudeBounds = [v_max, omg_max, theta_max, thrust_min, thrust_max, yaw_deviation, yaw_rate]^T
        // penaltyWeights = [pos_weight, vel_weight, omg_weight, theta_weight, thrust_weight]^T
        // physicalParams = [vehicle_mass, gravitational_acceleration, horizontal_drag_coeff,
        //                   vertical_drag_coeff, parasitic_drag_coeff, speed_smooth_factor]^T
        inline bool setup(const double &timeWeight,
                          const Eigen::Matrix3d &initialPVA,
                          const Eigen::Matrix3d &terminalPVA,
                          const Eigen::Vector2d &initialRYawPV,
                          const Eigen::Vector2d &terminalRYawPV,
                          const Eigen::VectorXd &realYawWPs,
                          const PolyhedraH &safeCorridor,
                          const double &lengthPerPiece,
                          const double &smoothingFactor,
                          const int &integralResolution,
                          const Eigen::VectorXd &magnitudeBounds,
                          const Eigen::VectorXd &penaltyWeights,
                          const Eigen::VectorXd &physicalParams,
                          const Eigen::VectorXd &yawParams)
        {
            ready = false;
            if (safeCorridor.empty() || realYawWPs.size() != static_cast<int>(safeCorridor.size()) - 1 ||
                magnitudeBounds.size() != 7 || penaltyWeights.size() != 5 ||
                physicalParams.size() != 6 || yawParams.size() != 2 ||
                !initialPVA.allFinite() || !terminalPVA.allFinite() ||
                !initialRYawPV.allFinite() || !terminalRYawPV.allFinite() ||
                !realYawWPs.allFinite() || !magnitudeBounds.allFinite() ||
                !penaltyWeights.allFinite() || !physicalParams.allFinite() || !yawParams.allFinite() ||
                !(lengthPerPiece > 0.0) || !std::isfinite(smoothingFactor) || smoothingFactor <= 0.0 ||
                integralResolution <= 0 || !std::isfinite(timeWeight) || timeWeight < 0.0 ||
                magnitudeBounds(0) <= 0.0 || (penaltyWeights.array() < 0.0).any() ||
                (magnitudeBounds.array() < 0.0).any() || magnitudeBounds(6) <= 0.0 ||
                magnitudeBounds(3) > magnitudeBounds(4) || physicalParams(5) <= 0.0 ||
                physicalParams(0) <= 0.0 || physicalParams(1) <= 0.0 || yawParams(1) < minRadius)
            {
                return false;
            }
            rho = timeWeight;
            hPolytopes = safeCorridor;
            for (size_t i = 0; i < hPolytopes.size(); i++)
            {
                if (hPolytopes[i].rows() < 4 || !hPolytopes[i].allFinite()) return false;
                const Eigen::ArrayXd norms =
                    hPolytopes[i].leftCols<3>().rowwise().norm();
                if ((norms <= 0.0).any()) return false;
                hPolytopes[i].array().colwise() /= norms;
            }

            if (!collectVertices())
            {
                return false;
            }

            polyN = hPolytopes.size();
            smoothEps = smoothingFactor;
            integralRes = integralResolution;
            magnitudeBd = magnitudeBounds;
            penaltyWt = penaltyWeights;
            physicalPm = physicalParams;
            allocSpeed = magnitudeBd(0);
            yawPm = yawParams;

            if (!seedPath(initialPVA.col(0), terminalPVA.col(0))) return false;
            const Eigen::Matrix3Xd deltas = shortPath.rightCols(polyN) - shortPath.leftCols(polyN);
            pieceIdx.resize(polyN);
            Eigen::VectorXd turns(polyN);
            pieceN = 0;
            for (int i = 0; i < polyN; ++i)
            {
                const double from = i == 0 ? initialRYawPV(0) : realYawWPs(i - 1);
                const double to = i == polyN - 1 ? terminalRYawPV(0) : realYawWPs(i);
                turns(i) = std::remainder(to - from, 2.0 * M_PI);
                // A single clamped cubic between opposite headings crosses the
                // origin. Give large turns an intermediate heading to steer around it.
                const double count = std::ceil(deltas.col(i).norm() / lengthPerPiece);
                // MINCO's position band matrix stores 6 rows of width 13 per piece.
                constexpr int maxPieces = INT_MAX / (6 * 13);
                if (!std::isfinite(count) || !std::isfinite(turns(i)) ||
                    std::max(count, 2.0) > maxPieces - pieceN) return false;
                pieceIdx(i) = std::max(std::abs(turns(i)) > M_PI / 2 ? 2 : 1, int(count));
                pieceN += pieceIdx(i);
            }
            const double endRadius = getRfunction(pieceN, yawParams);
            if (!std::isfinite(endRadius) || endRadius < minRadius) return false;
            yawDim = pieceN - 1;
            temporalDim = pieceN;
            spatialDim = 0;
            vPolyIdx.resize(pieceN - 1);
            hPolyIdx.resize(pieceN);
            for (int i = 0, j = 0, k; i < polyN; i++)
            {
                k = pieceIdx(i);
                for (int l = 0; l < k; l++, j++)
                {
                    if (l < k - 1)
                    {
                        vPolyIdx(j) = 2 * i;
                        spatialDim += vPolytopes[2 * i].cols();
                    }
                    else if (i < polyN - 1)
                    {
                        vPolyIdx(j) = 2 * i + 1;
                        spatialDim += vPolytopes[2 * i + 1].cols();
                    }
                    hPolyIdx(j) = i;
                }
            }

            flatmap.reset(physicalPm(0), physicalPm(1), physicalPm(2),
                          physicalPm(3), physicalPm(4), physicalPm(5));

            // Setup for MINCO_S3NU, FlatnessMap, and L-BFGS solver
            minco.setConditions(initialPVA, terminalPVA, pieceN);

            // Allocate temp variables
            points.resize(3, pieceN - 1);
            times.resize(pieceN);
            gradByPoints.resize(3, pieceN - 1);
            gradByTimes.resize(pieceN);
            partialGradByCoeffs.resize(6 * pieceN, 3);
            partialGradByTimes.resize(pieceN);

            auto initialYawPV = convertYaw(initialRYawPV);
            auto terminalYawPV = convertYaw(terminalRYawPV);

            initialYawPV *= getRfunction(0, yawPm);
            terminalYawPV *= getRfunction(pieceN, yawPm);

            // Subdivision adds spline knots inside each corridor. Interpolate
            // their references along the shortest angular arc.
            real_yaw_points.resize(pieceN - 1);
            yawTimeSeed.resize(pieceN);
            for (int i = 0, j = 0; i < polyN; ++i)
            {
                const double from = i == 0 ? initialRYawPV(0) : realYawWPs(i - 1);
                const double step = turns(i) / pieceIdx(i);
                for (int k = 1; k <= pieceIdx(i); ++k, ++j)
                {
                    yawTimeSeed(j) = std::abs(step) / magnitudeBd(6);
                    if (j < yawDim) real_yaw_points(j) = from + step * k;
                }
            }
            if (!initialYawPV.allFinite() || !terminalYawPV.allFinite()) return false;
            yaw_minco.setConditions(initialYawPV, terminalYawPV, pieceN);
            ready = true;
            return true;
        }

        inline double optimize(Trajectory<5> &traj,
                               Trajectory<3> &yaw_traj,
                               const double &relCostTol)
        {
            traj.clear();
            yaw_traj.clear();
            if (!ready || !std::isfinite(relCostTol) || relCostTol <= 0.0)
            {
                return INFINITY;
            }
            Eigen::VectorXd x(temporalDim + spatialDim + yawDim);
            Eigen::Map<Eigen::VectorXd> tau(x.data(), temporalDim);
            Eigen::Map<Eigen::VectorXd> xi(x.data() + temporalDim, spatialDim);
            Eigen::Map<Eigen::VectorXd> yaw_xi(x.data() + temporalDim + spatialDim, yawDim);
            initializePieces();
            // For rest-to-rest motion the minimum jerk cost is 720 L²/T⁵.
            // Balance it against rho*T before letting L-BFGS redistribute time.
            if (rho > 0.0)
            {
                const double length = (shortPath.rightCols(polyN) - shortPath.leftCols(polyN)).colwise().norm().sum();
                const double duration = std::pow(3600.0 * length * length / rho, 1.0 / 6.0);
                if (duration > times.sum()) times *= duration / times.sum();
            }
            tau = times.unaryExpr(&timeCoordinate);
            fitWaypoints(xi);
            yaw_xi = real_yaw_points;

            double minCostFunctional;
            lbfgs_params.mem_size = std::min<int>(32, x.size());
            lbfgs_params.past = 3;
            lbfgs_params.min_step = 1.0e-32;
            lbfgs_params.delta = relCostTol;
            lbfgs_params.max_iterations = 200;

            int ret = lbfgs::lbfgs_optimize(x,
                                            minCostFunctional,
                                            &GCOPTER_YAW_PolytopeSFC::costFunctional,
                                            nullptr,
                                            nullptr,
                                            this,
                                            lbfgs_params);

            if (ret < 0 || !std::isfinite(minCostFunctional) || !x.allFinite())
                return INFINITY;

            times = tau.unaryExpr(&duration);
            if (!times.allFinite() || (times.array() <= 0.0).any()) return INFINITY;
            if (!updatePoints(xi)) return INFINITY;
            forwardYaw(yaw_xi, yaw_points, yawPm);
            if (!yaw_points.allFinite()) return INFINITY;
            minco.setParameters(points, times);
            yaw_minco.setParameters(yaw_points, times);
            if (!minco.getCoeffs().allFinite() || !yaw_minco.getCoeffs().allFinite())
                return INFINITY;
            for (int i = 0; i < pieceN; ++i)
            {
                const auto c = yaw_minco.getCoeffs().block<4, 2>(4 * i, 0);
                const double t = times(i);
                const Eigen::Vector2d a = c.row(0).transpose();
                const Eigen::Vector2d b = a + t / 3 * c.row(1).transpose();
                const Eigen::Vector2d d = 2 * b - a + t * t / 3 * c.row(2).transpose();
                const Eigen::Vector2d e = c.transpose() * Eigen::Vector4d(1, t, t*t, t*t*t);
                if (!avoidsOrigin(a, b, d, e)) return INFINITY;
            }
            minco.getTrajectory(traj);
            yaw_minco.getTrajectory(yaw_traj);
            return minCostFunctional;
        }
    };

}

#endif
