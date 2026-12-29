#pragma once

#include <cmath>
#include <iostream>
#include <string>
#include <vector>
#include <iterator>
#include <stdexcept>
#include <utils/yaw_optimizer.hpp>
#include <utils/corridor_utils.hpp>

#include "gcopter/trajectory.hpp"
#include "gcopter/gcopter.hpp"
#include "gcopter/firi.hpp"
#include "gcopter/flatness.hpp"
#include "gcopter/voxel_map.hpp"
#include "gcopter/sfc_gen.hpp"
#include "gcopter/geo_utils.hpp"
#include <ros/ros.h>
#include <ros/console.h>

struct planInput
{
    Eigen::MatrixXd iniState;
    Eigen::MatrixXd finState;
    Eigen::Vector2d iniYaws;
    Eigen::Vector2d finYaws;
    std::vector<Eigen::Vector3d> route;
    std::vector<Eigen::Vector3d> coll_free_route;
    std::vector<double> yawRoute;
};

struct OptConfig
{
    double maxVelMag;
    double maxBdrMag;
    double maxTiltAngle;
    double minThrust;
    double maxThrust;
    double vehicleMass;
    double gravAcc;
    double horizDrag;
    double vertDrag;
    double parasDrag;
    double speedEps;
    double weightT, timeoutRRT;
    std::vector<double> chiVec;
    double smoothingEps;
    int integralIntervs;
    double relCostTol;

    OptConfig(const ros::NodeHandle &nh_priv)
    {
        if (!nh_priv.getParam("MaxVelMag", maxVelMag)) throw std::invalid_argument("Missing planner parameter: " + std::string("MaxVelMag"));
        if (!nh_priv.getParam("MaxBdrMag", maxBdrMag)) throw std::invalid_argument("Missing planner parameter: " + std::string("MaxBdrMag"));
        if (!nh_priv.getParam("MaxTiltAngle", maxTiltAngle)) throw std::invalid_argument("Missing planner parameter: " + std::string("MaxTiltAngle"));
        if (!nh_priv.getParam("MinThrust", minThrust)) throw std::invalid_argument("Missing planner parameter: " + std::string("MinThrust"));
        if (!nh_priv.getParam("MaxThrust", maxThrust)) throw std::invalid_argument("Missing planner parameter: " + std::string("MaxThrust"));
        if (!nh_priv.getParam("VehicleMass", vehicleMass)) throw std::invalid_argument("Missing planner parameter: " + std::string("VehicleMass"));
        if (!nh_priv.getParam("GravAcc", gravAcc)) throw std::invalid_argument("Missing planner parameter: " + std::string("GravAcc"));
        if (!nh_priv.getParam("HorizDrag", horizDrag)) throw std::invalid_argument("Missing planner parameter: " + std::string("HorizDrag"));
        if (!nh_priv.getParam("VertDrag", vertDrag)) throw std::invalid_argument("Missing planner parameter: " + std::string("VertDrag"));
        if (!nh_priv.getParam("ParasDrag", parasDrag)) throw std::invalid_argument("Missing planner parameter: " + std::string("ParasDrag"));
        if (!nh_priv.getParam("SpeedEps", speedEps)) throw std::invalid_argument("Missing planner parameter: " + std::string("SpeedEps"));
        if (!nh_priv.getParam("WeightT", weightT)) throw std::invalid_argument("Missing planner parameter: " + std::string("WeightT"));
        if (!nh_priv.getParam("ChiVec", chiVec)) throw std::invalid_argument("Missing planner parameter: " + std::string("ChiVec"));
        if (!nh_priv.getParam("SmoothingEps", smoothingEps)) throw std::invalid_argument("Missing planner parameter: " + std::string("SmoothingEps"));
        if (!nh_priv.getParam("IntegralIntervs", integralIntervs)) throw std::invalid_argument("Missing planner parameter: " + std::string("IntegralIntervs"));
        if (!nh_priv.getParam("RelCostTol", relCostTol)) throw std::invalid_argument("Missing planner parameter: " + std::string("RelCostTol"));
        nh_priv.param("TimeoutRRT", timeoutRRT, 0.01);
        if (!std::isfinite(smoothingEps) || !std::isfinite(relCostTol) ||
            !std::isfinite(timeoutRRT) || timeoutRRT <= 0 || chiVec.size() != 5 || integralIntervs <= 0 ||
            !std::isfinite(maxVelMag) || maxVelMag <= 0 || smoothingEps <= 0 || relCostTol <= 0)
        {
            throw std::invalid_argument("Planner requires five penalty weights and positive resolution and limits");
        }
    }
};

class OptPlanner
{
private:
    OptConfig Optconfig;

    Trajectory<5> jerk_traj;
    Trajectory<3> yaw_traj;

    Eigen::VectorXd magnitudeBounds, penaltyWeights, physicalParams, yawParams;
    int quadratureRes;
    std::vector<Eigen::MatrixX4d> hPolys;

    Eigen::Matrix3Xd waypointPath_;
    std::vector<int> routeCorridorCounts_;

    double MaxYawDevi, MaxYawRate;
public:
    OptPlanner(ros::NodeHandle &nh_private)
    : Optconfig(OptConfig(nh_private))
    {
        if (!nh_private.getParam("MaxYawRate", MaxYawRate)) throw std::invalid_argument("Missing planner parameter: " + std::string("MaxYawRate"));
        if (!nh_private.getParam("MaxYawDevi", MaxYawDevi)) throw std::invalid_argument("Missing planner parameter: " + std::string("MaxYawDevi"));

        yawParams.resize(2);
        nh_private.param("YawRk", yawParams(0), 0.2);
        nh_private.param("YawRb", yawParams(1), 1.0);

        /***set up params***/
        quadratureRes = Optconfig.integralIntervs;

        magnitudeBounds.resize(7);
        magnitudeBounds(0) = Optconfig.maxVelMag;
        magnitudeBounds(1) = Optconfig.maxBdrMag;
        magnitudeBounds(2) = Optconfig.maxTiltAngle;
        magnitudeBounds(3) = Optconfig.minThrust;
        magnitudeBounds(4) = Optconfig.maxThrust;
        magnitudeBounds(5) = MaxYawDevi;
        magnitudeBounds(6) = MaxYawRate;

        penaltyWeights.resize(5);
        physicalParams.resize(6);
        penaltyWeights(0) = (Optconfig.chiVec)[0];
        penaltyWeights(1) = (Optconfig.chiVec)[1];
        penaltyWeights(2) = (Optconfig.chiVec)[2];
        penaltyWeights(3) = (Optconfig.chiVec)[3];
        penaltyWeights(4) = (Optconfig.chiVec)[4];
        physicalParams(0) = Optconfig.vehicleMass;
        physicalParams(1) = Optconfig.gravAcc;
        physicalParams(2) = Optconfig.horizDrag;
        physicalParams(3) = Optconfig.vertDrag;
        physicalParams(4) = Optconfig.parasDrag;
        physicalParams(5) = Optconfig.speedEps;

    }

    const Trajectory<5> &positionTrajectory() const { return jerk_traj; }
    const Trajectory<3> &yawTrajectory() const { return yaw_traj; }
    const Eigen::VectorXd &getPhysicalParams() const { return physicalParams; }
    const std::vector<Eigen::MatrixX4d> &corridors() const { return hPolys; }

    template <typename Map>
    bool plan(planInput &input, Map &mapPtr, bool useYaw)
    {
        jerk_traj.clear();
        yaw_traj.clear();
        hPolys.clear();
        waypointPath_.resize(3, 0);
        if (input.iniState.rows() != 3 || input.iniState.cols() != 3 ||
            input.finState.rows() != 3 || input.finState.cols() != 3 ||
            !input.iniState.allFinite() || !input.finState.allFinite() ||
            !input.iniYaws.allFinite() || !input.finYaws.allFinite()) return false;
        for (const auto &point : input.route) if (!point.allFinite()) return false;
        for (const double yaw : input.yawRoute) if (!std::isfinite(yaw)) return false;
        input.coll_free_route.clear();
        if (!input.route.empty())
        {
            if (!traversePathPlan(input.iniState, input.finState, input.route,
                                  input.coll_free_route, mapPtr)) return false;
        }
        else if (!pathPlan(input.iniState, input.finState, input.coll_free_route, mapPtr))
        {
            return false;
        }

        if (!useYaw) return optimizePos(input.iniState, input.finState, hPolys);

        Eigen::VectorXd yawWpts(hPolys.size() - 1);
        if (input.yawRoute.empty())
        {
            const double turn = std::remainder(input.finYaws(0) - input.iniYaws(0), 2.0 * M_PI);
            for (int i = 0; i < yawWpts.size(); ++i)
                yawWpts(i) = input.iniYaws(0) + turn * (i + 1) / hPolys.size();
        }
        else if (!input.route.empty() && (input.yawRoute.size() + 2 == input.route.size() ||
                                         input.yawRoute.size() == input.route.size()))
        {
            // Each route edge can produce several corridors. Add references at
            // every corridor transition, retaining the requested route headings.
            std::vector<double> routeYaws = input.yawRoute;
            if (routeYaws.size() + 2 == input.route.size())
            {
                routeYaws.insert(routeYaws.begin(), input.iniYaws(0));
                routeYaws.push_back(input.finYaws(0));
            }
            for (int edge = 0, j = 0; edge < static_cast<int>(routeCorridorCounts_.size()); ++edge)
            {
                const double delta = std::remainder(routeYaws[edge + 1] - routeYaws[edge], 2.0 * M_PI);
                for (int k = 1; k <= routeCorridorCounts_[edge] && j < yawWpts.size(); ++k, ++j)
                    yawWpts(j) = routeYaws[edge] + delta * k / routeCorridorCounts_[edge];
            }
        }
        else if (input.yawRoute.size() == static_cast<size_t>(yawWpts.size()))
        {
            for (int i = 0; i < yawWpts.size(); ++i) yawWpts(i) = input.yawRoute[i];
        }
        else
        {
            ROS_WARN("Yaw references must match route waypoints or corridor transitions");
            return false;
        }

        bool success = optimizePosYaw(input.iniState,
                                      input.finState,
                                      input.iniYaws,
                                      input.finYaws,
                                      yawWpts,
                                      hPolys);

        if (success)
        {
            input.route.clear();
            input.yawRoute.clear();
            for (int i = 0; i < waypointPath_.cols(); ++i)
            {
                input.route.push_back(waypointPath_.col(i));
                input.yawRoute.push_back(i == 0 ? input.iniYaws(0) :
                                        i == waypointPath_.cols() - 1 ? input.finYaws(0) : yawWpts(i - 1));
            }
        }

        return success;
    }

    // given start and end states, plan the path and optimize the trajectory
    template <typename Map>
    inline bool pathPlan(Eigen::MatrixXd& iniState,
                         Eigen::MatrixXd& finState,
                         std::vector<Eigen::Vector3d> &route,
                         Map &mapPtr)
    {
        if (route.empty())
        {
            sfc_gen::planPath(iniState.col(0),
                                finState.col(0),
                                mapPtr.getOrigin(),
                                mapPtr.getCorner(),
                                &mapPtr, Optconfig.timeoutRRT,
                                route);
            // OMPL can return an approximate path after a timeout.
            if (route.size() < 2 || (route.back() - finState.col(0)).norm() > 1e-6)
            {
                ROS_DEBUG("Search did not reach the goal");
                return false;
            }
        }
        ROS_DEBUG_STREAM("route.size(): " << route.size());
        finState.col(0) = route.back();

        /* corridor generation */
        std::vector<Eigen::Vector3d> pc;
        mapPtr.getSurf(pc);

        if (!yaw_planner::buildCorridor(route, pc, mapPtr.getOrigin(),
                                        mapPtr.getCorner(), hPolys)) return false;

        ROS_DEBUG_STREAM("hPolys.size(): " << hPolys.size());

        return !hPolys.empty();
    }

    //given a route, plan a collision-free path
    template <typename Map>
    inline bool traversePathPlan(Eigen::MatrixXd& iniState,
                                 Eigen::MatrixXd& finState,
                                 std::vector<Eigen::Vector3d> &route,
                                 std::vector<Eigen::Vector3d> &coll_free_route,
                                 Map &mapPtr)
    {

        //route should be given
        if(route.size() < 2)
        {
            return false;
        }

        coll_free_route.clear();
        hPolys.clear();
        routeCorridorCounts_.clear();
        std::vector<Eigen::Vector3d> local_route;
        std::vector<Eigen::MatrixX4d> local_hPolys;
        std::vector<Eigen::Vector3d> pc;

        mapPtr.getSurf(pc); /* corridor generation */

        for (int i = 0; i < route.size()-1; i++)
        {
            local_route.clear();
            sfc_gen::planPath(route[i], route[i+1],
                              mapPtr.getOrigin(),
                              mapPtr.getCorner(),
                              &mapPtr, Optconfig.timeoutRRT,
                              local_route);

            if (local_route.size() < 2 || (local_route.back() - route[i+1]).norm() > 1e-6)
            {
                ROS_DEBUG("Search did not reach waypoint %d", i + 1);
                return false;
            }

            if (coll_free_route.size() > 0)
            {
                coll_free_route.pop_back(); // remove the last point
            }
            coll_free_route.insert(coll_free_route.end(), local_route.begin(), local_route.end());

            if (!yaw_planner::buildCorridor(local_route, pc, mapPtr.getOrigin(),
                                            mapPtr.getCorner(), local_hPolys)) return false;
            routeCorridorCounts_.push_back(local_hPolys.size());

            ROS_DEBUG_STREAM(" local_hPolys.size(): " << local_hPolys.size());

            hPolys.insert(hPolys.end(), std::make_move_iterator(local_hPolys.begin()),
                          std::make_move_iterator(local_hPolys.end()));
        }

        if (coll_free_route.empty() || hPolys.empty()) return false;
        finState.col(0) = coll_free_route.back();

        ROS_DEBUG_STREAM("hPolys.size(): " << hPolys.size());
        ROS_DEBUG_STREAM("coll_free_route.size(): " << coll_free_route.size());

        return true;
    }

    // only optimize the positions
    inline bool optimizePos(const Eigen::MatrixXd& iniState,
                             const Eigen::MatrixXd& finState,
                             const std::vector<Eigen::MatrixX4d>& hPolys)
    {
        if (hPolys.empty() || iniState.rows() != 3 || iniState.cols() != 3 ||
            finState.rows() != 3 || finState.cols() != 3 || !iniState.allFinite() || !finState.allFinite()) return false;
        gcopter::GCOPTER_PolytopeSFC optimizer;
        jerk_traj.clear();
        if (!optimizer.setup(Optconfig.weightT, iniState, finState, hPolys, INFINITY,
                             Optconfig.smoothingEps, quadratureRes, magnitudeBounds,
                             penaltyWeights, physicalParams)) return false;
        const double cost = optimizer.optimize(jerk_traj, Optconfig.relCostTol);
        return std::isfinite(cost) && jerk_traj.getPieceNum() > 0;
    }

    // optimize the positions and yaws
    inline bool optimizePosYaw(const Eigen::MatrixXd& iniState,
                               const Eigen::MatrixXd& finState,
                               const Eigen::Vector2d& iniYaws,
                               const Eigen::Vector2d& finYaws,
                               const Eigen::VectorXd& yawWpts,
                               const std::vector<Eigen::MatrixX4d>& hPolys)
    {
        gcopter::GCOPTER_YAW_PolytopeSFC gcopter;
        if (!gcopter.setup(Optconfig.weightT, iniState, finState, iniYaws, finYaws,
                           yawWpts, hPolys, INFINITY, Optconfig.smoothingEps, quadratureRes,
                           magnitudeBounds, penaltyWeights, physicalParams, yawParams))
            return false;

        const double cost = gcopter.optimize(jerk_traj, yaw_traj, Optconfig.relCostTol);
        if (!std::isfinite(cost)) return false;
        waypointPath_ = gcopter.getshortPath();
        return true;
    }
};
