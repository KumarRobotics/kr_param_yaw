#pragma once

#include <chrono>
#include <random>
#include "yaw_planner/planner.hpp"
#include "yaw_planner/visualizer.hpp"

class plannerInterface
{
    OptPlanner planner_;
    int problemMode;
    bool useYaw;
    std::mt19937 random_{std::random_device{}()};

    template <typename Map>
    void sampleWaypoints(planInput &input, const Map &map)
    {
        const Eigen::Vector3d start = input.iniState.col(0);
        const Eigen::Vector3d goal = input.finState.col(0);
        const double distance = (goal - start).norm();
        const int limit = std::max(1, static_cast<int>(std::ceil(distance / 2.0)));
        const int count = std::uniform_int_distribution<int>(1, limit)(random_);
        std::uniform_real_distribution<double> offset(-0.2 * distance, 0.2 * distance);
        std::uniform_real_distribution<double> altitude(std::min(start.z(), goal.z()),
                                                        std::max(start.z(), goal.z()));
        std::uniform_real_distribution<double> heading(-M_PI, M_PI);
        Eigen::Vector3d last = start;
        for (int attempt = 0; attempt < 50 && input.route.size() < static_cast<size_t>(count); ++attempt)
        {
            Eigen::Vector3d point;
            point.x() = last.x() + offset(random_);
            point.y() = last.y() + offset(random_);
            point.z() = altitude(random_);
            if (map.query(point)) continue;
            input.route.push_back(point);
            if (useYaw) input.yawRoute.push_back(heading(random_));
            last = point;
        }
        visualizer.visualizeRoute(input.route, input.yawRoute);
        input.route.insert(input.route.begin(), start);
        input.route.push_back(goal);
    }

public:
    Visualizer visualizer;
    double dilateRadius;

    explicit plannerInterface(ros::NodeHandle &nh) : planner_(nh), visualizer(nh)
    {
        if (!nh.getParam("ProblemMode", problemMode) || !nh.getParam("UseYaw", useYaw) ||
            !nh.getParam("DilateRadius", dilateRadius) || !std::isfinite(dilateRadius) ||
            dilateRadius < 0 || problemMode < 0 || problemMode > 1)
            throw std::invalid_argument("Expected ProblemMode 0 or 1, UseYaw and a nonnegative DilateRadius");
    }

    template <typename Map>
    bool planInterface(const std::vector<Eigen::Vector3d> &goals,
                       const std::vector<double> &headings, Map &map)
    {
        if (goals.size() != 2 || headings.size() != 2 || !goals[0].allFinite() ||
            !goals[1].allFinite() || !std::isfinite(headings[0]) || !std::isfinite(headings[1]))
            return false;

        visualizer.clearAll();
        const auto start = std::chrono::steady_clock::now();
        planInput input;
        input.iniState = Eigen::Matrix3d::Zero();
        input.finState = Eigen::Matrix3d::Zero();
        input.iniState.col(0) = goals.front();
        input.finState.col(0) = goals.back();
        input.iniYaws << headings.front(), 0.0;
        input.finYaws << headings.back(), 0.0;
        if (problemMode == 1) sampleWaypoints(input, map);

        const bool success = planner_.plan(input, map, useYaw);
        if (success)
        {
            const auto &position = planner_.positionTrajectory();
            if (useYaw)
            {
                const auto &yaw = planner_.yawTrajectory();
                visualizer.pubTraj(position, yaw);
                visualizer.visualizeYaw(position, yaw, planner_.getPhysicalParams());
                if (problemMode == 0) visualizer.visualizeRoute(input.route, input.yawRoute);
            }
            visualizer.visualizeTrajectory(position);
        }
        if (!input.coll_free_route.empty() && (success || problemMode == 1))
            visualizer.visualizePath(input.coll_free_route);
        const auto &corridors = planner_.corridors();
        if (!corridors.empty()) visualizer.visualizePolytope(corridors);

        const double ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start).count();
        if (success)
            ROS_INFO("Plan succeeded | route=%zu yaw_refs=%zu corridors=%zu time=%.1f ms",
                     input.coll_free_route.size(), input.yawRoute.size(), corridors.size(), ms);
        else
            ROS_WARN("Plan failed | time=%.1f ms", ms);
        return success;
    }
};
