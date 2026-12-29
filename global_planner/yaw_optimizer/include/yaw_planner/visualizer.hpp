#pragma once

#include "gcopter/trajectory.hpp"
#include "gcopter/quickhull.hpp"
#include "gcopter/geo_utils.hpp"
#include "gcopter/flatness.hpp"

#include <cmath>

#include <ros/ros.h>
#include <geometry_msgs/Point.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <kr_traj_msgs/PolyTrajByCoeffs.h>

class Visualizer
{
  private:
    static geometry_msgs::Point point(const Eigen::Vector3d &p)
    {
        geometry_msgs::Point result;
        result.x = p.x();
        result.y = p.y();
        result.z = p.z();
        return result;
    }

    ros::Publisher routePub;
    ros::Publisher wayPointsPub;
    ros::Publisher trajectoryPub;
    ros::Publisher meshPub;
    ros::Publisher edgePub;
    ros::Publisher spherePub;
    ros::Publisher yawPub;
    ros::Publisher yawRoutePub;
    ros::Publisher traverseRoutePub;

    std::string frame_id_;

    ros::Publisher trajPlotPub;
    uint32_t nextTrajectoryId_ = 1;

  public:
    explicit Visualizer(ros::NodeHandle &nh)
    {
        routePub = nh.advertise<visualization_msgs::Marker>("/visualizer/route", 10);
        wayPointsPub = nh.advertise<visualization_msgs::Marker>("/visualizer/waypoints", 10);
        trajectoryPub = nh.advertise<visualization_msgs::Marker>("/visualizer/trajectory", 10);
        meshPub = nh.advertise<visualization_msgs::Marker>("/visualizer/mesh", 1000);
        edgePub = nh.advertise<visualization_msgs::Marker>("/visualizer/edge", 1000);
        spherePub = nh.advertise<visualization_msgs::Marker>("/visualizer/spheres", 1000);
        yawPub = nh.advertise<visualization_msgs::MarkerArray>("/visualizer/yaws", 1000);
        yawRoutePub = nh.advertise<visualization_msgs::MarkerArray>("/visualizer/yawroute", 1000);
        traverseRoutePub = nh.advertise<visualization_msgs::Marker>("/visualizer/traverse_route", 1000);

        trajPlotPub = nh.advertise<kr_traj_msgs::PolyTrajByCoeffs>("/traj", 1000);

        nh.param("plan_frame_id", frame_id_, std::string("world"));
    }

    inline void clearAll()
    {
        visualization_msgs::Marker deleteMarker;
        visualization_msgs::MarkerArray deleteArray;

        deleteMarker.id = 0;
        deleteMarker.type = visualization_msgs::Marker::LINE_LIST;
        deleteMarker.header.stamp = ros::Time::now();
        deleteMarker.header.frame_id = frame_id_;
        deleteMarker.action = visualization_msgs::Marker::DELETEALL;
        wayPointsPub.publish(deleteMarker);
        trajectoryPub.publish(deleteMarker);
        meshPub.publish(deleteMarker);
        edgePub.publish(deleteMarker);

        deleteArray.markers.push_back(deleteMarker);
        yawPub.publish(deleteArray);
        yawRoutePub.publish(deleteArray);
        traverseRoutePub.publish(deleteMarker);
        routePub.publish(deleteMarker);
        spherePub.publish(deleteMarker);
    }

    inline void pubTraj(const Trajectory<5> &traj, const Trajectory<3> &yaw_traj)
    {

        if (traj.getPieceNum() == 0 || traj.getPieceNum() != yaw_traj.getPieceNum() ||
            !traj.getDurations().isApprox(yaw_traj.getDurations()))
            return;

        kr_traj_msgs::PolyTrajByCoeffs traj_msg;
        traj_msg.agent_id = 0;
        traj_msg.start_time = ros::Time::now();
        traj_msg.traj_id = nextTrajectoryId_++;
        traj_msg.order = 5;
        traj_msg.dim = 3;

        traj_msg.yaw_order = 3;
        traj_msg.yaw_dim = 2;

        int piece_num = traj.getPieceNum();
        traj_msg.coeff_x.resize(piece_num * (traj_msg.order + 1));
        traj_msg.coeff_y.resize(piece_num * (traj_msg.order + 1));
        traj_msg.coeff_z.resize(piece_num * (traj_msg.order + 1));
        traj_msg.duration.resize(piece_num);

        traj_msg.coeff_yaw_x.resize(piece_num * (traj_msg.yaw_order + 1));
        traj_msg.coeff_yaw_y.resize(piece_num * (traj_msg.yaw_order + 1));

        Eigen::VectorXd times = traj.getDurations();

        for (int i = 0; i < piece_num; i++)
        {
            traj_msg.duration[i] = times[i];

            const auto &coeff = traj[i].getCoeffMat();

            for (int j = 0; j < (traj_msg.order + 1); j++)
            {
                int idx = i * (traj_msg.order + 1) + j;
                traj_msg.coeff_x[idx] = coeff(0, j);
                traj_msg.coeff_y[idx] = coeff(1, j);
                traj_msg.coeff_z[idx] = coeff(2, j);
            }

            const auto &yaw_coeff = yaw_traj[i].getCoeffMat();
            for (int j = 0; j < (traj_msg.yaw_order + 1); j++)
            {
                int idx = i * (traj_msg.yaw_order + 1) + j;
                traj_msg.coeff_yaw_x[idx] = yaw_coeff(0, j);
                traj_msg.coeff_yaw_y[idx] = yaw_coeff(1, j);
            }
        }

        trajPlotPub.publish(traj_msg);
    }

    inline void visualizeRoute(const std::vector<Eigen::Vector3d> &route, const std::vector<double> &yawRoute)
    {
        visualization_msgs::Marker routeMarker, yawMarker;
        visualization_msgs::MarkerArray yawMarkerArray;

        routeMarker.id = 0;
        routeMarker.type = visualization_msgs::Marker::SPHERE_LIST;
        routeMarker.header.stamp = ros::Time::now();
        routeMarker.header.frame_id = frame_id_;
        routeMarker.pose.orientation.w = 1.00;
        routeMarker.action = visualization_msgs::Marker::ADD;
        routeMarker.ns = "traverse_route";
        routeMarker.color.r = 0.20;
        routeMarker.color.g = 0.00;
        routeMarker.color.b = 0.6;
        routeMarker.color.a = 0.9;
        routeMarker.scale.x = 0.6;
        routeMarker.scale.y = 0.6;
        routeMarker.scale.z = 0.6;

        yawMarker = routeMarker;
        yawMarker.type = visualization_msgs::Marker::ARROW;
        yawMarker.action = visualization_msgs::Marker::DELETEALL;
        yawMarkerArray.markers.push_back(yawMarker);
        yawRoutePub.publish(yawMarkerArray);
        yawMarkerArray.markers.clear();

        yawMarker.action = visualization_msgs::Marker::ADD;
        yawMarker.id = 0;
        yawMarker.ns = "yawRoute";
        yawMarker.color.r = 0.40;
        yawMarker.color.g = 0.00;
        yawMarker.color.b = 0.8;
        yawMarker.scale.x = 1.8;
        yawMarker.scale.y = 0.2;
        yawMarker.scale.z = 0.1;

        if (route.empty())
            return;
        for (const auto &p : route)
            routeMarker.points.push_back(point(p));
        traverseRoutePub.publish(routeMarker);
        if (yawRoute.size() != route.size())
            return;
        for (size_t i = 0; i < route.size(); ++i)
        {
            yawMarker.id = i;
            yawMarker.pose.position = routeMarker.points[i];
            yawMarker.pose.orientation.w = std::cos(0.5 * yawRoute[i]);
            yawMarker.pose.orientation.z = std::sin(0.5 * yawRoute[i]);
            yawMarkerArray.markers.push_back(yawMarker);
        }
        yawRoutePub.publish(yawMarkerArray);
    }

    // for collision free route
    inline void visualizePath(const std::vector<Eigen::Vector3d> &route)
    {
        visualization_msgs::Marker routeMarker, sphereMarker;

        routeMarker.id = 0;
        routeMarker.type = visualization_msgs::Marker::LINE_STRIP;
        routeMarker.header.stamp = ros::Time::now();
        routeMarker.header.frame_id = frame_id_;
        routeMarker.pose.orientation.w = 1.00;
        routeMarker.action = visualization_msgs::Marker::ADD;
        routeMarker.ns = "route";
        routeMarker.color.r = 1.0;
        routeMarker.color.g = 0.65;
        routeMarker.color.b = 0.0;
        routeMarker.color.a = 1.0;
        routeMarker.scale.x = 0.07;
        routeMarker.scale.y = 0.07;
        routeMarker.scale.z = 0.02;

        sphereMarker = routeMarker;
        sphereMarker.id = 1000;
        sphereMarker.type = visualization_msgs::Marker::SPHERE_LIST;
        sphereMarker.action = visualization_msgs::Marker::ADD;
        sphereMarker.ns = "route_point";
        sphereMarker.scale.x = 0.15;
        sphereMarker.scale.y = 0.15;
        sphereMarker.scale.z = 0.15;

        if (route.size() < 2)
            return;
        for (const auto &p : route)
            routeMarker.points.push_back(point(p));
        sphereMarker.points = routeMarker.points;
        routePub.publish(routeMarker);
        spherePub.publish(sphereMarker);
    }

    void visualizeTrajectory(const Trajectory<5> &traj)
    {
        if (traj.getPieceNum() == 0 ||
            (!wayPointsPub.getNumSubscribers() && !trajectoryPub.getNumSubscribers()))
            return;
        visualization_msgs::Marker wayPointsMarker, trajMarker;
        wayPointsMarker.header.stamp = ros::Time::now();
        wayPointsMarker.header.frame_id = frame_id_;
        wayPointsMarker.pose.orientation.w = 1.00;
        wayPointsMarker.action = visualization_msgs::Marker::ADD;
        wayPointsMarker.id = -1;
        wayPointsMarker.type = visualization_msgs::Marker::SPHERE_LIST;
        wayPointsMarker.ns = "waypoints";
        wayPointsMarker.color.r = 0.70;
        wayPointsMarker.color.g = 0.00;
        wayPointsMarker.color.b = 0.00;
        wayPointsMarker.color.a = 1.00;
        wayPointsMarker.scale.x = 0.15;
        wayPointsMarker.scale.y = 0.15;
        wayPointsMarker.scale.z = 0.5;

        trajMarker = wayPointsMarker;
        trajMarker.id = 0;
        trajMarker.ns = "trajectory";
        trajMarker.color.r = 0.01;
        trajMarker.color.g = 0.40;
        trajMarker.color.b = 0.00;
        trajMarker.scale.x = 0.18;

        if (wayPointsPub.getNumSubscribers())
        {
            const auto knots = traj.getPositions();
            for (int i = 0; i < knots.cols(); ++i)
                wayPointsMarker.points.push_back(point(knots.col(i)));
            wayPointsPub.publish(wayPointsMarker);
        }
        if (!trajectoryPub.getNumSubscribers())
            return;
        trajMarker.type = visualization_msgs::Marker::LINE_STRIP;
        const double duration = traj.getTotalDuration();
        for (double t = 0.0; t < duration; t += 0.01)
            trajMarker.points.push_back(point(traj.getPos(t)));
        trajMarker.points.push_back(point(traj.getPos(duration)));
        trajectoryPub.publish(trajMarker);
    }

    void visualizeYaw(const Trajectory<5> &traj, const Trajectory<3> &yaw_traj,
                      const Eigen::VectorXd &physical)
    {
        if (!yawPub.getNumSubscribers() || yaw_traj.getPieceNum() == 0 || traj.getPieceNum() == 0)
            return;
        flatness::FlatnessMap flatmap;
        flatmap.reset(physical(0), physical(1), physical(2), physical(3), physical(4), physical(5));
        visualization_msgs::MarkerArray yawMarkerArray;
        visualization_msgs::Marker yawMarker;
        yawMarker.header.stamp = ros::Time::now();
        yawMarker.header.frame_id = frame_id_;
        yawMarker.color.a = 1.0;
        yawMarker.type = visualization_msgs::Marker::ARROW;
        yawMarker.action = visualization_msgs::Marker::DELETEALL;
        yawMarkerArray.markers.push_back(yawMarker);
        yawPub.publish(yawMarkerArray);
        yawMarkerArray.markers.clear();

        yawMarker.action = visualization_msgs::Marker::ADD;
        yawMarker.ns = "yaw";
        yawMarker.color.r = 0.10;
        yawMarker.color.g = 0.60;
        yawMarker.color.b = 0.00;
        yawMarker.scale.x = 0.8;
        yawMarker.scale.y = 0.08;
        yawMarker.scale.z = 0.08;

        const double duration = traj.getTotalDuration();
        int i = 1;
        double thr;
        Eigen::Vector4d quat;
        Eigen::Vector3d omg;
        double T = 0.3;
        for (double t = T; t < duration; t += T)
        {

            Eigen::Vector3d pose = traj.getPos(t);
            Eigen::Vector2d vyaw = yaw_traj.getPos(t).head<2>();
            Eigen::Vector2d vyawvel = yaw_traj.getVel(t).head<2>();
            double yaw = std::atan2(vyaw(1), vyaw(0));
            double yawvel =
                (vyaw(0) * vyawvel(1) - vyaw(1) * vyawvel(0)) / (vyaw(0) * vyaw(0) + vyaw(1) * vyaw(1));

            flatmap.forward(traj.getVel(t), traj.getAcc(t), traj.getJer(t), yaw, yawvel, thr, quat, omg);

            yawMarker.id = i;
            i += 1;
            yawMarker.pose.position.x = pose(0);
            yawMarker.pose.position.y = pose(1);
            yawMarker.pose.position.z = pose(2);
            yawMarker.pose.orientation.w = quat(0);
            yawMarker.pose.orientation.x = quat(1);
            yawMarker.pose.orientation.y = quat(2);
            yawMarker.pose.orientation.z = quat(3);
            yawMarkerArray.markers.push_back(yawMarker);
        }

        yawPub.publish(yawMarkerArray);
    }

    void visualizePolytope(const std::vector<Eigen::MatrixX4d> &hPolys)
    {
        const bool showMesh = meshPub.getNumSubscribers() > 0;
        const bool showEdges = edgePub.getNumSubscribers() > 0;
        if (!showMesh && !showEdges)
            return;

        // RVIZ support tris for visualization
        visualization_msgs::Marker meshMarker, edgeMarker;

        meshMarker.id = 0;
        meshMarker.header.stamp = ros::Time::now();
        meshMarker.header.frame_id = frame_id_;
        meshMarker.pose.orientation.w = 1.00;
        meshMarker.action = visualization_msgs::Marker::ADD;
        meshMarker.type = visualization_msgs::Marker::TRIANGLE_LIST;
        meshMarker.ns = "mesh";
        meshMarker.color.r = 0.00;
        meshMarker.color.g = 0.00;
        meshMarker.color.b = 1.00;
        meshMarker.color.a = 0.15;
        meshMarker.scale.x = 1.0;
        meshMarker.scale.y = 1.0;
        meshMarker.scale.z = 1.0;

        edgeMarker = meshMarker;
        edgeMarker.type = visualization_msgs::Marker::LINE_LIST;
        edgeMarker.ns = "edge";
        edgeMarker.color.r = 0.00;
        edgeMarker.color.g = 1.00;
        edgeMarker.color.b = 1.00;
        edgeMarker.color.a = 1.00;
        edgeMarker.scale.x = 0.02;

        for (const auto &bounds : hPolys)
        {
            Eigen::Matrix3Xd vertices;
            if (!geo_utils::enumerateVs(bounds, vertices) || vertices.cols() < 4 || !vertices.allFinite())
                continue;
            quickhull::QuickHull<double> hull;
            const auto mesh = hull.getConvexHull(vertices.data(), vertices.cols(), false, true);
            const auto &indices = mesh.getIndexBuffer();
            for (size_t i = 0; i + 2 < indices.size(); i += 3)
            {
                for (size_t j = 0; j < 3; ++j)
                {
                    const auto vertex = point(vertices.col(indices[i + j]));
                    if (showMesh)
                        meshMarker.points.push_back(vertex);
                    if (showEdges)
                    {
                        edgeMarker.points.push_back(vertex);
                        edgeMarker.points.push_back(point(vertices.col(indices[i + (j + 1) % 3])));
                    }
                }
            }
        }
        if (showMesh)
            meshPub.publish(meshMarker);
        if (showEdges)
            edgePub.publish(edgeMarker);
    }

    inline void visualizeStartGoalWithYaw(const Eigen::Vector3d &center, const double &yaw, const int sg)
    {
        visualization_msgs::Marker poseMarker, poseDeleter;

        poseMarker.id = sg;
        poseMarker.type = visualization_msgs::Marker::ARROW;
        poseMarker.header.stamp = ros::Time::now();
        poseMarker.header.frame_id = frame_id_;
        poseMarker.pose.orientation.w = 1.00;
        poseMarker.action = visualization_msgs::Marker::ADD;
        poseMarker.ns = "StartGoalWithYaw";
        poseMarker.color.r = 1.00;
        poseMarker.color.g = 0.00;
        poseMarker.color.b = 0.00;
        poseMarker.color.a = 1.00;
        poseMarker.scale.x = 2.0;
        poseMarker.scale.y = 0.2;
        poseMarker.scale.z = 0.1;

        poseDeleter = poseMarker;
        poseDeleter.action = visualization_msgs::Marker::DELETEALL;
        double halfYaw = yaw * 0.5;
        poseMarker.pose.position.x = center(0);
        poseMarker.pose.position.y = center(1);
        poseMarker.pose.position.z = center(2);
        poseMarker.pose.orientation.w = std::cos(halfYaw);
        poseMarker.pose.orientation.x = 0.0;
        poseMarker.pose.orientation.y = 0.0;
        poseMarker.pose.orientation.z = std::sin(halfYaw);

        if (sg == 0)
        {
            spherePub.publish(poseDeleter);
            poseMarker.header.stamp = ros::Time::now();
        }
        spherePub.publish(poseMarker);
    }

    inline void visualizeStartGoal(const Eigen::Vector3d &center, const double &radius, const int sg)
    {
        visualization_msgs::Marker sphereMarkers, sphereDeleter;

        sphereMarkers.id = sg;
        sphereMarkers.type = visualization_msgs::Marker::SPHERE_LIST;
        sphereMarkers.header.stamp = ros::Time::now();
        sphereMarkers.header.frame_id = frame_id_;
        sphereMarkers.pose.orientation.w = 1.00;
        sphereMarkers.action = visualization_msgs::Marker::ADD;
        sphereMarkers.ns = "StartGoal";
        sphereMarkers.color.r = 1.00;
        sphereMarkers.color.g = 0.00;
        sphereMarkers.color.b = 0.00;
        sphereMarkers.color.a = 1.00;
        sphereMarkers.scale.x = radius * 2.0;
        sphereMarkers.scale.y = radius * 2.0;
        sphereMarkers.scale.z = radius * 2.0;

        sphereDeleter = sphereMarkers;
        sphereDeleter.action = visualization_msgs::Marker::DELETEALL;

        geometry_msgs::Point point;
        point.x = center(0);
        point.y = center(1);
        point.z = center(2);
        sphereMarkers.points.push_back(point);

        if (sg == 0)
        {
            spherePub.publish(sphereDeleter);
            sphereMarkers.header.stamp = ros::Time::now();
        }
        spherePub.publish(sphereMarkers);
    }
};
