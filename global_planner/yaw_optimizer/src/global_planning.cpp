
#include <ros/ros.h>
#include <ros/console.h>
#include <cmath>
#include <limits>
#include <string>
#include <vector>
#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/PointCloud2.h>
#include <random>


#include <cstring>
#include <array>
#include <algorithm>
#include <stdexcept>
#include <yaw_planner/planner_interface.hpp>

class PlannerMap : public voxel_map::VoxelMap
{
    std::vector<Eigen::Vector3d> occupied;

public:
    using voxel_map::VoxelMap::VoxelMap;

    bool contains(const Eigen::Vector3d &point) const
    {
        return (point.array() >= getOrigin().array()).all() &&
               (point.array() < getCorner().array()).all();
    }

    bool query(const Eigen::Vector3d &point) const
    {
        return !contains(point) || VoxelMap::query(point);
    }

    void addObstacle(const Eigen::Vector3d &point, bool inflate)
    {
        if (!contains(point)) return;
        // GCOPTER only populates its surface list during positive dilation.
        if (!inflate && !query(point)) occupied.push_back(posI2D(posD2I(point)));
        setOccupied(point);
    }

    void getSurf(std::vector<Eigen::Vector3d> &points) const
    {
        VoxelMap::getSurf(points);
        points.insert(points.end(), occupied.begin(), occupied.end());
    }
};

class PlannerServer
{
private:
    ros::NodeHandle nh;
    ros::Subscriber mapSub, targetSub;

    bool mapInitialized;
    PlannerMap voxelMap;
    std::vector<Eigen::Vector3d> startGoal;
    std::vector<double> startGoalYaw;

    std::string mapTopic, targetTopic;

    double voxelWidth;
    std::vector<double> mapBound;

    int problemSize;

public:

    plannerInterface planner_interface;

public:
    PlannerServer(ros::NodeHandle &nh_, ros::NodeHandle &nh_private)
        : nh(nh_),
          mapInitialized(false),
          planner_interface(nh_private)
    {

        if (!nh_private.getParam("MapTopic", mapTopic) ||
            !nh_private.getParam("TargetTopic", targetTopic) ||
            !nh_private.getParam("VoxelWidth", voxelWidth) ||
            !nh_private.getParam("MapBound", mapBound) || mapBound.size() != 6 ||
            !std::isfinite(voxelWidth) || voxelWidth <= 0.0)
            throw std::invalid_argument("MapTopic, TargetTopic, positive VoxelWidth and six MapBound values are required");
        nh_private.param("problemSize", problemSize, 0);
        if (problemSize < 0) throw std::invalid_argument("problemSize must be nonnegative");
        Eigen::Vector3i xyz;
        int count = 1;
        for (int i = 0; i < 3; ++i)
        {
            const double cells = std::floor((mapBound[2*i+1] - mapBound[2*i]) / voxelWidth);
            // GCOPTER stores the voxel count and strides in signed integers.
            if (!std::isfinite(cells) || cells < 1 || cells > std::numeric_limits<int>::max() / count)
                throw std::invalid_argument("Invalid map bounds or too many voxels");
            xyz(i) = static_cast<int>(cells);
            count *= xyz(i);
        }
        if (2 * planner_interface.dilateRadius >= xyz.z() * voxelWidth)
            throw std::invalid_argument("DilateRadius leaves no usable altitude");

        const Eigen::Vector3d offset(mapBound[0], mapBound[2], mapBound[4]);

        voxelMap = PlannerMap(xyz, offset, voxelWidth);

        mapSub = nh.subscribe(mapTopic, 1, &PlannerServer::mapCallBack, this,
                              ros::TransportHints().tcpNoDelay());

        targetSub = nh.subscribe(targetTopic, 1, &PlannerServer::targetCallBack, this,
                                 ros::TransportHints().tcpNoDelay());

    }

    inline void mapCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg)
    {
        if (!mapInitialized)
        {
            if (msg->point_step == 0 || msg->width == 0 || msg->height == 0) return;
            std::array<uint32_t, 3> offsets;
            const std::array<std::string, 3> names{{"x", "y", "z"}};
            for (size_t axis = 0; axis < names.size(); ++axis)
            {
                bool found = false;
                for (const auto &field : msg->fields)
                    if (field.name == names[axis] && field.datatype == sensor_msgs::PointField::FLOAT32 &&
                        field.count == 1 && static_cast<uint64_t>(field.offset) + sizeof(float) <= msg->point_step)
                    {
                        offsets[axis] = field.offset;
                        found = true;
                        break;
                    }
                if (!found) { ROS_WARN("Ignoring a cloud without valid XYZ fields"); return; }
            }
            if (msg->row_step < static_cast<uint64_t>(msg->width) * msg->point_step ||
                msg->data.size() < static_cast<uint64_t>(msg->row_step) * msg->height)
            {
                ROS_WARN("Ignoring malformed XYZ point cloud");
                return;
            }
            const uint16_t endianProbe = 1;
            const bool hostBigEndian = *reinterpret_cast<const uint8_t *>(&endianProbe) == 0;
            bool hasFinitePoint = false;
            for (uint32_t row = 0; row < msg->height; ++row)
                for (uint32_t column = 0; column < msg->width; ++column)
                {
                    const size_t base = static_cast<size_t>(row) * msg->row_step +
                                        static_cast<size_t>(column) * msg->point_step;
                    Eigen::Vector3d point;
                    for (size_t axis = 0; axis < offsets.size(); ++axis)
                    {
                        std::array<uint8_t, sizeof(float)> bytes;
                        std::memcpy(bytes.data(), msg->data.data() + base + offsets[axis], sizeof(float));
                        if (msg->is_bigendian != hostBigEndian) std::reverse(bytes.begin(), bytes.end());
                        float value;
                        std::memcpy(&value, bytes.data(), sizeof(value));
                        point(axis) = value;
                    }
                    if (!point.allFinite()) continue;
                    hasFinitePoint = true;
                    voxelMap.addObstacle(point, planner_interface.dilateRadius > 0);
                }
            if (!hasFinitePoint) return;
            voxelMap.dilate(std::ceil(planner_interface.dilateRadius / voxelMap.getScale()));
            mapInitialized = true;
            mapSub.shutdown();  // This planner uses a single static map.

        }
    }

    inline void targetCallBack(const geometry_msgs::PoseStamped::ConstPtr &msg)
    {
        if (!std::isfinite(msg->pose.position.x) || !std::isfinite(msg->pose.position.y) ||
            !std::isfinite(msg->pose.orientation.x) || !std::isfinite(msg->pose.orientation.y) ||
            !std::isfinite(msg->pose.orientation.z) || !std::isfinite(msg->pose.orientation.w)) return;
        if (mapInitialized)
        {
            if(problemSize == 0)
            {

                if (startGoal.size() >= 2)
                {
                    startGoal.clear();
                    startGoalYaw.clear();
                }
                Eigen::Quaterniond q(msg->pose.orientation.w, msg->pose.orientation.x,
                                     msg->pose.orientation.y, msg->pose.orientation.z);
                if (!std::isfinite(q.norm()) || q.norm() < 1.0e-12) return;
                q.normalize();
                const double margin = std::max(planner_interface.dilateRadius, 0.5 * voxelWidth);
                const double zGoal = mapBound[4] + margin + std::abs(q.z()) *
                    (voxelMap.getCorner().z() - mapBound[4] - 2 * margin);
                const Eigen::Vector3d goal(msg->pose.position.x, msg->pose.position.y, zGoal);
                if (voxelMap.query(goal) == 0)
                {
                    double yaw = std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                                            1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));

                    ROS_DEBUG("Selected yaw=%.3f rad", yaw);

                    startGoal.emplace_back(goal);
                    startGoalYaw.emplace_back(yaw);

                    planner_interface.visualizer.visualizeStartGoalWithYaw(goal, yaw, startGoal.size() - 1);
                }
                else
                {
                    ROS_WARN("Selected position is occupied or outside the map");
                }

                if (startGoal.size() == 2)
                {
                    planner_interface.planInterface(startGoal, startGoalYaw, voxelMap);
                    startGoal.clear();
                    startGoalYaw.clear();
                }
            }else
            {

                //randomly generate start and goal
                std::uniform_real_distribution<double> rand_x_, rand_y_, rand_z_;
                std::uniform_real_distribution<double> rand_yaw_;
                rand_yaw_ = std::uniform_real_distribution<double>(-M_PI, M_PI);
                rand_x_ = std::uniform_real_distribution<double>(mapBound[0], mapBound[1]);
                rand_y_ = std::uniform_real_distribution<double>(mapBound[2], mapBound[3]);
                rand_z_ = std::uniform_real_distribution<double>(mapBound[4], mapBound[5]);
                std::default_random_engine eng(10);

                int total_max_try = 0, success = 0;
                while (total_max_try < problemSize)
                {
                    int max_try = 0;
                    while (startGoal.size() < 2 && max_try < 20)
                    {
                        ++max_try;
                        Eigen::Vector3d goal;
                        goal(0) = rand_x_(eng);
                        goal(1) = rand_y_(eng);
                        goal(2) = rand_z_(eng);

                        //if too close just skip
                        if (startGoal.size() == 1)
                        {
                            if ((goal - startGoal[0]).norm() < 5.0 ||
                                (goal - startGoal[0]).norm() > 30.0)
                            {
                                continue;
                            }
                        }

                        if (voxelMap.query(goal) == 0)
                        {
                            planner_interface.visualizer.visualizeStartGoal(goal, 0.1, startGoal.size());
                            startGoal.emplace_back(goal);
                            double yaw = rand_yaw_(eng);
                            startGoalYaw.emplace_back(yaw);
                        }

                    }

                    bool result = startGoal.size() == 2 &&
                                  planner_interface.planInterface(startGoal, startGoalYaw, voxelMap);
                    startGoal.clear();
                    startGoalYaw.clear();
                    if (result)
                    {
                        success += 1;
                    }
                    total_max_try += 1;

                }

                ROS_INFO("Random trials: %d/%d succeeded", success, total_max_try);

            }

        }
        return;
    }

};

int main(int argc, char **argv)
{
    ros::init(argc, argv, "global_planning_node");
    ros::NodeHandle nh_;
    ros::NodeHandle nh_private("~");

    try
    {
        PlannerServer planner_server_utils(nh_, nh_private);
        ros::spin();
    }
    catch (const std::exception &error)
    {
        ROS_FATAL("Planner initialization failed: %s", error.what());
        return 1;
    }
    return 0;
}
