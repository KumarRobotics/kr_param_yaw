#pragma once

#include <Eigen/Core>
#include <cmath>
#include <algorithm>

namespace yaw_planner
{
    // Squared coordinates give nonnegative barycentric weights. Dividing by
    // their sum keeps every waypoint inside the convex hull of its vertices.
    struct Waypoint
    {
        static bool evaluate(const Eigen::Matrix3Xd &vertices,
                             Eigen::Ref<const Eigen::VectorXd> q,
                             Eigen::Ref<Eigen::Vector3d> point)
        {
            const double sum = q.squaredNorm();
            if (!(sum > 0.0) || !std::isfinite(sum)) return false;
            point.noalias() = vertices * (q.array().square() / sum).matrix();
            return point.allFinite();
        }

        // dp/dq_i = 2 q_i (vertex_i - p) / sum(q^2). The cubic penalty
        // discourages growth of the otherwise arbitrary scale of q.
        static double differentiate(const Eigen::Matrix3Xd &vertices,
                                    Eigen::Ref<const Eigen::VectorXd> q,
                                    const Eigen::Vector3d &point,
                                    const Eigen::Vector3d &force,
                                    Eigen::Ref<Eigen::VectorXd> gradient)
        {
            const double sum = q.squaredNorm();
            const double excess = std::max(0.0, sum - 1.0);
            gradient.array() = 2.0 * q.array() *
                (((vertices.transpose() * force).array() - point.dot(force)) / sum +
                 3.0 * excess * excess);
            return excess * excess * excess;
        }
    };
}
