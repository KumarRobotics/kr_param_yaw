// Adapted from GCOPTER (sfc_gen.hpp). Copyright (c) 2021 Zhepei Wang.
// MIT license and permission notice in yaw_optimizer/LICENSE.GCOPTER.

#pragma once

#include "gcopter/sfc_gen.hpp"
#include <vector>

namespace yaw_planner
{
    // Upstream convexCover reads valid_pc[0] even for obstacle-free segments.
    // Use its lower-level FIRI solver only where there are nearby obstacles.
    inline bool buildCorridor(const std::vector<Eigen::Vector3d> &path,
                              const std::vector<Eigen::Vector3d> &points,
                              const Eigen::Vector3d &lower,
                              const Eigen::Vector3d &upper,
                              std::vector<Eigen::MatrixX4d> &corridor)
    {
        constexpr double progress = 2.0, range = 2.8;
        corridor.clear();
        if (path.size() < 2 || !lower.allFinite() || !upper.allFinite() ||
            (lower.array() >= upper.array()).any()) return false;
        for (const auto &p : path)
            if (!p.allFinite() || (p.array() < lower.array()).any() ||
                (p.array() > upper.array()).any()) return false;

        Eigen::MatrixX4d box = Eigen::MatrixX4d::Zero(6, 4);
        for (int axis = 0; axis < 3; ++axis)
        {
            box(2 * axis, axis) = 1;
            box(2 * axis + 1, axis) = -1;
        }
        Eigen::Matrix3Xd nearby(3, points.size());
        Eigen::Vector3d start = path.front();
        for (size_t i = 1; i < path.size();)
        {
            const Eigen::Vector3d delta = path[i] - start;
            Eigen::Vector3d end = path[i];
            if (delta.norm() > progress) end = start + progress * delta.normalized();
            else ++i;

            const Eigen::Array3d lo = (start.cwiseMin(end).array() - range).max(lower.array());
            const Eigen::Array3d hi = (start.cwiseMax(end).array() + range).min(upper.array());
            for (int axis = 0; axis < 3; ++axis)
            {
                box(2 * axis, 3) = -hi[axis];
                box(2 * axis + 1, 3) = lo[axis];
            }
            Eigen::Index count = 0;
            for (const auto &p : points)
                if ((p.array() > lo).all() && (p.array() < hi).all())
                    nearby.col(count++) = p;

            const Eigen::Matrix3Xd obstacles = nearby.leftCols(count);
            auto inflate = [&](const Eigen::Vector3d &target, int iterations, Eigen::MatrixX4d &poly) {
                if (count == 0) poly = box;
                else if (!firi::firi(box, obstacles, start, target, poly, iterations)) return false;
                return poly.allFinite();
            };
            Eigen::MatrixX4d segment;
            if (!inflate(end, 4, segment)) return false;
            // Insert a bridge when the junction touches three or more faces.
            auto contacts = [&](const Eigen::MatrixX4d &poly) {
                return ((poly * start.homogeneous()).array() > -1e-6).count();
            };
            if (!corridor.empty() && contacts(segment) + contacts(corridor.back()) >= 3)
            {
                Eigen::MatrixX4d bridge;
                if (!inflate(start, 1, bridge)) return false;
                corridor.emplace_back(std::move(bridge));
            }
            corridor.emplace_back(std::move(segment));
            start = end;
        }
        sfc_gen::shortCut(corridor);
        return !corridor.empty();
    }
}
