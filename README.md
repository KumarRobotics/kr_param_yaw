# Global Yaw Parameterization for Trajectory Optimization

## About

Joint position and yaw trajectory optimization for autonomous quadrotor flight.

**Authors** — Yuwei Wu, Yuezhan Tao, Igor Spasojevic, and Vijay Kumar.

**Related paper** — “Trajectory Optimization with Global Yaw Parameterization for Field-of-View Constrained Autonomous Flight.” IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), 2024, pp. 10590–10596.

[Paper](https://doi.org/10.1109/IROS58592.2024.10802607) · [arXiv](https://arxiv.org/abs/2403.17067) · [Video](https://www.youtube.com/watch?v=QMbkoTyKe-k)

If you use this work in your research, please cite

```bibtex
@inproceedings{wu2024globalyaw,
  title     = {Trajectory Optimization with Global Yaw Parameterization for Field-of-View Constrained Autonomous Flight},
  author    = {Wu, Yuwei and Tao, Yuezhan and Spasojevic, Igor and Kumar, Vijay},
  booktitle = {2024 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  year      = {2024},
  pages     = {10590--10596},
  doi       = {10.1109/IROS58592.2024.10802607}
}
```

## Requirements

- The repo has been tested on 20.04 with ros-desktop-full installation. Follow the guidance to install [ROS](https://wiki.ros.org/ROS/Installation)


## Quick Start


```sh
mkdir -p yaw_ws/src
cd yaw_ws/src
git clone --recurse-submodules https://github.com/KumarRobotics/kr_param_yaw.git
cd ..
catkin build
source devel/setup.bash
roslaunch yaw_optimizer global_planning.launch
```

In RViz, select the start and goal with **2D Nav Goal**. The arrow controls heading and altitude.

[Planner settings](global_planner/yaw_optimizer/config/global_planning.yaml) select start-to-goal (`ProblemMode: 0`) or random intermediate waypoints (`1`).


After pulling, run `git submodule update --init --recursive` from the repository root.

## Acknowledgements

- [GCOPTER](https://github.com/yuwei-wu/GCOPTER) supplies trajectory optimization and geometry utilities. The [MIT notice](global_planner/yaw_optimizer/LICENSE.GCOPTER) covers the adapted optimizer and code.
- [kr_param_map](https://github.com/KumarRobotics/kr_param_map) supplies the demo map generator.
- [OpenAI](https://platform.openai.com/docs/overview) for code refactoring

## Maintenance

For any technical issues, please contact Yuwei Wu (yuweiwu@seas.upenn.edu, yuweiwu20001@outlook.com).
