# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

OCS2_ROS2 is a ROS2-compatible refactoring of the [OCS2 (Optimal Control Suite 2)](https://github.com/leggedrobotics/ocs2) library from ETH Zurich. It provides nonlinear Model Predictive Control (MPC) solvers for robotics applications, with examples ranging from simple systems (double integrator, cartpole) to complex legged robots and mobile manipulators.

C++17. Build system: ament_cmake + colcon. Tested on Ubuntu 22.04 (Humble) and 24.04 (Jazzy).

## Build Commands

```bash
# Source ROS2 environment first
source /opt/ros/humble/setup.bash  # or jazzy

# Build a specific example and all its dependencies
cd ~/ros2_ws
colcon build --packages-up-to ocs2_legged_robot_ros --symlink-install

# Build just one package (dependencies must already be built)
colcon build --packages-select ocs2_core --symlink-install

# Run tests for a single package
colcon test --packages-select ocs2_core
colcon test-result --verbose  # view results

# Run a specific test executable directly (after building)
./build/ocs2_core/test_control

# Install dependencies via rosdep
rosdep install --from-paths src --ignore-src -r -y
```

After cloning, initialize submodules: `git submodule update --init --recursive`

## Running Examples

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch ocs2_cartpole_ros cartpole.launch.py
ros2 launch ocs2_legged_robot_ros legged_robot_ddp.launch.py
ros2 launch ocs2_mobile_manipulator_ros franka.launch.py
```

Each example has multiple solver variants (DDP, SQP, IPM) available as separate launch files.

## Architecture

### Package Organization

```
core/           - Core algorithms (ocs2_core, ocs2_oc, ocs2_thirdparty)
mpc/            - MPC solvers (ocs2_ddp, ocs2_sqp, ocs2_ipm, ocs2_slp, ocs2_mpc, ocs2_qp_solver)
robotics/       - ROS2 integration, messages, Pinocchio kinematics, Python bindings
basic examples/ - Example robots with domain logic + ROS nodes
advance examples/ - Perceptive locomotion, RaiSim, MPC-Net
submodules/     - Robot URDF assets, terrain perception
```

Note: directory names `basic examples/` and `advance examples/` contain spaces.

### Package Pattern

Each robot example follows a two-package convention:
- **`ocs2_<robot>`**: Domain logic (dynamics, constraints, costs, interface) - no ROS dependency
- **`ocs2_<robot>_ros`**: ROS2 nodes, launch files, visualization - depends on the above

### RobotInterface Pattern

Every robot example implements a `RobotInterface` subclass that:
1. Loads configuration from `.info` files (task settings, reference trajectories, gait schedules)
2. Constructs the `OptimalControlProblem` (dynamics, costs, constraints)
3. Provides `Initializer`, `Rollout`, and `ReferenceManager`

The MPC node then wraps this in `MpcRosInterface` which handles ROS topic communication.

### MPC Node Topology

```
[TargetTrajectories topic] --> [MPC Node (DDP/SQP/IPM)] --> [MpcPolicy topic]
                                      |
                                [ReferenceManager]
                                [GaitReceiver] (legged robots)
                                      |
                               [Dummy/Real Robot]
```

### Core Type System

Defined in `core/ocs2_core/include/ocs2_core/Types.h`:
- `scalar_t` = double, `vector_t` = Eigen::VectorXd, `matrix_t` = Eigen::MatrixXd
- Array variants: `scalar_array_t`, `vector_array_t`, `matrix_array_t` (and `_array2_t`, `_array3_t`)
- `ScalarFunctionQuadraticApproximation` - quadratic approximations of cost/constraint functions

### ROS2 Messages

Defined in `robotics/ocs2_msgs/msg/`:
- `MpcObservation`, `MpcState`, `MpcInput` - state/control data
- `MpcTargetTrajectories` - reference trajectories
- `ModeSchedule` - gait phase schedule (hybrid systems)
- `MpcFlattenedController` - feedforward + feedback policy
- Service: `Reset.srv` - reset solver state

### Configuration Files

Each example has a `config/` directory containing:
- `mpc/task.info` - MPC problem definition (solver settings, costs, constraints, dynamics parameters)
- `command/reference.info` - reference trajectory settings
- `command/gait.info` - gait schedule (legged robots only)

Robot URDF/mesh files live in `submodules/ocs2_robotic_assets/resources/`.

### Key Dependencies

- **Eigen3** (v3.4+) - linear algebra
- **Boost** (v1.74+) - filesystem, logging
- **Pinocchio** (v3, from ROS packages) - robot kinematics
- **CppAD** (bundled in ocs2_thirdparty) - automatic differentiation
- **OpenMP** - parallel computation
- **hpipm/blasfeo** - required only for SQP solver (`ocs2_sqp`)

### Compile Flags

Centralized in `core/ocs2_core/cmake/ocs2_cxx_flags.cmake`. All packages include this. Key flags: `-pthread`, `-Wfatal-errors`, `-fPIC`, `-DBOOST_ALL_DYN_LINK`, OpenMP flags. Default build type is Release.

## Available MPC Solvers

| Solver | Package | Description |
|--------|---------|-------------|
| DDP | `ocs2_ddp` | Differential Dynamic Programming (most commonly used) |
| SQP | `ocs2_sqp` | Sequential Quadratic Programming (needs hpipm/blasfeo) |
| IPM | `ocs2_ipm` | Interior Point Method |
| SLP | `ocs2_slp` | Sequential Linear Programming |
