# UniO4-Aliengo

**Online–Offline–Online Reinforcement Learning for Quadrupedal Locomotion**

An adaptation of the [Uni-O4](https://lei-kun.github.io/uni-o4/) reinforcement learning framework (ICLR 2024) to the Unitree AlienGo quadrupedal robot for sim-to-real locomotion and real-world policy adaptation.

The framework integrates simulation-based policy pretraining, offline reinforcement learning, and online policy fine-tuning on physical hardware, providing a modular research platform for investigating sample-efficient policy adaptation and sim-to-real transfer in legged robotics.

[![Paper](https://img.shields.io/badge/Paper-arXiv-red)](https://arxiv.org/abs/2311.03351)
[![PyTorch](https://img.shields.io/badge/PyTorch-Framework-EE4C2C?logo=pytorch&logoColor=white)](https://pytorch.org/)
[![Isaac Gym](https://img.shields.io/badge/NVIDIA-Isaac%20Gym-76B900?logo=nvidia)](https://developer.nvidia.com/isaac-gym)
[![Robot](https://img.shields.io/badge/Unitree-AlienGo-blue)](https://www.unitree.com/)

## Overview

The original Uni-O4 framework unifies offline and online reinforcement learning through a common on-policy optimization objective, enabling transitions between different learning stages.

This repository adapts the framework to Unitree AlienGo, incorporating robot-specific observations, action representations, reward functions, hardware communication, state estimation, and real-world data collection.

The primary research objective is to investigate how offline-to-online policy optimization can mitigate the sim-to-real gap while reducing the amount of additional physical robot interaction required for policy adaptation.

## Learning Pipeline

<p align="center">
    <img src="media/learning_pipeline.png" alt="Uni-O4 AlienGo Learning Pipeline" width="100%">
</p>

The learning pipeline begins with PPO-based locomotion policy pretraining in Isaac Gym, followed by offline policy optimization using real-world experience collected on Unitree AlienGo. An ensemble of four behavioral policies is trained and subsequently optimized through multi-step policy optimization. The offline-trained policy and value networks are then used to initialize online PPO fine-tuning on the physical robot.

## Key Features

- **Online–Offline–Online RL:** Unified learning pipeline spanning simulation pretraining, offline optimization, and real-world fine-tuning.
- **Sim-to-Real Transfer:** Deployment of simulation-trained locomotion policies on Unitree AlienGo.
- **Offline Reinforcement Learning:** Ensemble behavior cloning, critic learning, dynamics modeling, offline policy evaluation, and multi-step policy optimization.
- **Gait-Conditioned Locomotion:** Support for commanded velocities and parameterized gait configurations.
- **Hardware Integration:** Low-level communication through the Unitree Legged SDK and LCM.
- **State Estimation:** Intel RealSense T265 integration and motion capture utilities.
- **Performance Evaluation:** Recorded locomotion datasets, velocity-tracking comparisons, and training diagnostics.

## Policy Interface

The locomotion policy uses proprioceptive observations, velocity commands, gait parameters, and temporal observation history.

| Component | Dimension |
| --- | ---: |
| Single-step observation | 58 |
| Observation history length | 5 |
| Stacked observation dimension | 290 |
| Action dimension | 12 |

The observation space includes:

- Projected gravity.
- Commanded linear and angular velocities.
- Gait parameters.
- Joint positions and velocities.
- Previous actions.
- Gait clock inputs.

The action space consists of commands corresponding to the robot's 12 actuated joints.

For the complete observation specification, see [Data Collection Documentation](unio4_data_collect/README.md).

## Repository Structure

| Directory | Description |
| --- | --- |
| [`pretraining/`](pretraining/) | Simulation-based policy training, offline policy optimization, and dynamics modeling. |
| [`unio4_data_collect/`](unio4_data_collect/) | Real-world policy deployment, offline data collection, and trajectory logging. |
| [`unio4_real/`](unio4_real/) | PPO-based online fine-tuning on the physical robot, including datasets, checkpoints, and training logs. |
| [`O2O_comparison_dataset/`](O2O_comparison_dataset/) | Offline-to-online policy evaluation datasets, velocity-tracking comparisons, and visualization utilities. |
| [`data_sim_policy/`](data_sim_policy/) | Real-world experience collected using simulation-trained policies. |
| [`aliengo/`](aliengo/) | URDF robot models and configuration files for Unitree AlienGo. |
| [`mocap/`](mocap/) | Motion capture utilities for robot pose and velocity estimation. |
| [`realsense_t265_tx2/`](realsense_t265_tx2/) | Intel RealSense T265 integration on NVIDIA Jetson TX2, including pose and odometry communication over LCM. |
| [`unitree_legged_sdk/`](unitree_legged_sdk/) | Unitree SDK and LCM middleware for low-level robot communication, control, and state feedback. |

## Getting Started

### Clone the Repository

```bash
git clone https://github.com/anubhav1772/UniO4-Aliengo.git
cd UniO4-Aliengo
```

### Hardware and Software

| Component | Platform / Framework |
| --- | --- |
| Robot | Unitree AlienGo |
| Simulation | NVIDIA Isaac Gym |
| Deep learning | PyTorch |
| Robot communication | Unitree Legged SDK |
| Communication middleware | LCM |
| Tracking camera | Intel RealSense T265 |
| Onboard computing | NVIDIA Jetson TX2 |

Configure the relevant Python environment, model checkpoints, local paths, and robot communication before running the training or deployment scripts.

### Unitree AlienGo SDK

Low-level robot communication and control are based on the official Unitree Legged SDK.

- [Unitree Legged SDK — AlienGo Branch](https://github.com/unitreerobotics/unitree_legged_sdk/tree/Aliengo)

### RealSense T265 Integration

The Intel RealSense T265 tracking camera provides robot pose, velocity, and acceleration estimates for real-world data collection and policy evaluation.

Camera measurements are processed on the NVIDIA Jetson TX2 and communicated through Lightweight Communications and Marshalling (LCM).

For configuration and implementation details, refer to the [RealSense T265 Integration Guide](realsense_t265_tx2/README.md).

## Offline Data Collection and Policy Deployment

To collect real-world experience using a simulation-trained policy:

```bash
cd unio4_data_collect
python go1_gym_deploy/scripts/deploy_policy.py --deploy_policy sim
```

The deployment framework supports three policy types:

| Argument | Description |
| --- | --- |
| `sim` | Simulation-pretrained policy (default). |
| `offline` | Offline-optimized policy. |
| `online` | Online-fine-tuned policy. |

For deploying an offline-optimized policy:

```bash
python go1_gym_deploy/scripts/deploy_policy.py --deploy_policy offline
```

For deploying an online-fine-tuned policy:

```bash
python go1_gym_deploy/scripts/deploy_policy.py --deploy_policy online
```

**Note:** The `sim` argument selects the simulation-trained policy for deployment on physical hardware; it does not launch a simulation environment. Some modules retain legacy Go1 naming conventions from the upstream implementation.

Before hardware deployment, verify checkpoint paths, joint mappings, communication interfaces, control limits, and emergency-stop access.

## Real-World Fine-Tuning

The [`unio4_real/`](unio4_real/) directory contains the PPO-based implementation for online policy fine-tuning using real-world robot interactions.

The module includes:

- Actor–critic networks.
- Offline and online experience buffers.
- PPO policy optimization.
- Reward computation and normalization.
- Policy checkpoint management.
- Training logs and TensorBoard diagnostics.

The primary training entry point is [`off2on.py`](unio4_real/off2on.py).

## Experimental Evaluation

The repository includes recorded datasets and evaluation utilities for comparing simulation-pretrained, offline-optimized, and online-fine-tuned locomotion policies.

Evaluation focuses on:

- Forward and lateral velocity tracking.
- Angular velocity tracking.
- Velocity-tracking errors.
- Episodic returns.
- Actor and critic training losses.
- Real-world policy adaptation.

For experimental results and visualization, refer to:

- [Offline-to-Online Policy Comparison](O2O_comparison_dataset/README.md)
- [Online Fine-Tuning Results](unio4_real/README.md)
- [Offline Data Collection](unio4_data_collect/README.md)

## References and Acknowledgments

This repository builds upon the original Uni-O4 framework:

**Uni-O4: Unifying Online and Offline Deep Reinforcement Learning with Multi-Step On-Policy Optimization**

Kun Lei, Zhengmao He, Chenhao Lu, Kaizhe Hu, Yang Gao, and Huazhe Xu.

International Conference on Learning Representations (ICLR), 2024.

- [Research Paper](https://arxiv.org/abs/2311.03351)
- [Official Project Page](https://lei-kun.github.io/uni-o4/)
- [Original GitHub Implementation](https://github.com/Lei-Kun/Uni-O4)

The original authors are credited for the Uni-O4 algorithm and its underlying learning framework. This repository focuses on its adaptation to Unitree AlienGo, robot-specific policy learning, real-world data collection, and hardware integration.

## Citation

If you use the Uni-O4 framework in your research, please cite the original work:

```bibtex
@inproceedings{lei2024unio4,
    title     = {Uni-O4: Unifying Online and Offline Deep Reinforcement Learning with Multi-Step On-Policy Optimization},
    author    = {Lei, Kun and He, Zhengmao and Lu, Chenhao and Hu, Kaizhe and Gao, Yang and Xu, Huazhe},
    booktitle = {International Conference on Learning Representations},
    year      = {2024},
    url       = {https://arxiv.org/abs/2311.03351}
}
```

## Contributing

Contributions, issues, and pull requests are welcome, particularly those related to offline-to-online reinforcement learning, sim-to-real transfer, and real-world quadrupedal locomotion.
