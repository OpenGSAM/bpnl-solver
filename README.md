# Robust Solution for the Ambiguous Blind Perspective-n-Line Problem

Official implementation of the paper:

**Robust Solution for the Ambiguous Blind Perspective-n-Line Problem**
Xiangxi Tian, Jinyuan Shao, Shuang Li, Jie Shan
Purdue University

---

## Overview

Camera pose estimation from line features is attractive for **structured environments** such as urban scenes, road networks, and indoor layouts. However, in practical settings **2D–3D line correspondences are often unknown and ambiguous**.

This work studies the **Blind Perspective-n-Line (BPnL)** problem, where both **camera pose and correspondences must be solved simultaneously**. The difficulty is amplified by:

* fragmented line detections
* repeated structures
* occlusions
* detector noise

As a result, **one 3D line may correspond to multiple or no 2D lines**, producing ambiguous **1-to-n correspondences**. 

To address this challenge, we propose two solvers:

1. **k-start BPnL solver**

   * Optimization-based method
   * Multi-start global search
   * Robust to missing and redundant correspondences

2. **BPnLNet**

   * Neural solver for ambiguous correspondences
   * Learns **soft correspondence probabilities**
   * Uses **optimal transport (Sinkhorn)** for matching
   * Integrates geometry-aware optimization

Extensive experiments on indoor and outdoor datasets show that the proposed methods significantly outperform classical BPnL baselines and remain robust under severe correspondence ambiguity. 

---

# Method

## Problem Formulation

Given

* a set of **2D image lines**
* a set of **3D scene lines**
* known camera intrinsics

the goal is to estimate

* camera **rotation**
* camera **translation**
* **2D–3D line correspondences**

without any prior correspondence information.

The challenge is that correspondences are **ambiguous and incomplete**.

---

## k-start BPnL Solver

The k-start solver follows an **iterative optimization framework**:

1. Randomly initialize camera pose
2. Determine candidate correspondences
3. Refine pose using geometric constraints
4. Repeat with multiple random starts

Key idea:

Allow **1-to-n correspondence assignments** instead of enforcing one-to-one matches.

This improves robustness against:

* fragmented line detections
* occlusion
* redundant line segments

---

## BPnLNet

BPnLNet replaces expensive global search with a **learned soft correspondence model**.

Architecture components:

**1. Feature Extraction**

* ResNet backbone
* self-attention
* cross-attention

**2. Correspondence Estimation**

Compute pairwise feature distances and solve an **optimal transport problem** using the **Sinkhorn algorithm**.

This produces a **soft correspondence probability matrix**.

**3. Pose Optimization**

Camera pose is estimated by minimizing a **probability-weighted geometric objective** over all candidate correspondences.

---

# Results

The proposed methods were evaluated on:

* **Indoor-Room dataset**
* **Outdoor-RoadNetwork dataset**

Results show:

* Significant improvements over **SoftPOSIT-line**
* Competitive performance compared with **point-based localization methods (HLoc, PixLoc)**
* Robustness to **noisy and fragmented line detections**

BPnLNet achieves:

* up to **69–88% reduction in rotation error**
* up to **77–93% reduction in translation error** compared to classical BPnL baselines. 

---

# Repository Structure

```
BPnL/
│
├── README.md
├── LICENSE
│
├── data/
│   ├── rawIMG/                # input images
│   ├── lines2D/               # detected 2D line segments
│   ├── ZurichRoadsNetwork.csv # 3D road network lines
│   ├── EOP.csv                # camera ground truth
│   ├── EOP_medium.csv
│   └── EOP_highest.csv
│
├── k_start_solver/
│   │
│   ├── main/
│   │   └── PnL_TXX_DLRoads_unknown.m      # main entry of k-start solver
│   │
│   ├── optimization/
│   │   ├── optimize_unknown.m
│   │   └── optimize_unknown_sequential.m
│   │
│   ├── ransac/
│   │   ├── RANSAC_unknown.m
│   │   └── RANSAC_p3l_unknown.m
│   │
│   ├── matching/
│   │   ├── matching.m
│   │   ├── getClusters.m
│   │   └── get_pre_judge.m
│   │
│   ├── geometry/
│   │   ├── getAngle.m
│   │   ├── GetPointLineDistance.m
│   │   ├── reproj2img.m
│   │   ├── RT_to_RTw2c.m
│   │   └── getGSD.m
│   │
│   ├── refinement/
│   │   ├── refine_eops_single.m
│   │   └── refine_euler_T.m
│   │
│   └── io/
│       ├── loadIMG.m
│       └── loadRawData.m
│
├── BPnLNet/
│   │
│   ├── models/
│   │
│   ├── training/
│   │
│   ├── inference/
│   │
│   └── utils/
│
└── scripts/
    └── run_k_start_demo.m
```



---

# Installation

Clone the repository:

```bash
git clone https://github.com/yourname/BPnL.git
cd BPnL
```

Install dependencies:

```bash
pip install -r requirements.txt
```

Example requirements:

```
numpy
torch
opencv-python
scipy
matplotlib
```

---

# Training BPnLNet

Generate simulated training data:

```bash
python training/dataset_generator.py
```

Train the model:

```bash
python training/train_bpnlnet.py
```

---

# Running Pose Estimation

Run the k-start solver:

```bash
python solvers/k_start_solver.py
```

Run BPnLNet:

```bash
python evaluation/evaluate_pose.py
```

---

# Citation

If you use this work in your research, please cite:

```bibtex
@article{tian2026bpnl,
  title={Robust Solution for the Ambiguous Blind Perspective-n-Line Problem},
  author={Tian, Xiangxi and Shao, Jinyuan and Li, Shuang and Shan, Jie},
  journal={TBD},
  year={2026}
}
```

---

# Acknowledgements

This research was conducted at **Purdue University**
