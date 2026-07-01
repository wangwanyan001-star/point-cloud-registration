# Point Cloud Registration — FARO TLS + GeoSLAM Zeb Horizon

基于 Open3D 实现的多源激光点云自动配准与精度评估 pipeline，
复现原课程项目（CloudCompare 手动配准）并升级为全自动 Python 实现。

## 背景

| 设备 | 类型 | 点数 |
|------|------|------|
| FARO Focus TLS | 固定式地面激光扫描仪（TLS） | 27,530,929 |
| GeoSLAM Zeb Horizon | SLAM 驱动手持移动扫描仪 | 30,663,458 |

两台设备在同一室内场景分别扫描，坐标系原点不同（Z轴差约 27 m），
需要配准融合后才能统一分析。

## 方法

```
原始点云（.las / .laz）
    ↓  laspy 读取
质心预对齐（修正坐标系平移偏差）
    ↓
体素降采样（voxel_size = 0.05 m）+ 法向量估计
    ↓
多尺度 Point-to-Plane ICP
    粗对齐（max_distance = 0.3 m）
    精对齐（max_distance = voxel_size）
    ↓
Cloud-to-Cloud 距离分析 + 误差直方图
```

**为什么跳过 RANSAC？**
室内场景平面结构（墙面/地板/天花板）高度重复，FPFH 特征匹配容易收敛到错误局部极值。
质心预对齐消除大偏移后，直接用 Point-to-Plane ICP 从 identity 矩阵出发收敛更可靠。

## 结果

| 指标 | 本项目（Open3D 自动） | 原项目（CloudCompare 手动） |
|------|----------------------|-----------------------------|
| 方法 | 质心预对齐 + 多尺度 ICP | 手动 4 点粗配准 + ICP |
| 误差 ≤ 3.4 cm 占比 | **67.9%** | 78.3% |
| 总体 RMSE | 25.2 cm | 2.91 cm |
| 点云规模 | 全量 30M 点 | 全量 30M 点 |

> 精度差距主要来自旋转偏差：质心预对齐只修正平移分量，
> 手动选点能同时提供旋转约束。室内对称几何使自动旋转估计困难，是已知局限。

## 环境依赖

```bash
conda create -n slam-proj python=3.10 -y
conda activate slam-proj
pip install open3d laspy lazrs numpy matplotlib
```

## 使用方法

**命令行（推荐）**

```bash
conda activate slam-proj
python registration.py --source data/tls.las --target data/zeb.laz
```

可选参数：

```
--voxel-size 0.05   体素大小（米），调大可加速，调小可提精度
--threshold  3.4    C2C 误差阈值（cm）
--no-vis            跳过 3D 可视化窗口（服务器/无显示器环境）
```

**Jupyter Notebook**

打开 `01_icp_registration.ipynb`，按顺序运行所有 cell。
注意：质心预对齐 cell（## 2.5）**不能跳过**，必须在降采样之前执行。

## 项目结构

```
slam-point-cloud-project/
├── data/
│   ├── tls.las          # FARO TLS 点云（未上传，文件过大）
│   └── zeb.laz          # GeoSLAM Zeb Horizon 点云（未上传，文件过大）
├── registration.py      # 主配准脚本（命令行可直接运行）
├── 01_icp_registration.ipynb  # 探索性分析 Notebook（含可视化）
└── c2c_histogram.png    # C2C 误差分布直方图（运行后生成）
```

## 技术栈

- **Open3D 0.19** — 点云处理、ICP 配准、法向量估计
- **laspy + lazrs** — 原生 .las/.laz 文件读取
- **NumPy / Matplotlib** — 误差统计与可视化
