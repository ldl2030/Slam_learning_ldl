# 激光 SLAM（LiDAR SLAM）详解

> 激光 SLAM 使用激光雷达作为主要传感器，具有精度高、稳定性好的特点

---

## 📖 一、概述

激光 SLAM 利用激光雷达（LiDAR）发射激光束并接收反射信号，通过测量激光往返时间计算距离，生成环境的点云数据，进而实现定位和建图。

### 核心优势
- ✅ 精度高（厘米级）
- ✅ 不受光照影响（白天黑夜都能工作）
- ✅ 直接获取深度信息
- ✅ 稳定性好

### 主要缺点
- ❌ 成本较高（激光雷达价格贵）
- ❌ 无法识别纹理和颜色
- ❌ 对玻璃、镜面等反射面敏感

---

## 🔧 二、核心算法原理

### 1. 点云配准（Point Cloud Registration）

```
输入：当前帧点云 P_current，参考帧点云 P_reference
输出：位姿变换 T (旋转 R + 平移 t)

步骤：
1. 特征提取（边缘点、平面点）
2. 特征匹配（ICP 迭代最近点）
3. 位姿优化（最小化配准误差）
4. 输出最优位姿
```

### 2. ICP 算法（Iterative Closest Point）

```python
# ICP 算法伪代码
def ICP(source, target, max_iter=50):
    T = identity_matrix()  # 初始变换
    
    for i in range(max_iter):
        # 1. 寻找最近点
        correspondences = find_closest_points(source, target)
        
        # 2. 计算最优变换
        T_new = compute_optimal_transform(correspondences)
        
        # 3. 应用变换
        source = apply_transform(source, T_new)
        T = T_new @ T
        
        # 4. 检查收敛
        if convergence_check(T, T_new):
            break
    
    return T
```

### 3. 后端优化

- **图优化**：将位姿作为节点，约束作为边
- **位姿图**：里程计约束 + 回环约束
- **优化库**：g2o、Ceres、GTSAM

---

## 🚀 三、主流算法框架

### 1. Gmapping（2D 激光 SLAM）

**特点：**
- 基于粒子滤波（Rao-Blackwellized Particle Filter）
- 适用于室内 2D 环境
- ROS 中广泛使用

**架构图：**
```
激光扫描 → 运动模型预测 → 粒子滤波 → 地图更新
                    ↓
                重采样 → 位姿估计
```

**GitHub：** https://github.com/ros-perception/slam_gmapping

---

### 2. Hector SLAM

**特点：**
- 无需里程计，纯激光匹配
- 基于高斯牛顿优化
- 适合高频激光雷达

**适用场景：**
- 无人机室内定位
- 无轮式编码器的机器人

**GitHub：** https://github.com/tu-darmstadt-ros-benchmarks/hector_slam

---

### 3. LOAM 系列（3D 激光 SLAM）

**LOAM（LiDAR Odometry and Mapping）**

**核心创新：**
- 分离里程计和建图（低频高精度 + 高频低精度）
- 提取边缘点和平面点特征
- 实时性好

**算法流程：**
```
点云预处理 → 特征提取 → 里程计估计 → 地图优化
    ↓            ↓           ↓           ↓
去畸变      边缘/平面    50Hz 跟踪   10Hz 匹配
```

**衍生版本：**
- **LeGO-LOAM**：轻量化，适合地面机器人
- **ALOAM**：改进版 LOAM
- **Fast-LIO**：紧耦合 IMU

**GitHub：** 
- LOAM: https://github.com/cuitaixiang/LOAM_NOTED
- LeGO-LOAM: https://github.com/RobustFieldAutonomyLab/LeGO-LOAM
- Fast-LIO2: https://github.com/hku-mars/FAST_LIO

---

### 4. Cartographer（Google 开源）

**特点：**
- 支持 2D 和 3D 激光 SLAM
- 基于子地图（Submap）和图优化
- 回环检测能力强
- 工业级应用广泛

**架构：**
```
局部 SLAM（前端）          全局 SLAM（后端）
├── 扫描匹配             ├── 回环检测
├── 子地图构建           ├── 位姿图优化
└── 实时位姿估计         └── 全局一致性
```

**GitHub：** https://github.com/cartographer-project/cartographer

**配置示例：**
```lua
-- 2D 激光配置
include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = {
    use_trajectory_builder_2d = true,
    trajectory_builder_2d = {
      use_imu_data = false,
      use_online_correlative_scan_matching = true,
    },
  },
  pose_graph = {
    optimize_every_n_nodes = 100,
  },
}
```

---

## 📊 四、算法对比

| 算法 | 维度 | 是否需要 IMU | 实时性 | 精度 | 适用场景 |
|-----|------|------------|-------|-----|---------|
| Gmapping | 2D | 否 | 中 | 中 | 室内服务机器人 |
| Hector SLAM | 2D | 否 | 高 | 中 | 无人机、无里程计 |
| LOAM | 3D | 否 | 高 | 高 | 自动驾驶、室外 |
| LeGO-LOAM | 3D | 否 | 高 | 高 | 地面机器人 |
| Fast-LIO2 | 3D | 是 | 极高 | 极高 | 无人机、高速运动 |
| Cartographer | 2D/3D | 可选 | 中 | 高 | 工业、仓储 |

---

## 💻 五、Python 代码示例

### 1. 点云读取和可视化

```python
import open3d as o3d
import numpy as np

def load_and_visualize_pcd(filename):
    """加载并可视化点云"""
    pcd = o3d.io.read_point_cloud(filename)
    
    # 可视化
    o3d.visualization.draw_geometries([pcd], 
                                       window_name="点云查看",
                                       width=800, height=600)
    
    # 打印统计信息
    print(f"点数：{len(pcd.points)}")
    print(f"平均点间距：{pcd.compute_nearest_neighbor_distance().mean():.4f}")
    
    return pcd

# 使用示例
# pcd = load_and_visualize_pcd("scan.pcd")
```

### 2. 简单的 ICP 配准

```python
import open3d as o3d

def simple_icp(source, target, threshold=0.02):
    """
    简单的 ICP 配准
    
    参数:
        source: 源点云
        target: 目标点云
        threshold: 对应点距离阈值
    
    返回:
        T: 变换矩阵
        pcd: 配准后的点云
    """
    # 计算法线
    source.estimate_normals()
    target.estimate_normals()
    
    # ICP 配准
    threshold = 0.02  # 2cm
    trans_init = np.asarray([[1, 0, 0, 0],
                            [0, 1, 0, 0],
                            [0, 0, 1, 0],
                            [0, 0, 0, 1]])
    
    reg_p2p = o3d.pipelines.registration.registration_icp(
        source, target, threshold, trans_init,
        o3d.pipelines.registration.TransformationEstimationPointToPlane()
    )
    
    # 应用变换
    pcd_aligned = source.transform(reg_p2p.transformation)
    
    print(f"ICP 收敛，适应度：{reg_p2p.fitness:.4f}")
    print(f"RMSE: {reg_p2p.inlier_rmse:.4f}")
    
    return reg_p2p.transformation, pcd_aligned

# 使用示例
# T, pcd_aligned = simple_icp(source_pcd, target_pcd)
```

### 3. 特征提取（边缘点和平面点）

```python
import numpy as np
from sklearn.cluster import KMeans

def extract_features(pcd, k_neighbors=10):
    """
    提取点云特征（简化版）
    
    基于曲率判断：
    - 高曲率 → 边缘点
    - 低曲率 → 平面点
    """
    points = np.asarray(pcd.points)
    
    # 计算每个点的局部曲率
    curvatures = []
    for i, point in enumerate(points):
        # 找 k 个最近邻
        distances = np.linalg.norm(points - point, axis=1)
        k_indices = np.argsort(distances)[1:k_neighbors+1]
        k_points = points[k_indices]
        
        # 计算协方差矩阵
        cov = np.cov(k_points.T)
        eigenvalues = np.linalg.eigvalsh(cov)
        
        # 曲率 = 最小特征值 / 特征值之和
        curvature = eigenvalues[0] / (eigenvalues.sum() + 1e-6)
        curvatures.append(curvature)
    
    curvatures = np.array(curvatures)
    
    # 分类
    threshold = np.percentile(curvatures, 70)
    edge_mask = curvatures > threshold
    plane_mask = curvatures < np.percentile(curvatures, 30)
    
    edge_points = pcd.select_by_index(np.where(edge_mask)[0])
    plane_points = pcd.select_by_index(np.where(plane_mask)[0])
    
    return edge_points, plane_points, curvatures
```

---

## 📁 六、常用数据集

| 数据集 | 类型 | 下载链接 | 说明 |
|-------|------|---------|------|
| KITTI | 3D 激光 + 视觉 | http://www.cvlibs.net/datasets/kitti/ | 自动驾驶经典数据集 |
| MulRan | 3D 激光 | https://sites.google.com/view/mulran-pr/home | 回环检测基准 |
| UrbanNav | 多传感器 | https://github.com/weisongwen/UrbanNav | 城市复杂场景 |
| 2D SLAM 数据集 | 2D 激光 | https://cvg.cit.tum.de/data/datasets/slam-dataset | 室内 2D |

---

## 🔗 七、参考网站与资源

### 官方文档
- Cartographer: https://google.github.io/cartographer/
- LOAM 论文: https://www.roboticsproceedings.org/rss10/p11.pdf

### 教程
- 激光 SLAM 入门：https://www.cnblogs.com/yanwei-li/p/8643440.html
- PCL 教程：https://pointclouds.org/documentation/

### 视频课程
- B 站：激光 SLAM 理论与实践
- Coursera: Robot Localization

### GitHub 项目
- Awesome LiDAR SLAM: https://github.com/YonghaoXu/Awesome-LiDAR-SLAM
- SLAM 综述：https://github.com/HeYijia/SLAM-Survey

---

## ✅ 八、学习检查清单

- [ ] 理解 ICP 算法原理并能手写简化版
- [ ] 能运行 Cartographer 或 LOAM
- [ ] 理解点云特征提取（边缘、平面）
- [ ] 了解图优化基本原理
- [ ] 能在 KITTI 数据集上测试算法
- [ ] 理解里程计和建图的区别

---

*更新时间：2026-04-06*
