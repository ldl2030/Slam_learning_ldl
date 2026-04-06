# 视觉 - 惯性 SLAM（VIO）详解

> VIO 融合视觉和 IMU 数据，兼具两者优势，是目前移动端和无人机的首选方案

---

## 📖 一、概述

视觉 - 惯性 SLAM（Visual-Inertial Odometry, VIO）将相机和 IMU（惯性测量单元）数据进行融合，通过互补优势实现更鲁棒的定位。

### 为什么需要 VIO？

| 问题 | 纯视觉 | 纯 IMU | VIO 融合 |
|-----|-------|-------|---------|
| 尺度不确定性 | ❌ 单目无法确定尺度 | ✅ 有尺度 | ✅ 可恢复尺度 |
| 快速运动 | ❌ 运动模糊失效 | ✅ 高频响应 | ✅ 互补 |
| 累积漂移 | ✅ 回环可修正 | ❌ 漂移严重 | ✅ 视觉修正 IMU |
| 弱纹理 | ❌ 特征不足 | ✅ 不受影响 | ✅ IMU 辅助 |

### IMU 简介

```
IMU（惯性测量单元）
├── 加速度计（Accelerometer）- 测量三轴加速度
└── 陀螺仪（Gyroscope）- 测量三轴角速度

输出频率：100-1000 Hz（远高于相机的 10-60 Hz）
```

---

## 🔧 二、VIO 核心原理

### 1. IMU 预积分

**问题：** IMU 频率高，每次视觉更新都要积分所有 IMU 测量，计算量大。

**解决：** 预积分理论，将两次视觉帧之间的 IMU 测量预先积分。

```python
# IMU 预积分公式（简化）
Δp_ij = Σ (Δt * v_k + 0.5 * Δt² * (R_k * a_k + g))
Δv_ij = Σ (Δt * (R_k * a_k + g))
ΔR_ij = Π exp(Δt * ω_k)

其中:
- Δp_ij: 位置增量
- Δv_ij: 速度增量  
- ΔR_ij: 旋转增量
- a_k, ω_k: IMU 测量（加速度、角速度）
- g: 重力
- R_k: 旋转矩阵
```

### 2. 紧耦合 vs 松耦合

```
松耦合（Loose Coupling）
├── 视觉和 IMU 独立估计位姿
├── 然后融合结果
└── 优点：简单；缺点：精度较低

紧耦合（Tight Coupling）
├── 视觉和 IMU 在优化层面融合
├── 共同优化状态变量
└── 优点：精度高；缺点：计算复杂
```

### 3. 状态定义

```
VIO 状态向量（滑动窗口）:
x = [p, v, q, b_a, b_g, λ_1, λ_2, ..., λ_n]

其中:
- p: 位置 (3D)
- v: 速度 (3D)
- q: 姿态四元数 (4D)
- b_a: 加速度计偏置 (3D)
- b_g: 陀螺仪偏置 (3D)
- λ: 路标点逆深度 (N 个)
```

---

## 🚀 三、主流 VIO 算法

### 1. VINS-Mono（单目 VIO）

**特点：**
- 单目相机 +IMU 紧耦合
- 完整的 SLAM 系统（含回环）
- 开源代码质量高

**架构：**
```
┌─────────────────────────────────────────────────────┐
│                  VINS-Mono 架构                      │
├─────────────────────────────────────────────────────┤
│  前端                                                │
│  ├── 视觉前端：特征跟踪（KLT 光流）                 │
│  └── IMU 前端：预积分                                │
├─────────────────────────────────────────────────────┤
│  后端（滑动窗口优化）                                │
│  ├── 状态：位姿 + 速度 + 偏置 + 路标点              │
│  ├── 残差：视觉重投影 + IMU 预积分                   │
│  └── 边缘化：维护滑动窗口大小                        │
├─────────────────────────────────────────────────────┤
│  回环检测                                            │
│  ├── 词袋模型                                        │
│  └── 位姿图优化                                      │
└─────────────────────────────────────────────────────┘
```

**GitHub：** https://github.com/HKUST-Aerial-Robotics/VINS-Mono

**安装：**
```bash
# 依赖
sudo apt install ros-noetic-cv-bridge ros-noetic-tf

# 编译
catkin_make
source devel/setup.bash

# 运行
roslaunch vins_estimator euroc.launch
rosbag play YOUR_DATASET.bag
```

---

### 2. OKVIS（开源关键帧 VIO）

**特点：**
- 支持单目和双目
- 基于关键帧的优化
- 学术引用广泛

**GitHub：** https://github.com/ethz-asl/okvis

---

### 3. MSCKF（多状态约束卡尔曼滤波）

**特点：**
- 基于滤波的方法
- 计算效率高
- 适合嵌入式平台

**原理：**
```
MSCKF 使用 EKF（扩展卡尔曼滤波）
状态向量只包含 IMU 状态
路标点不加入状态，用几何约束消除
```

**GitHub：** https://github.com/KumarRobotics/msckf_vio

---

### 4. Fast-LIO2（激光+IMU，但原理相通）

**特点：**
- 激光雷达 +IMU 紧耦合
- 基于迭代卡尔曼滤波（IKF）
- 速度极快（实时性高）

**GitHub：** https://github.com/hku-mars/FAST_LIO

---

## 📊 四、算法对比

| 算法 | 传感器 | 方法 | 速度 | 精度 | 特点 |
|-----|--------|-----|-----|-----|-----|
| VINS-Mono | 单目+IMU | 紧耦合优化 | 中 | 高 | 完整 SLAM |
| VINS-Fusion | 多传感器 | 紧耦合优化 | 中 | 高 | 支持 GPS |
| OKVIS | 单目/双目+IMU | 紧耦合优化 | 中 | 高 | 学术经典 |
| MSCKF | 单目+IMU | 滤波 | 高 | 中 | 嵌入式友好 |
| Fast-LIO2 | 激光+IMU | IKF | 极高 | 高 | 实时性最佳 |

---

## 💻 五、Python 代码示例

### 1. IMU 数据读取和可视化

```python
import numpy as np
import matplotlib.pyplot as plt

def parse_imu_data(filename):
    """
    读取 IMU 数据（以 EuRoC 格式为例）
    
    返回:
        timestamps: 时间戳
        gyro: 陀螺仪数据 (wx, wy, wz)
        accel: 加速度计数据 (ax, ay, az)
    """
    data = np.loadtxt(filename, delimiter=',')
    
    timestamps = data[:, 0] / 1e9  # ns -> s
    gyro = data[:, 1:4]  # wx, wy, wz
    accel = data[:, 4:7]  # ax, ay, az
    
    return timestamps, gyro, accel

def visualize_imu(timestamps, gyro, accel):
    """可视化 IMU 数据"""
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 8))
    
    # 陀螺仪
    ax1.plot(timestamps, gyro[:, 0], label='wx')
    ax1.plot(timestamps, gyro[:, 1], label='wy')
    ax1.plot(timestamps, gyro[:, 2], label='wz')
    ax1.set_xlabel('Time (s)')
    ax1.set_ylabel('Angular Velocity (rad/s)')
    ax1.set_title('Gyroscope')
    ax1.legend()
    ax1.grid(True)
    
    # 加速度计
    ax2.plot(timestamps, accel[:, 0], label='ax')
    ax2.plot(timestamps, accel[:, 1], label='ay')
    ax2.plot(timestamps, accel[:, 2], label='az')
    ax2.set_xlabel('Time (s)')
    ax2.set_ylabel('Acceleration (m/s²)')
    ax2.set_title('Accelerometer')
    ax2.legend()
    ax2.grid(True)
    
    plt.tight_layout()
    plt.savefig('imu_data.png')
    print("IMU 数据可视化已保存为 imu_data.png")

# 使用示例
# timestamps, gyro, accel = parse_imu_data('imu0.csv')
# visualize_imu(timestamps, gyro, accel)
```

### 2. 简单的 IMU 积分

```python
import numpy as np

class SimpleIMUIntegrator:
    """简单的 IMU 积分器（用于理解原理）"""
    
    def __init__(self, g=9.81):
        self.g = g  # 重力加速度
        self.p = np.zeros(3)  # 位置
        self.v = np.zeros(3)  # 速度
        self.R = np.eye(3)  # 旋转矩阵
    
    def integrate(self, accel, gyro, dt):
        """
        积分一步 IMU 数据
        
        参数:
            accel: 加速度计测量 (3D)
            gyro: 陀螺仪测量 (3D)
            dt: 时间间隔
        
        返回:
            p, v, R: 更新后的位置、速度、旋转
        """
        # 旋转更新（使用指数映射近似）
        dR = self._skew(gyro) * dt
        self.R = self.R @ (np.eye(3) + dR)
        
        # 加速度转换到世界坐标系
        accel_world = self.R @ accel + np.array([0, 0, -self.g])
        
        # 速度和位置更新
        self.v = self.v + accel_world * dt
        self.p = self.p + self.v * dt
        
        return self.p.copy(), self.v.copy(), self.R.copy()
    
    def _skew(self, w):
        """反对称矩阵"""
        return np.array([[0, -w[2], w[1]],
                        [w[2], 0, -w[0]],
                        [-w[1], w[0], 0]])

# 使用示例
# integrator = SimpleIMUIntegrator()
# for i in range(len(accel_data)):
#     p, v, R = integrator.integrate(accel[i], gyro[i], 0.01)
#     print(f"位置：{p}")
```

### 3. IMU 预积分（简化版）

```python
import numpy as np

class IMUPreintegrator:
    """IMU 预积分器（简化版，用于学习）"""
    
    def __init__(self, noise_acc=0.01, noise_gyro=0.001):
        self.noise_acc = noise_acc
        self.noise_gyro = noise_gyro
        
        # 预积分量
        self.delta_p = np.zeros(3)  # 位置增量
        self.delta_v = np.zeros(3)  # 速度增量
        self.delta_R = np.eye(3)  # 旋转增量
        
        # 偏置
        self.ba = np.zeros(3)  # 加速度计偏置
        self.bg = np.zeros(3)  # 陀螺仪偏置
    
    def integrate(self, accel, gyro, dt):
        """
        预积分一步
        
        参数:
            accel: 加速度计测量
            gyro: 陀螺仪测量
            dt: 时间间隔
        """
        # 去偏置
        accel_unbias = accel - self.ba
        gyro_unbias = gyro - self.bg
        
        # 旋转增量
        dR = self._skew(gyro_unbias) * dt
        self.delta_R = self.delta_R @ (np.eye(3) + dR)
        
        # 速度增量
        self.delta_v = self.delta_v + self.delta_R @ accel_unbias * dt
        
        # 位置增量
        self.delta_p = self.delta_p + self.delta_v * dt + \
                       0.5 * self.delta_R @ accel_unbias * dt * dt
        
        return self.delta_p, self.delta_v, self.delta_R
    
    def reset(self):
        """重置预积分量"""
        self.delta_p = np.zeros(3)
        self.delta_v = np.zeros(3)
        self.delta_R = np.eye(3)
    
    def _skew(self, w):
        """反对称矩阵"""
        return np.array([[0, -w[2], w[1]],
                        [w[2], 0, -w[0]],
                        [-w[1], w[0], 0]])

# 使用示例
# preint = IMUPreintegrator()
# for i in range(100):
#     dp, dv, dR = preint.integrate(accel[i], gyro[i], 0.01)
```

### 4. 视觉 +IMU 时间同步

```python
import numpy as np

def sync_visual_imu(vis_timestamps, imu_timestamps, threshold=0.01):
    """
    视觉和 IMU 时间同步（最近邻插值）
    
    参数:
        vis_timestamps: 视觉帧时间戳
        imu_timestamps: IMU 数据时间戳
        threshold: 同步阈值（秒）
    
    返回:
        synced_pairs: (vis_idx, imu_start_idx, imu_end_idx) 列表
    """
    synced_pairs = []
    
    for i, vis_ts in enumerate(vis_timestamps):
        # 找到前后两个 IMU 测量
        imu_before = np.where(imu_timestamps <= vis_ts)[0]
        imu_after = np.where(imu_timestamps >= vis_ts)[0]
        
        if len(imu_before) > 0 and len(imu_after) > 0:
            start_idx = imu_before[-1]
            end_idx = imu_after[0]
            
            # 检查时间差
            time_diff = imu_timestamps[end_idx] - imu_timestamps[start_idx]
            if time_diff < threshold:
                synced_pairs.append((i, start_idx, end_idx))
    
    print(f"同步完成：{len(synced_pairs)} 对匹配")
    return synced_pairs

# 使用示例
# pairs = sync_visual_imu(vis_ts, imu_ts)
```

---

## 📁 六、常用数据集

| 数据集 | 传感器 | 下载链接 | 说明 |
|-------|--------|---------|------|
| EuRoC MAV | 双目+IMU | https://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets | VIO 标准数据集 |
| VICON Room | 双目+IMU | 同上 | 室内精确轨迹 |
| MAV Lab | 双目+IMU | 同上 | 无人机场景 |
| TUM VI | 鱼眼+IMU | https://vision.in.tum.de/data/datasets/visual-inertial-dataset | 鱼眼相机 |
| KITTI | 双目+IMU+ 激光 | http://www.cvlibs.net/datasets/kitti/ | 自动驾驶 |

---

## 🔗 七、参考网站与资源

### 官方文档
- VINS-Mono 论文：https://ieeexplore.ieee.org/document/8460686
- OKVIS: http://libopenav.info/okvis/

### 教程
- VIO 入门：https://www.cnblogs.com/yanwei-li/p/8705373.html
- IMU 预积分详解：https://blog.csdn.net/heyijia0327/article/details/84933786

### 视频课程
- B 站：VINS-Mono 代码详解
- 高翔：VIO 理论与实践

### GitHub 项目
- Awesome VIO: https://github.com/HeYijia/SLAM-Survey
- VIO 代码集合：https://github.com/qq456cvb/SLAM

---

## ✅ 八、学习检查清单

- [ ] 理解 IMU 工作原理（加速度计、陀螺仪）
- [ ] 掌握 IMU 积分和预积分原理
- [ ] 理解紧耦合和松耦合的区别
- [ ] 能运行 VINS-Mono 并理解代码结构
- [ ] 理解滑动窗口优化
- [ ] 能在 EuRoC 数据集上测试 VIO
- [ ] 了解边缘化（marginalization）概念

---

*更新时间：2026-04-06*
