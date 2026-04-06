# 视觉 SLAM（Visual SLAM）详解

> 视觉 SLAM 使用相机作为传感器，成本低、信息丰富，是目前研究和应用的热点

---

## 📖 一、概述

视觉 SLAM 利用相机采集图像，通过图像特征匹配、几何约束等方法估计相机运动并构建环境地图。

### 核心优势
- ✅ 成本低（普通摄像头即可）
- ✅ 信息丰富（纹理、颜色、语义）
- ✅ 适合室内和近距离场景
- ✅ 可进行物体识别和语义理解

### 主要缺点
- ❌ 受光照影响大
- ❌ 运动模糊敏感
- ❌ 尺度不确定性（单目）
- ❌ 弱纹理环境失效

---

## 🔧 二、视觉 SLAM 分类

### 按传感器分
```
视觉 SLAM
├── 单目 SLAM（Monocular）- 一个相机，尺度不确定
├── 双目 SLAM（Stereo）- 两个相机，可测深度
└── RGB-D SLAM - 深度相机，直接获取深度
```

### 按算法原理分
```
视觉 SLAM
├── 特征点法 - 提取和匹配特征点（ORB、SIFT）
├── 直接法 - 直接使用像素灰度（DSO、LSD-SLAM）
└── 半直接法 - 结合两者（SVO）
```

---

## 🚀 三、主流算法框架

### 1. ORB-SLAM 系列（特征点法标杆）

**版本演进：**
- ORB-SLAM (2015) - 单目
- ORB-SLAM2 (2017) - 单目/双目/RGB-D
- ORB-SLAM3 (2020) - 多地图、IMU 融合

**核心模块：**
```
┌─────────────────────────────────────────────────────┐
│                    ORB-SLAM3 架构                    │
├─────────────────────────────────────────────────────┤
│  跟踪（Tracking）                                    │
│  ├── 特征提取（ORB 特征）                           │
│  ├── 特征匹配                                       │
│  ├── 位姿估计（PnP）                                │
│  └── 局部地图跟踪                                   │
├─────────────────────────────────────────────────────┤
│  局部建图（Local Mapping）                          │
│  ├── 关键帧筛选                                     │
│  ├── 局部 BA 优化                                   │
│  ├── 地图点剔除                                     │
│  └── 关键帧插入                                     │
├─────────────────────────────────────────────────────┤
│  回环检测（Loop Closing）                           │
│  ├── 词袋模型（DBoW2）                              │
│  ├── 相似性检测                                     │
│  └── 位姿图优化                                     │
└─────────────────────────────────────────────────────┘
```

**特点：**
- 精度高，稳定性好
- 完整的 SLAM 系统（跟踪 + 建图 + 回环 + 重定位）
- 代码结构清晰，适合学习

**GitHub：** https://github.com/uzh-rpg/orb_slam3

**安装（Ubuntu）：**
```bash
# 依赖
sudo apt install libEigen3-dev libopencv-dev libboost-dev

# 编译
git clone https://github.com/uzh-rpg/orb_slam3.git
cd orb_slam3
chmod +x build.sh
./build.sh
```

---

### 2. SVO（半直接法）

**特点：**
- 结合特征点法和直接法的优点
- 速度快（可达数百 Hz）
- 适合无人机等高速运动场景

**原理：**
```
1. 稀疏模型：只跟踪少量关键点
2. 直接法对齐：用光度误差优化位姿
3. 三角化：从多帧恢复深度
```

**GitHub：** https://github.com/uzh-rpg/rpg_svo_pro_open

---

### 3. DSO（直接法）

**特点：**
- 无需特征提取，直接使用像素
- 适合弱纹理环境
- 对光照变化敏感

**原理：**
```
光度误差 = Σ (I1(p) - I2(p'))²

通过最小化光度误差优化位姿
```

**GitHub：** https://github.com/JakobEngel/dso

---

### 4. VINS-Mono（视觉 +IMU）

**特点：**
- 单目视觉 +IMU 紧耦合
- 可恢复尺度
- 抗运动模糊

**架构：**
```
┌──────────────────────────────────────┐
│           VINS-Mono 流程             │
├──────────────────────────────────────┤
│  前端                                │
│  ├── 视觉部分：特征跟踪             │
│  └── IMU 部分：预积分                │
├──────────────────────────────────────┤
│  后端                                │
│  ├── 滑动窗口优化                   │
│  └── 边缘化先验                     │
├──────────────────────────────────────┤
│  回环检测                            │
│  └── 位姿图优化                     │
└──────────────────────────────────────┘
```

**GitHub：** https://github.com/HKUST-Aerial-Robotics/VINS-Mono

---

## 📊 四、算法对比

| 算法 | 类型 | 传感器 | 速度 | 精度 | 适用场景 |
|-----|------|--------|-----|-----|---------|
| ORB-SLAM3 | 特征点法 | 单目/双目/RGB-D | 中 | 高 | 通用 |
| SVO | 半直接法 | 单目/双目 | 高 | 中 | 无人机 |
| DSO | 直接法 | 单目 | 中 | 高 | 弱纹理 |
| VINS-Mono | 紧耦合 | 单目+IMU | 高 | 高 | 高速运动 |
| ORB-SLAM2 | 特征点法 | 单目/双目/RGB-D | 中 | 高 | 学习入门 |

---

## 💻 五、Python 代码示例

### 1. ORB 特征提取和匹配

```python
import cv2
import numpy as np

def extract_and_match_orb(img1, img2):
    """
    提取 ORB 特征并匹配
    
    参数:
        img1, img2: 输入图像（灰度图）
    
    返回:
        kp1, kp2: 关键点
        matches: 匹配结果
        matched_img: 可视化图像
    """
    # 创建 ORB 检测器
    orb = cv2.ORB_create(nfeatures=1000)
    
    # 检测关键点和计算描述子
    kp1, des1 = orb.detectAndCompute(img1, None)
    kp2, des2 = orb.detectAndCompute(img2, None)
    
    # BF 匹配器
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
    matches = bf.match(des1, des2)
    
    # 按距离排序
    matches = sorted(matches, key=lambda x: x.distance)
    
    # 可视化
    matched_img = cv2.drawMatches(img1, kp1, img2, kp2, 
                                   matches[:50], None, 
                                   flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS)
    
    return kp1, kp2, matches, matched_img

# 使用示例
# img1 = cv2.imread('frame1.png', 0)
# img2 = cv2.imread('frame2.png', 0)
# kp1, kp2, matches, vis = extract_and_match_orb(img1, img2)
# cv2.imshow('Matches', vis)
# cv2.waitKey(0)
```

### 2. 本质矩阵估计（对极几何）

```python
import cv2
import numpy as np

def estimate_essential_matrix(kp1, kp2, matches, K):
    """
    估计本质矩阵，恢复相机相对位姿
    
    参数:
        kp1, kp2: 关键点
        matches: 匹配
        K: 相机内参矩阵
    
    返回:
        R, t: 旋转和平移
        mask: 内点掩码
    """
    # 提取匹配点坐标
    pts1 = np.float32([kp1[m.queryIdx].pt for m in matches]).reshape(-1, 1, 2)
    pts2 = np.float32([kp2[m.trainIdx].pt for m in matches]).reshape(-1, 1, 2)
    
    # 估计本质矩阵（RANSAC）
    E, mask = cv2.findEssentialMat(pts1, pts2, K, 
                                    cv2.RANSAC, 0.999, 1.0)
    
    # 恢复位姿
    _, R, t, _ = cv2.recoverPose(E, pts1, pts2, K, mask=mask)
    
    print(f"内点数量：{mask.sum()}/{len(matches)}")
    print(f"旋转矩阵:\n{R}")
    print(f"平移向量:\n{t}")
    
    return R, t, mask

# 使用示例
# K = np.array([[fx, 0, cx],
#               [0, fy, cy],
#               [0, 0, 1]])
# R, t, mask = estimate_essential_matrix(kp1, kp2, matches, K)
```

### 3. PnP 位姿估计

```python
import cv2
import numpy as np

def solve_pnp(object_points, image_points, K, dist_coeffs=None):
    """
    PnP 求解相机位姿
    
    参数:
        object_points: 3D 世界坐标
        image_points: 2D 图像坐标
        K: 相机内参
        dist_coeffs: 畸变系数
    
    返回:
        rvec, tvec: 旋转向量和平移向量
    """
    if dist_coeffs is None:
        dist_coeffs = np.zeros((4, 1))
    
    # PnP 求解
    success, rvec, tvec = cv2.solvePnP(object_points, image_points, 
                                        K, dist_coeffs,
                                        flags=cv2.SOLVEPNP_ITERATIVE)
    
    # 旋转向量转旋转矩阵
    R, _ = cv2.Rodrigues(rvec)
    
    print(f"位姿求解成功：{success}")
    print(f"旋转矩阵:\n{R}")
    print(f"平移向量:\n{tvec}")
    
    return rvec, tvec, R

# 使用示例
# object_points = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], dtype=np.float32)
# image_points = np.array([[100, 100], [200, 150], [150, 250]], dtype=np.float32)
# rvec, tvec, R = solve_pnp(object_points, image_points, K)
```

### 4. 简单的视觉里程计

```python
import cv2
import numpy as np

class SimpleVO:
    """简单的视觉里程计（基于特征点法）"""
    
    def __init__(self, K):
        self.K = K  # 相机内参
        self.orb = cv2.ORB_create(nfeatures=1000)
        self.bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
        
        self.prev_kp = None
        self.prev_des = None
        self.trajectory = []
        self.current_pose = np.eye(4)
    
    def process_frame(self, img):
        """处理新帧，估计位姿"""
        # 特征提取
        kp, des = self.orb.detectAndCompute(img, None)
        
        if self.prev_kp is not None and self.prev_des is not None:
            # 特征匹配
            matches = self.bf.match(self.prev_des, des)
            matches = sorted(matches, key=lambda x: x.distance)
            
            if len(matches) > 20:
                # 提取匹配点
                pts1 = np.float32([self.prev_kp[m.queryIdx].pt 
                                   for m in matches]).reshape(-1, 1, 2)
                pts2 = np.float32([kp[m.trainIdx].pt 
                                   for m in matches]).reshape(-1, 1, 2)
                
                # 估计位姿变化
                E, mask = cv2.findEssentialMat(pts1, pts2, self.K, 
                                                cv2.RANSAC, 0.999, 1.0)
                _, R, t, _ = cv2.recoverPose(E, pts1, pts2, self.K, mask=mask)
                
                # 更新位姿
                T = np.eye(4)
                T[:3, :3] = R
                T[:3, 3] = t.flatten()
                self.current_pose = self.current_pose @ T
                self.trajectory.append(self.current_pose.copy())
                
                print(f"帧处理完成，匹配点：{mask.sum()}, 平移：{np.linalg.norm(t):.4f}")
        
        # 更新前一帧
        self.prev_kp = kp
        self.prev_des = des
        
        return self.current_pose

# 使用示例
# vo = SimpleVO(K)
# for img in image_sequence:
#     pose = vo.process_frame(img)
```

---

## 📁 六、常用数据集

| 数据集 | 类型 | 下载链接 | 说明 |
|-------|------|---------|------|
| TUM RGB-D | 单目 + 深度 | https://vision.in.tum.de/data/datasets/rgbd-dataset | SLAM 基准数据集 |
| EuRoC | 双目+IMU | https://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets | 无人机数据集 |
| KITTI | 双目 + 激光 | http://www.cvlibs.net/datasets/kitti/ | 自动驾驶 |
| EuroCity Persons | 视觉 | https://www.cityscapes-dataset.com/ | 城市场景 |
| ScanNet | RGB-D | http://www.scan-net.org/ | 室内 3D 重建 |

---

## 🔗 七、参考网站与资源

### 官方文档
- ORB-SLAM3: https://github.com/uzh-rpg/orb_slam3
- VINS-Mono: https://github.com/HKUST-Aerial-Robotics/VINS-Mono

### 教程
- 视觉 SLAM 十四讲：https://github.com/gaoxiang12/slam14ga
- OpenCV 教程：https://docs.opencv.org/

### 视频课程
- B 站：高翔 SLAM 十四讲
- Coursera: Visual Navigation for Flying Robots

### GitHub 项目
- Awesome Visual SLAM: https://github.com/HeYijia/SLAM-Survey
- SLAM 代码集合：https://github.com/qq456cvb/SLAM

---

## ✅ 八、学习检查清单

- [ ] 理解特征点法原理（ORB、SIFT）
- [ ] 能运行 ORB-SLAM3 并理解代码结构
- [ ] 理解对极几何和本质矩阵
- [ ] 掌握 PnP 位姿估计
- [ ] 了解 BA（束调整）优化
- [ ] 能在 TUM 数据集上测试算法
- [ ] 理解回环检测原理（词袋模型）

---

*更新时间：2026-04-06*
