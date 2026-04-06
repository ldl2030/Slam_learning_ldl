# SLAM 学习资源库 - Clawfile

> 为你整理的完整 SLAM 学习资源，从入门到进阶

**创建时间：** 2026-04-06  
**目标：** 帮助你从代码入手，快速入门 SLAM 算法

---

## 📁 文件夹结构

```
Clawfile/
├── README.md                    # 本文件 - 使用指南
├
├── 算法介绍/                    # 4 种主流 SLAM 算法详解
│   ├── 01-激光 SLAM 详解.md
│   ├── 02-视觉 SLAM 详解.md
│   ├── 03-视觉惯性 SLAM 详解.md
│   └── 04-深度学习 SLAM 详解.md
├
├── 代码实现/                    # Python 代码示例
│   ├── 01-特征提取与匹配.py
│   ├── 02-简单视觉里程计.py
│   └── 03-IMU 数据处理.py
├
├── 数据集/                      # 数据集下载指南
│   └── 数据集下载指南.md
├
├── 招聘要求/                    # 工程师技能要求
│   └── SLAM 算法工程师招聘要求 2025-2026.md
└
└── 参考资料/                    # 学习资源汇总
    └── 学习资源汇总.md
```

---

## 🚀 快速开始

### 第 1 步：了解招聘要求（1 小时）

阅读 `招聘要求/SLAM 算法工程师招聘要求 2025-2026.md`

了解：
- 企业需要什么技能
- 学习目标和方向
- 薪资水平和发展前景

### 第 2 步：选择算法方向（2 小时）

阅读 `算法介绍/` 下的 4 个文档，了解：

| 算法类型 | 特点 | 适合场景 | 入门难度 |
|---------|------|---------|---------|
| 激光 SLAM | 精度高、稳定 | 自动驾驶、机器人导航 | ⭐⭐ |
| 视觉 SLAM | 成本低、信息丰富 | AR/VR、无人机 | ⭐⭐⭐ |
| 视觉 - 惯性 SLAM | 鲁棒性好 | 无人机、手机端 | ⭐⭐⭐⭐ |
| 深度学习 SLAM | 前沿研究 | 学术研究、创新应用 | ⭐⭐⭐⭐⭐ |

**建议：** 从视觉 SLAM 入门，然后学习 VIO

### 第 3 步：运行代码示例（1 天）

```bash
# 进入代码目录
cd ~/Desktop/Clawfile/代码实现

# 安装依赖
pip install opencv-python numpy matplotlib

# 运行特征提取示例
python 01-特征提取与匹配.py

# 运行 IMU 处理示例
python 03-IMU 数据处理.py
```

### 第 4 步：下载数据集（1 天）

参考 `数据集/数据集下载指南.md`

**推荐入门数据集：**
- TUM RGB-D fr1/desk（视觉 SLAM）
- EuRoC MH_01_easy（VIO）

```bash
# 下载 TUM 数据集
mkdir -p ~/datasets/tum
cd ~/datasets/tum
wget https://vision.in.tum.de/rgbd/dataset/freiburg1/rgbd_dataset_freiburg1_desk.tgz
tar -xzf rgbd_dataset_freiburg1_desk.tgz
```

### 第 5 步：系统学习（1-3 个月）

参考 `参考资料/学习资源汇总.md`

**核心资源：**
- 📖 《视觉 SLAM 十四讲》- 高翔
- 🎬 B 站高翔 SLAM 视频课程
- 💻 ORB-SLAM3 开源代码

---

## 📚 学习路径

### 入门阶段（1-2 个月）

```
Week 1-2: 数学基础
├── 线性代数（矩阵、特征值）
├── 概率论（贝叶斯、高斯分布）
└── 几何基础（李群李代数）

Week 3-4: 编程基础
├── C++ 基础
├── Python 基础
└── Linux/ROS 环境

Week 5-8: SLAM 理论
├── 《视觉 SLAM 十四讲》
├── 相机模型
├── 特征提取与匹配
├── 对极几何
└── 位姿估计
```

### 实践阶段（2-4 个月）

```
Month 3: 跑通开源代码
├── 编译 ORB-SLAM3
├── 在 TUM 数据集上测试
└── 理解代码结构

Month 4: 深入理解
├── 阅读 ORB-SLAM 论文
├── 学习 g2o/Ceres 优化
└── 尝试修改代码
```

### 进阶阶段（4-12 个月）

```
Month 5-6: 选择方向深入
├── 视觉 SLAM: ORB-SLAM3 源码分析
├── 激光 SLAM: LOAM/Cartographer
└── VIO: VINS-Mono

Month 7-12: 项目实战
├── 自己采集数据测试
├── 参与开源项目
└── 准备求职项目
```

---

## 🎯 从代码入手的建议

### 为什么从代码入手？

1. **快速建立直观认识** - 比纯理论学习更有趣
2. **边做边学** - 遇到问题再查理论，印象更深
3. **积累项目经验** - 面试时有东西可讲

### 如何从代码入手？

```
Step 1: 跑起来
├── 下载开源代码
├── 按照 README 编译
└── 用数据集测试

Step 2: 看懂它
├── 理解代码结构
├── 追踪数据流
└── 画出流程图

Step 3: 修改它
├── 调整参数看效果
├── 添加调试输出
└── 尝试改进算法

Step 4: 重写它
├── 用 Python 实现简化版
├── 从零实现核心模块
└── 形成自己的理解
```

### Python 代码学习顺序

1. `代码实现/01-特征提取与匹配.py`
   - 学习 ORB/SIFT特征提取
   - 理解特征匹配原理

2. `代码实现/03-IMU 数据处理.py`
   - 学习 IMU 数据格式
   - 理解 IMU 积分原理

3. `代码实现/02-简单视觉里程计.py`
   - 综合应用
   - 理解 VO 完整流程

---

## 📊 4 种算法对比

### 激光 SLAM

**优势：**
- ✅ 精度高（厘米级）
- ✅ 不受光照影响
- ✅ 技术成熟

**劣势：**
- ❌ 成本高（激光雷达贵）
- ❌ 无法识别纹理

**代表算法：** LOAM、Cartographer、LeGO-LOAM

**应用场景：** 自动驾驶、服务机器人、仓储 AGV

---

### 视觉 SLAM

**优势：**
- ✅ 成本低（摄像头便宜）
- ✅ 信息丰富（纹理、颜色）
- ✅ 研究活跃

**劣势：**
- ❌ 受光照影响
- ❌ 弱纹理环境失效

**代表算法：** ORB-SLAM、SVO、DSO

**应用场景：** AR/VR、无人机、手机应用

---

### 视觉 - 惯性 SLAM（VIO）

**优势：**
- ✅ 融合视觉+IMU 优势
- ✅ 可恢复尺度
- ✅ 抗运动模糊

**劣势：**
- ❌ 标定复杂
- ❌ 计算量大

**代表算法：** VINS-Mono、OKVIS、MSCKF

**应用场景：** 无人机、手机端、机器人

---

### 深度学习 SLAM

**优势：**
- ✅ 端到端学习
- ✅ 可学习高级特征
- ✅ 研究前沿

**劣势：**
- ❌ 需要大量数据
- ❌ 泛化能力待提升
- ❌ 工业应用少

**代表算法：** DROID-SLAM、DeepVO、NeRF-SLAM

**应用场景：** 学术研究、创新应用

---

## 💼 招聘要求总结

### 必备技能

| 类别 | 具体要求 |
|-----|---------|
| 数学 | 线性代数、概率论、优化理论 |
| 编程 | C++（必须）、Python（重要） |
| 算法 | SLAM 基本原理、传感器融合 |
| 工具 | ROS/ROS2、Linux、Git |
| 库 | OpenCV、PCL、Eigen、g2o/Ceres |

### 加分项

- 深度学习经验
- 实际项目落地经验
- 顶会论文发表
- 开源项目贡献

### 学习建议

根据招聘要求，优先学习：
1. C++ 编程
2. ORB-SLAM3 源码
3. ROS 系统
4. 优化库（g2o/Ceres）

---

## 🔗 重要链接

### 数据集

- TUM RGB-D: https://vision.in.tum.de/data/datasets/rgbd-dataset
- EuRoC: https://projects.asl.ethz.ch/datasets/doku.php?id=kmavvisualinertialdatasets
- KITTI: http://www.cvlibs.net/datasets/kitti/

### 开源代码

- ORB-SLAM3: https://github.com/uzh-rpg/orb_slam3
- VINS-Mono: https://github.com/HKUST-Aerial-Robotics/VINS-Mono
- Cartographer: https://github.com/cartographer-project/cartographer

### 学习资源

- 视觉 SLAM 十四讲：https://github.com/gaoxiang12/slam14ga
- SLAM 综述：https://github.com/HeYijia/SLAM-Survey
- 计算机视觉 life（公众号）

---

## ✅ 学习检查清单

### 入门检查

- [ ] 了解 4 种 SLAM 算法的区别
- [ ] 理解相机模型和内参
- [ ] 能运行特征提取代码
- [ ] 了解 IMU 基本原理
- [ ] 知道 TUM/EuRoC 数据集

### 进阶检查

- [ ] 能编译运行 ORB-SLAM3
- [ ] 理解特征点法原理
- [ ] 理解对极几何和 PnP
- [ ] 了解图优化基本原理
- [ ] 能在数据集上测试算法

### 求职检查

- [ ] 深入理解 1-2 个开源项目
- [ ] 有实际项目经验
- [ ] 能解释算法原理和公式
- [ ] 能手写基础代码
- [ ] 了解行业前沿动态

---

## 📝 更新日志

- **2026-04-06**: 初始版本创建
  - 4 种 SLAM 算法详解
  - 3 个 Python 代码示例
  - 数据集下载指南
  - 招聘要求整理
  - 学习资源汇总

---

## 💡 使用建议

1. **不要一次性看完** - 按需查阅，边做边学
2. **多动手实践** - 代码比理论更重要
3. **善用搜索** - 遇到问题先 Google/GitHub
4. **加入社区** - 知乎、公众号、GitHub Issues
5. **保持耐心** - SLAM 学习曲线陡峭，坚持就是胜利

---

**祝你学习顺利！🚀**

有任何问题，随时回来查阅这些文档。
