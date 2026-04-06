#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
简单视觉里程计（VO）实现
========================
基于特征点法的单目视觉里程计，用于学习 VO 基本原理

依赖：
    pip install opencv-python numpy matplotlib
"""

import cv2
import numpy as np
import matplotlib.pyplot as plt
from typing import List, Tuple, Optional
from collections import deque


class Camera:
    """相机模型"""
    
    def __init__(self, fx: float, fy: float, cx: float, cy: float,
                 width: int = 640, height: int = 480):
        """
        Args:
            fx, fy: 焦距
            cx, cy: 主点
            width, height: 图像尺寸
        """
        self.fx = fx
        self.fy = fy
        self.cx = cx
        self.cy = cy
        self.width = width
        self.height = height
        
        # 内参矩阵
        self.K = np.array([[fx, 0, cx],
                           [0, fy, cy],
                           [0, 0, 1]])
        
        # 畸变系数（假设无畸变）
        self.dist_coeffs = np.zeros((4, 1))
    
    def project(self, points_3d: np.ndarray) -> np.ndarray:
        """
        3D 点投影到 2D 图像平面
        
        Args:
            points_3d: 3D 点 (N, 3)
        
        Returns:
            points_2d: 2D 点 (N, 2)
        """
        points_2d = self.K @ points_3d.T
        points_2d = points_2d[:2] / points_2d[2]
        return points_2d.T
    
    def unproject(self, points_2d: np.ndarray, depth: np.ndarray) -> np.ndarray:
        """
        2D 点反投影到 3D（需要深度）
        
        Args:
            points_2d: 2D 点 (N, 2)
            depth: 深度值 (N,)
        
        Returns:
            points_3d: 3D 点 (N, 3)
        """
        x = (points_2d[:, 0] - self.cx) / self.fx
        y = (points_2d[:, 1] - self.cy) / self.fy
        points_3d = np.stack([x * depth, y * depth, depth], axis=1)
        return points_3d


class Frame:
    """帧类 - 存储一帧图像的信息"""
    
    def __init__(self, frame_id: int, image: np.ndarray, 
                 kp: List, des: np.ndarray, pose: np.ndarray = None):
        """
        Args:
            frame_id: 帧 ID
            image: 图像
            kp: 关键点
            des: 描述子
            pose: 位姿 (4x4 变换矩阵)
        """
        self.frame_id = frame_id
        self.image = image
        self.kp = kp
        self.des = des
        self.pose = pose if pose is not None else np.eye(4)
        
        # 3D 地图点（初始化为 None）
        self.map_points_3d = None
        self.map_points_2d = None


class SimpleVO:
    """简单视觉里程计"""
    
    def __init__(self, camera: Camera, config: dict = None):
        """
        Args:
            camera: 相机模型
            config: 配置参数
        """
        self.camera = camera
        self.config = config or {}
        
        # ORB 特征提取器
        nfeatures = self.config.get('nfeatures', 1000)
        self.orb = cv2.ORB_create(nfeatures=nfeatures)
        
        # 匹配器
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
        
        # 帧序列
        self.frames = deque(maxlen=10)
        self.current_frame_id = 0
        
        # 轨迹
        self.trajectory = []
        self.current_pose = np.eye(4)
        
        # 地图点
        self.map_points_3d = []
        self.map_points_color = []
        
        # 配置参数
        self.min_matches = self.config.get('min_matches', 50)
        self.ransac_threshold = self.config.get('ransac_threshold', 1.0)
        self.triangulate_angle = self.config.get('triangulate_angle', 2.0)  # 度
    
    def extract_features(self, image: np.ndarray) -> Tuple[List, np.ndarray]:
        """提取特征"""
        kp, des = self.orb.detectAndCompute(image, None)
        return kp, des
    
    def match_features(self, des1: np.ndarray, des2: np.ndarray) -> List:
        """特征匹配"""
        matches = self.matcher.match(des1, des2)
        matches = sorted(matches, key=lambda x: x.distance)
        return matches
    
    def estimate_pose(self, kp1: List, kp2: List, matches: List,
                      points_3d: np.ndarray) -> Optional[np.ndarray]:
        """
        使用 PnP 估计位姿
        
        Args:
            kp1, kp2: 关键点
            matches: 匹配
            points_3d: 3D 地图点
        
        Returns:
            pose: 4x4 位姿矩阵
        """
        # 提取匹配点
        pts_3d = []
        pts_2d = []
        
        for m in matches:
            if m.queryIdx < len(points_3d):
                pts_3d.append(points_3d[m.queryIdx])
                pts_2d.append(kp2[m.trainIdx].pt)
        
        if len(pts_3d) < 4:
            return None
        
        pts_3d = np.array(pts_3d, dtype=np.float32)
        pts_2d = np.array(pts_2d, dtype=np.float32)
        
        # PnP + RANSAC
        success, rvec, tvec, inliers = cv2.solvePnPRansac(
            pts_3d, pts_2d, self.camera.K, self.camera.dist_coeffs,
            flags=cv2.SOLVEPNP_ITERATIVE
        )
        
        if not success:
            return None
        
        # 旋转向量转旋转矩阵
        R, _ = cv2.Rodrigues(rvec)
        
        # 构建变换矩阵
        pose = np.eye(4)
        pose[:3, :3] = R
        pose[:3, 3] = tvec.flatten()
        
        inlier_count = len(inliers) if inliers is not None else 0
        print(f"PnP 位姿估计：{inlier_count} 个内点")
        
        return pose
    
    def triangulate_points(self, kp1: List, kp2: List, matches: List,
                           pose1: np.ndarray, pose2: np.ndarray) -> np.ndarray:
        """
        三角化恢复 3D 点
        
        Args:
            kp1, kp2: 关键点
            matches: 匹配
            pose1, pose2: 两帧位姿
        
        Returns:
            points_3d: 3D 点
        """
        # 提取匹配点
        pts1 = np.float32([kp1[m.queryIdx].pt for m in matches]).reshape(-1, 1, 2)
        pts2 = np.float32([kp2[m.trainIdx].pt for m in matches]).reshape(-1, 1, 2)
        
        # 投影矩阵
        P1 = self.camera.K @ np.eye(3, 4)
        P2 = self.camera.K @ pose2[:3, :]
        
        # 三角化
        points_4d = cv2.triangulatePoints(P1, P2, pts1, pts2)
        points_3d = points_4d[:3] / points_4d[3]
        
        return points_3d.T
    
    def process_frame(self, image: np.ndarray) -> Optional[np.ndarray]:
        """
        处理新帧
        
        Args:
            image: 输入图像（灰度图）
        
        Returns:
            pose: 当前帧位姿
        """
        # 特征提取
        kp, des = self.extract_features(image)
        
        if kp is None or len(kp) < 10:
            print("特征点过少，跳过帧")
            return None
        
        current_pose = None
        
        if len(self.frames) > 0:
            # 有前一帧，进行匹配和位姿估计
            prev_frame = self.frames[-1]
            
            # 特征匹配
            matches = self.match_features(prev_frame.des, des)
            print(f"帧 {self.current_frame_id}: 匹配 {len(matches)} 对")
            
            if len(matches) >= self.min_matches:
                # 估计相对位姿
                if prev_frame.map_points_3d is not None and len(prev_frame.map_points_3d) > 0:
                    # 有 3D 地图点，使用 PnP
                    current_pose = self.estimate_pose(
                        prev_frame.kp, kp, matches,
                        prev_frame.map_points_3d
                    )
                else:
                    # 无 3D 点，使用本质矩阵
                    pts1 = np.float32([prev_frame.kp[m.queryIdx].pt for m in matches]).reshape(-1, 1, 2)
                    pts2 = np.float32([kp[m.trainIdx].pt for m in matches]).reshape(-1, 1, 2)
                    
                    E, mask = cv2.findEssentialMat(pts1, pts2, self.camera.K,
                                                    cv2.RANSAC, 0.999, 1.0)
                    _, R, t, _ = cv2.recoverPose(E, pts1, pts2, self.camera.K, mask=mask)
                    
                    # 构建相对位姿
                    T_rel = np.eye(4)
                    T_rel[:3, :3] = R
                    T_rel[:3, 3] = t.flatten()
                    
                    current_pose = prev_frame.pose @ T_rel
                    
                    # 三角化 3D 点
                    inlier_matches = [m for i, m in enumerate(matches) if mask[i]]
                    if len(inlier_matches) > 10:
                        points_3d = self.triangulate_points(
                            prev_frame.kp, kp, inlier_matches,
                            prev_frame.pose, current_pose
                        )
                        
                        # 过滤无效点
                        valid_mask = (points_3d[:, 2] > 0) & (points_3d[:, 2] < 100)
                        prev_frame.map_points_3d = points_3d[valid_mask]
                        prev_frame.map_points_2d = np.array([prev_frame.kp[m.queryIdx].pt 
                                                              for i, m in enumerate(inlier_matches) 
                                                              if valid_mask[i]])
                        
                        print(f"三角化 {len(prev_frame.map_points_3d)} 个 3D 点")
        
        if current_pose is None:
            # 第一帧或跟踪丢失，使用初始位姿
            current_pose = np.eye(4)
            print("使用初始位姿")
        
        # 创建新帧
        frame = Frame(self.current_frame_id, image, kp, des, current_pose)
        self.frames.append(frame)
        
        # 更新轨迹
        self.trajectory.append(current_pose.copy())
        self.current_pose = current_pose
        
        print(f"帧 {self.current_frame_id} 处理完成，位姿：{current_pose[:3, 3]}")
        
        self.current_frame_id += 1
        
        return current_pose
    
    def get_trajectory(self) -> np.ndarray:
        """获取轨迹"""
        positions = [pose[:3, 3] for pose in self.trajectory]
        return np.array(positions)
    
    def visualize_trajectory(self, save_path: str = 'trajectory.png'):
        """可视化轨迹"""
        positions = self.get_trajectory()
        
        if len(positions) == 0:
            print("无轨迹数据")
            return
        
        fig = plt.figure(figsize=(12, 5))
        
        # XY 平面
        ax1 = fig.add_subplot(121)
        ax1.plot(positions[:, 0], positions[:, 2], 'b-', linewidth=2)
        ax1.plot(positions[0, 0], positions[0, 2], 'go', markersize=10, label='Start')
        ax1.plot(positions[-1, 0], positions[-1, 2], 'ro', markersize=10, label='End')
        ax1.set_xlabel('X (m)')
        ax1.set_ylabel('Z (m)')
        ax1.set_title('Trajectory (XZ Plane)')
        ax1.legend()
        ax1.grid(True)
        ax1.axis('equal')
        
        # 3D 轨迹
        ax2 = fig.add_subplot(122, projection='3d')
        ax2.plot(positions[:, 0], positions[:, 1], positions[:, 2], 'b-', linewidth=2)
        ax2.scatter(positions[0, 0], positions[0, 1], positions[0, 2], 
                    c='g', s=100, label='Start')
        ax2.scatter(positions[-1, 0], positions[-1, 1], positions[-1, 2], 
                    c='r', s=100, label='End')
        ax2.set_xlabel('X')
        ax2.set_ylabel('Y')
        ax2.set_zlabel('Z')
        ax2.set_title('3D Trajectory')
        ax2.legend()
        
        plt.tight_layout()
        plt.savefig(save_path, dpi=150)
        print(f"轨迹已保存：{save_path}")


def main():
    """主函数 - 演示 VO"""
    print("=" * 60)
    print("简单视觉里程计（VO）")
    print("=" * 60)
    
    # 相机参数（示例）
    camera = Camera(fx=525.0, fy=525.0, cx=319.5, cy=239.5)
    
    # 创建 VO 系统
    vo = SimpleVO(camera, config={
        'nfeatures': 1000,
        'min_matches': 50,
        'ransac_threshold': 1.0
    })
    
    # 读取图像序列（替换为你的图像目录）
    image_dir = 'data/images'
    import glob
    image_files = sorted(glob.glob(f'{image_dir}/*.png'))
    
    if len(image_files) == 0:
        print(f"未在 {image_dir} 找到图像，使用示例...")
        # 创建示例
        print("请提供图像序列进行测试")
        return
    
    print(f"找到 {len(image_files)} 张图像")
    
    # 处理每一帧
    for img_path in image_files:
        print(f"\n处理：{img_path}")
        img = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
        
        if img is None:
            continue
        
        pose = vo.process_frame(img)
    
    # 可视化轨迹
    vo.visualize_trajectory()
    
    print("\n" + "=" * 60)
    print("VO 处理完成！")
    print("=" * 60)


if __name__ == '__main__':
    main()
