#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
SLAM 基础：特征提取与匹配
=========================
实现多种特征提取和匹配算法，是视觉 SLAM 的前端基础

依赖：
    pip install opencv-python numpy matplotlib
"""

import cv2
import numpy as np
import matplotlib.pyplot as plt
from typing import Tuple, List, Optional


class FeatureExtractor:
    """特征提取器基类"""
    
    def __init__(self, name: str):
        self.name = name
    
    def detect_and_compute(self, img: np.ndarray) -> Tuple[List, np.ndarray]:
        """
        检测关键点并计算描述子
        
        Args:
            img: 输入图像（灰度图）
        
        Returns:
            keypoints: 关键点列表
            descriptors: 描述子矩阵
        """
        raise NotImplementedError


class ORBExtractor(FeatureExtractor):
    """ORB 特征提取器"""
    
    def __init__(self, nfeatures: int = 1000):
        super().__init__("ORB")
        self.orb = cv2.ORB_create(nfeatures=nfeatures)
    
    def detect_and_compute(self, img: np.ndarray) -> Tuple[List, np.ndarray]:
        return self.orb.detectAndCompute(img, None)


class SIFTExtractor(FeatureExtractor):
    """SIFT 特征提取器"""
    
    def __init__(self, nfeatures: int = 0):
        super().__init__("SIFT")
        self.sift = cv2.SIFT_create(nfeatures=nfeatures)
    
    def detect_and_compute(self, img: np.ndarray) -> Tuple[List, np.ndarray]:
        return self.sift.detectAndCompute(img, None)


class AKAZEExtractor(FeatureExtractor):
    """AKAZE 特征提取器"""
    
    def __init__(self):
        super().__init__("AKAZE")
        self.akaze = cv2.AKAZE_create()
    
    def detect_and_compute(self, img: np.ndarray) -> Tuple[List, np.ndarray]:
        return self.akaze.detectAndCompute(img, None)


class FeatureMatcher:
    """特征匹配器"""
    
    def __init__(self, method: str = 'bf'):
        """
        Args:
            method: 'bf' (BruteForce) 或 'flann'
        """
        self.method = method
        
        if method == 'bf':
            # Hamming 距离用于 ORB/AKAZE
            self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
        elif method == 'flann':
            # FLANN 用于 SIFT
            index_params = dict(algorithm=1, trees=5)
            search_params = dict(checks=50)
            self.matcher = cv2.FlannBasedMatcher(index_params, search_params)
    
    def match(self, desc1: np.ndarray, desc2: np.ndarray, 
              ratio_test: bool = False) -> List:
        """
        特征匹配
        
        Args:
            desc1, desc2: 描述子
            ratio_test: 是否使用 Lowe's ratio test
        
        Returns:
            matches: 匹配列表
        """
        if ratio_test:
            # Lowe's ratio test
            raw_matches = self.matcher.knnMatch(desc1, desc2, k=2)
            matches = []
            for m, n in raw_matches:
                if m.distance < 0.75 * n.distance:
                    matches.append(m)
            return matches
        else:
            return self.matcher.match(desc1, desc2)


def extract_and_match(img1: np.ndarray, img2: np.ndarray,
                      method: str = 'orb',
                      ratio_test: bool = False) -> dict:
    """
    完整的特征提取和匹配流程
    
    Args:
        img1, img2: 输入图像（灰度图）
        method: 特征提取方法 ('orb', 'sift', 'akaze')
        ratio_test: 是否使用 ratio test
    
    Returns:
        results: 包含关键点、描述子、匹配结果的字典
    """
    # 选择特征提取器
    if method == 'orb':
        extractor = ORBExtractor()
        matcher = FeatureMatcher('bf')
    elif method == 'sift':
        extractor = SIFTExtractor()
        matcher = FeatureMatcher('flann')
    elif method == 'akaze':
        extractor = AKAZEExtractor()
        matcher = FeatureMatcher('bf')
    else:
        raise ValueError(f"Unknown method: {method}")
    
    # 特征提取
    kp1, des1 = extractor.detect_and_compute(img1)
    kp2, des2 = extractor.detect_and_compute(img2)
    
    print(f"{extractor.name} 特征提取:")
    print(f"  图像 1: {len(kp1)} 个关键点")
    print(f"  图像 2: {len(kp2)} 个关键点")
    
    # 特征匹配
    matches = matcher.match(des1, des2, ratio_test=ratio_test)
    print(f"  匹配数量：{len(matches)}")
    
    return {
        'kp1': kp1,
        'kp2': kp2,
        'des1': des1,
        'des2': des2,
        'matches': matches,
        'method': method
    }


def visualize_matches(img1: np.ndarray, img2: np.ndarray,
                      kp1: List, kp2: List, matches: List,
                      max_matches: int = 100) -> np.ndarray:
    """
    可视化特征匹配
    
    Args:
        img1, img2: 输入图像
        kp1, kp2: 关键点
        matches: 匹配
        max_matches: 最多显示的匹配数
    
    Returns:
        vis_img: 可视化图像
    """
    # 限制显示数量
    matches_vis = matches[:max_matches]
    
    # 绘制匹配
    vis_img = cv2.drawMatches(img1, kp1, img2, kp2, 
                               matches_vis, None,
                               flags=cv2.DrawMatchesFlags_NOT_DRAW_SINGLE_POINTS)
    
    return vis_img


def estimate_fundamental_matrix(kp1: List, kp2: List, 
                                 matches: List,
                                 K: Optional[np.ndarray] = None) -> dict:
    """
    估计基础矩阵/本质矩阵，恢复相对位姿
    
    Args:
        kp1, kp2: 关键点
        matches: 匹配
        K: 相机内参矩阵（如果提供则计算本质矩阵）
    
    Returns:
        results: 包含矩阵和位姿的字典
    """
    # 提取匹配点坐标
    pts1 = np.float32([kp1[m.queryIdx].pt for m in matches]).reshape(-1, 1, 2)
    pts2 = np.float32([kp2[m.trainIdx].pt for m in matches]).reshape(-1, 1, 2)
    
    if K is None:
        # 估计基础矩阵
        F, mask = cv2.findFundamentalMat(pts1, pts2, cv2.FM_RANSAC, 1.0)
        print(f"基础矩阵估计完成，内点：{mask.sum()}/{len(matches)}")
        
        return {
            'matrix': F,
            'type': 'fundamental',
            'mask': mask,
            'inliers': mask.sum()
        }
    else:
        # 估计本质矩阵
        E, mask = cv2.findEssentialMat(pts1, pts2, K, cv2.RANSAC, 0.999, 1.0)
        print(f"本质矩阵估计完成，内点：{mask.sum()}/{len(matches)}")
        
        # 恢复位姿
        _, R, t, _ = cv2.recoverPose(E, pts1, pts2, K, mask=mask)
        
        print(f"相对位姿:")
        print(f"  旋转矩阵:\n{R}")
        print(f"  平移向量:\n{t.flatten()}")
        
        return {
            'matrix': E,
            'type': 'essential',
            'mask': mask,
            'inliers': mask.sum(),
            'R': R,
            't': t
        }


def main():
    """主函数 - 演示特征提取和匹配"""
    print("=" * 60)
    print("SLAM 基础：特征提取与匹配")
    print("=" * 60)
    
    # 读取图像（替换为你的图像路径）
    img1_path = 'frame1.png'
    img2_path = 'frame2.png'
    
    try:
        img1_color = cv2.imread(img1_path)
        img2_color = cv2.imread(img2_path)
        img1 = cv2.cvtColor(img1_color, cv2.COLOR_BGR2GRAY)
        img2 = cv2.cvtColor(img2_color, cv2.COLOR_BGR2GRAY)
    except:
        print(f"无法加载图像，使用示例图像...")
        # 创建示例图像
        img1 = np.random.randint(0, 255, (480, 640), dtype=np.uint8)
        img2 = np.random.randint(0, 255, (480, 640), dtype=np.uint8)
    
    # 测试不同特征提取方法
    methods = ['orb', 'sift', 'akaze']
    
    for method in methods:
        print(f"\n{'='*40}")
        print(f"测试 {method.upper()} 特征")
        print(f"{'='*40}")
        
        try:
            results = extract_and_match(img1, img2, method=method, ratio_test=True)
            
            # 可视化
            vis_img = visualize_matches(
                img1, img2, 
                results['kp1'], results['kp2'], 
                results['matches']
            )
            
            # 保存可视化结果
            output_path = f'matches_{method}.png'
            cv2.imwrite(output_path, vis_img)
            print(f"匹配可视化已保存：{output_path}")
            
            # 估计基础矩阵
            if len(results['matches']) > 8:
                pose_results = estimate_fundamental_matrix(
                    results['kp1'], results['kp2'], 
                    results['matches']
                )
        
        except Exception as e:
            print(f"{method} 处理失败：{e}")
    
    print("\n" + "=" * 60)
    print("完成！")
    print("=" * 60)


if __name__ == '__main__':
    main()
