#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
IMU 数据处理与积分
==================
实现 IMU 数据读取、可视化、积分和预积分

依赖：
    pip install numpy matplotlib pandas
"""

import numpy as np
import matplotlib.pyplot as plt
from typing import Tuple, Optional
from dataclasses import dataclass


@dataclass
class IMUData:
    """IMU 数据类"""
    timestamp: float  # 时间戳（秒）
    accel: np.ndarray  # 加速度 (3,)
    gyro: np.ndarray  # 角速度 (3,)


class IMUParser:
    """IMU 数据解析器"""
    
    @staticmethod
    def parse_euroc(filename: str) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        解析 EuRoC 格式 IMU 数据
        
        格式：timestamp,ax,ay,az,wx,wy,wz
        
        Args:
            filename: 数据文件路径
        
        Returns:
            timestamps, accel, gyro
        """
        data = np.loadtxt(filename, delimiter=',')
        
        timestamps = data[:, 0] / 1e9  # ns -> s
        accel = data[:, 1:4]  # m/s²
        gyro = data[:, 4:7]  # rad/s
        
        return timestamps, accel, gyro
    
    @staticmethod
    def parse_tum(filename: str) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        解析 TUM 格式 IMU 数据
        
        格式：timestamp ax ay az wx wy wz
        
        Args:
            filename: 数据文件路径
        
        Returns:
            timestamps, accel, gyro
        """
        data = np.loadtxt(filename)
        
        timestamps = data[:, 0]
        accel = data[:, 1:4]
        gyro = data[:, 4:7]
        
        return timestamps, accel, gyro


class IMUVisualizer:
    """IMU 数据可视化"""
    
    @staticmethod
    def plot_imu(timestamps: np.ndarray, accel: np.ndarray, 
                 gyro: np.ndarray, save_path: str = 'imu_data.png'):
        """
        绘制 IMU 数据
        
        Args:
            timestamps: 时间戳
            accel: 加速度
            gyro: 角速度
            save_path: 保存路径
        """
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(14, 8))
        
        # 陀螺仪
        ax1.plot(timestamps, gyro[:, 0], 'r-', label='wx', linewidth=1)
        ax1.plot(timestamps, gyro[:, 1], 'g-', label='wy', linewidth=1)
        ax1.plot(timestamps, gyro[:, 2], 'b-', label='wz', linewidth=1)
        ax1.set_xlabel('Time (s)', fontsize=12)
        ax1.set_ylabel('Angular Velocity (rad/s)', fontsize=12)
        ax1.set_title('Gyroscope Data', fontsize=14)
        ax1.legend(loc='upper right')
        ax1.grid(True, alpha=0.3)
        
        # 加速度计
        ax2.plot(timestamps, accel[:, 0], 'r-', label='ax', linewidth=1)
        ax2.plot(timestamps, accel[:, 1], 'g-', label='ay', linewidth=1)
        ax2.plot(timestamps, accel[:, 2], 'b-', label='az', linewidth=1)
        ax2.set_xlabel('Time (s)', fontsize=12)
        ax2.set_ylabel('Acceleration (m/s²)', fontsize=12)
        ax2.set_title('Accelerometer Data', fontsize=14)
        ax2.legend(loc='upper right')
        ax2.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(save_path, dpi=150)
        print(f"IMU 数据可视化已保存：{save_path}")
    
    @staticmethod
    def plot_imu_statistics(timestamps: np.ndarray, accel: np.ndarray,
                            gyro: np.ndarray, save_path: str = 'imu_stats.png'):
        """
        绘制 IMU 统计信息
        
        Args:
            timestamps: 时间戳
            accel: 加速度
            gyro: 角速度
            save_path: 保存路径
        """
        # 计算统计量
        accel_norm = np.linalg.norm(accel, axis=1)
        gyro_norm = np.linalg.norm(gyro, axis=1)
        
        fig, axes = plt.subplots(2, 2, figsize=(14, 10))
        
        # 加速度范数
        axes[0, 0].plot(timestamps, accel_norm, 'b-', linewidth=1)
        axes[0, 0].axhline(y=9.81, color='r', linestyle='--', label='g=9.81 m/s²')
        axes[0, 0].set_xlabel('Time (s)')
        axes[0, 0].set_ylabel('Acceleration Norm (m/s²)')
        axes[0, 0].set_title('Acceleration Norm')
        axes[0, 0].legend()
        axes[0, 0].grid(True, alpha=0.3)
        
        # 角速度范数
        axes[0, 1].plot(timestamps, gyro_norm, 'b-', linewidth=1)
        axes[0, 1].set_xlabel('Time (s)')
        axes[0, 1].set_ylabel('Angular Velocity Norm (rad/s)')
        axes[0, 1].set_title('Angular Velocity Norm')
        axes[0, 1].grid(True, alpha=0.3)
        
        # 加速度直方图
        axes[1, 0].hist(accel_norm, bins=50, color='b', alpha=0.7)
        axes[1, 0].axvline(x=9.81, color='r', linestyle='--', label='g=9.81 m/s²')
        axes[1, 0].set_xlabel('Acceleration Norm (m/s²)')
        axes[1, 0].set_ylabel('Frequency')
        axes[1, 0].set_title('Acceleration Distribution')
        axes[1, 0].legend()
        axes[1, 0].grid(True, alpha=0.3)
        
        # 角速度直方图
        axes[1, 1].hist(gyro_norm, bins=50, color='b', alpha=0.7)
        axes[1, 1].set_xlabel('Angular Velocity Norm (rad/s)')
        axes[1, 1].set_ylabel('Frequency')
        axes[1, 1].set_title('Angular Velocity Distribution')
        axes[1, 1].grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.savefig(save_path, dpi=150)
        print(f"IMU 统计信息已保存：{save_path}")


class IMUIntegrator:
    """IMU 积分器"""
    
    def __init__(self, g: float = 9.81):
        """
        Args:
            g: 重力加速度 (m/s²)
        """
        self.g = g
        
        # 状态
        self.p = np.zeros(3)  # 位置
        self.v = np.zeros(3)  # 速度
        self.R = np.eye(3)  # 旋转矩阵
        
        # 历史
        self.trajectory = []
        self.velocities = []
    
    def _skew(self, w: np.ndarray) -> np.ndarray:
        """反对称矩阵"""
        return np.array([[0, -w[2], w[1]],
                        [w[2], 0, -w[0]],
                        [-w[1], w[0], 0]])
    
    def integrate(self, accel: np.ndarray, gyro: np.ndarray, 
                  dt: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        积分一步 IMU 数据（欧拉积分）
        
        Args:
            accel: 加速度计测量 (m/s²)
            gyro: 陀螺仪测量 (rad/s)
            dt: 时间间隔 (s)
        
        Returns:
            p, v, R: 更新后的位置、速度、旋转
        """
        # 旋转更新（一阶近似）
        dR = self._skew(gyro) * dt
        self.R = self.R @ (np.eye(3) + dR)
        
        # 正交化旋转矩阵
        U, _, Vt = np.linalg.svd(self.R)
        self.R = U @ Vt
        
        # 加速度转换到世界坐标系
        accel_world = self.R @ accel + np.array([0, 0, -self.g])
        
        # 速度更新
        self.v = self.v + accel_world * dt
        
        # 位置更新
        self.p = self.p + self.v * dt
        
        # 记录历史
        self.trajectory.append(self.p.copy())
        self.velocities.append(self.v.copy())
        
        return self.p.copy(), self.v.copy(), self.R.copy()
    
    def integrate_rk4(self, accel: np.ndarray, gyro: np.ndarray,
                      dt: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        RK4 积分（更高精度）
        
        Args:
            accel: 加速度计测量
            gyro: 陀螺仪测量
            dt: 时间间隔
        
        Returns:
            p, v, R: 更新后的状态
        """
        # 保存当前状态
        p0, v0, R0 = self.p.copy(), self.v.copy(), self.R.copy()
        
        # k1
        a1 = self.R @ accel + np.array([0, 0, -self.g])
        dv1 = a1
        dp1 = v0
        dR1 = self._skew(gyro) @ R0
        
        # k2
        R1 = R0 + 0.5 * dt * dR1
        a2 = R1 @ accel + np.array([0, 0, -self.g])
        dv2 = a2
        dp2 = v0 + 0.5 * dt * dv1
        
        # k3
        R2 = R0 + 0.5 * dt * dR1
        a3 = R2 @ accel + np.array([0, 0, -self.g])
        dv3 = a3
        dp3 = v0 + 0.5 * dt * dv2
        
        # k4
        R3 = R0 + dt * dR1
        a4 = R3 @ accel + np.array([0, 0, -self.g])
        dv4 = a4
        dp4 = v0 + dt * dv3
        
        # 更新
        self.v = v0 + dt * (dv1 + 2*dv2 + 2*dv3 + dv4) / 6
        self.p = p0 + dt * (dp1 + 2*dp2 + 2*dp3 + dp4) / 6
        self.R = R0 + dt * (dR1 + 2*dR2 + 2*dR3 + dR4) / 6
        
        # 正交化
        U, _, Vt = np.linalg.svd(self.R)
        self.R = U @ Vt
        
        return self.p.copy(), self.v.copy(), self.R.copy()
    
    def reset(self):
        """重置状态"""
        self.p = np.zeros(3)
        self.v = np.zeros(3)
        self.R = np.eye(3)
        self.trajectory = []
        self.velocities = []
    
    def get_trajectory(self) -> np.ndarray:
        """获取轨迹"""
        return np.array(self.trajectory)
    
    def visualize_trajectory(self, save_path: str = 'imu_trajectory.png'):
        """可视化 IMU 积分轨迹"""
        traj = self.get_trajectory()
        
        if len(traj) == 0:
            print("无轨迹数据")
            return
        
        fig = plt.figure(figsize=(14, 5))
        
        # XY 平面
        ax1 = fig.add_subplot(121)
        ax1.plot(traj[:, 0], traj[:, 1], 'b-', linewidth=1)
        ax1.plot(traj[0, 0], traj[0, 1], 'go', markersize=10, label='Start')
        ax1.plot(traj[-1, 0], traj[-1, 1], 'ro', markersize=10, label='End')
        ax1.set_xlabel('X (m)')
        ax1.set_ylabel('Y (m)')
        ax1.set_title('IMU Trajectory (XY Plane)')
        ax1.legend()
        ax1.grid(True, alpha=0.3)
        ax1.axis('equal')
        
        # 3D 轨迹
        ax2 = fig.add_subplot(122, projection='3d')
        ax2.plot(traj[:, 0], traj[:, 1], traj[:, 2], 'b-', linewidth=1)
        ax2.scatter(traj[0, 0], traj[0, 1], traj[0, 2], c='g', s=100, label='Start')
        ax2.scatter(traj[-1, 0], traj[-1, 1], traj[-1, 2], c='r', s=100, label='End')
        ax2.set_xlabel('X')
        ax2.set_ylabel('Y')
        ax2.set_zlabel('Z')
        ax2.set_title('3D IMU Trajectory')
        ax2.legend()
        
        plt.tight_layout()
        plt.savefig(save_path, dpi=150)
        print(f"IMU 轨迹已保存：{save_path}")


class IMUPreintegrator:
    """IMU 预积分器（简化版）"""
    
    def __init__(self, noise_acc: float = 0.01, noise_gyro: float = 0.001):
        """
        Args:
            noise_acc: 加速度计噪声
            noise_gyro: 陀螺仪噪声
        """
        self.noise_acc = noise_acc
        self.noise_gyro = noise_gyro
        
        # 预积分量
        self.delta_p = np.zeros(3)
        self.delta_v = np.zeros(3)
        self.delta_R = np.eye(3)
        
        # 偏置
        self.ba = np.zeros(3)
        self.bg = np.zeros(3)
        
        # 雅可比（用于优化）
        self.J = np.eye(9)
    
    def _skew(self, w: np.ndarray) -> np.ndarray:
        """反对称矩阵"""
        return np.array([[0, -w[2], w[1]],
                        [w[2], 0, -w[0]],
                        [-w[1], w[0], 0]])
    
    def integrate(self, accel: np.ndarray, gyro: np.ndarray, 
                  dt: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        预积分一步
        
        Args:
            accel: 加速度计测量
            gyro: 陀螺仪测量
            dt: 时间间隔
        
        Returns:
            delta_p, delta_v, delta_R
        """
        # 去偏置
        accel_unbias = accel - self.ba
        gyro_unbias = gyro - self.bg
        
        # 旋转增量
        dR = self._skew(gyro_unbias) * dt
        self.delta_R = self.delta_R @ (np.eye(3) + dR)
        
        # 正交化
        U, _, Vt = np.linalg.svd(self.delta_R)
        self.delta_R = U @ Vt
        
        # 速度增量
        self.delta_v = self.delta_v + self.delta_R @ accel_unbias * dt
        
        # 位置增量
        self.delta_p = self.delta_p + self.delta_v * dt + \
                       0.5 * self.delta_R @ accel_unbias * dt * dt
        
        return self.delta_p.copy(), self.delta_v.copy(), self.delta_R.copy()
    
    def reset(self):
        """重置预积分量"""
        self.delta_p = np.zeros(3)
        self.delta_v = np.zeros(3)
        self.delta_R = np.eye(3)
        self.J = np.eye(9)


def main():
    """主函数 - 演示 IMU 处理"""
    print("=" * 60)
    print("IMU 数据处理与积分")
    print("=" * 60)
    
    # 示例：使用 EuRoC 数据
    data_file = 'data/imu0.csv'
    
    try:
        # 解析数据
        timestamps, accel, gyro = IMUParser.parse_euroc(data_file)
        print(f"加载 {len(timestamps)} 条 IMU 数据")
        print(f"时间范围：{timestamps[0]:.2f} - {timestamps[-1]:.2f} s")
        print(f"加速度范围：{accel.min():.2f} - {accel.max():.2f} m/s²")
        print(f"角速度范围：{gyro.min():.2f} - {gyro.max():.2f} rad/s")
        
        # 可视化
        IMUVisualizer.plot_imu(timestamps, accel, gyro)
        IMUVisualizer.plot_imu_statistics(timestamps, accel, gyro)
        
        # 积分
        integrator = IMUIntegrator()
        
        for i in range(1, len(timestamps)):
            dt = timestamps[i] - timestamps[i-1]
            integrator.integrate(accel[i], gyro[i], dt)
        
        # 可视化轨迹
        integrator.visualize_trajectory()
        
    except FileNotFoundError:
        print(f"数据文件 {data_file} 未找到")
        print("请下载 EuRoC 数据集或提供 IMU 数据文件")
        
        # 生成示例数据
        print("\n生成示例 IMU 数据...")
        n = 1000
        dt = 0.01
        timestamps = np.arange(n) * dt
        
        # 模拟静止 + 匀速运动
        accel = np.random.randn(n, 3) * 0.01 + np.array([0, 0, 9.81])
        gyro = np.random.randn(n, 3) * 0.001
        
        # 添加一段运动
        accel[100:200, 0] += 1.0  # X 方向加速
        gyro[300:400, 2] += 0.5  # Z 轴旋转
        
        # 可视化
        IMUVisualizer.plot_imu(timestamps, accel, gyro, 'imu_demo.png')
        
        # 积分
        integrator = IMUIntegrator()
        for i in range(1, n):
            integrator.integrate(accel[i], gyro[i], dt)
        
        integrator.visualize_trajectory('imu_demo_trajectory.png')
    
    print("\n" + "=" * 60)
    print("IMU 处理完成！")
    print("=" * 60)


if __name__ == '__main__':
    main()
