import krpc
import time

conn = krpc.connect()
vessel = conn.space_center.active_vessel


class PID:
    def __init__(self, setpoint=180):
        self.setpoint = setpoint  # 目标高度（设定值）
        
        # PID 系数（需根据实际情况调参）
        self.kp = 0.03        # 比例系数
        self.ki = 0.001       # 积分系数
        self.kd = 0.5         # 微分系数
        
        # 基础油门（悬停所需的大致油门值）
        self.base_throttle = 0.25
        
        # 状态变量
        self.integral = 0           # 积分累积值
        self.prev_error = 0         # 上一次误差（用于微分计算）
        self.prev_time = None       # 上一次时间戳
        
        # 限幅参数（防止积分饱和和输出超限）
        self.integral_max = 50      # 积分限幅
        self.output_min = 0.0       # 最小油门
        self.output_max = 1.0       # 最大油门
        
        # 微分滤波系数（0-1，越小滤波越强）
        self.derivative_filter = 0.3
        self.filtered_derivative = 0

    def compute(self, current_height):
        """
        计算 PID 输出
        
        Args:
            current_height: 当前高度
            
        Returns:
            油门输出值（0.0 - 1.0）
        """
        current_time = time.time()
        
        # 计算误差（目标 - 当前，高度不足时误差为正）
        error = self.setpoint - current_height
        
        # 计算时间间隔 dt
        if self.prev_time is None:
            dt = 0.1  # 首次运行使用默认值
        else:
            dt = current_time - self.prev_time
            if dt <= 0:
                dt = 0.1  # 防止除零
        
        # === P 比例项 ===
        p_term = self.kp * error
        
        # === I 积分项（带限幅防止积分饱和）===
        self.integral += error * dt
        # 积分限幅（Anti-windup）
        self.integral = max(-self.integral_max, min(self.integral_max, self.integral))
        i_term = self.ki * self.integral
        
        # === D 微分项（使用误差变化率，带低通滤波）===
        if self.prev_time is not None:
            raw_derivative = (error - self.prev_error) / dt
            # 低通滤波减少噪声
            self.filtered_derivative = (
                self.derivative_filter * raw_derivative + 
                (1 - self.derivative_filter) * self.filtered_derivative
            )
        d_term = self.kd * self.filtered_derivative
        
        # === 计算总输出 ===
        output = self.base_throttle + p_term + i_term + d_term
        
        # 输出限幅
        output = max(self.output_min, min(self.output_max, output))
        
        # 更新状态
        self.prev_error = error
        self.prev_time = current_time
        
        # 调试输出
        print(f"高度: {current_height:.1f}m | 误差: {error:.1f}m | "
              f"P: {p_term:.3f} | I: {i_term:.3f} | D: {d_term:.3f} | "
              f"油门: {output:.3f}")
        
        return output
    
    def reset(self):
        """重置 PID 状态（切换目标时调用）"""
        self.integral = 0
        self.prev_error = 0
        self.prev_time = None
        self.filtered_derivative = 0
    
    def set_target(self, new_setpoint):
        """设置新的目标高度"""
        self.setpoint = new_setpoint
        self.reset()


if __name__ == "__main__":
    # 创建 PID 控制器实例（只创建一次！）
    pid_controller = PID(setpoint=180)
    
    # 激活下一级（点火）
    vessel.control.activate_next_stage()
    
    # 主控制循环
    try:
        while True:
            # 获取当前高度
            current_height = vessel.flight().surface_altitude
            
            # 计算油门输出
            throttle = pid_controller.compute(current_height)
            
            # 应用油门
            vessel.control.throttle = throttle
            
            # 控制循环频率（约 10Hz）
            time.sleep(0.1)
            
    except KeyboardInterrupt:
        print("\n控制终止，关闭油门")
        vessel.control.throttle = 0.0
