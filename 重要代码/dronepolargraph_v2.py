#!/usr/bin/env python3
"""
================================================
  DronePolargraph 无人机蜘蛛绘图机 — Python地面站
================================================
  作者：mocraft
  说明：本文件为教学用途，每个模块都有详细注释。
        学生可以在此基础上修改、调试和扩展功能。

  依赖库（首次运行前安装）：
      pip install pyserial Pillow numpy

  运行方式：
      python dronepolargraph_gs.py

  文件结构：
    ┌─ 第1部分：参数配置（最常修改这里）
    ├─ 第2部分：逆运动学 IK（坐标 → 绳长）
    ├─ 第3部分：图像处理（灰度、边缘、抖动）
    ├─ 第4部分：G-code 生成（图像 → 运动指令）
    ├─ 第5部分：串口通信
    └─ 第6部分：GUI界面（tkinter）
================================================
"""

import tkinter as tk
from tkinter import ttk, filedialog, messagebox, scrolledtext
import serial
import serial.tools.list_ports
import threading
import time
import math
import numpy as np
from PIL import Image, ImageTk, ImageFilter, ImageEnhance

# ================================================================
#  第1部分：参数配置
#  ----------------------------------------------------------------
#  修改这里的数值来匹配你的实际硬件安装尺寸。
#  单位全部是 mm（毫米）。
# ================================================================

class Config:
    # --- 新几何结构参数 ---
    # 电机和笔在同一块板子上，绳子从板子上的电机连接到上方固定点

    # 电机间距：两个电机在板子上的水平距离
    MOTOR_SEP    = 350      # 单位：mm，两个电机相距35厘米

    # 固定点间距：左右上方固定点之间的水平距离
    ANCHOR_SEP   = 800      # 单位：mm，固定点相距80厘米

    # 初始高度差：笔初始位置到固定点的垂直距离
    # 正值表示固定点在笔上方
    # 初始绳长 = sqrt(225² + 213.25²) ≈ 310mm
    INITIAL_H    = 213.25   # 单位：mm，根据实际安装位置修改

    # --- 画布参数 ---
    CANVAS_W     = 400      # 绘图区域宽度 mm
    CANVAS_H     = 400      # 绘图区域高度 mm

    # ★ 绘图区Y轴偏移 (mm)：将整个绘图区域向下平移，使Y≤0
    #   避免笔太靠近上方锚点（Y>0 → 绳长过短 → IK近奇异 → 画不直）
    #   成功版自测全部在Y=0处运行，所以设置此偏移让光栅扫描也从Y=0开始向下
    DRAWING_Y_OFFSET = 200  # 把画布顶部从Y=+200下移到Y=0

    # --- 串口参数 ---
    BAUDRATE = 115200
    # 每行G-code发送后等待 "ok" 回复的超时时间（秒）
    SERIAL_TIMEOUT = 5.0

    # --- G-code 生成参数（默认值，GUI中可调节）---
    DEFAULT_THRESHOLD = 128  # 黑白阈值 (0-255)
    DEFAULT_SPACING   = 3    # 扫描行间距 mm
    DEFAULT_EDGE_THR  = 60   # 边缘检测灵敏度
    DEFAULT_SCALE     = 80   # 图像缩放百分比
    DEFAULT_MIN_SEGMENT = 3  # 最短线段长度 mm（短于此值跳过，避免电机抖动）


# ================================================================
#  第2部分：逆运动学 IK（Inverse Kinematics）
#  ----------------------------------------------------------------
#  输入：笔的 XY 坐标（画布中心为原点）
#  输出：两根绳子各自需要的长度（mm）
#
#  新几何结构：
#    电机和笔在同一块板子上，绳子从板子上的电机连接到上方固定点
#    左电机 M1 相对于笔的位置：(-MOTOR_SEP/2, 0)
#    右电机 M2 相对于笔的位置：( MOTOR_SEP/2, 0)
#    左固定点 A = (-ANCHOR_SEP/2,  INITIAL_H)
#    右固定点 B = ( ANCHOR_SEP/2,  INITIAL_H)
#    笔位置 P = (x, y)
#
#  当笔移动到 (x, y) 时：
#    左电机位置 = (x - MOTOR_SEP/2, y)
#    右电机位置 = (x + MOTOR_SEP/2, y)
#
#    L1 = |M1A| = sqrt((x - MOTOR_SEP/2 - Ax)^2 + (y - Ay)^2)
#    L2 = |M2B| = sqrt((x + MOTOR_SEP/2 - Bx)^2 + (y - By)^2)
#
#  注意：坐标系 Y 轴向上为正，固定点在笔初始位置上方。
# ================================================================

def compute_rope_lengths(x: float, y: float) -> tuple[float, float]:
    """
    计算从两个固定点到电机位置的绳子长度。

    参数:
        x: 笔X坐标 (mm, 画布中心为原点，向右为正)
        y: 笔Y坐标 (mm, 向上为正)

    返回:
        (L1, L2) -- 左绳长度, 右绳长度 (mm)
    """
    # 电机相对于笔的偏移
    motor_offset = Config.MOTOR_SEP / 2  # 175mm

    # 固定点坐标
    anchor_x = Config.ANCHOR_SEP / 2     # 290mm
    anchor_y = Config.INITIAL_H          # 200mm

    # 当笔移动到 (x, y) 时，电机位置
    left_motor_x = x - motor_offset
    right_motor_x = x + motor_offset

    # 左固定点位置
    left_anchor_x = -anchor_x
    left_anchor_y = anchor_y

    # 右固定点位置
    right_anchor_x = anchor_x
    right_anchor_y = anchor_y

    # 计算绳长
    L1 = math.sqrt((left_motor_x - left_anchor_x) ** 2 + (y - left_anchor_y) ** 2)
    L2 = math.sqrt((right_motor_x - right_anchor_x) ** 2 + (y - right_anchor_y) ** 2)

    return L1, L2




# ================================================================
#  第3部分：图像处理
#  ----------------------------------------------------------------
#  包含三种处理方式，学生可以尝试修改参数来改变绘图效果：
#    1. 光栅扫描：逐行扫描，适合大面积填充图形
#    2. 边缘检测：只画轮廓，线条感强
#    3. 抖动半调：用密度模拟灰度，效果类似报纸印刷
# ================================================================

def apply_brightness_contrast(img: Image.Image, brightness: int, contrast: int) -> Image.Image:
    """
    调整图像的亮度和对比度。

    参数:
        img: PIL图像对象
        brightness: 亮度调整量 (-100 到 +100)
        contrast:   对比度调整量 (-100 到 +100)
    """
    # 亮度调整
    if brightness != 0:
        factor = (brightness + 100) / 100.0
        img = ImageEnhance.Brightness(img).enhance(factor)

    # 对比度调整
    if contrast != 0:
        factor = (contrast + 100) / 100.0
        img = ImageEnhance.Contrast(img).enhance(factor)

    return img


def to_grayscale(img: Image.Image) -> np.ndarray:
    """
    将图像转为灰度 numpy 数组。
    灰度公式: G = 0.299*R + 0.587*G + 0.114*B（人眼感知权重）
    """
    gray_img = img.convert("L")
    return np.array(gray_img, dtype=np.float32)


def sobel_edge_detection(gray: np.ndarray, threshold: float) -> np.ndarray:
    """
    Sobel 边缘检测算法。
    通过计算像素梯度来找出边缘（亮度变化剧烈的区域）。

    参数:
        gray:      灰度图像数组 (H×W)
        threshold: 边缘阈值，越小检测到的边缘越多

    返回:
        二值数组，1=边缘, 0=非边缘
    """
    h, w = gray.shape
    edges = np.zeros((h, w), dtype=np.uint8)

    for y in range(1, h - 1):
        for x in range(1, w - 1):
            # 取3×3邻域
            p = gray[y-1:y+2, x-1:x+2]
            # Sobel 算子：X方向梯度（检测竖向边缘）
            gx = (-p[0,0] + p[0,2] - 2*p[1,0] + 2*p[1,2] - p[2,0] + p[2,2])
            # Sobel 算子：Y方向梯度（检测横向边缘）
            gy = (-p[0,0] - 2*p[0,1] - p[0,2] + p[2,0] + 2*p[2,1] + p[2,2])
            # 梯度幅值
            magnitude = math.sqrt(gx*gx + gy*gy)
            edges[y, x] = 1 if magnitude > threshold else 0

    return edges


def sobel_fast(gray: np.ndarray, threshold: float) -> np.ndarray:
    """
    使用 numpy 向量化的快速 Sobel 边缘检测（推荐使用此版本）。
    与 sobel_edge_detection 结果相同，但速度快 100 倍以上。
    """
    # 将图像值归一化
    g = gray.astype(np.float32)

    # Sobel 卷积（手动实现，不依赖 scipy）
    # X方向卷积核: [[-1,0,1],[-2,0,2],[-1,0,1]]
    gx = ( -g[:-2, :-2] + g[:-2, 2:]
           -2*g[1:-1, :-2] + 2*g[1:-1, 2:]
           -g[2:, :-2] + g[2:, 2:] )

    # Y方向卷积核: [[-1,-2,-1],[0,0,0],[1,2,1]]
    gy = ( -g[:-2, :-2] - 2*g[:-2, 1:-1] - g[:-2, 2:]
           +g[2:, :-2] + 2*g[2:, 1:-1] + g[2:, 2:] )

    mag = np.sqrt(gx**2 + gy**2)

    # 补边框
    result = np.zeros(gray.shape, dtype=np.uint8)
    result[1:-1, 1:-1] = (mag > threshold).astype(np.uint8)
    return result


def floyd_steinberg_dither(gray: np.ndarray, threshold: float = 128) -> np.ndarray:
    """
    Floyd-Steinberg 误差扩散抖动算法。

    原理：将量化误差（黑/白判断的误差）按比例扩散给周边像素，
          使得整体看起来有中间灰度，而不是只有纯黑白。

    误差扩散系数：
        已处理像素  [ *  7/16 ]
                   [3/16 5/16 1/16]
    """
    h, w = gray.shape
    d = gray.copy().astype(np.float32)
    out = np.zeros((h, w), dtype=np.uint8)

    for y in range(h):
        for x in range(w):
            old_val = d[y, x]
            # 量化：和阈值比较，判断是黑还是白
            new_val = 0.0 if old_val < threshold else 255.0
            out[y, x] = 1 if new_val == 0 else 0  # 1=画, 0=不画

            # 计算量化误差
            err = old_val - new_val

            # 按 Floyd-Steinberg 系数扩散误差到周边像素
            if x + 1 < w:
                d[y, x+1]     += err * 7.0 / 16.0
            if y + 1 < h:
                if x > 0:
                    d[y+1, x-1] += err * 3.0 / 16.0
                d[y+1, x]     += err * 5.0 / 16.0
                if x + 1 < w:
                    d[y+1, x+1] += err * 1.0 / 16.0

    return out


# ================================================================
#  第4部分：G-code 生成
#  ----------------------------------------------------------------
#  将图像的二值掩码（哪些像素需要画）转换为 G-code 运动指令。
#
#  G-code 常用指令说明：
#    G0 X.. Y..  → 快速移动到坐标（抬笔移动）
#    G1 X.. Y..  → 直线切削移动（落笔画线）
#    M3          → 落笔（舵机转到落笔角度）
#    M5          → 抬笔（舵机转到抬笔角度）
# ================================================================

class GcodeGenerator:
    """
    G-code 生成器。
    使用方法：
        gen = GcodeGenerator(threshold=128, spacing_mm=3, scale=0.8)
        gcode_lines = gen.generate(image, mode='raster')
    """

    def __init__(self, threshold=128, spacing_mm=3, edge_thr=60,
                 scale=0.8, brightness=0, contrast=0, min_segment_mm=3):
        self.threshold      = threshold
        self.spacing_mm     = spacing_mm
        self.edge_thr       = edge_thr
        self.scale          = scale        # 0.1 ~ 1.0
        self.brightness     = brightness   # -100 ~ +100
        self.contrast       = contrast     # -100 ~ +100
        self.min_segment_mm = min_segment_mm  # 最短线段长度mm

        # 处理分辨率：每mm对应多少像素（越高越精细，但越慢）
        self.px_per_mm = 2              # 2px/mm = 0.5mm精度

    def generate(self, pil_image: Image.Image, mode: str = 'raster') -> list[str]:
        """
        主入口：将 PIL 图像转换为 G-code 列表。

        参数:
            pil_image: 已载入的PIL图像
            mode:      'raster'（光栅）| 'outline'（轮廓）| 'dither'（抖动）

        返回:
            G-code 字符串列表，每行一条指令
        """
        # --- 计算绘图尺寸 ---
        draw_w = Config.CANVAS_W * self.scale
        draw_h = Config.CANVAS_H * self.scale
        aspect = pil_image.width / pil_image.height

        # 等比例缩放，确保图像不超出画布
        if aspect > draw_w / draw_h:
            fit_w, fit_h = draw_w, draw_w / aspect
        else:
            fit_w, fit_h = draw_h * aspect, draw_h

        # --- 缩放图像到处理分辨率 ---
        img_w = round(fit_w * self.px_per_mm)
        img_h = round(fit_h * self.px_per_mm)
        img = pil_image.resize((img_w, img_h), Image.LANCZOS)

        # --- 亮度/对比度调整 ---
        img = apply_brightness_contrast(img, self.brightness, self.contrast)

        # --- 获取灰度矩阵 ---
        gray = to_grayscale(img)

        # --- 像素坐标 → G-code坐标的转换函数 ---
        #   X: 居中映射，范围 [-fit_w/2, +fit_w/2]
        #   Y: 居中映射到画布物理中心 (Y=-DRAWING_Y_OFFSET=-200)
        #      图像顶部 → -DRAWING_Y_OFFSET + fit_h/2
        #      图像底部 → -DRAWING_Y_OFFSET - fit_h/2
        #      整幅图在Y≤0安全区内，且相对画布视觉居中
        def to_gx(px):  return (px / img_w) * fit_w - fit_w / 2
        def to_gy(py):  return -Config.DRAWING_Y_OFFSET + fit_h/2 - (py / img_h) * fit_h

        # --- G-code 文件头 ---
        lines = [
            "; DronePolargraph G-code",
            f"; mocraft | Mode:{mode} | Size:{fit_w:.0f}x{fit_h:.0f}mm",
            f"; Generated at {time.strftime('%Y-%m-%d %H:%M:%S')}",
            f"G0 X0 Y{-Config.DRAWING_Y_OFFSET:.2f} Z1",
        ]

        # --- 根据模式生成路径 ---
        if mode == 'outline':
            mask = sobel_fast(gray, self.edge_thr)
        elif mode == 'dither':
            mask = floyd_steinberg_dither(gray, self.threshold)
        else:  # raster
            mask = (gray < self.threshold).astype(np.uint8)

        step_px = max(1, round(self.spacing_mm * self.px_per_mm))
        lines += self._mask_to_gcode(mask, img_w, img_h, to_gx, to_gy, step_px)

        # --- G-code 文件尾 ---
        lines += [f"G0 X0 Y{-Config.DRAWING_Y_OFFSET:.2f} Z1", "; END"]
        return lines

    def _mask_to_gcode(self, mask, w, h, to_gx, to_gy, step_px) -> list[str]:
        """
        将二值掩码（1=画, 0=不画）转换为 G-code 运动指令。

        ★ 关键改进（解决光栅扫描画不直的问题）：
          1. 使用 Z 轴内联控笔（G0 Z1=抬笔移动, G1 Z-1=落笔画线）
             替代分离的 M3/M5 指令 → 减少串口往返次数
          2. 过滤短于 min_segment_mm 的线段 → 避免DC电机在极短距离下定位不准
          3. Y 坐标从 Y∈[0, -fit_h] 安全区（远离锚点IK奇异区）

        奇偶行使用双向扫描（蛇形路径），减少不必要的抬笔移动。
        """
        lines = []
        row_idx = 0
        min_seg_px = max(2, int(self.min_segment_mm * self.px_per_mm))

        for y in range(0, h, step_px):
            row_idx += 1
            xs = range(0, w) if row_idx % 2 == 1 else range(w - 1, -1, -1)
            direction = 1 if row_idx % 2 == 1 else -1

            in_segment = False
            seg_start_x = 0

            for x in xs:
                is_dark = (mask[y, x] == 1)

                if is_dark and not in_segment:
                    seg_start_x = x
                    in_segment  = True

                elif not is_dark and in_segment:
                    seg_end_x = x - direction
                    seg_len_px = abs(seg_end_x - seg_start_x) + 1
                    if seg_len_px >= min_seg_px:
                        if direction == 1:
                            sx, ex = seg_start_x, seg_end_x
                        else:
                            sx, ex = seg_end_x, seg_start_x
                        gy = to_gy(y)
                        lines.append(f"G0 X{to_gx(sx):.2f} Y{gy:.2f} Z1")
                        lines.append(f"G1 X{to_gx(ex):.2f} Y{gy:.2f} Z-1")
                    in_segment = False

            # 处理行末尾的未关闭区间
            if in_segment:
                seg_end_x = list(xs)[-1]
                seg_len_px = abs(seg_end_x - seg_start_x) + 1
                if seg_len_px >= min_seg_px:
                    if direction == 1:
                        sx, ex = seg_start_x, seg_end_x
                    else:
                        sx, ex = seg_end_x, seg_start_x
                    gy = to_gy(y)
                    lines.append(f"G0 X{to_gx(sx):.2f} Y{gy:.2f} Z1")
                    lines.append(f"G1 X{to_gx(ex):.2f} Y{gy:.2f} Z-1")

        return lines


# ================================================================
#  第5部分：串口通信
#  ----------------------------------------------------------------
#
#  通信协议（与 CNCjs 兼容）：
#    PC → 控制器：发送 G-code 指令（如 "G0 X10 Y20\n"）
#    控制器 → PC：收到指令后回复 "ok"
#    PC 收到 "ok" 后才发下一行，确保不丢指令。
# ================================================================

class SerialManager:
    """
    串口管理器。
    负责连接、断开、发送指令，以及回调通知。
    """

    def __init__(self, on_receive=None, on_status=None):
        """
        参数:
            on_receive: 收到数据时的回调函数 fn(line: str)
            on_status:  连接状态变化时的回调 fn(connected: bool)
        """
        self.ser        = None
        self.connected  = False
        self._rx_thread = None
        self._rx_buf    = ""

        self.on_receive = on_receive or (lambda l: None)
        self.on_status  = on_status  or (lambda c: None)

        # 用于等待 "ok" 响应的事件
        self._ok_event  = threading.Event()

    @staticmethod
    def list_ports() -> list[str]:
        """列出所有可用串口。"""
        return [p.device for p in serial.tools.list_ports.comports()]

    def connect(self, port: str, baudrate: int = 115200) -> bool:
        """
        连接串口。
        返回 True 表示成功，False 表示失败。

        ★ 连接后自动发送换行符跳过自测：
          首次上电 → 自测正常跑（验证硬件）
          Python 连接时触发复位 → 自测被自动跳过 → 直接进入就绪
        """
        try:
            self.ser = serial.Serial(port, baudrate, timeout=0.1)
            self.connected = True
            # 启动后台接收线程
            self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
            self._rx_thread.start()

            # ★ 等待控制器复位完成并进入自测倒计时（约2秒）
            #   然后发送换行符跳过自测，直接进入正常 G-code 模式
            time.sleep(2.0)
            self.ser.write(b'\n')
            self.ser.flush()
            self.on_receive("→ [自动跳过自测]")

            self.on_status(True)
            return True
        except Exception as e:
            self.on_receive(f"[错误] 连接失败: {e}")
            return False

    def disconnect(self):
        """断开串口连接。"""
        self.connected = False
        if self.ser and self.ser.is_open:
            self.ser.close()
        self.on_status(False)

    def send(self, line: str):
        """
        发送一行G-code指令（自动加上换行符）。
        """
        if not self.connected:
            return
        try:
            self.ser.write((line.strip() + '\n').encode('utf-8'))
            self.on_receive(f"→ {line.strip()}")
        except Exception as e:
            self.on_receive(f"[错误] 发送失败: {e}")

    def send_and_wait(self, line: str, timeout: float = 5.0) -> bool:
        """
        发送指令并等待 "ok" 回复。

        参数:
            line:    要发送的G-code指令
            timeout: 等待超时时间（秒）

        返回:
            True = 收到 ok, False = 超时
        """
        self._ok_event.clear()
        self.send(line)
        return self._ok_event.wait(timeout)

    def _rx_loop(self):
        """
        后台接收线程（内部方法，不要直接调用）。
        持续读取串口数据，解析行，触发回调。
        """
        while self.connected:
            try:
                data = self.ser.read(64).decode('utf-8', errors='ignore')
                if data:
                    self._rx_buf += data
                    while '\n' in self._rx_buf:
                        line, self._rx_buf = self._rx_buf.split('\n', 1)
                        line = line.strip()
                        if line:
                            self.on_receive(f"← {line}")
                            # 收到 ok，唤醒等待的发送线程
                            if line.lower() == 'ok':
                                self._ok_event.set()
            except Exception:
                break


# ================================================================
#  第6部分：GUI 界面
#  ----------------------------------------------------------------
#  使用 tkinter 构建界面。
#  主要分为：
#    - 左侧：控制面板（连接、手动控制、参数设置）
#    - 中间：墙面可视化画布
#    - 右侧：G-code 预览和发送控制
# ================================================================

class WallCanvas(tk.Canvas):
    """
    墙面可视化组件。
    用于显示：锚点位置、绳子、无人机当前位置、绘图路径预览。
    """

    def __init__(self, parent, **kwargs):
        super().__init__(parent, bg='#070b10', **kwargs)
        self.drone_x   = 0.0                           # 无人机当前X坐标 (mm)
        self.drone_y   = -Config.DRAWING_Y_OFFSET      # 默认在画布中心 (Y=-200)
        self.path_segs = []    # G-code路径缓存 [(type, x, y), ...]
        self.bind("<Configure>", lambda e: self.redraw())

    def world_to_canvas(self, mx: float, my: float) -> tuple[float, float]:
        """
        将毫米坐标转换为画布像素坐标。

        G-code 坐标系：原点在画布中心，X右Y上
        tkinter 坐标系：原点在左上角，X右Y下

        参数:
            mx: 毫米X坐标
            my: 毫米Y坐标（向上为正）
        返回:
            (cx, cy) 画布像素坐标
        """
        w = self.winfo_width()
        h = self.winfo_height()
        if w < 10 or h < 10:
            return 0, 0

        # 虚拟空间尺寸（锚点上方20mm到画布下方）
        virt_w = Config.ANCHOR_SEP * 1.2
        virt_h = Config.INITIAL_H + Config.CANVAS_H + 60

        scale = min((w - 40) / virt_w, (h - 40) / virt_h)

        # 画布像素中心（对应 G-code 原点）
        cx = w / 2
        cy = (Config.INITIAL_H + 20) * scale + 20

        px = cx + mx * scale
        py = cy - my * scale   # Y轴翻转

        return px, py

    def redraw(self):
        """重绘整个墙面可视化。"""
        self.delete("all")
        w = self.winfo_width()
        h = self.winfo_height()
        if w < 10 or h < 10:
            return

        # 固定点位置
        anchor_x = Config.ANCHOR_SEP / 2  # 290mm
        anchor_y = Config.INITIAL_H      # 200mm

        # 电机相对于笔的偏移
        motor_offset = Config.MOTOR_SEP / 2  # 175mm

        # 当前笔位置
        pen_x = self.drone_x
        pen_y = self.drone_y

        # 左电机位置
        left_motor_x = pen_x - motor_offset
        left_motor_y = pen_y

        # 右电机位置
        right_motor_x = pen_x + motor_offset
        right_motor_y = pen_y

        # --- 绘制画布边界（对齐物理坐标：Y从 canvas_top 到 canvas_bot）---
        canvas_y_top = -Config.DRAWING_Y_OFFSET + Config.CANVAS_H/2
        canvas_y_bot = -Config.DRAWING_Y_OFFSET - Config.CANVAS_H/2
        l, t = self.world_to_canvas(-Config.CANVAS_W/2, canvas_y_top)
        r, b = self.world_to_canvas( Config.CANVAS_W/2, canvas_y_bot)
        self.create_rectangle(l, t, r, b, outline='#1a4a7a', fill='#0a1a30', width=1)
        self.create_text((l+r)/2, t - 8, text="绘图区域", fill='#2d5a8a', font=('Arial', 8))

        # --- 绘制G-code路径预览 ---
        if self.path_segs:
            pen_down = False
            prev_px = prev_py = None
            for seg_type, sx, sy in self.path_segs:
                px, py = self.world_to_canvas(sx, sy)
                if seg_type == 'move':
                    prev_px, prev_py = px, py
                    pen_down = False
                elif seg_type == 'draw' and prev_px is not None:
                    self.create_line(prev_px, prev_py, px, py,
                                     fill='#2d6e2d', width=0.8)
                    prev_px, prev_py = px, py
                    pen_down = True

        # --- 转换所有位置到画布坐标 ---
        # 左固定点
        la_px, la_py = self.world_to_canvas(-anchor_x, anchor_y)
        # 右固定点
        ra_px, ra_py = self.world_to_canvas(anchor_x, anchor_y)
        # 笔位置
        pen_px, pen_py = self.world_to_canvas(pen_x, pen_y)
        # 左电机位置
        lm_px, lm_py = self.world_to_canvas(left_motor_x, left_motor_y)
        # 右电机位置
        rm_px, rm_py = self.world_to_canvas(right_motor_x, right_motor_y)

        # --- 绘制绳子（从固定点到电机）---
        self.create_line(la_px, la_py, lm_px, lm_py,
                         fill='#2d4a6b', width=1.5, dash=(4, 3))
        self.create_line(ra_px, ra_py, rm_px, rm_py,
                         fill='#2d4a6b', width=1.5, dash=(4, 3))

        # --- 绘制板子（连接两个电机和笔）---
        self.create_line(lm_px, lm_py, rm_px, rm_py,
                         fill='#4a3a2a', width=2)

        # --- 绘制固定点 ---
        for px, py, label in [(la_px, la_py, 'A'), (ra_px, ra_py, 'B')]:
            self.create_oval(px-6, py-6, px+6, py+6,
                             fill='#264f78', outline='#58a6ff', width=1.5)
            self.create_text(px + (12 if label == 'B' else -12), py,
                             text=label, fill='#58a6ff', font=('Arial', 9, 'bold'))

        # --- 绘制左电机 ---
        self.create_rectangle(lm_px-8, lm_py-8, lm_px+8, lm_py+8,
                             fill='#3a4a5a', outline='#7a8a9a', width=1.5)
        self.create_text(lm_px, lm_py-12, text="M1", fill='#7a8a9a', font=('Arial', 8))

        # --- 绘制右电机 ---
        self.create_rectangle(rm_px-8, rm_py-8, rm_px+8, rm_py+8,
                             fill='#3a4a5a', outline='#7a8a9a', width=1.5)
        self.create_text(rm_px, rm_py-12, text="M2", fill='#7a8a9a', font=('Arial', 8))

        # --- 绘制笔 ---
        self.create_oval(pen_px-7, pen_py-7, pen_px+7, pen_py+7,
                         fill='#3a1f00', outline='#e3892e', width=2)
        # 十字标记
        self.create_line(pen_px-10, pen_py, pen_px+10, pen_py, fill='#e3892e', width=1)
        self.create_line(pen_px, pen_py-10, pen_px, pen_py+10, fill='#e3892e', width=1)

        # --- 绳长信息 ---
        L1, L2 = compute_rope_lengths(self.drone_x, self.drone_y)
        info = f"X:{self.drone_x:.1f}  Y:{self.drone_y:.1f}  L1:{L1:.1f}  L2:{L2:.1f}"
        self.create_text(w/2, h-10, text=info, fill='#5a6a7a', font=('Courier', 9))

    def set_position(self, x: float, y: float):
        """更新无人机位置并重绘。"""
        self.drone_x = x
        self.drone_y = y
        self.redraw()

    def set_path(self, path_segs: list):
        """设置G-code路径缓存并重绘。"""
        self.path_segs = path_segs
        self.redraw()


class App(tk.Tk):
    """
    主应用窗口。
    """

    def __init__(self):
        super().__init__()

        self.title("DronePolargraph 无人机绘图地面站")
        self.geometry("1200x750")
        self.configure(bg='#0d1117')
        self.minsize(900, 600)

        # 状态变量
        self.serial_mgr  = SerialManager(
            on_receive = self._on_serial_receive,
            on_status  = self._on_serial_status
        )
        self.gcode_lines  = []       # 当前的G-code列表
        self.loaded_image = None     # 已载入的PIL图像
        self.is_sending   = False    # 是否正在发送
        self.stop_flag    = False    # 停止标志

        self._build_ui()
        self._refresh_ports()

        # 定时更新串口列表
        self.after(2000, self._auto_refresh_ports)

    # ----------------------------------------------------------------
    #  UI 构建
    # ----------------------------------------------------------------

    def _build_ui(self):
        """构建整体界面布局。"""
        # 样式配置
        style = ttk.Style(self)
        style.theme_use('clam')
        style.configure('.',        background='#0d1117', foreground='#c9d1d9',
                         font=('Segoe UI', 9))
        style.configure('TLabelframe', background='#161b22', bordercolor='#30363d')
        style.configure('TLabelframe.Label', background='#161b22', foreground='#8b949e',
                         font=('Segoe UI', 8, 'bold'))
        style.configure('TButton',   background='#21262d', foreground='#c9d1d9',
                         bordercolor='#30363d')
        style.map('TButton', background=[('active','#30363d')])
        style.configure('Accent.TButton', background='#1f6feb', foreground='white')
        style.map('Accent.TButton', background=[('active','#388bfd')])
        style.configure('Green.TButton',  background='#196c2e', foreground='white')
        style.map('Green.TButton',  background=[('active','#2ea043')])
        style.configure('Red.TButton',    background='#5c1a1a', foreground='#f85149')
        style.configure('TScale',    background='#0d1117', troughcolor='#21262d')
        style.configure('TCombobox', fieldbackground='#0d1117', foreground='#c9d1d9',
                         selectbackground='#1f6feb')

        # 主框架：三栏布局
        main = tk.Frame(self, bg='#0d1117')
        main.pack(fill='both', expand=True, padx=0, pady=0)

        left   = self._build_left(main)
        center = self._build_center(main)
        right  = self._build_right(main)

        left.pack  (side='left',  fill='y',    padx=0, pady=0)
        right.pack (side='right', fill='y',    padx=0, pady=0)
        center.pack(side='left',  fill='both', expand=True)

    def _build_left(self, parent) -> tk.Frame:
        """左侧控制面板。"""
        frame = tk.Frame(parent, bg='#161b22', width=230,
                         relief='flat', bd=0)
        frame.pack_propagate(False)

        # ── 串口连接 ──
        conn_frame = ttk.LabelFrame(frame, text=" 串口连接 ")
        conn_frame.pack(fill='x', padx=8, pady=(10,4))

        port_row = tk.Frame(conn_frame, bg='#161b22')
        port_row.pack(fill='x', padx=6, pady=4)
        tk.Label(port_row, text="端口", bg='#161b22', fg='#8b949e',
                 font=('Segoe UI', 8)).pack(side='left')
        self.port_var = tk.StringVar()
        self.port_cb  = ttk.Combobox(port_row, textvariable=self.port_var, width=10)
        self.port_cb.pack(side='left', padx=4)

        baud_row = tk.Frame(conn_frame, bg='#161b22')
        baud_row.pack(fill='x', padx=6, pady=2)
        tk.Label(baud_row, text="波特率", bg='#161b22', fg='#8b949e',
                 font=('Segoe UI', 8)).pack(side='left')
        self.baud_var = tk.StringVar(value='115200')
        ttk.Combobox(baud_row, textvariable=self.baud_var, width=8,
                     values=['9600','57600','115200']).pack(side='left', padx=4)

        btn_row = tk.Frame(conn_frame, bg='#161b22')
        btn_row.pack(fill='x', padx=6, pady=4)
        self.btn_connect    = ttk.Button(btn_row, text="连接",
                                          style='Accent.TButton', command=self._connect)
        self.btn_connect.pack(side='left', expand=True, fill='x')
        self.btn_disconnect = ttk.Button(btn_row, text="断开",
                                          command=self._disconnect, state='disabled')
        self.btn_disconnect.pack(side='left', expand=True, fill='x', padx=(4,0))
        self.btn_refresh_port = ttk.Button(btn_row, text="↺",
                                            command=self._refresh_ports, width=3)
        self.btn_refresh_port.pack(side='left', padx=(4,0))

        self.conn_label = tk.Label(conn_frame, text="● 未连接",
                                    bg='#161b22', fg='#8b949e', font=('Segoe UI', 8))
        self.conn_label.pack(pady=2)

        # ── 手动控制 ──
        jog_frame = ttk.LabelFrame(frame, text=" 手动控制 (Jog) ")
        jog_frame.pack(fill='x', padx=8, pady=4)

        jog_grid = tk.Frame(jog_frame, bg='#161b22')
        jog_grid.pack(pady=4)

        jog_btn_cfg = {'bg':'#21262d','fg':'#c9d1d9','relief':'flat',
                       'width':3,'height':1,'font':('Segoe UI', 12)}
        # 方向按钮布局
        tk.Button(jog_grid, text='↑', **jog_btn_cfg,
                  command=lambda: self._jog(0, 1)).grid(row=0, column=1, padx=2, pady=2)
        tk.Button(jog_grid, text='←', **jog_btn_cfg,
                  command=lambda: self._jog(-1, 0)).grid(row=1, column=0, padx=2, pady=2)
        tk.Button(jog_grid, text='⌂', bg='#0d2340', fg='#58a6ff',
                  relief='flat', width=3, height=1, font=('Segoe UI', 11),
                  command=self._go_home).grid(row=1, column=1, padx=2, pady=2)
        tk.Button(jog_grid, text='→', **jog_btn_cfg,
                  command=lambda: self._jog(1, 0)).grid(row=1, column=2, padx=2, pady=2)
        tk.Button(jog_grid, text='↓', **jog_btn_cfg,
                  command=lambda: self._jog(0, -1)).grid(row=2, column=1, padx=2, pady=2)

        step_row = tk.Frame(jog_frame, bg='#161b22')
        step_row.pack(fill='x', padx=6, pady=2)
        tk.Label(step_row, text="步长(mm)", bg='#161b22', fg='#8b949e',
                 font=('Segoe UI', 8)).pack(side='left')
        self.jog_step_var = tk.StringVar(value='10')
        tk.Entry(step_row, textvariable=self.jog_step_var, width=6,
                 bg='#0d1117', fg='#c9d1d9', insertbackground='#c9d1d9').pack(side='left', padx=4)

        pen_row = tk.Frame(jog_frame, bg='#161b22')
        pen_row.pack(fill='x', padx=6, pady=4)
        ttk.Button(pen_row, text="✏ 落笔 M3", command=lambda: self._send_cmd("M3")
                   ).pack(side='left', expand=True, fill='x')
        ttk.Button(pen_row, text="↑ 抬笔 M5", command=lambda: self._send_cmd("M5")
                   ).pack(side='left', expand=True, fill='x', padx=(4,0))

        # ── 画板参数 ──
        cfg_frame = ttk.LabelFrame(frame, text=" 画板参数 (mm) ")
        cfg_frame.pack(fill='x', padx=8, pady=4)

        params = [
            ("电机间距", 'cfg_motor_sep', Config.MOTOR_SEP),
            ("固定点间距", 'cfg_sep',     Config.ANCHOR_SEP),
            ("初始高度", 'cfg_initial_h', Config.INITIAL_H),
            ("画布宽度", 'cfg_cw',      Config.CANVAS_W),
            ("画布高度", 'cfg_ch',      Config.CANVAS_H),
        ]
        self._cfg_vars = {}
        for label, attr, default in params:
            row = tk.Frame(cfg_frame, bg='#161b22')
            row.pack(fill='x', padx=6, pady=2)
            tk.Label(row, text=label, bg='#161b22', fg='#8b949e',
                     font=('Segoe UI', 8), width=8, anchor='w').pack(side='left')
            var = tk.StringVar(value=str(default))
            self._cfg_vars[attr] = var
            tk.Entry(row, textvariable=var, width=7,
                     bg='#0d1117', fg='#58a6ff', insertbackground='#58a6ff'
                     ).pack(side='left', padx=4)

        ttk.Button(cfg_frame, text="应用参数",
                   command=self._apply_config).pack(fill='x', padx=6, pady=4)

        # 实时坐标显示
        pos_frame = ttk.LabelFrame(frame, text=" 实时位置 ")
        pos_frame.pack(fill='x', padx=8, pady=4)
        self.pos_label = tk.Label(pos_frame, text="X: 0.00  Y: 0.00\nL1: -  L2: -",
                                   bg='#161b22', fg='#3fb950', font=('Courier', 9))
        self.pos_label.pack(pady=4)

        return frame

    def _build_center(self, parent) -> tk.Frame:
        """中间可视化和日志区域。"""
        frame = tk.Frame(parent, bg='#0d1117')

        # 墙面可视化
        self.wall_canvas = WallCanvas(frame, highlightthickness=0)
        self.wall_canvas.pack(fill='both', expand=True, padx=4, pady=4)

        # 串口日志
        log_frame = tk.Frame(frame, bg='#161b22', height=120)
        log_frame.pack(fill='x', padx=4, pady=(0,4))
        log_frame.pack_propagate(False)

        log_hdr = tk.Frame(log_frame, bg='#161b22')
        log_hdr.pack(fill='x', padx=4, pady=2)
        tk.Label(log_hdr, text="串口日志", bg='#161b22', fg='#8b949e',
                 font=('Segoe UI', 8, 'bold')).pack(side='left')
        ttk.Button(log_hdr, text="清除", width=4,
                   command=lambda: self.log_text.delete('1.0', 'end')
                   ).pack(side='right')

        self.log_text = tk.Text(log_frame, height=6, bg='#070b10', fg='#5a6a7a',
                                 font=('Courier New', 8), state='disabled',
                                 wrap='word', insertbackground='#c9d1d9')
        self.log_text.pack(fill='both', expand=True, padx=4, pady=(0,4))
        # 配置颜色标签
        self.log_text.tag_config('tx',   foreground='#3fb950')
        self.log_text.tag_config('rx',   foreground='#58a6ff')
        self.log_text.tag_config('err',  foreground='#f85149')
        self.log_text.tag_config('info', foreground='#8b949e')

        return frame

    def _build_right(self, parent) -> tk.Frame:
        """右侧图像处理和G-code控制面板。"""
        frame = tk.Frame(parent, bg='#161b22', width=270,
                         relief='flat', bd=0)
        frame.pack_propagate(False)

        # ── 图像导入 ──
        img_frame = ttk.LabelFrame(frame, text=" 图像导入 ")
        img_frame.pack(fill='x', padx=8, pady=(10,4))

        ttk.Button(img_frame, text="📁 选择图像文件",
                   style='Accent.TButton',
                   command=self._load_image).pack(fill='x', padx=6, pady=4)
        self.img_label = tk.Label(img_frame, text="未选择图像",
                                   bg='#161b22', fg='#8b949e', font=('Segoe UI', 8))
        self.img_label.pack(pady=2)
        # 图像预览
        self.img_preview = tk.Label(img_frame, bg='#161b22', cursor='hand2')
        self.img_preview.pack(pady=2)

        # ── 绘图模式 ──
        mode_frame = ttk.LabelFrame(frame, text=" 绘图模式 ")
        mode_frame.pack(fill='x', padx=8, pady=4)
        self.mode_var = tk.StringVar(value='raster')
        modes = [('光栅扫描', 'raster'), ('边缘轮廓', 'outline'), ('抖动半调', 'dither')]
        mode_row = tk.Frame(mode_frame, bg='#161b22')
        mode_row.pack(fill='x', padx=4, pady=4)
        for text, val in modes:
            ttk.Radiobutton(mode_row, text=text, variable=self.mode_var, value=val
                            ).pack(side='left', padx=4)

        # ── 处理参数 ──
        param_frame = ttk.LabelFrame(frame, text=" 处理参数 ")
        param_frame.pack(fill='x', padx=8, pady=4)

        slider_params = [
            ("黑白阈值", 'sl_threshold', 20,  235, Config.DEFAULT_THRESHOLD),
            ("行间距mm", 'sl_spacing',    1,   20,  Config.DEFAULT_SPACING),
            ("边缘强度", 'sl_edge',       10,  200, Config.DEFAULT_EDGE_THR),
            ("缩放%",   'sl_scale',      10,  100, Config.DEFAULT_SCALE),
            ("亮度",    'sl_bright',    -100,  100, 0),
            ("对比度",  'sl_contrast',  -100,  100, 0),
        ]
        self._slider_vars = {}
        for label, attr, lo, hi, default in slider_params:
            row = tk.Frame(param_frame, bg='#161b22')
            row.pack(fill='x', padx=6, pady=1)
            tk.Label(row, text=label, bg='#161b22', fg='#8b949e',
                     font=('Segoe UI', 8), width=6, anchor='w').pack(side='left')
            var = tk.IntVar(value=default)
            self._slider_vars[attr] = var
            val_label = tk.Label(row, textvariable=var, bg='#161b22', fg='#58a6ff',
                                  font=('Segoe UI', 8), width=4)
            val_label.pack(side='right')
            ttk.Scale(row, variable=var, from_=lo, to=hi, orient='horizontal'
                      ).pack(side='left', fill='x', expand=True)

        self.btn_generate = ttk.Button(param_frame, text="⚙ 生成 G-code",
                                        style='Accent.TButton',
                                        command=self._generate_gcode, state='disabled')
        self.btn_generate.pack(fill='x', padx=6, pady=6)

        # ── G-code 预览 ──
        gcode_frame = ttk.LabelFrame(frame, text=" G-code 预览 ")
        gcode_frame.pack(fill='both', expand=True, padx=8, pady=4)

        self.gcode_stat = tk.Label(gcode_frame, text="行数: -  估时: -",
                                    bg='#161b22', fg='#8b949e', font=('Segoe UI', 8))
        self.gcode_stat.pack(anchor='w', padx=6, pady=2)

        self.gcode_text = scrolledtext.ScrolledText(
            gcode_frame, height=8, bg='#070b10', fg='#4d5761',
            font=('Courier New', 8), state='disabled', wrap='none')
        self.gcode_text.pack(fill='both', expand=True, padx=4, pady=2)
        self.gcode_text.tag_config('cmd', foreground='#58a6ff')
        self.gcode_text.tag_config('cmt', foreground='#3d4d5d')

        # 进度条
        self.progress_var = tk.DoubleVar(value=0)
        self.progress_bar = ttk.Progressbar(gcode_frame, variable=self.progress_var,
                                             maximum=100)
        self.progress_bar.pack(fill='x', padx=6, pady=2)
        self.progress_label = tk.Label(gcode_frame, text="", bg='#161b22',
                                        fg='#8b949e', font=('Segoe UI', 8))
        self.progress_label.pack()

        # 操作按钮
        btn_row = tk.Frame(gcode_frame, bg='#161b22')
        btn_row.pack(fill='x', padx=6, pady=4)
        self.btn_save  = ttk.Button(btn_row, text="💾 保存",
                                     command=self._save_gcode, state='disabled')
        self.btn_save.pack(side='left', expand=True, fill='x')
        self.btn_send  = ttk.Button(btn_row, text="▶ 发送",
                                     style='Green.TButton',
                                     command=self._send_gcode, state='disabled')
        self.btn_send.pack(side='left', expand=True, fill='x', padx=(4,0))
        self.btn_stop  = ttk.Button(btn_row, text="■ 停止",
                                     style='Red.TButton',
                                     command=self._stop_send, state='disabled')
        self.btn_stop.pack(side='left', expand=True, fill='x', padx=(4,0))

        return frame

    # ----------------------------------------------------------------
    #  事件处理方法
    # ----------------------------------------------------------------

    def _refresh_ports(self):
        """刷新串口列表。"""
        ports = SerialManager.list_ports()
        self.port_cb['values'] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def _auto_refresh_ports(self):
        """每2秒自动刷新一次串口列表（定时任务）。"""
        if not self.serial_mgr.connected:
            self._refresh_ports()
        self.after(2000, self._auto_refresh_ports)

    def _connect(self):
        """连接串口按钮的回调。"""
        port  = self.port_var.get()
        baud  = int(self.baud_var.get())
        if not port:
            messagebox.showwarning("提示", "请先选择串口")
            return
        if self.serial_mgr.connect(port, baud):
            self.log("info", f"已连接 {port} @ {baud}")

    def _disconnect(self):
        """断开串口按钮的回调。"""
        self.serial_mgr.disconnect()

    def _on_serial_status(self, connected: bool):
        """串口连接状态变化回调（在子线程中调用，使用after调度到主线程）。"""
        self.after(0, self._update_conn_ui, connected)

    def _update_conn_ui(self, connected: bool):
        """更新连接相关的UI状态（必须在主线程调用）。"""
        if connected:
            self.conn_label.config(text="● 已连接", fg='#3fb950')
            self.btn_connect.config(state='disabled')
            self.btn_disconnect.config(state='normal')
            if self.gcode_lines:
                self.btn_send.config(state='normal')
        else:
            self.conn_label.config(text="● 未连接", fg='#8b949e')
            self.btn_connect.config(state='normal')
            self.btn_disconnect.config(state='disabled')
            self.btn_send.config(state='disabled')

    def _on_serial_receive(self, line: str):
        """收到串口数据的回调（在子线程中调用）。"""
        self.after(0, self._log_serial, line)

    def _log_serial(self, line: str):
        """在日志框中显示串口数据（必须在主线程调用）。"""
        tag = 'tx' if line.startswith('→') else ('rx' if line.startswith('←') else 'info')
        self.log(tag, line)

    def log(self, tag: str, message: str):
        """向日志框追加一行带颜色的消息。"""
        ts = time.strftime('%H:%M:%S')
        self.log_text.config(state='normal')
        self.log_text.insert('end', f"[{ts}] {message}\n", tag)
        self.log_text.see('end')
        self.log_text.config(state='disabled')

    def _send_cmd(self, cmd: str):
        """发送单条G-code指令。"""
        if self.serial_mgr.connected:
            self.serial_mgr.send(cmd)
        else:
            self.log('info', f"[离线] 指令: {cmd}")

    def _jog(self, dx: float, dy: float):
        """手动点动。"""
        try:
            step = float(self.jog_step_var.get())
        except ValueError:
            step = 10.0
        nx = self.wall_canvas.drone_x + dx * step
        ny = self.wall_canvas.drone_y + dy * step
        self.wall_canvas.set_position(nx, ny)
        self._update_pos_label(nx, ny)
        self._send_cmd(f"G0 X{nx:.2f} Y{ny:.2f}")

    def _go_home(self):
        """回到原点。"""
        cy = -Config.DRAWING_Y_OFFSET
        self.wall_canvas.set_position(0, cy)
        self._update_pos_label(0, cy)
        self._send_cmd(f"G0 X0 Y{cy:.2f}")

    def _update_pos_label(self, x: float, y: float):
        """更新位置标签显示。"""
        L1, L2 = compute_rope_lengths(x, y)
        self.pos_label.config(
            text=f"X: {x:.2f}  Y: {y:.2f}\nL1: {L1:.1f}  L2: {L2:.1f}")

    def _apply_config(self):
        """应用用户修改的画板参数。"""
        try:
            Config.MOTOR_SEP = float(self._cfg_vars['cfg_motor_sep'].get())
            Config.ANCHOR_SEP = float(self._cfg_vars['cfg_sep'].get())
            Config.INITIAL_H = float(self._cfg_vars['cfg_initial_h'].get())
            Config.CANVAS_W   = float(self._cfg_vars['cfg_cw'].get())
            Config.CANVAS_H   = float(self._cfg_vars['cfg_ch'].get())
            self.wall_canvas.redraw()
            self.log('info', "画板参数已更新")
        except ValueError:
            messagebox.showerror("参数错误", "请输入有效的数字")

    def _load_image(self):
        """打开文件对话框选择图像。"""
        path = filedialog.askopenfilename(
            filetypes=[("图像文件", "*.png *.jpg *.jpeg *.bmp *.gif"),
                       ("所有文件", "*.*")])
        if not path:
            return
        try:
            self.loaded_image = Image.open(path).convert("RGB")
            self.img_label.config(
                text=f"{path.split('/')[-1]} ({self.loaded_image.width}×{self.loaded_image.height})")
            # 显示缩略图
            thumb = self.loaded_image.copy()
            thumb.thumbnail((230, 100), Image.LANCZOS)
            self._img_tk = ImageTk.PhotoImage(thumb)
            self.img_preview.config(image=self._img_tk)
            self.btn_generate.config(state='normal')
            self.log('info', f"图像已载入: {path}")
        except Exception as e:
            messagebox.showerror("加载失败", str(e))

    def _generate_gcode(self):
        """生成G-code（在后台线程运行，避免UI卡顿）。"""
        if not self.loaded_image:
            return
        self.btn_generate.config(state='disabled', text="⚙ 生成中...")
        threading.Thread(target=self._generate_thread, daemon=True).start()

    def _generate_thread(self):
        """G-code生成线程（后台运行）。"""
        try:
            gen = GcodeGenerator(
                threshold      = self._slider_vars['sl_threshold'].get(),
                spacing_mm     = self._slider_vars['sl_spacing'].get(),
                edge_thr       = self._slider_vars['sl_edge'].get(),
                scale          = self._slider_vars['sl_scale'].get() / 100.0,
                brightness     = self._slider_vars['sl_bright'].get(),
                contrast       = self._slider_vars['sl_contrast'].get(),
                min_segment_mm = Config.DEFAULT_MIN_SEGMENT,
            )
            lines = gen.generate(self.loaded_image, mode=self.mode_var.get())
            # 切回主线程更新UI
            self.after(0, self._on_gcode_ready, lines)
        except Exception as e:
            self.after(0, lambda: messagebox.showerror("生成错误", str(e)))
            self.after(0, lambda: self.btn_generate.config(state='normal', text="⚙ 生成 G-code"))

    def _on_gcode_ready(self, lines: list[str]):
        """G-code生成完成后的UI更新（主线程）。"""
        self.gcode_lines = lines

        # 统计信息
        draw_lines = sum(1 for l in lines if l.startswith('G1'))
        move_lines = sum(1 for l in lines if l.startswith('G0'))
        est_sec    = draw_lines * 0.05 + move_lines * 0.03
        mins, secs = divmod(int(est_sec), 60)
        self.gcode_stat.config(
            text=f"行数: {len(lines)}  绘制段: {draw_lines}  估计时间: {mins}分{secs}秒")

        # 显示G-code预览（前500行）
        self.gcode_text.config(state='normal')
        self.gcode_text.delete('1.0', 'end')
        for line in lines[:500]:
            tag = 'cmt' if line.startswith(';') else 'cmd'
            self.gcode_text.insert('end', line + '\n', tag)
        if len(lines) > 500:
            self.gcode_text.insert('end', f"; ... 还有 {len(lines)-500} 行 ...\n", 'cmt')
        self.gcode_text.config(state='disabled')

        # 构建路径缓存用于可视化
        self._build_path_cache(lines)

        # 更新按钮状态
        self.btn_generate.config(state='normal', text="⚙ 生成 G-code")
        self.btn_save.config(state='normal')
        if self.serial_mgr.connected:
            self.btn_send.config(state='normal')

        self.log('info', f"G-code生成完成，共 {len(lines)} 行")

    def _build_path_cache(self, lines: list[str]):
        """
        从G-code行列表中提取路径点，用于可视化显示。
        返回格式：[('move'|'draw', x, y), ...]
        支持 M3/M5 和 Z 轴两种控笔方式。
        """
        segs = []
        pen_down = False
        for line in lines:
            line = line.strip()
            if line.startswith('M3'):
                pen_down = True
                continue
            elif line.startswith('M5'):
                pen_down = False
                continue
            elif line.startswith('G0') or line.startswith('G1'):
                xm = None; ym = None; zm = None
                parts = line.split()
                for p in parts:
                    if p.startswith('X'): xm = float(p[1:])
                    if p.startswith('Y'): ym = float(p[1:])
                    if p.startswith('Z'): zm = float(p[1:])
                # Z 轴控制笔状态（Z>0=抬笔, Z<=0=落笔）
                if zm is not None:
                    pen_down = (zm <= 0)
                if xm is not None and ym is not None:
                    seg_type = 'draw' if pen_down else 'move'
                    segs.append((seg_type, xm, ym))
        self.wall_canvas.set_path(segs)

    def _save_gcode(self):
        """保存G-code到文件。"""
        if not self.gcode_lines:
            return
        path = filedialog.asksaveasfilename(
            defaultextension=".gcode",
            filetypes=[("G-code文件", "*.gcode"), ("文本文件", "*.txt")])
        if path:
            with open(path, 'w', encoding='utf-8') as f:
                f.write('\n'.join(self.gcode_lines))
            self.log('info', f"G-code已保存: {path}")

    def _send_gcode(self):
        """开始发送G-code（在后台线程运行）。"""
        if not self.gcode_lines or not self.serial_mgr.connected:
            return
        self.is_sending = True
        self.stop_flag  = False
        self.btn_send.config(state='disabled')
        self.btn_stop.config(state='normal')
        threading.Thread(target=self._send_thread, daemon=True).start()

    def _send_thread(self):
        """G-code发送线程（后台运行）。"""
        lines = self.gcode_lines
        total = len(lines)
        start_time = time.time()

        for i, line in enumerate(lines):
            if self.stop_flag:
                break

            line = line.strip()
            if not line or line.startswith(';'):
                continue

            if line.startswith('G0') or line.startswith('G1'):
                xm = ym = None
                for p in line.split():
                    if p.startswith('X'): xm = float(p[1:])
                    if p.startswith('Y'): ym = float(p[1:])
                if xm is not None and ym is not None:
                    self.after(0, self.wall_canvas.set_position, xm, ym)
                    self.after(0, self._update_pos_label, xm, ym)

            ok = self.serial_mgr.send_and_wait(line, timeout=Config.SERIAL_TIMEOUT)
            if not ok:
                self.after(0, self.log, 'err', f"超时未收到ok: {line}")

            pct = (i + 1) / total * 100
            elapsed = time.time() - start_time
            eta = elapsed / (i + 1) * (total - i - 1) if i > 0 else 0
            self.after(0, self._update_progress, pct, i+1, total, eta)

        self.after(0, self._on_send_done)

    def _update_progress(self, pct: float, done: int, total: int, eta: float):
        self.progress_var.set(pct)
        mins, secs = divmod(int(eta), 60)
        self.progress_label.config(
            text=f"{pct:.1f}%  ({done}/{total})  剩余约{mins}分{secs}秒")

    def _on_send_done(self):
        self.is_sending = False
        self.btn_send.config(state='normal')
        self.btn_stop.config(state='disabled')
        self.log('info', "✓ 发送完成")

    def _stop_send(self):
        self.stop_flag = True
        self.log('info', "已请求停止发送")


if __name__ == "__main__":
    print("=" * 50)
    print("  DronePolargraph 无人机绘图地面站")
    print("  依赖: pip install pyserial Pillow numpy")
    print("=" * 50)

    missing = []
    try: import serial
    except ImportError: missing.append("pyserial")
    try: from PIL import Image
    except ImportError: missing.append("Pillow")
    try: import numpy
    except ImportError: missing.append("numpy")

    if missing:
        print(f"\n[错误] 缺少依赖库: {', '.join(missing)}")
        print(f"请运行: pip install {' '.join(missing)}")
        input("按回车键退出...")
        exit(1)

    app = App()
    app.mainloop()