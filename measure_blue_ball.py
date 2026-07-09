#!/usr/bin/python
# -*- coding:utf-8 -*-
"""
双大恒 USB3.0 相机：基于立体标定的黄色圆形目标 3D 坐标与距离测量
=================================================================
前置条件:
  - 已通过 stereo.py 完成立体标定, 生成 stereo_extrinsics_bdb5.npz
    - 双相机视野中放置一个黄色圆形物体

工作流程:
  1. 加载双目内参(K1,D1,K2,D2)和外参(R,T);
  2. 计算立体校正映射, 对左右图像进行极线对齐;
    3. 对左右图分别进行 HSV 黄色分割, 提取最大轮廓并拟合圆心;
  4. 利用左右圆心像素坐标计算视差, 通过 Q 矩阵重建 3D 坐标;
  5. 实时显示左右画面、校正线、检测圆心, 并叠加 3D 距离与坐标信息。

按键:
  q / ESC : 退出
"""

import argparse
import queue
import threading
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

import cv2
import numpy as np
import gxipy as gx

# ======================== 相机固定硬件参数（曝光/增益/采集） ========================
TARGET_MODELS = ("MER2-301-125U3C", "MER-301-125U3C")

EXPOSURE_TIME_US = 5000.0
GAIN_DB = 23.0
GET_IMAGE_TIMEOUT_MS = 1000
ACQ_BUFFER_NUM = 5
TARGET_FPS = 60.0

# ======================== 两台相机独立白平衡参数 ========================
# MER2-301-125U3C（水星二代）白平衡系数
WB_MER2_R = 1.9414
WB_MER2_G = 1.00000
WB_MER2_B = 2.2109

# MER-301-125U3C（水星一代）白平衡系数
WB_MER_R = 2.00000
WB_MER_G = 1.00000
WB_MER_B = 2.1094

# ======================== MER2专用软件亮度（仅后处理，不改硬件曝光增益） ========================
MER2_BRIGHTNESS_VALUE = 45   # 范围 -150~150，10~20 为轻微提亮

STEREO_RESULT_NPZ = "stereo_extrinsics_bdb5.npz"
WINDOW_NAME = "Stereo Yellow Ball Measurement"

# 黄色 HSV 阈值 (可能需根据实际光照微调)
YELLOW_LOWER = np.array([18, 80, 80])
YELLOW_UPPER = np.array([40, 255, 255])
MIN_CONTOUR_AREA = 200               # 过滤小噪点的最小面积
TRACKING_ROI_SIZE = 400              # 基于上一帧中心的检测 ROI 边长；跟丢后下一帧回到全图检测
# =========================================================


# ======================== 数据结构 ========================
@dataclass
class CameraState:
    name: str
    model: str
    sn: str
    camera: object
    color: bool = False
    software_brightness: int = 0
    camera_matrix: Optional[np.ndarray] = None
    dist_coeffs: Optional[np.ndarray] = None


@dataclass
class DetectionState:
    center: Optional[Tuple[float, float]] = None


# ======================== 相机通用与同步 ========================
def try_set(feature_setter, value, name):
    """设置相机参数，失败打印警告但不中断程序。"""
    try:
        feature_setter(value)
    except Exception as exc:
        print("[WARN] 设置 %s=%s 失败: %s" % (name, value, exc))

def set_custom_wb(camera, r_coeff, g_coeff, b_coeff):
    """关闭自动白平衡，并写入手动 RGB 三色平衡系数。"""
    try_set(camera.BalanceWhiteAuto.set, gx.GxAutoEntry.OFF, "BalanceWhiteAuto")

    try_set(camera.BalanceRatioSelector.set, gx.GxBalanceRatioSelectorEntry.GREEN,
            "BalanceRatioSelector.GREEN")
    try_set(camera.BalanceRatio.set, g_coeff, "BalanceRatio.GREEN")

    try_set(camera.BalanceRatioSelector.set, gx.GxBalanceRatioSelectorEntry.RED,
            "BalanceRatioSelector.RED")
    try_set(camera.BalanceRatio.set, r_coeff, "BalanceRatio.RED")

    try_set(camera.BalanceRatioSelector.set, gx.GxBalanceRatioSelectorEntry.BLUE,
            "BalanceRatioSelector.BLUE")
    try_set(camera.BalanceRatio.set, b_coeff, "BalanceRatio.BLUE")


def configure_camera(camera, model_name):
    try_set(camera.AcquisitionMode.set, gx.GxAcquisitionModeEntry.CONTINUOUS, "AcquisitionMode")
    try_set(camera.TriggerMode.set, gx.GxSwitchEntry.ON, "TriggerMode")
    try_set(camera.TriggerSource.set, gx.GxTriggerSourceEntry.SOFTWARE, "TriggerSource")
    try_set(camera.ExposureAuto.set, gx.GxAutoEntry.OFF, "ExposureAuto")
    try_set(camera.GainAuto.set, gx.GxAutoEntry.OFF, "GainAuto")
    try_set(camera.ExposureTime.set, EXPOSURE_TIME_US, "ExposureTime")
    try_set(camera.Gain.set, GAIN_DB, "Gain")
    try_set(camera.data_stream[0].set_acquisition_buffer_number, ACQ_BUFFER_NUM, "AcquisitionBufferNumber")

    if model_name.startswith("MER2"):
        set_custom_wb(camera, WB_MER2_R, WB_MER2_G, WB_MER2_B)
        print("[INFO] %s 白平衡 R:%.4f G:%.4f B:%.4f，软件亮度 %+d" % (
            model_name, WB_MER2_R, WB_MER2_G, WB_MER2_B, MER2_BRIGHTNESS_VALUE))
    else:
        set_custom_wb(camera, WB_MER_R, WB_MER_G, WB_MER_B)
        print("[INFO] %s 白平衡 R:%.4f G:%.4f B:%.4f，软件亮度不调整" % (
            model_name, WB_MER_R, WB_MER_G, WB_MER_B))

def is_color_camera(cam):
    try:
        return cam.PixelColorFilter.is_implemented()
    except Exception:
        return False

def raw_to_bgr(raw_image, color):
    if raw_image is None or raw_image.get_status() != gx.GxFrameStatusList.SUCCESS:
        return None
    if color:
        rgb = raw_image.convert("RGB")
        arr = rgb.get_numpy_array() if rgb else None
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if arr is not None else None
    return raw_image.get_numpy_array()


def apply_software_brightness(image, brightness):
    """仅对显示/后续视觉处理结果做软件亮度偏移，不改相机硬件曝光和增益。"""
    if image is None or brightness == 0:
        return image
    adjusted = image.astype(np.int16) + int(brightness)
    return np.clip(adjusted, 0, 255).astype(np.uint8)

def list_u3v_devices(device_manager):
    dev_num, dev_info_list = device_manager.update_device_list_ex(gx.GxTLClassList.TL_TYPE_U3V)
    return dev_info_list or []

def open_target_cameras(device_manager):
    dev_info_list = list_u3v_devices(device_manager)
    opened = []
    used_sns = set()
    for model_prefix in TARGET_MODELS:
        info = next((d for d in dev_info_list if (d.get("model_name") or "").startswith(model_prefix) and d.get("sn") not in used_sns), None)
        if info is None:
            raise RuntimeError("未找到型号前缀为 %s 的相机" % model_prefix)
        sn = info.get("sn")
        used_sns.add(sn)
        cam = device_manager.open_device_by_sn(sn)
        model_name = info.get("model_name")
        software_brightness = MER2_BRIGHTNESS_VALUE if (model_name or "").startswith("MER2") else 0
        opened.append(CameraState(model_prefix, model_name, sn, cam, is_color_camera(cam), software_brightness))
    return opened

def start_cameras(camera_states):
    for s in camera_states:
        configure_camera(s.camera, s.model or s.name)
    for s in camera_states:
        s.camera.stream_on()
        try: s.camera.data_stream[0].flush_queue()
        except: pass

def stop_cameras(camera_states):
    for s in camera_states:
        try: s.camera.stream_off()
        except: pass
    for s in camera_states:
        try: s.camera.close_device()
        except: pass

def camera_capture_worker(state, release_barrier, result_queue, stop_event):
    camera = state.camera
    stream = camera.data_stream[0]
    trigger = camera.TriggerSoftware
    while not stop_event.is_set():
        try: release_barrier.wait()
        except threading.BrokenBarrierError: break
        if stop_event.is_set(): break
        try:
            trigger.send_command()
            raw = stream.get_image(timeout=GET_IMAGE_TIMEOUT_MS)
        except: raw = None
        result_queue.put((state.name, raw))


# ======================== 立体视觉处理 ========================
def load_stereo_params(npz_path):
    data = np.load(npz_path, allow_pickle=False)
    params = {
        "K1": data["K1"], "D1": data["D1"],
        "K2": data["K2"], "D2": data["D2"],
        "R": data["R"], "T": data["T"],
        "image_size": tuple(int(v) for v in data["image_size"])
    }
    print("[INFO] 已加载立体标定参数: %s" % npz_path)
    return params

def compute_rectification(params):
    K1, D1 = params["K1"], params["D1"]
    K2, D2 = params["K2"], params["D2"]
    R, T = params["R"], params["T"]
    img_size = params["image_size"]
    
    R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(
        K1, D1, K2, D2, img_size, R, T, alpha=0.0)
    
    left_map1, left_map2 = cv2.initUndistortRectifyMap(K1, D1, R1, P1, img_size, cv2.CV_16SC2)
    right_map1, right_map2 = cv2.initUndistortRectifyMap(K2, D2, R2, P2, img_size, cv2.CV_16SC2)
    return left_map1, left_map2, right_map1, right_map2, Q

def get_roi_rect(img_shape, center, roi_size):
    height, width = img_shape[:2]
    cx, cy = center
    half = roi_size // 2
    x1 = max(0, int(round(cx)) - half)
    y1 = max(0, int(round(cy)) - half)
    x2 = min(width, x1 + roi_size)
    y2 = min(height, y1 + roi_size)
    x1 = max(0, x2 - roi_size)
    y1 = max(0, y2 - roi_size)
    return x1, y1, x2, y2


def detect_yellow_center(img, state=None, roi_size=TRACKING_ROI_SIZE):
    """检测黄色色块；有上一帧中心时优先在 ROI 内检测，失败则下一帧回到全图。"""
    if img is None:
        return None, None, None, None
    
    disp = img.copy()
    roi_rect = None
    offset_x = 0
    offset_y = 0
    search_img = img

    if state is not None and state.center is not None:
        roi_rect = get_roi_rect(img.shape, state.center, roi_size)
        x1, y1, x2, y2 = roi_rect
        search_img = img[y1:y2, x1:x2]
        offset_x = x1
        offset_y = y1
        cv2.rectangle(disp, (x1, y1), (x2 - 1, y2 - 1), (255, 255, 0), 1)

    hsv = cv2.cvtColor(search_img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, YELLOW_LOWER, YELLOW_UPPER)
    
    # 形态学去噪
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        if state is not None:
            state.center = None
        return None, None, None, disp
    
    c = max(contours, key=cv2.contourArea)
    if cv2.contourArea(c) < MIN_CONTOUR_AREA:
        if state is not None:
            state.center = None
        return None, None, None, disp
    
    # 获取最小外接圆 (包含亚像素中心)
    (cx, cy), radius = cv2.minEnclosingCircle(c)
    cx = float(cx + offset_x)
    cy = float(cy + offset_y)
    radius = float(radius)
    if state is not None:
        state.center = (cx, cy)
    return cx, cy, radius, disp

def calculate_3d_point(cx_l, cy_l, cx_r, cy_r, Q):
    """利用视差和 Q 矩阵计算 3D 坐标"""
    disparity = cx_l - cx_r
    if disparity <= 0:
        return None, None
    
    # 构造 4D 向量 [x, y, d, 1]
    point_4d = np.array([cx_l, cy_l, disparity, 1.0], dtype=np.float64).reshape(4, 1)
    
    # 乘以 Q 矩阵得到 3D 齐次坐标
    point_3d_h = Q @ point_4d
    point_3d = point_3d_h / point_3d_h[3]
    
    X = point_3d[0, 0]
    Y = point_3d[1, 0]
    Z = point_3d[2, 0]
    distance = np.sqrt(X**2 + Y**2 + Z**2)
    return (X, Y, Z), distance


# ======================== 辅助 ========================
def poll_key():
    key = cv2.waitKey(1) & 0xFF
    if key == 27: return "\x1b"
    if key != 255: return chr(key).lower()
    return None

def is_stop_key(key):
    return key == "\x1b" or key == "q"

def side_by_side(left_img, right_img):
    h1, w1 = left_img.shape[:2]
    h2, w2 = right_img.shape[:2]
    h = max(h1, h2)
    canvas = np.zeros((h, w1 + w2 + 10, 3), dtype=np.uint8)
    l = left_img if left_img.ndim == 3 else cv2.cvtColor(left_img, cv2.COLOR_GRAY2BGR)
    r = right_img if right_img.ndim == 3 else cv2.cvtColor(right_img, cv2.COLOR_GRAY2BGR)
    canvas[:h1, :w1] = l
    canvas[:h2, w1 + 10:] = r
    return canvas


# ======================== 主流程 ========================
def run_measurement(camera_states, args, params):
    names = [s.name for s in camera_states]
    left_st = camera_states[0]
    right_st = camera_states[1]

    # 预计算校正映射
    left_map1, left_map2, right_map1, right_map2, Q = compute_rectification(params)
    image_size = params["image_size"]
    print("[INFO] 立体校正映射计算完成。开始实时测量...\n")

    release_barrier = threading.Barrier(len(camera_states) + 1)
    result_queue = queue.Queue()
    stop_event = threading.Event()
    threads = []
    for st in camera_states:
        t = threading.Thread(target=camera_capture_worker,
                             args=(st, release_barrier, result_queue, stop_event), daemon=True)
        t.start()
        threads.append(t)

    frame_interval = 1.0 / args.fps
    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
    next_trigger_time = time.perf_counter()
    left_detection_state = DetectionState()
    right_detection_state = DetectionState()

    try:
        while True:
            now = time.perf_counter()
            if now < next_trigger_time:
                time.sleep(next_trigger_time - now)
            next_trigger_time += frame_interval

            while not result_queue.empty():
                try: result_queue.get_nowait()
                except: break

            try: release_barrier.wait()
            except threading.BrokenBarrierError: break

            results = {}
            deadline = time.perf_counter() + (GET_IMAGE_TIMEOUT_MS / 1000.0) + 2.0
            while len(results) < len(camera_states):
                remaining = deadline - time.perf_counter()
                if remaining <= 0: break
                try:
                    nm, raw = result_queue.get(timeout=remaining)
                    results[nm] = raw
                except: break

            img_l = raw_to_bgr(results.get(names[0]), left_st.color)
            img_r = raw_to_bgr(results.get(names[1]), right_st.color)
            if img_l is None or img_r is None:
                if is_stop_key(poll_key()): break
                continue
            img_l = apply_software_brightness(img_l, left_st.software_brightness)
            img_r = apply_software_brightness(img_r, right_st.software_brightness)

            # 1. 立体校正
            rect_l = cv2.remap(img_l, left_map1, left_map2, cv2.INTER_LINEAR)
            rect_r = cv2.remap(img_r, right_map1, right_map2, cv2.INTER_LINEAR)

            # 2. 黄色圆检测
            cx_l, cy_l, r_l, disp_l = detect_yellow_center(rect_l, left_detection_state)
            cx_r, cy_r, r_r, disp_r = detect_yellow_center(rect_r, right_detection_state)

            # 3. 画极线验证对齐
            for y in range(0, image_size[1], 40):
                cv2.line(disp_l, (0, y), (image_size[0], y), (0, 255, 255), 1)
                cv2.line(disp_r, (0, y), (image_size[0], y), (0, 255, 255), 1)

            # 4. 画检测点和匹配连线
            if cx_l is not None:
                cv2.circle(disp_l, (int(cx_l), int(cy_l)), int(r_l), (0, 255, 0), 2)
                cv2.circle(disp_l, (int(cx_l), int(cy_l)), 3, (0, 0, 255), -1)
            if cx_r is not None:
                cv2.circle(disp_r, (int(cx_r), int(cy_r)), int(r_r), (0, 255, 0), 2)
                cv2.circle(disp_r, (int(cx_r), int(cy_r)), 3, (0, 0, 255), -1)
            
            if cx_l is not None and cx_r is not None:
                # 画连线跨越两张图
                cv2.line(disp_l, (int(cx_l), int(cy_l)), (image_size[0], int(cy_r)), (255, 0, 0), 1)
                cv2.line(disp_r, (0, int(cy_l)), (int(cx_r), int(cy_r)), (255, 0, 0), 1)

            canvas = side_by_side(disp_l, disp_r)

            # 5. 计算 3D 坐标并叠加
            if cx_l is not None and cx_r is not None:
                coords_3d, dist = calculate_3d_point(cx_l, cy_l, cx_r, cy_r, Q)
                if coords_3d is not None:
                    X, Y, Z = coords_3d
                    text_dist = "Distance: %.2f mm" % dist
                    text_xyz = "X: %.2f mm, Y: %.2f mm, Z: %.2f mm" % (X, Y, Z)
                    text_disp = "Disparity: %.2f px" % (cx_l - cx_r)
                    
                    cv2.putText(canvas, text_dist, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
                    cv2.putText(canvas, text_xyz, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                    cv2.putText(canvas, text_disp, (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
                else:
                    cv2.putText(canvas, "Disparity <= 0, too close!", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
            else:
                cv2.putText(canvas, "Yellow target NOT detected in both cameras", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

            cv2.imshow(WINDOW_NAME, canvas)
            if is_stop_key(poll_key()): break

    finally:
        stop_event.set()
        try: release_barrier.abort()
        except: pass
        for t in threads: t.join(timeout=1.0)
        cv2.destroyAllWindows()

def parse_args():
    p = argparse.ArgumentParser(description="双大恒相机黄色圆形3D测量")
    p.add_argument("--fps", type=float, default=TARGET_FPS, help="预览帧率")
    p.add_argument("--npz", default=STEREO_RESULT_NPZ, help="stereo.py 生成的标定文件")
    args = p.parse_args()
    if args.fps <= 0: p.error("--fps 必须大于 0")
    return args

def main():
    args = parse_args()
    device_manager = gx.DeviceManager()
    camera_states = []
    try:
        camera_states = open_target_cameras(device_manager)
        params = load_stereo_params(args.npz)
        start_cameras(camera_states)
        run_measurement(camera_states, args, params)
    finally:
        stop_cameras(camera_states)

if __name__ == "__main__":
    main()
