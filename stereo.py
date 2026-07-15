#!/usr/bin/python
# -*- coding:utf-8 -*-
"""
双大恒 USB3.0 相机外参(立体)标定脚本 (带采集进度评估)
=====================================================
前置条件:
  - 两台相机已通过 main.py 各自完成单目内参标定, 生成:
      MER2-301-125U3C_calibration_bdb5.npz
      MER-301-125U3C_calibration_bdb5.npz
  - 两台相机型号为 MER2-301-125U3C / MER-301-125U3C (USB3.0)
  - 使用 BDB-5 非对称圆点标定板 (5 行 x 4 实际列, 间距 20 mm)

工作流程:
  1. 枚举并打开两台 U3V 相机;
  2. 加载各自内参 (camera_matrix, dist_coeffs, image_size);
  3. 两个采集线程用 Barrier 同步释放, 同一时刻软触发取图;
  4. 实时并排显示左右画面;
  5. 按 s: 检测左右帧 BDB-5 圆点阵, 两边都成功才保存该样本对;
  6. 采集达到指定数量后, 每次保存都会自动进行临时立体标定,
     并报告 R/T 的变化情况, 辅助判断是否还需要继续采集;
  7. 按 d: 撤销最后一对样本;
  8. 按 k: 用 cv2.stereoCalibrate (CALIB_FIX_INTRINSIC) 计算 R, T, E, F;
  9. 按 r: 切换立体校正视图 (极线水平), 直观验证标定质量;
  10. 按 q / ESC: 退出.

输出:
  stereo_extrinsics_bdb5.npz  : R, T, E, F, K1, D1, K2, D2, rms, image_size ...
  stereo_extrinsics_bdb5.yaml : 同上, 便于人工查看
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

# ======================== 可调参数 ========================
TARGET_MODELS = ("MER2-301-125U3C", "MER-301-125U3C")

EXPOSURE_TIME_US = 5000.0          # 曝光
GAIN_DB = 24.0                       # 增益
GET_IMAGE_TIMEOUT_MS = 1000
ACQ_BUFFER_NUM = 5
TARGET_FPS = 20.0                    # 预览帧率

# BDB-5 标定板
BDB5_ROWS = 5
BDB5_LOGICAL_COLS = 8
BDB5_DOTS_PER_ROW = 4
BDB5_SPACING_MM = 20.0
BDB5_PATTERN_SIZE = (BDB5_DOTS_PER_ROW, BDB5_ROWS)

MIN_CALIBRATION_PAIRS = 15           # 最少样本对数(触发进度评估的阈值)
AUTO_CAPTURE_INTERVAL_SEC = 5.0      # 自动模式下两次保存样本的最小间隔
AUTO_STABLE_COUNT = 3                # 连续多少次“较稳定”后自动完成标定

# 单目内参文件 (顺序对应 TARGET_MODELS), 可用命令行覆盖
INTRINSIC_FILES_NPZ = (
    "MER2-301-125U3C_calibration_bdb5.npz",
    "MER-301-125U3C_calibration_bdb5.npz",
)

# 输出
STEREO_RESULT_NPZ = "stereo_extrinsics_bdb5.npz"
STEREO_RESULT_YAML = "stereo_extrinsics_bdb5.yaml"

CAPTURE_KEY = "s"
CALIBRATE_KEY = "k"
RECTIFY_KEY = "r"
UNDO_KEY = "d"
STOP_KEY = "q"
WINDOW_NAME = "Stereo Extrinsic Calibration (BDB-5)"

# 收敛判定阈值
CONVERGENCE_GOOD_ANGLE = 0.35        # 度
CONVERGENCE_GOOD_T_REL = 0.7         # 百分比 (%)
CONVERGENCE_BAD_ANGLE = 2.0          # 度
CONVERGENCE_BAD_T_REL = 5.0          # 百分比 (%)
# =========================================================


# ======================== 数据结构 ========================
@dataclass
class CameraState:
    name: str
    model: str
    sn: str
    camera: object
    color: bool = False
    camera_matrix: Optional[np.ndarray] = None
    dist_coeffs: Optional[np.ndarray] = None
    image_size: Optional[Tuple[int, int]] = None


# ======================== 命令行 ========================
def parse_args():
    p = argparse.ArgumentParser(description="双大恒 USB3.0 相机外参(立体)标定")
    p.add_argument("--fps", type=float, default=TARGET_FPS, help="预览目标帧率, 默认 %(default)s")
    p.add_argument("--min-pairs", type=int, default=MIN_CALIBRATION_PAIRS,
                   help="最少有效样本对数, 默认 %(default)s")
    p.add_argument("--left-npz", default=INTRINSIC_FILES_NPZ[0],
                   help="第 1 台相机(左)内参 npz 文件")
    p.add_argument("--right-npz", default=INTRINSIC_FILES_NPZ[1],
                   help="第 2 台相机(右)内参 npz 文件")
    p.add_argument("--out-npz", default=STEREO_RESULT_NPZ)
    p.add_argument("--out-yaml", default=STEREO_RESULT_YAML)
    p.add_argument("--auto", action="store_true",
                   help="自动检测并保存有效样本；连续稳定后自动完成标定并保存")
    p.add_argument("--auto-interval", type=float, default=AUTO_CAPTURE_INTERVAL_SEC,
                   help="自动模式下两次保存样本的最小间隔(秒), 默认 %(default)s")
    p.add_argument("--auto-stable-count", type=int, default=AUTO_STABLE_COUNT,
                   help="连续多少次进度为较稳定后自动完成标定, 默认 %(default)s")
    p.add_argument("--auto-exit", action="store_true",
                   help="自动标定保存完成后直接退出程序")
    args = p.parse_args()
    if args.fps <= 0:
        p.error("--fps 必须大于 0")
    if args.min_pairs < 5:
        p.error("--min-pairs 至少 5")
    if args.auto_interval <= 0:
        p.error("--auto-interval 必须大于 0")
    if args.auto_stable_count <= 0:
        p.error("--auto-stable-count 必须大于 0")
    return args


# ======================== 相机通用 ========================
def try_set(feature_setter, value, name):
    try:
        feature_setter(value)
    except Exception as exc:                               # noqa: BLE001
        print("[WARN] 设置 %s=%s 失败或不支持: %s" % (name, value, exc))


def configure_camera(camera):
    try_set(camera.AcquisitionMode.set, gx.GxAcquisitionModeEntry.CONTINUOUS, "AcquisitionMode")
    try_set(camera.TriggerMode.set, gx.GxSwitchEntry.ON, "TriggerMode")
    try_set(camera.TriggerSource.set, gx.GxTriggerSourceEntry.SOFTWARE, "TriggerSource")
    try_set(camera.ExposureAuto.set, gx.GxAutoEntry.OFF, "ExposureAuto")
    try_set(camera.GainAuto.set, gx.GxAutoEntry.OFF, "GainAuto")
    try_set(camera.ExposureTime.set, EXPOSURE_TIME_US, "ExposureTime")
    try_set(camera.Gain.set, GAIN_DB, "Gain")
    try_set(camera.data_stream[0].set_acquisition_buffer_number, ACQ_BUFFER_NUM,
            "AcquisitionBufferNumber")


def is_color_camera(cam):
    try:
        return cam.PixelColorFilter.is_implemented()
    except Exception:                                     # noqa: BLE001
        return False


def raw_to_bgr(raw_image, color):
    if raw_image is None:
        return None
    if raw_image.get_status() != gx.GxFrameStatusList.SUCCESS:
        return None
    if color:
        rgb = raw_image.convert("RGB")
        if rgb is None:
            return None
        arr = rgb.get_numpy_array()
        if arr is None:
            return None
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    return raw_image.get_numpy_array()


# ======================== 设备枚举 ========================
def list_u3v_devices(device_manager):
    dev_num, dev_info_list = device_manager.update_device_list_ex(gx.GxTLClassList.TL_TYPE_U3V)
    dev_info_list = dev_info_list or []
    print("发现 %d 台 USB3.0(U3V) 相机:" % dev_num)
    for info in dev_info_list:
        print("  index=%s model=%s sn=%s access_status=%s" % (
            info.get("index"), info.get("model_name"),
            info.get("sn"), info.get("access_status")))
    return dev_info_list


def open_target_cameras(device_manager):
    dev_info_list = list_u3v_devices(device_manager)
    if len(dev_info_list) < len(TARGET_MODELS):
        raise RuntimeError("发现相机数 %d 不足 %d 台" % (len(dev_info_list), len(TARGET_MODELS)))
    opened = []
    used_sns = set()
    for model_prefix in TARGET_MODELS:
        info = None
        for dev in dev_info_list:
            mn = dev.get("model_name") or ""
            sn = dev.get("sn")
            if mn.startswith(model_prefix) and sn not in used_sns:
                info = dev
                break
        if info is None:
            raise RuntimeError("未找到型号前缀为 %s 的可用 USB3.0 相机" % model_prefix)
        sn = info.get("sn")
        used_sns.add(sn)
        print("打开相机: target=%s model=%s sn=%s" % (model_prefix, info.get("model_name"), sn))
        cam = device_manager.open_device_by_sn(sn)
        opened.append(CameraState(model_prefix, info.get("model_name"), sn, cam,
                                  is_color_camera(cam)))
    return opened


def load_intrinsics(camera_states, npz_paths):
    for state, path in zip(camera_states, npz_paths):
        try:
            data = np.load(path, allow_pickle=False)
            state.camera_matrix = data["camera_matrix"].astype(np.float64)
            state.dist_coeffs = data["dist_coeffs"].astype(np.float64).reshape(-1)
            w = int(data["image_size"][0])
            h = int(data["image_size"][1])
            state.image_size = (w, h)
            print("[INFO] 已加载 %s 内参: %s  image_size=%s" % (state.name, path, state.image_size))
        except Exception as exc:                           # noqa: BLE001
            raise RuntimeError("加载 %s 内参失败 (%s): %s" % (state.name, path, exc))
    if camera_states[0].image_size != camera_states[1].image_size:
        print("[WARN] 两台相机内参图像尺寸不一致: %s vs %s — 将以实际采集帧为准" % (
            camera_states[0].image_size, camera_states[1].image_size))


def start_cameras(camera_states):
    for s in camera_states:
        configure_camera(s.camera)
    for s in camera_states:
        s.camera.stream_on()
        try:
            s.camera.data_stream[0].flush_queue()
        except Exception as exc:                           # noqa: BLE001
            print("[WARN] %s flush_queue 失败: %s" % (s.name, exc))


def stop_cameras(camera_states):
    for s in camera_states:
        try:
            s.camera.stream_off()
        except Exception:                                 # noqa: BLE001
            pass
    for s in camera_states:
        try:
            s.camera.close_device()
        except Exception:                                 # noqa: BLE001
            pass


# ==================== BDB-5 检测 ====================
def create_bdb5_object_points():
    pts = []
    for row in range(BDB5_ROWS):
        for col in range(BDB5_DOTS_PER_ROW):
            x = (2 * col + row % 2) * BDB5_SPACING_MM
            y = row * BDB5_SPACING_MM
            pts.append((x, y, 0.0))
    return np.asarray(pts, dtype=np.float32)


def create_blob_detector():
    params = cv2.SimpleBlobDetector_Params()
    params.minThreshold = 3
    params.maxThreshold = 255
    params.thresholdStep = 5
    params.minRepeatability = 1
    params.minDistBetweenBlobs = 8
    params.filterByColor = True
    params.blobColor = 255
    params.filterByArea = True
    params.minArea = 80
    params.maxArea = 300000
    params.filterByCircularity = False
    params.filterByConvexity = False
    params.filterByInertia = False
    return cv2.SimpleBlobDetector_create(params)


def detect_board_mask(gray):
    blurred = cv2.GaussianBlur(gray, (7, 7), 0)
    _, dark = cv2.threshold(blurred, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    h, w = gray.shape[:2]
    close_size = max(15, int(min(w, h) * 0.045))
    if close_size % 2 == 0:
        close_size += 1
    close_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (close_size, close_size))
    dark = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, close_kernel, iterations=2)
    open_size = max(5, close_size // 3)
    if open_size % 2 == 0:
        open_size += 1
    open_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (open_size, open_size))
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, open_kernel, iterations=1)
    contours, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    contour = max(contours, key=cv2.contourArea)
    if cv2.contourArea(contour) < w * h * 0.08:
        return None
    mask = np.zeros_like(gray)
    cv2.drawContours(mask, [contour], -1, 255, thickness=cv2.FILLED)
    dilate_size = max(5, close_size // 2)
    if dilate_size % 2 == 0:
        dilate_size += 1
    dilate_kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (dilate_size, dilate_size))
    mask = cv2.dilate(mask, dilate_kernel, iterations=1)
    return mask


def make_grid_detection_images(gray):
    board_mask = detect_board_mask(gray)
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)
    sources = []
    if board_mask is not None:
        sources.append(cv2.bitwise_and(gray, gray, mask=board_mask))
        sources.append(cv2.bitwise_and(clahe, clahe, mask=board_mask))
    sources.extend([gray, clahe])
    images = []
    for src in sources:
        blurred = cv2.GaussianBlur(src, (5, 5), 0)
        _, binary = cv2.threshold(blurred, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        if board_mask is not None:
            binary = cv2.bitwise_and(binary, binary, mask=board_mask)
        images.append(src)
        images.append(binary)
        for ks in (7, 11, 15, 21):
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (ks, ks))
            images.append(cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel, iterations=1))
    return images


def find_bdb5_circles(image, detector):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    flag_options = (
        cv2.CALIB_CB_ASYMMETRIC_GRID | cv2.CALIB_CB_CLUSTERING,
        cv2.CALIB_CB_ASYMMETRIC_GRID,
    )
    for candidate in make_grid_detection_images(gray):
        for flags in flag_options:
            found, centers = cv2.findCirclesGrid(
                candidate, BDB5_PATTERN_SIZE, flags=flags, blobDetector=detector)
            if found:
                centers = np.asarray(centers, dtype=np.float32).reshape(-1, 1, 2)
                return True, centers, gray
    return False, None, gray


# ======================== 立体标定核心 ========================
def stereo_calibrate(obj_pts, l_pts, r_pts, K1, D1, K2, D2, image_size):
    """固定内参, 仅优化 R, T, E, F。"""
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-6)
    flags = cv2.CALIB_FIX_INTRINSIC
    rms, _, _, _, _, R, T, E, F = cv2.stereoCalibrate(
        obj_pts, l_pts, r_pts,
        K1.astype(np.float64), D1.astype(np.float64),
        K2.astype(np.float64), D2.astype(np.float64),
        image_size, criteria=criteria, flags=flags)
    return rms, R, T, E, F


def compute_epipolar_error(F, l_pts_list, r_pts_list):
    """所有样本中, 匹配点到对应极线的平均/最大距离。"""
    errors = []
    for lpts, rpts in zip(l_pts_list, r_pts_list):
        l = lpts.reshape(-1, 1, 2).astype(np.float64)
        r = rpts.reshape(-1, 1, 2).astype(np.float64)
        lines_r = cv2.computeCorrespondEpilines(l, 1, F).reshape(-1, 3)
        for p, ln in zip(r.reshape(-1, 2), lines_r):
            denom = np.sqrt(ln[0] ** 2 + ln[1] ** 2) or 1.0
            errors.append(abs(ln[0] * p[0] + ln[1] * p[1] + ln[2]) / denom)
        lines_l = cv2.computeCorrespondEpilines(r, 2, F).reshape(-1, 3)
        for p, ln in zip(l.reshape(-1, 2), lines_l):
            denom = np.sqrt(ln[0] ** 2 + ln[1] ** 2) or 1.0
            errors.append(abs(ln[0] * p[0] + ln[1] * p[1] + ln[2]) / denom)
    if not errors:
        return 0.0, 0.0
    return float(np.mean(errors)), float(np.max(errors))


def save_stereo_result(rms, R, T, E, F, image_size, n,
                       K1, D1, K2, D2, npz_path, yaml_path):
    np.savez(npz_path,
             R=R, T=T, E=E, F=F,
             K1=K1, D1=D1, K2=K2, D2=D2,
             rms=np.array([rms], dtype=np.float64),
             image_size=np.array(image_size, dtype=np.int32),
             sample_count=np.array([n], dtype=np.int32),
             spacing_mm=np.array([BDB5_SPACING_MM], dtype=np.float32))
    fs = cv2.FileStorage(yaml_path, cv2.FILE_STORAGE_WRITE)
    fs.write("R", R)
    fs.write("T", T)
    fs.write("E", E)
    fs.write("F", F)
    fs.write("K1", K1)
    fs.write("D1", D1)
    fs.write("K2", K2)
    fs.write("D2", D2)
    fs.write("rms", float(rms))
    fs.write("image_width", int(image_size[0]))
    fs.write("image_height", int(image_size[1]))
    fs.write("sample_count", int(n))
    fs.write("spacing_mm", float(BDB5_SPACING_MM))
    fs.release()


def finalize_stereo_calibration(obj_pts, l_pts, r_pts, left_st, right_st,
                                image_size, out_npz, out_yaml, mode_name="手动"):
    print("\n========== %s立体标定中 ==========" % mode_name)
    rms, R, T, E, F = stereo_calibrate(
        obj_pts, l_pts, r_pts,
        left_st.camera_matrix, left_st.dist_coeffs,
        right_st.camera_matrix, right_st.dist_coeffs,
        image_size)
    mean_err, max_err = compute_epipolar_error(F, l_pts, r_pts)

    R1, R2, P1, P2, _Q, _, _ = cv2.stereoRectify(
        left_st.camera_matrix, left_st.dist_coeffs,
        right_st.camera_matrix, right_st.dist_coeffs,
        image_size, R, T, alpha=0.0)
    left_map1, left_map2 = cv2.initUndistortRectifyMap(
        left_st.camera_matrix, left_st.dist_coeffs,
        R1, P1, image_size, cv2.CV_16SC2)
    right_map1, right_map2 = cv2.initUndistortRectifyMap(
        right_st.camera_matrix, right_st.dist_coeffs,
        R2, P2, image_size, cv2.CV_16SC2)

    save_stereo_result(
        rms, R, T, E, F, image_size, len(obj_pts),
        left_st.camera_matrix, left_st.dist_coeffs,
        right_st.camera_matrix, right_st.dist_coeffs,
        out_npz, out_yaml)

    print("样本对数      : %d" % len(obj_pts))
    print("RMS (stereo)  : %.6f" % rms)
    print("极线平均误差  : %.4f pixel" % mean_err)
    print("极线最大误差  : %.4f pixel" % max_err)
    print("旋转矩阵 R (left -> right):")
    print(np.array2string(R, precision=6, suppress_small=False))
    print("平移向量 T (left -> right, mm):")
    print(np.array2string(T.ravel(), precision=6, suppress_small=False))
    print("基线长度 |T|  : %.3f mm" % float(np.linalg.norm(T)))
    print("结果已保存    : %s , %s" % (out_npz, out_yaml))
    print("按 r 查看校正视图(极线应水平对齐), 按 q 退出\n")
    return R, T, left_map1, left_map2, right_map1, right_map2


# ======================== 进度评估 (借鉴 main.py) ========================
def rotmat_to_angle_deg(R):
    """计算旋转矩阵对应的等效旋转角度(度)。"""
    trace = np.trace(R)
    cos_angle = np.clip((trace - 1.0) / 2.0, -1.0, 1.0)
    angle = np.arccos(cos_angle)
    return np.degrees(angle)


def evaluate_stereo_progress(obj_pts, l_pts, r_pts, left_st, right_st, image_size, prev_R, prev_T):
    """
    进行临时立体标定, 计算并对比上一次外参的变化, 输出进度评估。
    """
    try:
        rms, R, T, E, F = stereo_calibrate(
            obj_pts, l_pts, r_pts,
            left_st.camera_matrix, left_st.dist_coeffs,
            right_st.camera_matrix, right_st.dist_coeffs,
            image_size
        )
        mean_err, max_err = compute_epipolar_error(F, l_pts, r_pts)
        T_norm = float(np.linalg.norm(T))
        
        print("\n========== 立体标定进度评估 (%d 对) ==========" % len(obj_pts))
        print("临时 RMS       : %.6f" % rms)
        print("极线平均误差   : %.4f pixel" % mean_err)
        print("基线长度 |T|   : %.3f mm" % T_norm)
        
        if prev_R is not None and prev_T is not None:
            # 1. 旋转矩阵 R 的变化 (转换为两矩阵差的旋转角)
            R_diff = R @ prev_R.T
            angle_diff = rotmat_to_angle_deg(R_diff)
            
            # 2. 平移向量 T 的相对变化率
            T_rel_change = (np.linalg.norm(T - prev_T) / (T_norm + 1e-9)) * 100.0
            
            print("相比上次评估变化:")
            print("  R 旋转角变化 : %.4f°" % angle_diff)
            print("  T 相对变化   : %.4f%%" % T_rel_change)
            
            if angle_diff <= CONVERGENCE_GOOD_ANGLE and T_rel_change <= CONVERGENCE_GOOD_T_REL:
                status = "较稳定"
                print(">>> 结论: 外参已趋于稳定，可按 '%s' 完成最终标定。" % CALIBRATE_KEY)
            elif angle_diff > CONVERGENCE_BAD_ANGLE or T_rel_change > CONVERGENCE_BAD_T_REL:
                status = "继续采样"
                print(">>> 结论: 外参仍在较大变化，建议继续采集不同姿态样本。")
            else:
                status = "继续采样"
                print(">>> 结论: 外参正在收敛，建议再采集几张不同角度样本。")
        else:
            status = "建立基线"
            print(">>> 结论: 已建立第 1 次临时外参基线，请继续采集不同姿态样本。")
            
        print("==============================================\n")
        return R, T, status
        
    except Exception as exc:                               # noqa: BLE001
        print("[WARN] 进度评估失败: %s" % exc)
        return prev_R, prev_T, "评估失败"


# ======================== 同步采集线程 ========================
def camera_capture_worker(state, release_barrier, result_queue, stop_event):
    """每次 barrier 释放时: 软触发 → get_image → 推入 result_queue。"""
    camera = state.camera
    stream = camera.data_stream[0]
    trigger = camera.TriggerSoftware
    while not stop_event.is_set():
        try:
            release_barrier.wait()
        except threading.BrokenBarrierError:
            break
        if stop_event.is_set():
            break
        try:
            trigger.send_command()
            raw = stream.get_image(timeout=GET_IMAGE_TIMEOUT_MS)
        except Exception:                                 # noqa: BLE001
            raw = None
        result_queue.put((state.name, raw, time.perf_counter_ns()))


# ======================== 辅助 ========================
def poll_key():
    key = cv2.waitKey(1) & 0xFF
    if key == 27:
        return "\x1b"
    if key != 255:
        return chr(key).lower()
    return None


def is_stop_key(key):
    return key == "\x1b" or key == STOP_KEY.lower()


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
def run_stereo_calibration(camera_states, args):
    names = [s.name for s in camera_states]
    left_st = camera_states[0]
    right_st = camera_states[1]

    obj_template = create_bdb5_object_points()
    obj_pts: List[np.ndarray] = []
    l_pts: List[np.ndarray] = []
    r_pts: List[np.ndarray] = []
    detector = create_blob_detector()

    # ---- 同步采集线程 ----
    release_barrier = threading.Barrier(len(camera_states) + 1)
    result_queue: queue.Queue = queue.Queue()
    stop_event = threading.Event()
    threads = []
    for st in camera_states:
        t = threading.Thread(target=camera_capture_worker,
                             args=(st, release_barrier, result_queue, stop_event),
                             daemon=True)
        t.start()
        threads.append(t)

    frame_interval = 1.0 / args.fps
    image_size = left_st.image_size or right_st.image_size

    # 校正映射(标定后才有)
    left_map1 = left_map2 = right_map1 = right_map2 = None
    stereo_R = stereo_T = None
    show_rectified = False

    # 进度评估记录
    prev_R = None
    prev_T = None
    progress_status = "WAITING %d PAIRS" % args.min_pairs
    stable_progress_count = 0
    last_auto_capture_time = 0.0
    auto_finished = False

    last_message = "MOVE BDB-5 BOARD, PRESS S TO CAPTURE"
    last_pair_found = False

    print("\n开始双目外参标定")
    print("按键: s=保存当前帧对  d=撤销上一对  k=执行立体标定  r=切换校正视图  q/ESC=退出")
    print("建议采集 %d 对以上, 覆盖两相机共同视野内不同位置 / 角度 / 距离。\n" % args.min_pairs)
    if args.auto:
        last_message = "AUTO MODE: MOVE BDB-5 BOARD"
        print("自动模式: 每 %.2f 秒尝试保存一对有效样本；%d 对后开始评估；连续 %d 次较稳定后自动保存到: %s , %s\n" % (
            args.auto_interval, args.min_pairs, args.auto_stable_count, args.out_npz, args.out_yaml))

    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
    next_trigger_time = time.perf_counter()
    frame_count = 0
    fail_count = 0

    try:
        while True:
            now = time.perf_counter()
            if now < next_trigger_time:
                time.sleep(next_trigger_time - now)
            next_trigger_time += frame_interval

            # 清空上一轮残留
            while not result_queue.empty():
                try:
                    result_queue.get_nowait()
                except queue.Empty:
                    break

            # ---- 同步释放两台相机 ----
            try:
                release_barrier.wait()
            except threading.BrokenBarrierError:
                print("[ERROR] 同步 Barrier 已断开")
                break

            # ---- 收齐两台结果 ----
            results = {}
            deadline = time.perf_counter() + (GET_IMAGE_TIMEOUT_MS / 1000.0) + 2.0
            while len(results) < len(camera_states):
                remaining = deadline - time.perf_counter()
                if remaining <= 0:
                    break
                try:
                    nm, raw, ts = result_queue.get(timeout=remaining)
                except queue.Empty:
                    break
                results[nm] = (raw, ts)

            raw_l = results.get(names[0], (None, 0))[0]
            raw_r = results.get(names[1], (None, 0))[0]
            img_l = raw_to_bgr(raw_l, left_st.color)
            img_r = raw_to_bgr(raw_r, right_st.color)

            if img_l is None or img_r is None:
                fail_count += 1
                if fail_count % 10 == 0:
                    print("[WARN] 已累计取图失败 %d 次" % fail_count)
                key = poll_key()
                if is_stop_key(key):
                    break
                continue

            frame_count += 1
            if image_size is None:
                h, w = img_l.shape[:2]
                image_size = (w, h)

            disp_l = img_l.copy() if img_l.ndim == 3 else cv2.cvtColor(img_l, cv2.COLOR_GRAY2BGR)
            disp_r = img_r.copy() if img_r.ndim == 3 else cv2.cvtColor(img_r, cv2.COLOR_GRAY2BGR)

            # ---- 校正视图 ----
            if show_rectified and left_map1 is not None:
                rect_l = cv2.remap(disp_l, left_map1, left_map2, cv2.INTER_LINEAR)
                rect_r = cv2.remap(disp_r, right_map1, right_map2, cv2.INTER_LINEAR)
                for y in range(0, image_size[1], 40):
                    cv2.line(rect_l, (0, y), (image_size[0], y), (0, 255, 255), 1)
                    cv2.line(rect_r, (0, y), (image_size[0], y), (0, 255, 255), 1)
                canvas = side_by_side(rect_l, rect_r)
            else:
                canvas = side_by_side(disp_l, disp_r)

            # ---- 文字叠加 ----
            cv2.putText(canvas, "Pairs: %d/%d" % (len(obj_pts), args.min_pairs),
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
            cv2.putText(canvas, last_message, (10, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (0, 255, 0) if last_pair_found else (0, 0, 255), 2)
            cv2.putText(canvas, "L=%s  R=%s" % (names[0], names[1]),
                        (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
            control_text = "auto:on s:save d:undo k:calib r:rectify q:quit" if args.auto else "s:save d:undo k:calib r:rectify q:quit"
            cv2.putText(canvas, control_text,
                        (10, 115), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
            
            # 在画面上显示进度评估状态
            progress_color = (0, 255, 0) if progress_status.startswith("较稳定") else (255, 255, 0)
            cv2.putText(canvas, "PROGRESS: %s" % progress_status,
                        (10, 140), cv2.FONT_HERSHEY_SIMPLEX, 0.6, progress_color, 2)

            cv2.imshow(WINDOW_NAME, canvas)
            key = poll_key()
            if is_stop_key(key):
                break

            auto_should_capture = False
            if args.auto and not auto_finished and key is None:
                capture_time = time.perf_counter()
                if capture_time - last_auto_capture_time >= args.auto_interval:
                    last_auto_capture_time = capture_time
                    auto_should_capture = True

            # ---- 保存样本对 ----
            if key == CAPTURE_KEY or auto_should_capture:
                capture_mode = "AUTO" if auto_should_capture else "MANUAL"
                found_l, centers_l, _ = find_bdb5_circles(img_l, detector)
                found_r, centers_r, _ = find_bdb5_circles(img_r, detector)
                if found_l and found_r:
                    obj_pts.append(obj_template.copy())
                    l_pts.append(centers_l.astype(np.float32).copy())
                    r_pts.append(centers_r.astype(np.float32).copy())
                    last_pair_found = True
                    last_message = "%s SAVED PAIR #%d" % (capture_mode, len(obj_pts))
                    print("[OK] %s 保存第 %d 对样本 (L=%d dots, R=%d dots)" %
                          (capture_mode, len(obj_pts), len(centers_l), len(centers_r)))
                    
                    # --- 进度评估触发 ---
                    if len(obj_pts) >= args.min_pairs:
                        prev_R, prev_T, progress_status = evaluate_stereo_progress(
                            obj_pts, l_pts, r_pts, left_st, right_st, image_size, prev_R, prev_T
                        )
                        if progress_status == "较稳定":
                            stable_progress_count += 1
                            progress_status = "较稳定 %d/%d" % (stable_progress_count, args.auto_stable_count)
                        else:
                            stable_progress_count = 0

                        if args.auto and not auto_finished and stable_progress_count >= args.auto_stable_count:
                            stereo_R, stereo_T, left_map1, left_map2, right_map1, right_map2 = finalize_stereo_calibration(
                                obj_pts, l_pts, r_pts, left_st, right_st,
                                image_size, args.out_npz, args.out_yaml, mode_name="自动")
                            auto_finished = True
                            show_rectified = True
                            last_pair_found = True
                            last_message = "AUTO CALIBRATION SAVED"
                            progress_status = "AUTO SAVED"
                            if args.auto_exit:
                                break
                    else:
                        progress_status = "WAITING %d PAIRS" % (args.min_pairs - len(obj_pts))
                        stable_progress_count = 0
                        
                else:
                    last_pair_found = False
                    miss = ""
                    if not found_l:
                        miss += " L"
                    if not found_r:
                        miss += " R"
                    last_message = "%s BOARD NOT DETECTED IN%s" % (capture_mode, miss)
                    if capture_mode == "MANUAL":
                        print("[WARN] 检测失败:%s" % miss)

            # ---- 撤销 ----
            elif key == UNDO_KEY:
                if obj_pts:
                    obj_pts.pop()
                    l_pts.pop()
                    r_pts.pop()
                    last_pair_found = True
                    last_message = "UNDO -> %d PAIRS" % len(obj_pts)
                    print("[INFO] 撤销一对样本, 剩余 %d 对" % len(obj_pts))
                    # 撤销后强制重置进度评估基线
                    if len(obj_pts) < args.min_pairs:
                        prev_R = None
                        prev_T = None
                        stable_progress_count = 0
                        progress_status = "WAITING %d PAIRS" % (args.min_pairs - len(obj_pts))
                    else:
                        stable_progress_count = 0
                        progress_status = "RESET, CAPTURE NEXT TO RE-EVALUATE"
                else:
                    print("[WARN] 没有可撤销的样本")

            # ---- 立体标定 ----
            elif key == CALIBRATE_KEY:
                if len(obj_pts) < args.min_pairs:
                    print("[WARN] 样本不足: 当前 %d, 至少 %d" % (len(obj_pts), args.min_pairs))
                else:
                    stereo_R, stereo_T, left_map1, left_map2, right_map1, right_map2 = finalize_stereo_calibration(
                        obj_pts, l_pts, r_pts, left_st, right_st,
                        image_size, args.out_npz, args.out_yaml, mode_name="手动")

            # ---- 切换校正视图 ----
            elif key == RECTIFY_KEY:
                if stereo_R is None:
                    print("[WARN] 尚未完成立体标定, 无法显示校正视图")
                else:
                    show_rectified = not show_rectified
                    print("[INFO] 校正视图: %s" % ("ON" if show_rectified else "OFF"))

    finally:
        stop_event.set()
        try:
            release_barrier.abort()
        except Exception:                                 # noqa: BLE001
            pass
        for t in threads:
            t.join(timeout=1.0)
        cv2.destroyAllWindows()
        print("采集结束: 共 %d 帧, 失败 %d 次, 有效样本对 %d." %
              (frame_count, fail_count, len(obj_pts)))


# ======================== 入口 ========================
def main():
    args = parse_args()
    device_manager = gx.DeviceManager()
    camera_states: List[CameraState] = []
    try:
        camera_states = open_target_cameras(device_manager)
        load_intrinsics(camera_states, (args.left_npz, args.right_npz))
        start_cameras(camera_states)
        print("\n开始双相机外参标定: FPS=%.1f, 曝光=%.1f us, 增益=%.1f dB" %
              (args.fps, EXPOSURE_TIME_US, GAIN_DB))
        run_stereo_calibration(camera_states, args)
    finally:
        stop_cameras(camera_states)


if __name__ == "__main__":
    main()
