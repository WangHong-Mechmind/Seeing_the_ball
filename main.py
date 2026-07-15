#!/usr/bin/python
# -*- coding:utf-8 -*-
"""
大恒 USB3.0 相机 + BDB-5 圆点标定板单目标定示例。

标定板参数：5 行 x 8 逻辑列，错位非对称圆点阵，实际 20 个圆点，逻辑间距 20 mm。
运行后移动标定板到不同位置/角度，检测到圆点阵时按 s 保存样本，
样本足够后按 k 计算相机内参和畸变参数，按 q 或 ESC 退出。
"""

import argparse
import os
import time

try:
    import msvcrt
except ImportError:
    msvcrt = None

import cv2
import numpy as np

import gxipy as gx

# ------------------------- 可调参数 -------------------------
EXPOSURE_TIME_US = 10000.0    # 曝光时间(微秒)，越小可达到的触发频率越高
GAIN_DB = 24.0                  # 增益(dB)
GET_IMAGE_TIMEOUT_MS = 1000    # 取图超时(毫秒)
ACQ_BUFFER_NUM = 5             # 采集缓冲区数量
TARGET_FPS = 20.0              # 软触发目标帧率
BDB5_ROWS = 5                  # BDB-5 行数
BDB5_LOGICAL_COLS = 8          # BDB-5 逻辑列数，实际圆点隔列排列
BDB5_DOTS_PER_ROW = 4          # 每行实际圆点数
BDB5_SPACING_MM = 20.0         # 相邻圆点中心间距(mm)
MIN_CALIBRATION_IMAGES = 12    # 建议至少采集 12 张不同姿态的有效样本
CONVERGENCE_BAD_REL_CHANGE = 0.01   # 内参最大相对变化达到 1% 时认为尚未稳定
CONVERGENCE_GOOD_REL_CHANGE = 0.001 # 内参最大相对变化低于 0.1% 时认为较稳定
CAPTURE_KEY = "s"              # 保存当前有效标定样本
CALIBRATE_KEY = "k"            # 开始计算标定结果
UNDO_KEY = "d"                 # 删除最后一张样本
STOP_KEY = "q"                 # 按这个键中断采集
BDB5_PATTERN_SIZE = (BDB5_DOTS_PER_ROW, BDB5_ROWS)
CALIBRATION_RESULT_SUFFIX = "calibration_bdb5"
WINDOW_NAME = "BDB-5 Camera Calibration"
# ----------------------------------------------------------


def parse_args():
    parser = argparse.ArgumentParser(description="大恒 USB3.0 相机 BDB-5 单目标定")
    parser.add_argument("--model", default=None,
                        help="按相机型号前缀选择相机，例如 MER2-301-125U3C")
    parser.add_argument("--sn", default=None,
                        help="按相机序列号选择相机；指定后优先于 --index/--model")
    parser.add_argument("--index", default=None,
                        help="按 Galaxy 枚举 index 选择相机；优先级低于 --sn，高于 --model")
    parser.add_argument("--out-prefix", default=None,
                        help="输出文件前缀；不含扩展名，例如 MER2-301-125U3C_calibration_bdb5")
    parser.add_argument("--out-npz", default=None,
                        help="标定 npz 输出路径；不传则按相机型号自动生成")
    parser.add_argument("--out-yaml", default=None,
                        help="标定 yaml 输出路径；不传则按相机型号自动生成")
    return parser.parse_args()


def sanitize_filename(value):
    text = str(value or "camera").strip()
    cleaned = "".join(ch if ch.isalnum() or ch in "._-" else "_" for ch in text)
    return cleaned or "camera"


def replace_extension(path, extension):
    root, _ = os.path.splitext(path)
    return root + extension


def select_device(dev_info_list, args):
    if args.sn:
        for info in dev_info_list:
            if str(info.get("sn")) == str(args.sn):
                return info
        raise RuntimeError("未找到 SN=%s 的 USB3.0 相机" % args.sn)

    if args.index is not None:
        for info in dev_info_list:
            if str(info.get("index")) == str(args.index):
                return info
        raise RuntimeError("未找到 index=%s 的 USB3.0 相机" % args.index)

    if args.model:
        for info in dev_info_list:
            model_name = info.get("model_name") or ""
            if model_name.startswith(args.model):
                return info
        raise RuntimeError("未找到型号前缀为 %s 的 USB3.0 相机" % args.model)

    return dev_info_list[0]


def build_output_paths(args, camera_info):
    model_name = camera_info.get("model_name") or camera_info.get("sn") or "camera"
    default_prefix = "%s_%s" % (sanitize_filename(model_name), CALIBRATION_RESULT_SUFFIX)
    prefix = args.out_prefix or default_prefix

    npz_path = args.out_npz
    yaml_path = args.out_yaml
    if npz_path is None and yaml_path is None:
        npz_path = prefix + ".npz"
        yaml_path = prefix + ".yaml"
    elif npz_path is None:
        npz_path = replace_extension(yaml_path, ".npz")
    elif yaml_path is None:
        yaml_path = replace_extension(npz_path, ".yaml")

    return npz_path, yaml_path


def try_set(feature_setter, value, name):
    """安全地设置某个相机功能，功能不支持时打印提示而不中断程序。"""
    try:
        feature_setter(value)
    except Exception as exc:  # noqa: BLE001 - 相机功能可用性因型号而异
        print("[WARN] 设置 %s=%s 失败或不支持: %s" % (name, value, exc))


def configure_camera(cam):
    """将相机配置为连续采集 + 软触发模式。"""
    # 连续采集模式
    try_set(cam.AcquisitionMode.set, gx.GxAcquisitionModeEntry.CONTINUOUS, "AcquisitionMode")

    # 打开触发模式
    try_set(cam.TriggerMode.set, gx.GxSwitchEntry.ON, "TriggerMode")
    # 触发源设置为软触发
    try_set(cam.TriggerSource.set, gx.GxTriggerSourceEntry.SOFTWARE, "TriggerSource")

    # 关闭自动曝光/自动增益，使用固定值以保证高频稳定
    try_set(cam.ExposureAuto.set, gx.GxAutoEntry.OFF, "ExposureAuto")
    try_set(cam.GainAuto.set, gx.GxAutoEntry.OFF, "GainAuto")
    try_set(cam.ExposureTime.set, EXPOSURE_TIME_US, "ExposureTime")
    try_set(cam.Gain.set, GAIN_DB, "Gain")


def is_color_camera(cam):
    """判断是否为彩色相机（存在 Bayer 像素格式则视为彩色）。"""
    try:
        return cam.PixelColorFilter.is_implemented()
    except Exception:  # noqa: BLE001
        return False


def raw_to_bgr(raw_image, color):
    """把原始图像转换成可供 OpenCV 显示的 numpy 数组(BGR / 灰度)。"""
    if raw_image is None:
        return None
    if raw_image.get_status() != gx.GxFrameStatusList.SUCCESS:
        return None

    if color:
        rgb_image = raw_image.convert("RGB")
        if rgb_image is None:
            return None
        numpy_rgb = rgb_image.get_numpy_array()
        if numpy_rgb is None:
            return None
        return cv2.cvtColor(numpy_rgb, cv2.COLOR_RGB2BGR)

    # 灰度相机直接返回单通道数组
    return raw_image.get_numpy_array()


def create_bdb5_object_points():
    """生成 BDB-5 非对称圆点阵世界坐标，原点为左上角十字圆点。"""
    object_points = []
    for row in range(BDB5_ROWS):
        for col in range(BDB5_DOTS_PER_ROW):
            x = (2 * col + row % 2) * BDB5_SPACING_MM
            y = row * BDB5_SPACING_MM
            object_points.append((x, y, 0.0))

    object_points = np.asarray(object_points, dtype=np.float32)
    return object_points


def create_blob_detector():
    """创建适合 BDB-5 黑底白圆点标定板的 Blob 检测器。"""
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
    """粗分割黑色标定板区域，避免亮背景干扰圆点检测。"""
    blurred = cv2.GaussianBlur(gray, (7, 7), 0)
    _, dark = cv2.threshold(blurred, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)

    height, width = gray.shape[:2]
    close_size = max(15, int(min(width, height) * 0.045))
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

    min_area = width * height * 0.08
    contour = max(contours, key=cv2.contourArea)
    if cv2.contourArea(contour) < min_area:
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
    """生成多种预处理图，提升带十字角点圆点的识别稳定性。"""
    board_mask = detect_board_mask(gray)
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(gray)

    source_images = []
    if board_mask is not None:
        source_images.append(cv2.bitwise_and(gray, gray, mask=board_mask))
        source_images.append(cv2.bitwise_and(clahe, clahe, mask=board_mask))
    source_images.extend([gray, clahe])

    images = []
    for source in source_images:
        blurred = cv2.GaussianBlur(source, (5, 5), 0)
        _, binary = cv2.threshold(blurred, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        if board_mask is not None:
            binary = cv2.bitwise_and(binary, binary, mask=board_mask)

        images.append(source)
        images.append(binary)
        for kernel_size in (7, 11, 15, 21):
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (kernel_size, kernel_size))
            images.append(cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel, iterations=1))

    return images


def find_bdb5_circles(image, detector):
    """检测 BDB-5 非对称圆点阵，返回 found、centers、gray。"""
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


def draw_bdb5_overlay(display, centers):
    """在图像上绘制 BDB-5 圆心、编号和错位网格连线。"""
    points = np.asarray(centers, dtype=np.float32).reshape(-1, 2)
    if len(points) != BDB5_ROWS * BDB5_DOTS_PER_ROW:
        for index, point in enumerate(points):
            center = tuple(np.round(point).astype(int))
            cv2.drawMarker(display, center, (0, 0, 255), cv2.MARKER_CROSS, 16, 2)
            cv2.putText(display, str(index + 1), (center[0] + 8, center[1] - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
        return display

    grid = points.reshape(BDB5_ROWS, BDB5_DOTS_PER_ROW, 2)
    overlay = display.copy()

    # 同一行内连线
    for row in range(BDB5_ROWS):
        for col in range(BDB5_DOTS_PER_ROW - 1):
            p1 = tuple(np.round(grid[row, col]).astype(int))
            p2 = tuple(np.round(grid[row, col + 1]).astype(int))
            cv2.line(overlay, p1, p2, (0, 255, 255), 2, cv2.LINE_AA)

    # 相邻行按非对称错位关系连线
    for row in range(BDB5_ROWS - 1):
        for col in range(BDB5_DOTS_PER_ROW):
            current = tuple(np.round(grid[row, col]).astype(int))
            candidate_cols = (col, col - 1) if row % 2 == 0 else (col, col + 1)
            for next_col in candidate_cols:
                if 0 <= next_col < BDB5_DOTS_PER_ROW:
                    neighbor = tuple(np.round(grid[row + 1, next_col]).astype(int))
                    cv2.line(overlay, current, neighbor, (255, 180, 0), 2, cv2.LINE_AA)

    cv2.addWeighted(overlay, 0.65, display, 0.35, 0, display)

    for row in range(BDB5_ROWS):
        for col in range(BDB5_DOTS_PER_ROW):
            index = row * BDB5_DOTS_PER_ROW + col
            center = tuple(np.round(grid[row, col]).astype(int))
            cv2.circle(display, center, 11, (0, 255, 0), 2, cv2.LINE_AA)
            cv2.circle(display, center, 3, (0, 0, 255), -1, cv2.LINE_AA)
            cv2.drawMarker(display, center, (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
            cv2.putText(display, str(index + 1), (center[0] + 9, center[1] - 9),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)

    origin = tuple(np.round(grid[0, 0]).astype(int))
    cv2.putText(display, "O", (origin[0] - 24, origin[1] - 12),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

    return display


def poll_key():
    """非阻塞读取 OpenCV 窗口或 PowerShell 终端中的单个按键。"""
    key = cv2.waitKey(1) & 0xFF
    if key == 27:
        return "\x1b"
    if key != 255:
        return chr(key).lower()

    if msvcrt is None:
        return None

    while msvcrt.kbhit():
        char = msvcrt.getwch()
        if char in ("\x00", "\xe0"):
            if msvcrt.kbhit():
                msvcrt.getwch()
            continue
        if char == "\x1b":
            return "\x1b"
        return char.lower()

    return None


def is_stop_key(key):
    return key == "\x1b" or key == STOP_KEY.lower()


def calculate_reprojection_error(object_points_list, image_points_list, rvecs, tvecs,
                                 camera_matrix, dist_coeffs):
    total_error = 0.0
    for index, object_points in enumerate(object_points_list):
        projected_points, _ = cv2.projectPoints(
            object_points, rvecs[index], tvecs[index], camera_matrix, dist_coeffs)
        error = cv2.norm(image_points_list[index], projected_points, cv2.NORM_L2)
        total_error += error / len(projected_points)

    return total_error / len(object_points_list)


def calibrate_camera(object_points_list, image_points_list, image_size):
    if len(image_points_list) < MIN_CALIBRATION_IMAGES:
        print("[WARN] 有效样本不足：当前 %d 张，建议至少 %d 张。" % (
            len(image_points_list), MIN_CALIBRATION_IMAGES))
        return None

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6)
    rms, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
        object_points_list, image_points_list, image_size, None, None,
        flags=0, criteria=criteria)
    mean_error = calculate_reprojection_error(
        object_points_list, image_points_list, rvecs, tvecs, camera_matrix, dist_coeffs)

    return rms, mean_error, camera_matrix, dist_coeffs, rvecs, tvecs


def get_intrinsic_vector(calibration_result):
    """提取用于观察收敛的核心内参向量 fx, fy, cx, cy。"""
    camera_matrix = calibration_result[2]
    return np.array([
        camera_matrix[0, 0],
        camera_matrix[1, 1],
        camera_matrix[0, 2],
        camera_matrix[1, 2],
    ], dtype=np.float64)


def get_distortion_vector(calibration_result):
    """提取前 5 个畸变参数用于辅助观察。"""
    dist_coeffs = calibration_result[3].reshape(-1).astype(np.float64)
    if len(dist_coeffs) >= 5:
        return dist_coeffs[:5]

    padded = np.zeros(5, dtype=np.float64)
    padded[:len(dist_coeffs)] = dist_coeffs
    return padded


def show_calibration_progress(current_result, previous_result, sample_count):
    """输出临时标定结果，并用相邻两次内参变化估计收敛进度。"""
    rms, mean_error, camera_matrix, dist_coeffs, _, _ = current_result
    intrinsic = get_intrinsic_vector(current_result)
    distortion = get_distortion_vector(current_result)

    print("\n========== 临时标定 %d 张 ==========" % sample_count)
    print("RMS: %.6f, 平均重投影误差: %.6f pixel" % (rms, mean_error))
    print("fx=%.3f, fy=%.3f, cx=%.3f, cy=%.3f" % tuple(intrinsic))
    print("dist(k1,k2,p1,p2,k3)=", np.array2string(distortion, precision=6, suppress_small=False))

    if previous_result is None:
        print("收敛进度: 已建立第 1 次临时内参基线；继续采集不同姿态样本。")
        print("====================================\n")
        return "BASELINE RMS %.3f" % rms

    previous_intrinsic = get_intrinsic_vector(previous_result)
    previous_distortion = get_distortion_vector(previous_result)

    denominator = np.maximum(np.abs(previous_intrinsic), 1.0)
    intrinsic_rel_change = np.abs(intrinsic - previous_intrinsic) / denominator
    max_rel_change = float(np.max(intrinsic_rel_change))
    distortion_max_change = float(np.max(np.abs(distortion - previous_distortion)))

    progress = 100.0 * (1.0 - max_rel_change / CONVERGENCE_BAD_REL_CHANGE)
    progress = float(np.clip(progress, 0.0, 100.0))
    stable_text = "较稳定" if max_rel_change <= CONVERGENCE_GOOD_REL_CHANGE else "继续采样"

    print("相比上一轮最大内参相对变化: %.4f%%" % (max_rel_change * 100.0))
    print("相比上一轮最大畸变参数变化: %.6g" % distortion_max_change)
    print("收敛进度估计: %.1f%% (%s)" % (progress, stable_text))
    print("====================================\n")

    return "PROGRESS %.1f%% dK %.4f%% RMS %.3f" % (
        progress, max_rel_change * 100.0, rms)


def save_calibration(result, image_size, sample_count, npz_path, yaml_path):
    rms, mean_error, camera_matrix, dist_coeffs, rvecs, tvecs = result

    np.savez(
        npz_path,
        camera_matrix=camera_matrix,
        dist_coeffs=dist_coeffs,
        rms=np.array([rms], dtype=np.float64),
        mean_reprojection_error=np.array([mean_error], dtype=np.float64),
        image_size=np.array(image_size, dtype=np.int32),
        board_rows=np.array([BDB5_ROWS], dtype=np.int32),
        board_logical_cols=np.array([BDB5_LOGICAL_COLS], dtype=np.int32),
        dots_per_row=np.array([BDB5_DOTS_PER_ROW], dtype=np.int32),
        spacing_mm=np.array([BDB5_SPACING_MM], dtype=np.float32),
        sample_count=np.array([sample_count], dtype=np.int32),
        rvecs=np.array(rvecs, dtype=np.float64),
        tvecs=np.array(tvecs, dtype=np.float64),
    )

    storage = cv2.FileStorage(yaml_path, cv2.FILE_STORAGE_WRITE)
    storage.write("camera_matrix", camera_matrix)
    storage.write("dist_coeffs", dist_coeffs)
    storage.write("rms", float(rms))
    storage.write("mean_reprojection_error", float(mean_error))
    storage.write("image_width", int(image_size[0]))
    storage.write("image_height", int(image_size[1]))
    storage.write("board_rows", int(BDB5_ROWS))
    storage.write("board_logical_cols", int(BDB5_LOGICAL_COLS))
    storage.write("dots_per_row", int(BDB5_DOTS_PER_ROW))
    storage.write("spacing_mm", float(BDB5_SPACING_MM))
    storage.write("sample_count", int(sample_count))
    storage.release()

    print("\n========== 标定完成 ==========")
    print("RMS: %.6f" % rms)
    print("平均重投影误差: %.6f pixel" % mean_error)
    print("相机内参矩阵 camera_matrix:\n%s" % camera_matrix)
    print("畸变参数 dist_coeffs:\n%s" % dist_coeffs.ravel())
    print("结果已保存: %s, %s" % (npz_path, yaml_path))
    print("==============================\n")


def main():
    args = parse_args()
    device_manager = gx.DeviceManager()

    # 只枚举 USB3.0(U3V) 相机，避免误连 GigE / 3D 相机(如 Mech-Eye)
    dev_num, dev_info_list = device_manager.update_device_list_ex(gx.GxTLClassList.TL_TYPE_U3V)
    if dev_num == 0:
        print("未发现任何 USB3.0(U3V) 相机，请检查连接。")
        return

    print("发现 %d 台 USB3.0 相机：" % dev_num)
    for info in dev_info_list:
        print("  index=%s  model=%s  sn=%s" % (
            info.get("index"), info.get("model_name"), info.get("sn")))

    try:
        target = select_device(dev_info_list, args)
    except RuntimeError as exc:
        print("[ERROR] %s" % exc)
        return

    npz_path, yaml_path = build_output_paths(args, target)
    print("打开: model=%s  sn=%s" % (target.get("model_name"), target.get("sn")))
    print("本次标定结果将保存到: %s, %s" % (npz_path, yaml_path))
    cam = device_manager.open_device_by_sn(target.get("sn"))

    try:
        configure_camera(cam)
        color = is_color_camera(cam)
        print("相机类型: %s" % ("彩色" if color else "黑白"))

        # 设置采集缓冲区数量（部分型号支持）
        try_set(cam.data_stream[0].set_acquisition_buffer_number, ACQ_BUFFER_NUM, "AcquisitionBufferNumber")

        # 开流
        cam.stream_on()

        frame_interval = 1.0 / TARGET_FPS
        object_points_template = create_bdb5_object_points()
        object_points_list = []
        image_points_list = []
        image_size = None
        detector = create_blob_detector()

        print("开始 BDB-5 标定采集，目标 %.1f FPS。" % TARGET_FPS)
        print("实时预览不检测圆点；按 %s 时才检测当前帧并保存有效样本。" % CAPTURE_KEY)
        print("按键：%s=检测并保存当前帧，%s=删除最后一张，%s=计算标定，%s/ESC=退出。" % (
            CAPTURE_KEY, UNDO_KEY, CALIBRATE_KEY, STOP_KEY))
        print("建议采集 %d 张以上，覆盖画面中心、四角、不同距离和倾角。" % MIN_CALIBRATION_IMAGES)

        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)

        frame_count = 0
        fail_count = 0
        fps = 0.0
        t_start = time.time()
        next_trigger_time = time.perf_counter()
        last_capture_found = False
        last_capture_message = "PRESS S TO DETECT"
        previous_calibration_result = None
        calibration_progress_message = "CALIB PROGRESS: WAITING 12 SAMPLES"

        while True:
            now = time.perf_counter()
            if now < next_trigger_time:
                time.sleep(next_trigger_time - now)
            next_trigger_time += frame_interval

            # 发送一次软触发命令
            cam.TriggerSoftware.send_command()

            # 取图
            raw_image = cam.data_stream[0].get_image(timeout=GET_IMAGE_TIMEOUT_MS)
            image = raw_to_bgr(raw_image, color)
            if image is None:
                fail_count += 1
                if fail_count % 10 == 0:
                    print("[WARN] 已连续/累计取图失败 %d 次" % fail_count)
                key = poll_key()
                if is_stop_key(key):
                    break
                continue

            frame_count += 1
            if image_size is None:
                gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
                image_size = (gray.shape[1], gray.shape[0])

            # 每 25 帧刷新一次 FPS 统计
            if frame_count % 25 == 0:
                now = time.time()
                fps = 25.0 / (now - t_start) if now > t_start else 0.0
                t_start = now

            # 叠加 FPS 文本
            display = image if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
            display = display.copy()

            status_color = (0, 255, 0) if last_capture_found else (0, 0, 255)
            cv2.putText(display, "BDB-5: %s" % last_capture_message,
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, status_color, 2)
            cv2.putText(display, "Samples: %d/%d" % (len(image_points_list), MIN_CALIBRATION_IMAGES),
                        (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
            cv2.putText(display, "FPS: %.1f  Frame: %d" % (fps, frame_count),
                        (10, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            cv2.putText(display, "Keys: s save  d undo  k calibrate  q/ESC quit",
                        (10, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            cv2.putText(display, calibration_progress_message,
                        (10, 150), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 0), 2)

            cv2.imshow(WINDOW_NAME, display)

            key = poll_key()
            if is_stop_key(key):
                break
            if key == CAPTURE_KEY:
                print("开始检测当前帧...")
                found, centers, gray = find_bdb5_circles(image, detector)
                if image_size is None:
                    image_size = (gray.shape[1], gray.shape[0])

                if found:
                    object_points_list.append(object_points_template.copy())
                    image_points_list.append(centers.astype(np.float32).copy())
                    last_capture_found = True
                    last_capture_message = "FOUND"
                    print("已保存有效样本 %d/%d" % (
                        len(image_points_list), MIN_CALIBRATION_IMAGES))
                    if len(image_points_list) >= MIN_CALIBRATION_IMAGES:
                        current_result = calibrate_camera(
                            object_points_list, image_points_list, image_size)
                        if current_result is not None:
                            calibration_progress_message = show_calibration_progress(
                                current_result, previous_calibration_result, len(image_points_list))
                            previous_calibration_result = current_result
                    else:
                        remaining = MIN_CALIBRATION_IMAGES - len(image_points_list)
                        calibration_progress_message = "CALIB PROGRESS: NEED %d MORE" % remaining
                else:
                    last_capture_found = False
                    last_capture_message = "NO BOARD"
                    print("[WARN] 当前帧未检测到 BDB-5 圆点阵，未保存样本。")
            elif key == UNDO_KEY:
                if image_points_list:
                    object_points_list.pop()
                    image_points_list.pop()
                    previous_calibration_result = None
                    if len(image_points_list) >= MIN_CALIBRATION_IMAGES:
                        calibration_progress_message = "CALIB PROGRESS: RESET, CAPTURE NEXT"
                    else:
                        remaining = MIN_CALIBRATION_IMAGES - len(image_points_list)
                        calibration_progress_message = "CALIB PROGRESS: NEED %d MORE" % remaining
                    print("已删除最后一张样本，当前剩余 %d 张。" % len(image_points_list))
                else:
                    print("[WARN] 当前没有可删除的样本。")
            elif key == CALIBRATE_KEY:
                if image_size is None:
                    print("[WARN] 尚未获取有效图像，无法标定。")
                    continue
                result = calibrate_camera(object_points_list, image_points_list, image_size)
                if result is not None:
                    save_calibration(result, image_size, len(image_points_list), npz_path, yaml_path)

        print("采集结束，共取得 %d 帧，失败 %d 次，有效标定样本 %d 张。" % (
            frame_count, fail_count, len(image_points_list)))

    finally:
        # 资源清理
        try:
            cam.stream_off()
        except Exception:  # noqa: BLE001
            pass
        cam.close_device()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
