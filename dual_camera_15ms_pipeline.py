#!/usr/bin/python
# -*- coding:utf-8 -*-
"""
双大恒 USB3.0 相机 60Hz 周期软触发 + 异步处理流水线示例。

线程结构：
    1. 采集主循环：按绝对 60Hz 周期同步释放两台相机软触发，收齐两台图像元数据；
    2. 相机工作线程 x2：各自发送 TriggerSoftware 并等待当前帧返回；
    3. 处理线程：处理上一周期收齐的两台结果，示例处理为计算帧号/时间差等元数据。

说明：当前脚本为保持 60Hz 周期，使用 raw_dq 只读取图像元数据并立即还 buffer；
如果后续要处理像素数据，需要在还 buffer 前拷贝图像，或改用 get_image 路径并接受额外开销。
"""

import argparse
import csv
import ctypes
import queue
import statistics
import threading
import time
from dataclasses import dataclass

import cv2
import gxipy as gx
import numpy as np
from gxipy.gxwrapper import GxFrameBuffer, gx_dq_buf, gx_q_buf


# ======================== 相机固定硬件参数（曝光/增益/采集） ========================
TARGET_MODELS = ("MER2-301-125U3C", "MER-301-125U3C")
EXPOSURE_TIME_US = 5000.0
GAIN_DB = 23.0
GET_IMAGE_TIMEOUT_MS = 1000
ACQ_BUFFER_NUM = 5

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

# ------------------------- 流水线/传输可调参数 -------------------------
STREAM_TRANSFER_SIZE = 1048576
STREAM_TRANSFER_URB = 64
PERIOD_SEC = 1.0 / 60.0
TEST_FRAME_COUNT = 1000
ACQUIRE_METHOD = "raw_dq"       # raw_dq 或 get_image
ACQ_CSV_FILE = "dual_camera_60hz_acquisition.csv"
PROC_CSV_FILE = "dual_camera_60hz_processing.csv"
YELLOW_SCALE = 0.5

               # 在半分辨率伪 RGB 基础上继续缩放，越小越快
YELLOW_MIN_AREA = 80.0           # 缩放后图像中的最小黄色区域面积
YELLOW_MIN_CIRCULARITY = 0.55    # 4*pi*area/perimeter^2
YELLOW_ROI_SIZE = 400            # 上一帧中心周围的 ROI 边长；跟丢后下一帧回到全图
TARGET_YELLOW_LOWER = (18, 80, 80)
TARGET_YELLOW_UPPER = (40, 255, 255)
# ----------------------------------------------------------


@dataclass
class CameraState:
    name: str
    model: str
    sn: str
    camera: object
    software_brightness: int = 0


@dataclass
class YellowTrackState:
    center: tuple[float, float] | None = None


def parse_args():
    parser = argparse.ArgumentParser(description="双相机 60Hz 软触发采集 + 异步处理流水线")
    parser.add_argument("-n", "--frames", type=int, default=TEST_FRAME_COUNT,
                        help="测试周期数，默认 %(default)s")
    parser.add_argument("-p", "--period", type=float, default=PERIOD_SEC,
                        help="采集周期(秒)，默认 %(default)s")
    parser.add_argument("--method", choices=("raw_dq", "get_image"), default=ACQUIRE_METHOD,
                        help="取图方法，默认 %(default)s")
    parser.add_argument("--process-sleep-ms", type=float, default=0.0,
                        help="示例处理额外 sleep 时间，用于模拟算法耗时，默认 %(default)s")
    parser.add_argument("--detect-yellow-circle", "--detect-blue-circle", dest="detect_yellow_circle",
                        action="store_true",
                        help="执行快速黄色圆形检测；--detect-blue-circle 为兼容旧命令的别名")
    parser.add_argument("--yellow-scale", "--blue-scale", dest="yellow_scale", type=float,
                        default=YELLOW_SCALE,
                        help="黄色检测缩放比例，基于半分辨率伪 RGB，默认 %(default)s")
    parser.add_argument("--yellow-min-area", "--blue-min-area", dest="yellow_min_area", type=float,
                        default=YELLOW_MIN_AREA,
                        help="黄色圆形最小面积，作用于缩放后图像，默认 %(default)s")
    parser.add_argument("--yellow-min-circularity", "--blue-min-circularity", dest="yellow_min_circularity",
                        type=float, default=YELLOW_MIN_CIRCULARITY,
                        help="黄色圆形最小圆度，默认 %(default)s")
    parser.add_argument("--yellow-roi-size", "--blue-roi-size", dest="yellow_roi_size", type=int,
                        default=YELLOW_ROI_SIZE,
                        help="黄色圆形跟踪 ROI 边长；检测失败后下一帧全图检测，默认 %(default)s")
    parser.add_argument("--queue-size", type=int, default=16,
                        help="处理队列最大长度，默认 %(default)s；满了会丢弃该周期处理任务但仍记录采集")
    parser.add_argument("--acq-csv", default=ACQ_CSV_FILE,
                        help="采集 CSV 输出路径，默认 %(default)s")
    parser.add_argument("--proc-csv", default=PROC_CSV_FILE,
                        help="处理 CSV 输出路径，默认 %(default)s")
    parser.add_argument("--progress-every", type=int, default=1000,
                        help="每多少周期打印一次进度，0 表示不打印逐步进度，默认 %(default)s")
    args = parser.parse_args()

    if args.frames <= 0:
        parser.error("--frames 必须大于 0")
    if args.period <= 0:
        parser.error("--period 必须大于 0")
    if args.process_sleep_ms < 0:
        parser.error("--process-sleep-ms 不能小于 0")
    if args.queue_size <= 0:
        parser.error("--queue-size 必须大于 0")
    if args.progress_every < 0:
        parser.error("--progress-every 不能小于 0")
    if not (0 < args.yellow_scale <= 1.0):
        parser.error("--yellow-scale 必须在 (0, 1] 范围内")
    if args.yellow_min_area <= 0:
        parser.error("--yellow-min-area 必须大于 0")
    if args.yellow_min_circularity <= 0:
        parser.error("--yellow-min-circularity 必须大于 0")
    if args.yellow_roi_size <= 0:
        parser.error("--yellow-roi-size 必须大于 0")

    return args


def try_set(feature_setter, value, name):
    """设置相机参数，失败打印警告但不中断程序。"""
    try:
        feature_setter(value)
    except Exception as exc:  # noqa: BLE001
        print("[WARN] 设置 %s=%s 失败或不支持: %s" % (name, value, exc))


def try_set_feature(owner, feature_name, value):
    feature = getattr(owner, feature_name, None)
    if feature is None:
        print("[WARN] 当前 gxipy 对象未暴露 %s，跳过设置。" % feature_name)
        return
    try_set(feature.set, value, feature_name)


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
    """配置硬件采集参数、白平衡和按型号区分的软件亮度参数。"""
    try_set(camera.AcquisitionMode.set, gx.GxAcquisitionModeEntry.CONTINUOUS, "AcquisitionMode")
    try_set(camera.DeviceLinkThroughputLimitMode.set, gx.GxSwitchEntry.OFF,
            "DeviceLinkThroughputLimitMode")
    try_set(camera.PixelFormat.set, gx.GxPixelFormatEntry.BAYER_RG8, "PixelFormat")
    try_set(camera.TriggerMode.set, gx.GxSwitchEntry.ON, "TriggerMode")
    try_set(camera.TriggerSource.set, gx.GxTriggerSourceEntry.SOFTWARE, "TriggerSource")
    try_set(camera.AcquisitionFrameRateMode.set, gx.GxSwitchEntry.OFF, "AcquisitionFrameRateMode")
    try_set(camera.ExposureAuto.set, gx.GxAutoEntry.OFF, "ExposureAuto")
    try_set(camera.GainAuto.set, gx.GxAutoEntry.OFF, "GainAuto")
    try_set(camera.ExposureTime.set, EXPOSURE_TIME_US, "ExposureTime")
    try_set(camera.Gain.set, GAIN_DB, "Gain")
    try_set(camera.data_stream[0].set_acquisition_buffer_number, ACQ_BUFFER_NUM,
            "AcquisitionBufferNumber")

    if model_name.startswith("MER2"):
        set_custom_wb(camera, WB_MER2_R, WB_MER2_G, WB_MER2_B)
        print("[INFO] %s 白平衡 R:%.4f G:%.4f B:%.4f，软件亮度 %+d" % (
            model_name, WB_MER2_R, WB_MER2_G, WB_MER2_B, MER2_BRIGHTNESS_VALUE))
    else:
        set_custom_wb(camera, WB_MER_R, WB_MER_G, WB_MER_B)
        print("[INFO] %s 白平衡 R:%.4f G:%.4f B:%.4f，软件亮度不调整" % (
            model_name, WB_MER_R, WB_MER_G, WB_MER_B))

    stream = camera.data_stream[0]
    try_set_feature(stream, "StreamBufferHandlingMode", gx.GxDSStreamBufferHandlingModeEntry.OLDEST_FIRST)
    try_set_feature(stream, "StreamTransferSize", STREAM_TRANSFER_SIZE)
    try_set_feature(stream, "StreamTransferNumberUrb", STREAM_TRANSFER_URB)


def list_u3v_devices(device_manager):
    dev_num, dev_info_list = device_manager.update_device_list_ex(gx.GxTLClassList.TL_TYPE_U3V)
    dev_info_list = dev_info_list or []
    print("发现 %d 台 USB3.0(U3V) 相机：" % dev_num)
    for info in dev_info_list:
        print("  index=%s  model=%s  sn=%s  access_status=%s" % (
            info.get("index"), info.get("model_name"), info.get("sn"), info.get("access_status")))
    return dev_info_list


def find_device_by_model(dev_info_list, model_prefix):
    for info in dev_info_list:
        model_name = info.get("model_name") or ""
        if model_name.startswith(model_prefix):
            return info
    return None


def open_target_cameras(device_manager):
    dev_info_list = list_u3v_devices(device_manager)
    opened = []
    for model_prefix in TARGET_MODELS:
        info = find_device_by_model(dev_info_list, model_prefix)
        if info is None:
            raise RuntimeError("未找到型号前缀为 %s 的 USB3.0 相机" % model_prefix)

        model_name = info.get("model_name")
        sn = info.get("sn")
        print("打开相机: target=%s  model=%s  sn=%s" % (model_prefix, model_name, sn))
        camera = device_manager.open_device_by_sn(sn)
        software_brightness = MER2_BRIGHTNESS_VALUE if (model_name or "").startswith("MER2") else 0
        opened.append(CameraState(model_prefix, model_name, sn, camera, software_brightness))
    return opened


def start_cameras(camera_states):
    for state in camera_states:
        configure_camera(state.camera, state.model or state.name)
    for state in camera_states:
        state.camera.stream_on()
        try:
            state.camera.data_stream[0].flush_queue()
        except Exception as exc:  # noqa: BLE001
            print("[WARN] %s flush_queue 失败或不支持: %s" % (state.name, exc))


def stop_cameras(camera_states):
    for state in camera_states:
        try:
            state.camera.stream_off()
        except Exception:  # noqa: BLE001
            pass
    for state in camera_states:
        try:
            state.camera.close_device()
        except Exception:  # noqa: BLE001
            pass


def get_device_handle(camera):
    try:
        return camera._Device__dev_handle
    except AttributeError as exc:
        raise RuntimeError("无法获取 gxipy 设备句柄，raw_dq 方法不可用") from exc


def acquire_with_raw_dq(device_handle, success_status, hold_buffer=False):
    ptr_frame_buffer = ctypes.POINTER(GxFrameBuffer)()
    status = gx_dq_buf(device_handle, ctypes.byref(ptr_frame_buffer), GET_IMAGE_TIMEOUT_MS)
    if status == gx.GxStatusList.TIMEOUT:
        return False, None, None, None, None, "dq_buf timeout", None, None, None, None
    if status != gx.GxStatusList.SUCCESS:
        return False, None, None, None, None, "dq_buf status=%s" % status, None, None, None, None

    frame_buffer = ptr_frame_buffer.contents
    keep_buffer = False
    try:
        ok = frame_buffer.status == success_status
        error = "" if ok else "incomplete frame status=%s" % frame_buffer.status
        keep_buffer = hold_buffer and ok
        return (
            ok,
            frame_buffer.frame_id,
            frame_buffer.timestamp,
            frame_buffer.width,
            frame_buffer.height,
            error,
            frame_buffer.pixel_format,
            frame_buffer.image_buf if keep_buffer else None,
            ptr_frame_buffer if keep_buffer else None,
            device_handle if keep_buffer else None,
        )
    finally:
        if not keep_buffer:
            gx_q_buf(device_handle, ptr_frame_buffer)


def acquire_with_get_image(stream, success_status, copy_image=False):
    image = stream.get_image(timeout=GET_IMAGE_TIMEOUT_MS)
    if image is None:
        return False, None, None, None, None, "get_image timeout", None, None, None, None
    frame_data = image.frame_data
    ok = frame_data.status == success_status
    error = "" if ok else "incomplete frame status=%s" % frame_data.status
    image_bytes = image.get_data() if copy_image and ok else None
    return (ok, frame_data.frame_id, frame_data.timestamp, frame_data.width,
            frame_data.height, error, frame_data.pixel_format, image_bytes, None, None)


def camera_worker(state, start_barrier, result_queue, stop_event, frame_count, acquire_method, copy_image):
    camera = state.camera
    stream = camera.data_stream[0]
    camera_name = state.name
    trigger_software = camera.TriggerSoftware
    success_status = gx.GxFrameStatusList.SUCCESS
    device_handle = get_device_handle(camera) if acquire_method == "raw_dq" else None
    software_brightness = state.software_brightness

    for index in range(frame_count):
        if stop_event.is_set():
            break
        try:
            start_barrier.wait()
        except threading.BrokenBarrierError:
            break

        trigger_ns = time.perf_counter_ns()
        try:
            trigger_software.send_command()
            if acquire_method == "raw_dq":
                ok, frame_id, timestamp, width, height, error, pixel_format, image_source, buffer_ptr, buffer_device = acquire_with_raw_dq(
                    device_handle, success_status, copy_image)
            else:
                ok, frame_id, timestamp, width, height, error, pixel_format, image_source, buffer_ptr, buffer_device = acquire_with_get_image(
                    stream, success_status, copy_image)
            received_ns = time.perf_counter_ns()
            result_queue.put((camera_name, index, ok, trigger_ns, received_ns,
                              frame_id, timestamp, width, height, error,
                              pixel_format, image_source, buffer_ptr, buffer_device,
                              software_brightness))
        except Exception as exc:  # noqa: BLE001
            received_ns = time.perf_counter_ns()
            result_queue.put((camera_name, index, False, trigger_ns, received_ns,
                              None, None, None, None, str(exc), None, None, None, None,
                              software_brightness))


def collect_iteration_results(result_queue, index, camera_names):
    results = {}
    deadline = time.perf_counter() + (GET_IMAGE_TIMEOUT_MS / 1000.0) + 0.1
    while len(results) < len(camera_names):
        remaining = deadline - time.perf_counter()
        if remaining <= 0:
            break
        try:
            result = result_queue.get(timeout=remaining)
        except queue.Empty:
            break
        camera_name = result[0]
        result_index = result[1]
        if result_index != index:
            print("[WARN] 收到非当前轮结果: expect=%d got=%d camera=%s" % (
                index, result_index, camera_name))
            continue
        results[camera_name] = result
    return [results.get(name) for name in camera_names]


def result_delta_ms(left_ns, right_ns):
    return abs(left_ns - right_ns) / 1_000_000.0


def signed_delta_ms(left_ns, right_ns):
    return (left_ns - right_ns) / 1_000_000.0


def empty_yellow_result(enabled=False):
    if enabled:
        return {"found": False, "count": 0, "cx": "", "cy": "", "radius": "", "area": "", "circularity": "", "roi_used": False}
    return {"found": "", "count": "", "cx": "", "cy": "", "radius": "", "area": "", "circularity": "", "roi_used": ""}


def print_summary(values, name):
    if not values:
        print("%s: 无有效数据" % name)
        return
    print("%s: count=%d  min=%.3fms  max=%.3fms  avg=%.3fms  std=%.3fms" % (
        name,
        len(values),
        min(values),
        max(values),
        statistics.mean(values),
        statistics.pstdev(values) if len(values) > 1 else 0.0,
    ))


def get_tracking_roi(width, height, center, roi_size):
    if center is None:
        return 0, 0, int(width), int(height), False

    half = roi_size // 2
    cx, cy = center
    x1 = max(0, int(round(cx)) - half)
    y1 = max(0, int(round(cy)) - half)
    x2 = min(int(width), x1 + roi_size)
    y2 = min(int(height), y1 + roi_size)
    x1 = max(0, x2 - roi_size)
    y1 = max(0, y2 - roi_size)

    # BayerRG8 需要偶数起点和偶数尺寸，保证 ROI 内仍是 R/G/G/B 排列。
    x1 &= ~1
    y1 &= ~1
    x2 &= ~1
    y2 &= ~1
    if x2 <= x1 or y2 <= y1:
        return 0, 0, int(width), int(height), False
    return x1, y1, x2, y2, True


def bayer_rg8_to_fast_rgb(image_source, width, height, scale, roi_rect=None, brightness=0):
    image_size = width * height
    if isinstance(image_source, (bytes, bytearray, memoryview)):
        raw = np.frombuffer(image_source, dtype=np.uint8, count=image_size).reshape(height, width)
    else:
        buffer_type = ctypes.c_ubyte * image_size
        raw = np.ctypeslib.as_array(buffer_type.from_address(int(image_source))).reshape(height, width)

    origin_x = 0
    origin_y = 0
    if roi_rect is not None:
        x1, y1, x2, y2 = roi_rect
        raw = raw[y1:y2, x1:x2]
        origin_x = x1
        origin_y = y1

    even_height = height & ~1
    even_width = width & ~1
    even_height = min(even_height, raw.shape[0] & ~1)
    even_width = min(even_width, raw.shape[1] & ~1)
    raw = raw[:even_height, :even_width]

    # BayerRG8 2x2: R G / G B，合成为半分辨率 RGB，避免全分辨率 demosaic。
    red = raw[0::2, 0::2]
    green = ((raw[0::2, 1::2].astype(np.uint16) + raw[1::2, 0::2].astype(np.uint16)) // 2).astype(np.uint8)
    blue = raw[1::2, 1::2]
    rgb = np.dstack((red, green, blue))

    if brightness:
        rgb = np.clip(rgb.astype(np.int16) + int(brightness), 0, 255).astype(np.uint8)

    if scale < 1.0:
        rgb = cv2.resize(rgb, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    return rgb, origin_x, origin_y


def detect_yellow_circle_from_bayer(image_source, width, height, scale, min_area,
                                    min_circularity, track_state=None, roi_size=YELLOW_ROI_SIZE,
                                    brightness=0):
    if image_source is None or width is None or height is None:
        return {"found": False, "count": 0, "cx": "", "cy": "", "radius": "", "area": "", "circularity": "", "roi_used": False}

    roi_rect = None
    roi_used = False
    if track_state is not None and track_state.center is not None:
        x1, y1, x2, y2, roi_used = get_tracking_roi(width, height, track_state.center, roi_size)
        if roi_used:
            roi_rect = (x1, y1, x2, y2)

    rgb, origin_x, origin_y = bayer_rg8_to_fast_rgb(
        image_source, int(width), int(height), scale, roi_rect, brightness)
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)

    # 黄色阈值：适合常见黄色物体；后续可按现场光照调整。
    mask = cv2.inRange(hsv, TARGET_YELLOW_LOWER, TARGET_YELLOW_UPPER)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=1)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=1)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    valid_count = 0
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < min_area:
            continue
        perimeter = cv2.arcLength(contour, True)
        if perimeter <= 0:
            continue
        circularity = 4.0 * np.pi * area / (perimeter * perimeter)
        if circularity < min_circularity:
            continue
        valid_count += 1
        if best is None or area > best["area"]:
            (x, y), radius = cv2.minEnclosingCircle(contour)
            best = {"x": x, "y": y, "radius": radius, "area": area, "circularity": circularity}

    if best is None:
        if track_state is not None:
            track_state.center = None
        return {"found": False, "count": valid_count, "cx": "", "cy": "", "radius": "", "area": "", "circularity": "", "roi_used": roi_used}

    # 坐标从“半分辨率 * scale”映射回原始图像坐标。
    to_original = 2.0 / scale
    cx = origin_x + best["x"] * to_original
    cy = origin_y + best["y"] * to_original
    if track_state is not None:
        track_state.center = (cx, cy)
    return {
        "found": True,
        "count": valid_count,
        "cx": cx,
        "cy": cy,
        "radius": best["radius"] * to_original,
        "area": best["area"] * to_original * to_original,
        "circularity": best["circularity"],
        "roi_used": roi_used,
    }


def release_frame_buffer(result):
    if result is None:
        return
    buffer_ptr = result[12] if len(result) > 12 else None
    buffer_device = result[13] if len(result) > 13 else None
    if buffer_ptr is not None and buffer_device is not None:
        gx_q_buf(buffer_device, buffer_ptr)


def get_result_brightness(result):
    return result[14] if result is not None and len(result) > 14 else 0


def detect_yellow_pair(left, right, detect_yellow_circle, yellow_scale, yellow_min_area,
                       yellow_min_circularity, yellow_states, yellow_roi_size):
    yellow_results = []
    if detect_yellow_circle:
        for state_index, result in enumerate((left, right)):
            if result is None or not result[2]:
                yellow_states[state_index].center = None
                yellow_results.append({"found": False, "count": 0, "cx": "", "cy": "", "radius": "", "area": "", "circularity": "", "roi_used": False})
            else:
                yellow_results.append(detect_yellow_circle_from_bayer(
                    result[11], result[7], result[8], yellow_scale, yellow_min_area,
                        yellow_min_circularity, yellow_states[state_index], yellow_roi_size,
                        get_result_brightness(result)))
    else:
        yellow_results = [
            {"found": "", "count": "", "cx": "", "cy": "", "radius": "", "area": "", "circularity": "", "roi_used": ""},
            {"found": "", "count": "", "cx": "", "cy": "", "radius": "", "area": "", "circularity": "", "roi_used": ""},
        ]
    return yellow_results


def calculate_placeholder_position(yellow_left, yellow_right):
    if not (yellow_left.get("found") and yellow_right.get("found")):
        return "", "", "", ""

    disparity = float(yellow_left["cx"]) - float(yellow_right["cx"])
    center_y = (float(yellow_left["cy"]) + float(yellow_right["cy"])) * 0.5
    average_radius = (float(yellow_left["radius"]) + float(yellow_right["radius"])) * 0.5
    return disparity, center_y, average_radius, "placeholder_only"


def process_pair(packet, process_sleep_ms, detect_yellow_circle, yellow_scale, yellow_min_area,
                 yellow_min_circularity, yellow_states, yellow_roi_size):
    process_start_ns = time.perf_counter_ns()
    left = packet["results"][0]
    right = packet["results"][1]
    image_stage_start_ns = process_start_ns
    yellow_results = [empty_yellow_result(detect_yellow_circle), empty_yellow_result(detect_yellow_circle)]
    try:
        yellow_results = detect_yellow_pair(
            left, right, detect_yellow_circle, yellow_scale, yellow_min_area,
            yellow_min_circularity, yellow_states, yellow_roi_size)
    finally:
        release_frame_buffer(left)
        release_frame_buffer(right)

    buffer_release_ns = time.perf_counter_ns()

    if process_sleep_ms > 0:
        time.sleep(process_sleep_ms / 1000.0)

    ok = left is not None and right is not None and left[2] and right[2]

    receive_delta = ""
    timestamp_delta = ""
    frame_id_delta = ""
    if left is not None and right is not None:
        if left[4] is not None and right[4] is not None:
            receive_delta = result_delta_ms(left[4], right[4])
        if left[6] is not None and right[6] is not None:
            timestamp_delta = abs(left[6] - right[6])
        if left[5] is not None and right[5] is not None:
            frame_id_delta = int(left[5]) - int(right[5])

    # 示例处理结果：当前只基于元数据生成一个稳定性评分，后续可替换为真实视觉算法。
    sync_score = ""
    if receive_delta != "":
        sync_score = max(0.0, 1.0 - receive_delta / 15.0)

    disparity_px, center_y_px, average_radius_px, position_note = calculate_placeholder_position(
        yellow_results[0], yellow_results[1])

    process_end_ns = time.perf_counter_ns()
    return {
        "index": packet["index"],
        "ok": ok,
        "receive_delta_ms": receive_delta,
        "timestamp_delta_raw": timestamp_delta,
        "frame_id_delta": frame_id_delta,
        "sync_score": sync_score,
        "queue_delay_ms": (process_start_ns - packet["enqueue_ns"]) / 1_000_000.0,
        "image_stage_ms": (buffer_release_ns - image_stage_start_ns) / 1_000_000.0,
        "post_buffer_process_ms": (process_end_ns - buffer_release_ns) / 1_000_000.0,
        "process_ms": (process_end_ns - process_start_ns) / 1_000_000.0,
        "pipeline_total_ms": (process_end_ns - packet["cycle_start_ns"]) / 1_000_000.0,
        "backlog_at_enqueue": packet["backlog_at_enqueue"],
        "yellow_left": yellow_results[0],
        "yellow_right": yellow_results[1],
        "position_disparity_px": disparity_px,
        "position_center_y_px": center_y_px,
        "position_average_radius_px": average_radius_px,
        "position_note": position_note,
    }


def processing_worker(process_queue, stop_event, process_sleep_ms, process_rows,
                      detect_yellow_circle, yellow_scale, yellow_min_area, yellow_min_circularity, yellow_roi_size):
    yellow_states = [YellowTrackState(), YellowTrackState()]
    while not stop_event.is_set() or not process_queue.empty():
        try:
            packet = process_queue.get(timeout=0.1)
        except queue.Empty:
            continue
        process_rows.append(process_pair(
            packet, process_sleep_ms, detect_yellow_circle, yellow_scale, yellow_min_area,
            yellow_min_circularity, yellow_states, yellow_roi_size))
        process_queue.task_done()


def run_pipeline(camera_states, frame_count, period_sec, acquire_method,
                 process_sleep_ms, queue_size, progress_every,
                 detect_yellow_circle, yellow_scale, yellow_min_area, yellow_min_circularity, yellow_roi_size):
    camera_names = [state.name for state in camera_states]
    camera_index = {name: index for index, name in enumerate(camera_names)}
    start_barrier = threading.Barrier(len(camera_states) + 1)
    result_queue = queue.Queue()
    process_queue = queue.Queue(maxsize=queue_size)
    stop_event = threading.Event()
    process_stop_event = threading.Event()
    camera_threads = []
    process_rows = []

    for state in camera_states:
        thread = threading.Thread(
            target=camera_worker,
            args=(state, start_barrier, result_queue, stop_event, frame_count, acquire_method, detect_yellow_circle),
            daemon=True,
        )
        thread.start()
        camera_threads.append(thread)

    process_thread = threading.Thread(
        target=processing_worker,
        args=(process_queue, process_stop_event, process_sleep_ms, process_rows,
              detect_yellow_circle, yellow_scale, yellow_min_area, yellow_min_circularity, yellow_roi_size),
        daemon=True,
    )
    process_thread.start()

    acquisition_rows = []
    pair_total_latencies = []
    trigger_deltas = []
    receive_deltas = []
    overruns = []
    queue_drops = 0
    valid_cycles = 0
    period_ns = int(period_sec * 1_000_000_000)
    schedule_start_ns = time.perf_counter_ns() + 200_000_000
    previous_cycle_start_ns = None

    try:
        for index in range(frame_count):
            target_ns = schedule_start_ns + index * period_ns
            now_ns = time.perf_counter_ns()
            if now_ns < target_ns:
                time.sleep((target_ns - now_ns) / 1_000_000_000.0)

            cycle_start_ns = time.perf_counter_ns()
            schedule_late_ms = max(0.0, (cycle_start_ns - target_ns) / 1_000_000.0)

            try:
                start_barrier.wait()
            except threading.BrokenBarrierError:
                print("[ERROR] 同步 Barrier 已断开，停止采集。")
                break

            results = collect_iteration_results(result_queue, index, camera_names)
            cycle_end_ns = time.perf_counter_ns()
            pair_total_ms = (cycle_end_ns - cycle_start_ns) / 1_000_000.0
            pair_total_latencies.append(pair_total_ms)

            overrun_ms = max(0.0, (cycle_end_ns - (target_ns + period_ns)) / 1_000_000.0)
            overruns.append(overrun_ms)
            actual_period_ms = ""
            if previous_cycle_start_ns is not None:
                actual_period_ms = (cycle_start_ns - previous_cycle_start_ns) / 1_000_000.0
            previous_cycle_start_ns = cycle_start_ns

            frame_results = [None for _ in camera_names]
            for result in results:
                if result is not None:
                    frame_results[camera_index[result[0]]] = result

            left, right = frame_results[0], frame_results[1]
            ok = left is not None and right is not None and left[2] and right[2]
            if ok:
                valid_cycles += 1

            trigger_delta = ""
            receive_delta = ""
            left_t2r = ""
            right_t2r = ""
            if left is not None and right is not None:
                if left[3] is not None and right[3] is not None:
                    trigger_delta = result_delta_ms(left[3], right[3])
                    trigger_deltas.append(trigger_delta)
                if left[4] is not None and right[4] is not None:
                    receive_delta = result_delta_ms(left[4], right[4])
                    receive_deltas.append(receive_delta)
            if left is not None and left[3] is not None and left[4] is not None:
                left_t2r = result_delta_ms(left[4], left[3])
            if right is not None and right[3] is not None and right[4] is not None:
                right_t2r = result_delta_ms(right[4], right[3])

            backlog_at_enqueue = process_queue.qsize()
            packet = {
                "index": index + 1,
                "cycle_start_ns": cycle_start_ns,
                "cycle_end_ns": cycle_end_ns,
                "enqueue_ns": time.perf_counter_ns(),
                "results": frame_results,
                "backlog_at_enqueue": backlog_at_enqueue,
            }
            dropped_processing = False
            try:
                process_queue.put_nowait(packet)
            except queue.Full:
                queue_drops += 1
                dropped_processing = True
                release_frame_buffer(frame_results[0])
                release_frame_buffer(frame_results[1])

            acquisition_rows.append([
                index + 1,
                ok,
                schedule_late_ms,
                actual_period_ms,
                pair_total_ms,
                overrun_ms,
                trigger_delta,
                receive_delta,
                left_t2r,
                right_t2r,
                None if left is None else left[5],
                None if right is None else right[5],
                None if left is None else left[6],
                None if right is None else right[6],
                "missing image" if left is None else left[9],
                "missing image" if right is None else right[9],
                backlog_at_enqueue,
                dropped_processing,
            ])

            if progress_every and (index + 1) % progress_every == 0:
                print("[%d/%d] pair_total=%.3fms overrun=%.3fms process_backlog=%d drops=%d" % (
                    index + 1, frame_count, pair_total_ms, overrun_ms, backlog_at_enqueue, queue_drops))
    finally:
        stop_event.set()
        try:
            start_barrier.abort()
        except Exception:  # noqa: BLE001
            pass
        for thread in camera_threads:
            thread.join(timeout=1.0)
        process_queue.join()
        process_stop_event.set()
        process_thread.join(timeout=1.0)

    return acquisition_rows, process_rows, {
        "valid_cycles": valid_cycles,
        "pair_total_latencies": pair_total_latencies,
        "trigger_deltas": trigger_deltas,
        "receive_deltas": receive_deltas,
        "overruns": overruns,
        "queue_drops": queue_drops,
    }


def write_acquisition_csv(path, rows, camera_names):
    with open(path, "w", newline="", encoding="utf-8-sig") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow([
            "cycle_index",
            "ok",
            "schedule_late_ms",
            "actual_cycle_period_ms",
            "pair_total_latency_ms",
            "overrun_ms",
            "trigger_delta_ms",
            "receive_delta_ms",
            "%s_trigger_to_receive_ms" % camera_names[0],
            "%s_trigger_to_receive_ms" % camera_names[1],
            "%s_frame_id" % camera_names[0],
            "%s_frame_id" % camera_names[1],
            "%s_camera_timestamp" % camera_names[0],
            "%s_camera_timestamp" % camera_names[1],
            "%s_error" % camera_names[0],
            "%s_error" % camera_names[1],
            "process_backlog_at_enqueue",
            "processing_dropped",
        ])
        writer.writerows(rows)


def write_processing_csv(path, rows, camera_names):
    with open(path, "w", newline="", encoding="utf-8-sig") as csv_file:
        writer = csv.writer(csv_file)
        header = [
            "cycle_index",
            "ok",
            "receive_delta_ms",
            "camera_timestamp_delta_raw",
            "frame_id_delta",
            "sync_score_placeholder",
            "queue_delay_ms",
            "image_stage_ms_before_qbuf",
            "post_buffer_process_ms",
            "process_ms",
            "pipeline_total_ms",
            "backlog_at_enqueue",
            "position_disparity_px_placeholder",
            "position_center_y_px_placeholder",
            "position_average_radius_px_placeholder",
            "position_note",
        ]
        for name in camera_names:
            header.extend([
                "%s_yellow_found" % name,
                "%s_yellow_roi_used" % name,
                "%s_yellow_count" % name,
                "%s_yellow_cx" % name,
                "%s_yellow_cy" % name,
                "%s_yellow_radius" % name,
                "%s_yellow_area" % name,
                "%s_yellow_circularity" % name,
            ])
        writer.writerow(header)
        for row in rows:
            output = [
                row["index"],
                row["ok"],
                row["receive_delta_ms"],
                row["timestamp_delta_raw"],
                row["frame_id_delta"],
                row["sync_score"],
                row["queue_delay_ms"],
                row["image_stage_ms"],
                row["post_buffer_process_ms"],
                row["process_ms"],
                row["pipeline_total_ms"],
                row["backlog_at_enqueue"],
                row["position_disparity_px"],
                row["position_center_y_px"],
                row["position_average_radius_px"],
                row["position_note"],
            ]
            for side in ("yellow_left", "yellow_right"):
                yellow = row[side]
                output.extend([
                    yellow["found"],
                    yellow["roi_used"],
                    yellow["count"],
                    yellow["cx"],
                    yellow["cy"],
                    yellow["radius"],
                    yellow["area"],
                    yellow["circularity"],
                ])
            writer.writerow(output)


def main():
    args = parse_args()
    device_manager = gx.DeviceManager()
    camera_states = []
    try:
        camera_states = open_target_cameras(device_manager)
        start_cameras(camera_states)

        print("\n开始 60Hz 流水线测试：周期 %.3f ms，周期数 %d，曝光 %.1f us，取图方法 %s" % (
            args.period * 1000.0, args.frames, EXPOSURE_TIME_US, args.method))
        print("采集线程负责软触发和收图；处理线程异步处理上一周期。")
        if args.detect_yellow_circle:
            print("已启用黄色圆形检测：yellow_scale=%.3f min_area=%.1f min_circularity=%.2f roi=%dx%d" % (
                args.yellow_scale, args.yellow_min_area, args.yellow_min_circularity,
                args.yellow_roi_size, args.yellow_roi_size))
        else:
            print("未启用黄色圆形检测，仅处理元数据。")
        print("")

        acquisition_rows, process_rows, stats = run_pipeline(
            camera_states,
            args.frames,
            args.period,
            args.method,
            args.process_sleep_ms,
            args.queue_size,
            args.progress_every,
            args.detect_yellow_circle,
            args.yellow_scale,
            args.yellow_min_area,
            args.yellow_min_circularity,
            args.yellow_roi_size,
        )
        camera_names = [state.name for state in camera_states]
        write_acquisition_csv(args.acq_csv, acquisition_rows, camera_names)
        write_processing_csv(args.proc_csv, process_rows, camera_names)

        print("\n========== 60Hz 流水线测试统计 ==========")
        print("有效采集周期: %d/%d" % (stats["valid_cycles"], args.frames))
        print_summary(stats["pair_total_latencies"], "采集主循环：触发前到双相机都收到图像")
        print_summary(stats["trigger_deltas"], "两台相机软触发发送时间差 delta_trigger_time")
        print_summary(stats["receive_deltas"], "两台相机程序收到图像时间差 delta_receive_time")
        print_summary(stats["overruns"], "采集主循环：超过当前周期的超时量")
        overrun_count = sum(1 for value in stats["overruns"] if value > 0)
        print("超过周期次数: %d" % overrun_count)
        print("处理完成周期: %d, 处理队列丢弃: %d" % (len(process_rows), stats["queue_drops"]))
        print("采集 CSV: %s" % args.acq_csv)
        print("处理 CSV: %s" % args.proc_csv)
        print("========================================")
    finally:
        stop_cameras(camera_states)


if __name__ == "__main__":
    main()