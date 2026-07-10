#!/usr/bin/python
# -*- coding:utf-8 -*-
"""
双大恒 USB3.0 相机 10ms 软触发流水线测试。

目标：
    尝试利用“曝光和图像传输/读取可重叠”的能力，实现 10ms 周期软触发。

线程结构：
    1. trigger_scheduler：按绝对 10ms 时间表释放触发事件，不等待图像返回；
    2. trigger_worker x2：收到事件后尽快发送 TriggerSoftware；
    3. grab_worker x2：独立持续 raw_dq 取图，记录 frame_id / timestamp / host_receive_ns；
    4. pair_processor：按 frame_id 配对左右结果，做黄色 ROI 圆检测和后续占位解算。

判定重点：
    - trigger_period_ms 是否接近 10ms；
    - 两台 frame_id 是否连续；
    - receive_period_ms 是否接近 10ms；
    - receive_after_trigger_ms 是否稳定而不是线性增长；
    - pair_receive_delta_ms 是否足够小；
    - 队列和未配对帧是否持续增长。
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
ACQ_BUFFER_NUM = 3
STREAM_BUFFER_MODE = "oldest_first_overwrite"
STREAM_TRANSFER_SIZE = None
STREAM_TRANSFER_URB = None

# ======================== 两台相机独立白平衡参数 ========================
WB_MER2_R = 1.9414
WB_MER2_G = 1.00000
WB_MER2_B = 2.2109

WB_MER_R = 2.00000
WB_MER_G = 1.00000
WB_MER_B = 2.1094

# ======================== MER2专用软件亮度（仅后处理，不改硬件曝光增益） ========================
MER2_BRIGHTNESS_VALUE = 45

# ======================== 10ms 流水线参数 ========================
PERIOD_SEC = 0.010
TEST_FRAME_COUNT = 3000
ACQ_CSV_FILE = "dual_camera_10ms_acquisition.csv"
PAIR_CSV_FILE = "dual_camera_10ms_pairs.csv"
YELLOW_SCALE = 0.25
YELLOW_MIN_AREA = 20.0
YELLOW_MIN_CIRCULARITY = 0.55
YELLOW_ROI_SIZE = 400
WARMUP_PAIR_COUNT = 3
TARGET_YELLOW_LOWER = (18, 80, 80)
TARGET_YELLOW_UPPER = (40, 255, 255)
# ==============================================================


@dataclass
class CameraState:
    name: str
    model: str
    sn: str
    camera: object
    software_brightness: int = 0
    exposure_time_us: float = EXPOSURE_TIME_US
    timestamp_tick_frequency: int | None = None


@dataclass
class YellowTrackState:
    center: tuple[float, float] | None = None


def parse_args():
    parser = argparse.ArgumentParser(description="双相机 10ms 软触发流水线测试")
    parser.add_argument("-n", "--frames", type=int, default=TEST_FRAME_COUNT,
                        help="触发周期数，默认 %(default)s")
    parser.add_argument("-p", "--period", type=float, default=PERIOD_SEC,
                        help="触发周期(秒)，默认 %(default)s")
    parser.add_argument("--detect-yellow-circle", action="store_true",
                        help="在配对处理线程中做黄色 ROI 圆检测")
    parser.add_argument("--yellow-scale", type=float, default=YELLOW_SCALE,
                        help="黄色检测缩放比例，默认 %(default)s")
    parser.add_argument("--yellow-min-area", type=float, default=YELLOW_MIN_AREA,
                        help="黄色圆形最小面积，默认 %(default)s")
    parser.add_argument("--yellow-min-circularity", type=float, default=YELLOW_MIN_CIRCULARITY,
                        help="黄色圆形最小圆度，默认 %(default)s")
    parser.add_argument("--yellow-roi-size", type=int, default=YELLOW_ROI_SIZE,
                        help="黄色圆形跟踪 ROI 边长，默认 %(default)s")
    parser.add_argument("--pair-queue-size", type=int, default=64,
                        help="配对处理队列长度，默认 %(default)s")
    parser.add_argument("--acq-buffer-num", type=int, default=ACQ_BUFFER_NUM,
                        help="SDK 采集 buffer 数量，默认 %(default)s")
    parser.add_argument("--stream-buffer-mode", choices=("oldest_first", "oldest_first_overwrite", "newest_only"),
                        default=STREAM_BUFFER_MODE,
                        help="SDK buffer 取帧策略，默认 %(default)s")
    parser.add_argument("--stream-transfer-size", type=int, default=STREAM_TRANSFER_SIZE,
                        help="SDK USB StreamTransferSize；不传则保持 SDK 默认")
    parser.add_argument("--stream-transfer-urb", type=int, default=STREAM_TRANSFER_URB,
                        help="SDK USB StreamTransferNumberUrb；不传则保持 SDK 默认")
    parser.add_argument("--camera-roi", type=int, nargs=4, metavar=("WIDTH", "HEIGHT", "OFFSET_X", "OFFSET_Y"),
                        help="硬件采集 ROI，格式: WIDTH HEIGHT OFFSET_X OFFSET_Y；默认不裁剪")
    parser.add_argument("--scheduler-csv", "--acq-csv", dest="scheduler_csv",
                        default=ACQ_CSV_FILE,
                        help="触发调度 CSV 输出路径，--acq-csv 为兼容别名，默认 %(default)s")
    parser.add_argument("--pair-csv", default=PAIR_CSV_FILE,
                        help="配对处理 CSV 输出路径，默认 %(default)s")
    parser.add_argument("--progress-every", type=int, default=1000,
                        help="每多少个触发周期打印一次进度，0 表示不打印，默认 %(default)s")
    parser.add_argument("--warmup-pairs", type=int, default=WARMUP_PAIR_COUNT,
                        help="统计时丢弃开头多少个配对帧，默认 %(default)s")
    args = parser.parse_args()

    if args.frames <= 0:
        parser.error("--frames 必须大于 0")
    if args.period <= 0:
        parser.error("--period 必须大于 0")
    if args.pair_queue_size <= 0:
        parser.error("--pair-queue-size 必须大于 0")
    if args.acq_buffer_num <= 0:
        parser.error("--acq-buffer-num 必须大于 0")
    if args.stream_transfer_size is not None and args.stream_transfer_size <= 0:
        parser.error("--stream-transfer-size 必须大于 0")
    if args.stream_transfer_urb is not None and args.stream_transfer_urb <= 0:
        parser.error("--stream-transfer-urb 必须大于 0")
    if args.camera_roi is not None:
        width, height, offset_x, offset_y = args.camera_roi
        if width <= 0 or height <= 0:
            parser.error("--camera-roi 的 WIDTH/HEIGHT 必须大于 0")
        if offset_x < 0 or offset_y < 0:
            parser.error("--camera-roi 的 OFFSET_X/OFFSET_Y 不能小于 0")
    if not (0 < args.yellow_scale <= 1.0):
        parser.error("--yellow-scale 必须在 (0, 1] 范围内")
    if args.yellow_min_area <= 0:
        parser.error("--yellow-min-area 必须大于 0")
    if args.yellow_min_circularity <= 0:
        parser.error("--yellow-min-circularity 必须大于 0")
    if args.yellow_roi_size <= 0:
        parser.error("--yellow-roi-size 必须大于 0")
    if args.progress_every < 0:
        parser.error("--progress-every 不能小于 0")
    if args.warmup_pairs < 0:
        parser.error("--warmup-pairs 不能小于 0")
    return args


def try_set(feature_setter, value, name):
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


def try_get_feature(owner, feature_name, default=None):
    feature = getattr(owner, feature_name, None)
    if feature is None:
        return default
    try:
        return feature.get()
    except Exception as exc:  # noqa: BLE001
        print("[WARN] 读取 %s 失败或不支持: %s" % (feature_name, exc))
        return default


def try_get_feature_range(owner, feature_name):
    feature = getattr(owner, feature_name, None)
    if feature is None:
        return None
    try:
        return feature.get_range()
    except Exception as exc:  # noqa: BLE001
        print("[WARN] 读取 %s range 失败或不支持: %s" % (feature_name, exc))
        return None


def align_to_feature_range(value, feature_range, prefer_floor=True):
    if not feature_range:
        return int(value)
    min_value = int(feature_range.get("min", value))
    max_value = int(feature_range.get("max", value))
    inc = int(feature_range.get("inc", 1)) or 1
    value = max(min_value, min(int(value), max_value))
    steps = (value - min_value) // inc if prefer_floor else int(round((value - min_value) / inc))
    return max(min_value, min(max_value, min_value + steps * inc))


def get_stream_buffer_mode_entry(mode_name):
    modes = {
        "oldest_first": gx.GxDSStreamBufferHandlingModeEntry.OLDEST_FIRST,
        "oldest_first_overwrite": gx.GxDSStreamBufferHandlingModeEntry.OLDEST_FIRST_OVERWRITE,
        "newest_only": gx.GxDSStreamBufferHandlingModeEntry.NEWEST_ONLY,
    }
    return modes[mode_name]


def set_custom_wb(camera, r_coeff, g_coeff, b_coeff):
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


def configure_camera_roi(camera, camera_roi):
    if camera_roi is None:
        return None
    target_width, target_height, target_offset_x, target_offset_y = camera_roi
    try_set(camera.OffsetX.set, 0, "OffsetX")
    try_set(camera.OffsetY.set, 0, "OffsetY")

    width_range = try_get_feature_range(camera, "Width")
    height_range = try_get_feature_range(camera, "Height")
    width = align_to_feature_range(target_width, width_range, prefer_floor=True)
    height = align_to_feature_range(target_height, height_range, prefer_floor=True)
    try_set(camera.Width.set, width, "Width")
    try_set(camera.Height.set, height, "Height")

    offset_x_range = try_get_feature_range(camera, "OffsetX")
    offset_y_range = try_get_feature_range(camera, "OffsetY")
    offset_x = align_to_feature_range(target_offset_x, offset_x_range, prefer_floor=True)
    offset_y = align_to_feature_range(target_offset_y, offset_y_range, prefer_floor=True)
    try_set(camera.OffsetX.set, offset_x, "OffsetX")
    try_set(camera.OffsetY.set, offset_y, "OffsetY")
    applied = {
        "width": int(try_get_feature(camera, "Width", width)),
        "height": int(try_get_feature(camera, "Height", height)),
        "offset_x": int(try_get_feature(camera, "OffsetX", offset_x)),
        "offset_y": int(try_get_feature(camera, "OffsetY", offset_y)),
    }
    print("[INFO] 硬件 ROI: %dx%d offset=(%d,%d)" % (
        applied["width"], applied["height"], applied["offset_x"], applied["offset_y"]))
    return applied


def configure_camera(camera, model_name, acq_buffer_num, stream_buffer_mode,
                     stream_transfer_size=None, stream_transfer_urb=None, camera_roi=None):
    try_set(camera.AcquisitionMode.set, gx.GxAcquisitionModeEntry.CONTINUOUS, "AcquisitionMode")
    try_set(camera.DeviceLinkThroughputLimitMode.set, gx.GxSwitchEntry.OFF,
            "DeviceLinkThroughputLimitMode")
    try_set(camera.PixelFormat.set, gx.GxPixelFormatEntry.BAYER_RG8, "PixelFormat")
    configure_camera_roi(camera, camera_roi)
    try_set(camera.TriggerMode.set, gx.GxSwitchEntry.ON, "TriggerMode")
    try_set(camera.TriggerSource.set, gx.GxTriggerSourceEntry.SOFTWARE, "TriggerSource")
    try_set(camera.AcquisitionFrameRateMode.set, gx.GxSwitchEntry.OFF, "AcquisitionFrameRateMode")
    try_set(camera.ExposureAuto.set, gx.GxAutoEntry.OFF, "ExposureAuto")
    try_set(camera.GainAuto.set, gx.GxAutoEntry.OFF, "GainAuto")
    try_set(camera.ExposureTime.set, EXPOSURE_TIME_US, "ExposureTime")
    try_set(camera.Gain.set, GAIN_DB, "Gain")
    try_set(camera.data_stream[0].set_acquisition_buffer_number, acq_buffer_num,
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
    try_set_feature(stream, "StreamBufferHandlingMode", get_stream_buffer_mode_entry(stream_buffer_mode))
    if stream_transfer_size is not None:
        try_set_feature(stream, "StreamTransferSize", stream_transfer_size)
    if stream_transfer_urb is not None:
        try_set_feature(stream, "StreamTransferNumberUrb", stream_transfer_urb)
    return (
        float(try_get_feature(camera, "ExposureTime", EXPOSURE_TIME_US)),
        try_get_feature(camera, "TimestampTickFrequency"),
    )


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


def start_cameras(camera_states, acq_buffer_num, stream_buffer_mode,
                  stream_transfer_size=None, stream_transfer_urb=None, camera_roi=None):
    for state in camera_states:
        exposure_time_us, timestamp_tick_frequency = configure_camera(
            state.camera, state.model or state.name, acq_buffer_num, stream_buffer_mode,
            stream_transfer_size, stream_transfer_urb, camera_roi)
        state.exposure_time_us = exposure_time_us
        state.timestamp_tick_frequency = timestamp_tick_frequency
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


def raw_dq_frame(device_handle, success_status):
    ptr_frame_buffer = ctypes.POINTER(GxFrameBuffer)()
    status = gx_dq_buf(device_handle, ctypes.byref(ptr_frame_buffer), GET_IMAGE_TIMEOUT_MS)
    if status == gx.GxStatusList.TIMEOUT:
        return False, None, None, None, None, "dq_buf timeout", None, None
    if status != gx.GxStatusList.SUCCESS:
        return False, None, None, None, None, "dq_buf status=%s" % status, None, None

    frame_buffer = ptr_frame_buffer.contents
    ok = frame_buffer.status == success_status
    error = "" if ok else "incomplete frame status=%s" % frame_buffer.status
    return (
        ok,
        frame_buffer.frame_id,
        frame_buffer.timestamp,
        frame_buffer.width,
        frame_buffer.height,
        error,
        frame_buffer.image_buf,
        ptr_frame_buffer,
    )


def release_buffer(device_handle, ptr_frame_buffer):
    if device_handle is not None and ptr_frame_buffer is not None:
        gx_q_buf(device_handle, ptr_frame_buffer)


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
    x1 &= ~1
    y1 &= ~1
    x2 &= ~1
    y2 &= ~1
    if x2 <= x1 or y2 <= y1:
        return 0, 0, int(width), int(height), False
    return x1, y1, x2, y2, True


def bayer_rg8_to_fast_rgb(image_source, width, height, scale, roi_rect=None, brightness=0):
    image_size = width * height
    buffer_type = ctypes.c_ubyte * image_size
    raw = np.ctypeslib.as_array(buffer_type.from_address(int(image_source))).reshape(height, width)

    origin_x = 0
    origin_y = 0
    if roi_rect is not None:
        x1, y1, x2, y2 = roi_rect
        raw = raw[y1:y2, x1:x2]
        origin_x = x1
        origin_y = y1

    raw = raw[:raw.shape[0] & ~1, :raw.shape[1] & ~1]
    red = raw[0::2, 0::2]
    green = ((raw[0::2, 1::2].astype(np.uint16) + raw[1::2, 0::2].astype(np.uint16)) // 2).astype(np.uint8)
    blue = raw[1::2, 1::2]
    rgb = np.dstack((red, green, blue))

    if brightness:
        rgb = np.clip(rgb.astype(np.int16) + int(brightness), 0, 255).astype(np.uint8)
    if scale < 1.0:
        rgb = cv2.resize(rgb, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    return rgb, origin_x, origin_y


def detect_yellow_circle(image_source, width, height, scale, min_area, min_circularity,
                         track_state, roi_size, brightness=0):
    if image_source is None or width is None or height is None:
        return {"found": False, "count": 0, "cx": "", "cy": "", "radius": "", "area": "", "circularity": "", "roi_used": False}

    roi_rect = None
    roi_used = False
    if track_state.center is not None:
        x1, y1, x2, y2, roi_used = get_tracking_roi(width, height, track_state.center, roi_size)
        if roi_used:
            roi_rect = (x1, y1, x2, y2)

    rgb, origin_x, origin_y = bayer_rg8_to_fast_rgb(image_source, int(width), int(height), scale, roi_rect, brightness)
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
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
        track_state.center = None
        return {"found": False, "count": valid_count, "cx": "", "cy": "", "radius": "", "area": "", "circularity": "", "roi_used": roi_used}

    to_original = 2.0 / scale
    cx = origin_x + best["x"] * to_original
    cy = origin_y + best["y"] * to_original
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


def trigger_scheduler(frame_count, period_sec, start_time_ns, tick_queues, stop_event, scheduler_rows, progress_every):
    period_ns = int(period_sec * 1_000_000_000)
    previous_release_ns = None
    for index in range(frame_count):
        target_ns = start_time_ns + index * period_ns
        now_ns = time.perf_counter_ns()
        if now_ns < target_ns:
            time.sleep((target_ns - now_ns) / 1_000_000_000.0)
        release_ns = time.perf_counter_ns()
        late_ms = max(0.0, (release_ns - target_ns) / 1_000_000.0)
        actual_period_ms = ""
        if previous_release_ns is not None:
            actual_period_ms = (release_ns - previous_release_ns) / 1_000_000.0
        previous_release_ns = release_ns
        for tick_queue in tick_queues:
            tick_queue.put((index, target_ns, release_ns))
        scheduler_rows.append((index + 1, target_ns, release_ns, late_ms, actual_period_ms))
        if progress_every and (index + 1) % progress_every == 0:
            max_queue = max(tick_queue.qsize() for tick_queue in tick_queues)
            print("[trigger %d/%d] late=%.3fms max_tick_queue=%d" % (index + 1, frame_count, late_ms, max_queue))
    stop_event.set()


def trigger_worker(state, tick_queue, trigger_records, stop_event):
    trigger = state.camera.TriggerSoftware
    camera_name = state.name
    while not stop_event.is_set() or not tick_queue.empty():
        try:
            index, target_ns, release_ns = tick_queue.get(timeout=0.1)
        except queue.Empty:
            continue
        send_start_ns = time.perf_counter_ns()
        ok = True
        error = ""
        try:
            trigger.send_command()
        except Exception as exc:  # noqa: BLE001
            ok = False
            error = str(exc)
        send_end_ns = time.perf_counter_ns()
        trigger_records[camera_name][index] = (camera_name, index, ok, target_ns, release_ns, send_start_ns, send_end_ns, error)
        tick_queue.task_done()


def grab_worker(state, frame_count, period_sec, frame_queue, stop_event, detect_yellow_enabled,
                yellow_scale, yellow_min_area, yellow_min_circularity, yellow_roi_size):
    camera_name = state.name
    device_handle = get_device_handle(state.camera)
    success_status = gx.GxFrameStatusList.SUCCESS
    yellow_state = YellowTrackState()
    received_count = 0
    previous_receive_ns = None
    previous_timestamp = None
    while received_count < frame_count and not stop_event.is_set():
        dq_start_ns = time.perf_counter_ns()
        ok, frame_id, timestamp, width, height, error, image_source, buffer_ptr = raw_dq_frame(device_handle, success_status)
        received_ns = time.perf_counter_ns()
        receive_period_ms = ""
        camera_timestamp_period_ms = ""
        if ok:
            if previous_receive_ns is not None:
                receive_period_ms = (received_ns - previous_receive_ns) / 1_000_000.0
            if (previous_timestamp is not None and timestamp is not None and
                    state.timestamp_tick_frequency):
                camera_timestamp_period_ms = ((int(timestamp) - int(previous_timestamp)) /
                                              float(state.timestamp_tick_frequency) * 1000.0)
            previous_receive_ns = received_ns
            previous_timestamp = timestamp
        timing_result = {
            "exposure_time_ms": state.exposure_time_us / 1000.0,
            "period_ms": period_sec * 1000.0,
            "raw_dq_wait_ms": (received_ns - dq_start_ns) / 1_000_000.0,
            "receive_period_ms": receive_period_ms,
            "camera_timestamp_period_ms": camera_timestamp_period_ms,
            "yellow_detect_ms": "",
            "buffer_hold_after_receive_ms": "",
        }
        yellow_result = {"found": "", "count": "", "cx": "", "cy": "", "radius": "", "area": "", "circularity": "", "roi_used": ""}
        try:
            if detect_yellow_enabled:
                detect_start_ns = time.perf_counter_ns()
                if ok:
                    yellow_result = detect_yellow_circle(
                        image_source, width, height, yellow_scale, yellow_min_area,
                        yellow_min_circularity, yellow_state, yellow_roi_size,
                        state.software_brightness)
                else:
                    yellow_state.center = None
                timing_result["yellow_detect_ms"] = (time.perf_counter_ns() - detect_start_ns) / 1_000_000.0
        finally:
            release_buffer(device_handle, buffer_ptr)
            timing_result["buffer_hold_after_receive_ms"] = (time.perf_counter_ns() - received_ns) / 1_000_000.0
        frame_queue.put((camera_name, int(frame_id) if frame_id is not None else None, ok,
                         dq_start_ns, received_ns, timestamp, width, height, error, yellow_result,
                         timing_result, received_count))
        received_count += 1


def pair_processor(camera_names, frame_count, frame_queue, trigger_records, stop_event,
                   pair_queue, pair_rows, unpaired_limit=200):
    left_name, right_name = camera_names
    left_buffer = {}
    right_buffer = {}
    frame_id_offsets = {left_name: None, right_name: None}
    paired_count = 0
    while paired_count < frame_count and (not stop_event.is_set() or not frame_queue.empty()):
        try:
            frame = frame_queue.get(timeout=0.1)
        except queue.Empty:
            continue
        name, frame_id = frame[0], frame[1]
        if frame_id is None:
            frame_queue.task_done()
            continue
        if name == left_name:
            left_buffer[frame_id] = frame
        else:
            right_buffer[frame_id] = frame

        if frame_id in left_buffer and frame_id in right_buffer:
            left = left_buffer.pop(frame_id)
            right = right_buffer.pop(frame_id)
            if frame_id_offsets[left_name] is None:
                frame_id_offsets[left_name] = frame_id - left[11]
            if frame_id_offsets[right_name] is None:
                frame_id_offsets[right_name] = frame_id - right[11]
            left_trigger_index = frame_id - frame_id_offsets[left_name]
            right_trigger_index = frame_id - frame_id_offsets[right_name]
            trigger_left = trigger_records[left_name].get(left_trigger_index)
            trigger_right = trigger_records[right_name].get(right_trigger_index)
            process_pair_record(left_name, right_name, frame_id, left, right, trigger_left, trigger_right,
                                left_trigger_index, right_trigger_index, frame_id_offsets[left_name],
                                frame_id_offsets[right_name], pair_queue, pair_rows)
            paired_count += 1

        # 防止长时间异常时无限积压。
        while len(left_buffer) > unpaired_limit:
            left_buffer.pop(min(left_buffer))
        while len(right_buffer) > unpaired_limit:
            right_buffer.pop(min(right_buffer))
        frame_queue.task_done()


def process_pair_record(left_name, right_name, frame_id, left, right, trigger_left, trigger_right,
                        left_trigger_index, right_trigger_index, left_frame_id_offset,
                        right_frame_id_offset, pair_queue, pair_rows):
    pair_process_ns = time.perf_counter_ns()
    left_receive_ns, right_receive_ns = left[4], right[4]
    pair_receive_delta_ms = result_delta_ms(left_receive_ns, right_receive_ns)
    trigger_delta_ms = ""
    left_delay_ms = ""
    right_delay_ms = ""
    if trigger_left is not None and trigger_right is not None:
        trigger_delta_ms = result_delta_ms(trigger_left[5], trigger_right[5])
        left_delay_ms = result_delta_ms(left_receive_ns, trigger_left[5])
        right_delay_ms = result_delta_ms(right_receive_ns, trigger_right[5])

    left_timing = build_timing_result(left[10], left_receive_ns, trigger_left)
    right_timing = build_timing_result(right[10], right_receive_ns, trigger_right)

    yellow_left = left[9]
    yellow_right = right[9]
    disparity = ""
    center_y = ""
    average_radius = ""
    if yellow_left.get("found") and yellow_right.get("found"):
        disparity = float(yellow_left["cx"]) - float(yellow_right["cx"])
        center_y = (float(yellow_left["cy"]) + float(yellow_right["cy"])) * 0.5
        average_radius = (float(yellow_left["radius"]) + float(yellow_right["radius"])) * 0.5

    row = {
        "frame_id": frame_id,
        "left_receive_index": left[11],
        "right_receive_index": right[11],
        "left_trigger_index": left_trigger_index,
        "right_trigger_index": right_trigger_index,
        "frame_id_minus_left_receive_index": frame_id - left[11] if frame_id is not None else "",
        "frame_id_minus_right_receive_index": frame_id - right[11] if frame_id is not None else "",
        "frame_id_minus_left_trigger_index": left_frame_id_offset,
        "frame_id_minus_right_trigger_index": right_frame_id_offset,
        "left_ok": left[2],
        "right_ok": right[2],
        "pair_receive_delta_ms": pair_receive_delta_ms,
        "trigger_delta_ms": trigger_delta_ms,
        "left_receive_after_trigger_ms": left_delay_ms,
        "right_receive_after_trigger_ms": right_delay_ms,
        "left_timestamp": left[5],
        "right_timestamp": right[5],
        "timestamp_delta_raw": abs(left[5] - right[5]) if left[5] is not None and right[5] is not None else "",
        "left_yellow": yellow_left,
        "right_yellow": yellow_right,
        "left_timing": left_timing,
        "right_timing": right_timing,
        "position_disparity_px": disparity,
        "position_center_y_px": center_y,
        "position_average_radius_px": average_radius,
        "pair_process_ns": pair_process_ns,
    }
    pair_rows.append(row)
    try:
        pair_queue.put_nowait(row)
    except queue.Full:
        pass


def build_timing_result(frame_timing, receive_ns, trigger_record):
    result = dict(frame_timing)
    result.update({
        "trigger_send_duration_ms": "",
        "trigger_to_receive_ms": "",
        "trigger_end_to_receive_ms": "",
        "estimated_transfer_after_exposure_ms": "",
        "frame_age_cycles": "",
    })
    if trigger_record is None or receive_ns is None:
        return result

    send_start_ns = trigger_record[5]
    send_end_ns = trigger_record[6]
    exposure_ns = int(float(result["exposure_time_ms"]) * 1_000_000.0)
    estimated_exposure_end_ns = send_end_ns + exposure_ns
    result["trigger_send_duration_ms"] = (send_end_ns - send_start_ns) / 1_000_000.0
    result["trigger_to_receive_ms"] = (receive_ns - send_start_ns) / 1_000_000.0
    result["trigger_end_to_receive_ms"] = (receive_ns - send_end_ns) / 1_000_000.0
    result["estimated_transfer_after_exposure_ms"] = (receive_ns - estimated_exposure_end_ns) / 1_000_000.0
    if result.get("period_ms"):
        result["frame_age_cycles"] = result["trigger_to_receive_ms"] / float(result["period_ms"])
    return result


def result_delta_ms(left_ns, right_ns):
    return abs(left_ns - right_ns) / 1_000_000.0


def format_ms(value):
    if value == "" or value is None:
        return ""
    return "%.6f" % value


def print_summary(values, name, unit="ms"):
    values = [value for value in values if value != ""]
    if not values:
        print("%s: 无有效数据" % name)
        return
    print("%s: count=%d  min=%.3f%s  max=%.3f%s  avg=%.3f%s  std=%.3f%s" % (
        name, len(values), min(values), unit, max(values), unit, statistics.mean(values), unit,
        statistics.pstdev(values) if len(values) > 1 else 0.0, unit))


def print_frame_id_summary(rows):
    frame_ids = [row["frame_id"] for row in rows if row["frame_id"] is not None]
    if not frame_ids:
        print("frame_id 范围: 无有效数据")
        return
    unique_ids = sorted(set(frame_ids))
    expected_count = unique_ids[-1] - unique_ids[0] + 1
    missing_count = expected_count - len(unique_ids)
    print("frame_id 范围: %d..%d  唯一配对=%d  区间缺失=%d" % (
        unique_ids[0], unique_ids[-1], len(unique_ids), missing_count))
    deltas = sorted(set(row["frame_id_minus_left_trigger_index"] for row in rows
                        if row["frame_id_minus_left_trigger_index"] != ""))
    if deltas:
        print("frame_id - 左相机触发序号: %s" % ", ".join(str(delta) for delta in deltas[:8]))


def print_yellow_summary(rows, camera_names):
    if not rows:
        print("黄色检测: 无有效统计数据")
        return
    left_found = [bool(row["left_yellow"].get("found")) for row in rows]
    right_found = [bool(row["right_yellow"].get("found")) for row in rows]
    both_found = [left and right for left, right in zip(left_found, right_found)]
    total = len(rows)
    print("黄色检测成功率: %s=%d/%d(%.1f%%)  %s=%d/%d(%.1f%%)  双目=%d/%d(%.1f%%)" % (
        camera_names[0], sum(left_found), total, sum(left_found) * 100.0 / total,
        camera_names[1], sum(right_found), total, sum(right_found) * 100.0 / total,
        sum(both_found), total, sum(both_found) * 100.0 / total))


def wait_queue_drained(work_queue, timeout_sec):
    deadline = time.perf_counter() + timeout_sec
    while work_queue.unfinished_tasks > 0 and time.perf_counter() < deadline:
        time.sleep(0.01)
    return work_queue.unfinished_tasks == 0


def write_scheduler_csv(path, rows):
    with open(path, "w", newline="", encoding="utf-8-sig") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow(["index", "target_ns", "release_ns", "schedule_late_ms", "actual_trigger_period_ms"])
        writer.writerows(rows)


def write_pair_csv(path, rows, camera_names):
    left_name, right_name = camera_names
    with open(path, "w", newline="", encoding="utf-8-sig") as csv_file:
        writer = csv.writer(csv_file)
        header = [
            "frame_id", "left_receive_index", "right_receive_index", "left_trigger_index", "right_trigger_index",
            "frame_id_minus_left_receive_index", "frame_id_minus_right_receive_index",
            "frame_id_minus_left_trigger_index", "frame_id_minus_right_trigger_index",
            "left_ok", "right_ok", "pair_receive_delta_ms", "trigger_delta_ms",
            "%s_receive_after_trigger_ms" % left_name,
            "%s_receive_after_trigger_ms" % right_name,
            "%s_timestamp" % left_name,
            "%s_timestamp" % right_name,
            "timestamp_delta_raw",
            "position_disparity_px", "position_center_y_px", "position_average_radius_px",
        ]
        for name in camera_names:
            header.extend([
                "%s_exposure_time_ms" % name,
                "%s_estimated_transfer_after_exposure_ms" % name,
                "%s_trigger_to_receive_ms" % name,
                "%s_trigger_end_to_receive_ms" % name,
                "%s_trigger_send_duration_ms" % name,
                "%s_raw_dq_wait_ms" % name,
                "%s_yellow_detect_ms" % name,
                "%s_buffer_hold_after_receive_ms" % name,
                "%s_frame_age_cycles" % name,
                "%s_receive_period_ms" % name,
                "%s_camera_timestamp_period_ms" % name,
            ])
        for name in camera_names:
            header.extend([
                "%s_yellow_found" % name, "%s_yellow_roi_used" % name, "%s_yellow_count" % name,
                "%s_yellow_cx" % name, "%s_yellow_cy" % name, "%s_yellow_radius" % name,
                "%s_yellow_area" % name, "%s_yellow_circularity" % name,
            ])
        writer.writerow(header)
        for row in rows:
            output = [
                row["frame_id"], row["left_receive_index"], row["right_receive_index"],
                row["left_trigger_index"], row["right_trigger_index"],
                row["frame_id_minus_left_receive_index"], row["frame_id_minus_right_receive_index"],
                row["frame_id_minus_left_trigger_index"], row["frame_id_minus_right_trigger_index"],
                row["left_ok"], row["right_ok"], row["pair_receive_delta_ms"],
                row["trigger_delta_ms"], row["left_receive_after_trigger_ms"],
                row["right_receive_after_trigger_ms"], row["left_timestamp"], row["right_timestamp"],
                row["timestamp_delta_raw"], row["position_disparity_px"], row["position_center_y_px"],
                row["position_average_radius_px"],
            ]
            for side in ("left_timing", "right_timing"):
                timing = row[side]
                output.extend([
                    format_ms(timing.get("exposure_time_ms")),
                    format_ms(timing.get("estimated_transfer_after_exposure_ms")),
                    format_ms(timing.get("trigger_to_receive_ms")),
                    format_ms(timing.get("trigger_end_to_receive_ms")),
                    format_ms(timing.get("trigger_send_duration_ms")),
                    format_ms(timing.get("raw_dq_wait_ms")),
                    format_ms(timing.get("yellow_detect_ms")),
                    format_ms(timing.get("buffer_hold_after_receive_ms")),
                    format_ms(timing.get("frame_age_cycles")),
                    format_ms(timing.get("receive_period_ms")),
                    format_ms(timing.get("camera_timestamp_period_ms")),
                ])
            for side in ("left_yellow", "right_yellow"):
                yellow = row[side]
                output.extend([yellow.get("found"), yellow.get("roi_used"), yellow.get("count"),
                               yellow.get("cx"), yellow.get("cy"), yellow.get("radius"),
                               yellow.get("area"), yellow.get("circularity")])
            writer.writerow(output)


def main():
    args = parse_args()
    device_manager = gx.DeviceManager()
    camera_states = []
    try:
        camera_states = open_target_cameras(device_manager)
        start_cameras(camera_states, args.acq_buffer_num, args.stream_buffer_mode,
                      args.stream_transfer_size, args.stream_transfer_urb, args.camera_roi)
        camera_names = [state.name for state in camera_states]
        start_time_ns = time.perf_counter_ns() + 300_000_000

        tick_queues = {name: queue.Queue(maxsize=4) for name in camera_names}
        frame_queue = queue.Queue(maxsize=512)
        pair_queue = queue.Queue(maxsize=args.pair_queue_size)
        trigger_stop_event = threading.Event()
        grab_stop_event = threading.Event()
        pair_stop_event = threading.Event()
        trigger_records = {name: {} for name in camera_names}
        scheduler_rows = []
        pair_rows = []
        trigger_threads = []
        grab_threads = []

        for state in camera_states:
            trigger_threads.append(threading.Thread(
                target=trigger_worker,
                args=(state, tick_queues[state.name], trigger_records, trigger_stop_event),
                daemon=True))
            trigger_threads[-1].start()
            grab_threads.append(threading.Thread(
                target=grab_worker,
                    args=(state, args.frames, args.period, frame_queue, grab_stop_event, args.detect_yellow_circle,
                      args.yellow_scale, args.yellow_min_area, args.yellow_min_circularity, args.yellow_roi_size),
                daemon=True))
            grab_threads[-1].start()

        pair_thread = threading.Thread(
            target=pair_processor,
            args=(camera_names, args.frames, frame_queue, trigger_records, pair_stop_event, pair_queue, pair_rows),
            daemon=True)
        pair_thread.start()

        print("\n开始 10ms 流水线测试：周期 %.3f ms，触发数 %d，曝光 %.1f us" % (
            args.period * 1000.0, args.frames, EXPOSURE_TIME_US))
        print("SDK buffer 数量 %d，buffer 策略 %s" % (args.acq_buffer_num, args.stream_buffer_mode))
        if args.stream_transfer_size is not None or args.stream_transfer_urb is not None:
            print("USB 流传输参数: StreamTransferSize=%s  StreamTransferNumberUrb=%s" % (
                args.stream_transfer_size if args.stream_transfer_size is not None else "SDK默认",
                args.stream_transfer_urb if args.stream_transfer_urb is not None else "SDK默认"))
        if args.camera_roi is not None:
            print("硬件 ROI 请求: width=%d height=%d offset_x=%d offset_y=%d" % tuple(args.camera_roi))
            print("注意：硬件 ROI 会改变像素坐标原点；后续双目 3D 解算需同步处理 ROI offset/标定参数。")
        if args.detect_yellow_circle:
            print("黄色检测: scale=%.3f min_area=%.1f min_circularity=%.2f tracking_roi=%dx%d" % (
                args.yellow_scale, args.yellow_min_area, args.yellow_min_circularity,
                args.yellow_roi_size, args.yellow_roi_size))
        print("触发线程不等待图像；取图线程持续 raw_dq；按 frame_id 配对。\n")

        trigger_scheduler(args.frames, args.period, start_time_ns, list(tick_queues.values()), trigger_stop_event,
                          scheduler_rows, args.progress_every)

        for q in tick_queues.values():
            q.join()
        trigger_stop_event.set()
        for thread in trigger_threads:
            thread.join(timeout=1.0)

        # 等待取图线程尽量取满目标帧数。
        deadline = time.perf_counter() + 5.0
        while any(thread.is_alive() for thread in grab_threads) and time.perf_counter() < deadline:
            time.sleep(0.05)
        grab_stop_event.set()
        for thread in grab_threads:
            thread.join(timeout=1.0)

        pair_stop_event.set()
        wait_queue_drained(frame_queue, timeout_sec=3.0)
        pair_thread.join(timeout=1.0)

        write_scheduler_csv(args.scheduler_csv, scheduler_rows)
        write_pair_csv(args.pair_csv, pair_rows, camera_names)

        stats_rows = pair_rows[min(args.warmup_pairs, len(pair_rows)):]
        trigger_periods = [row[4] for row in scheduler_rows[1 + args.warmup_pairs:] if row[4] != ""]
        pair_receive_deltas = [row["pair_receive_delta_ms"] for row in stats_rows]
        trigger_deltas = [row["trigger_delta_ms"] for row in stats_rows if row["trigger_delta_ms"] != ""]
        left_delays = [row["left_receive_after_trigger_ms"] for row in stats_rows if row["left_receive_after_trigger_ms"] != ""]
        right_delays = [row["right_receive_after_trigger_ms"] for row in stats_rows if row["right_receive_after_trigger_ms"] != ""]
        left_transfer_delays = [row["left_timing"]["estimated_transfer_after_exposure_ms"] for row in stats_rows
                                if row["left_timing"]["estimated_transfer_after_exposure_ms"] != ""]
        right_transfer_delays = [row["right_timing"]["estimated_transfer_after_exposure_ms"] for row in stats_rows
                                 if row["right_timing"]["estimated_transfer_after_exposure_ms"] != ""]
        left_receive_periods = [row["left_timing"]["receive_period_ms"] for row in stats_rows
                                if row["left_timing"]["receive_period_ms"] != ""]
        right_receive_periods = [row["right_timing"]["receive_period_ms"] for row in stats_rows
                                 if row["right_timing"]["receive_period_ms"] != ""]
        left_raw_dq_waits = [row["left_timing"]["raw_dq_wait_ms"] for row in stats_rows
                     if row["left_timing"]["raw_dq_wait_ms"] != ""]
        right_raw_dq_waits = [row["right_timing"]["raw_dq_wait_ms"] for row in stats_rows
                      if row["right_timing"]["raw_dq_wait_ms"] != ""]
        left_yellow_detects = [row["left_timing"]["yellow_detect_ms"] for row in stats_rows
                 if row["left_timing"].get("yellow_detect_ms") != ""]
        right_yellow_detects = [row["right_timing"]["yellow_detect_ms"] for row in stats_rows
                  if row["right_timing"].get("yellow_detect_ms") != ""]
        left_buffer_holds = [row["left_timing"]["buffer_hold_after_receive_ms"] for row in stats_rows
                 if row["left_timing"].get("buffer_hold_after_receive_ms") != ""]
        right_buffer_holds = [row["right_timing"]["buffer_hold_after_receive_ms"] for row in stats_rows
                  if row["right_timing"].get("buffer_hold_after_receive_ms") != ""]
        left_frame_age_cycles = [row["left_timing"]["frame_age_cycles"] for row in stats_rows
                     if row["left_timing"]["frame_age_cycles"] != ""]
        right_frame_age_cycles = [row["right_timing"]["frame_age_cycles"] for row in stats_rows
                      if row["right_timing"]["frame_age_cycles"] != ""]
        left_timestamp_periods = [row["left_timing"]["camera_timestamp_period_ms"] for row in stats_rows
                                  if row["left_timing"]["camera_timestamp_period_ms"] != ""]
        right_timestamp_periods = [row["right_timing"]["camera_timestamp_period_ms"] for row in stats_rows
                                   if row["right_timing"]["camera_timestamp_period_ms"] != ""]
        position_disparities = [row["position_disparity_px"] for row in stats_rows
                    if row["position_disparity_px"] != ""]
        position_center_ys = [row["position_center_y_px"] for row in stats_rows
                      if row["position_center_y_px"] != ""]
        position_radii = [row["position_average_radius_px"] for row in stats_rows
                  if row["position_average_radius_px"] != ""]

        print("\n========== 10ms 流水线测试统计 ==========")
        print("触发数: %d" % args.frames)
        print("配对数: %d" % len(pair_rows))
        print("统计丢弃 warmup 配对数: %d" % (len(pair_rows) - len(stats_rows)))
        print_frame_id_summary(pair_rows)
        for state in camera_states:
            print("%s 实际曝光设置: %.3f ms" % (state.name, state.exposure_time_us / 1000.0))
        print_summary(trigger_periods, "实际触发周期")
        print_summary(trigger_deltas, "两台软触发发送时间差")
        print_summary(pair_receive_deltas, "配对帧程序收到时间差")
        print_summary(left_delays, "%s 收到图像相对触发延迟" % camera_names[0])
        print_summary(right_delays, "%s 收到图像相对触发延迟" % camera_names[1])
        print_summary(left_transfer_delays, "%s 估算曝光后传输/排队耗时" % camera_names[0])
        print_summary(right_transfer_delays, "%s 估算曝光后传输/排队耗时" % camera_names[1])
        print_summary(left_raw_dq_waits, "%s raw_dq 等待耗时" % camera_names[0])
        print_summary(right_raw_dq_waits, "%s raw_dq 等待耗时" % camera_names[1])
        print_summary(left_yellow_detects, "%s 黄色检测耗时" % camera_names[0])
        print_summary(right_yellow_detects, "%s 黄色检测耗时" % camera_names[1])
        print_summary(left_buffer_holds, "%s 收图后持有 SDK buffer 耗时" % camera_names[0])
        print_summary(right_buffer_holds, "%s 收图后持有 SDK buffer 耗时" % camera_names[1])
        print_summary(left_frame_age_cycles, "%s 帧年龄(触发到收图/周期)" % camera_names[0], "cycles")
        print_summary(right_frame_age_cycles, "%s 帧年龄(触发到收图/周期)" % camera_names[1], "cycles")
        print_summary(left_receive_periods, "%s 主机收图周期" % camera_names[0])
        print_summary(right_receive_periods, "%s 主机收图周期" % camera_names[1])
        print_summary(left_timestamp_periods, "%s 相机 timestamp 周期" % camera_names[0])
        print_summary(right_timestamp_periods, "%s 相机 timestamp 周期" % camera_names[1])
        if args.detect_yellow_circle:
            print_yellow_summary(stats_rows, camera_names)
            print_summary(position_disparities, "黄色目标视差")
            print_summary(position_center_ys, "黄色目标中心 Y")
            print_summary(position_radii, "黄色目标平均半径")
        print("调度 CSV: %s" % args.scheduler_csv)
        print("配对 CSV: %s" % args.pair_csv)
        print("========================================")
    finally:
        stop_cameras(camera_states)


if __name__ == "__main__":
    main()
