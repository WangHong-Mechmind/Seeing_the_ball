#!/usr/bin/python
# -*- coding:utf-8 -*-
"""
双大恒 USB3.0 相机同步/连续采集测试。

目标相机：
    - MER2-301-125U3C
    - MER-301-125U3C

软触发测试方法：
    1. 枚举 USB3.0(U3V) 相机；
    2. 按型号前缀找到两台相机；
    3. 两个线程用同一个 Barrier 同步释放；
    4. 每个线程释放后立即发送软触发并 get_image；
    5. 主线程收齐两台结果后等待指定间隔，再触发下一轮。

连续采集测试方法：
    1. 关闭触发模式，两台相机同时开流连续采集；
    2. 两个采集线程持续取帧并记录主机收到时间、frame_id、相机 timestamp；
    3. 主线程按主机收到时间最近邻配对，统计每对帧的时间差。

说明：软件触发无法保证硬件级同步；本脚本用于评估当前程序/SDK/USB链路下的软触发与取图时间差。
如需严格同步，应使用同一路硬件触发信号同时触发两台相机。
"""

import argparse
import csv
import ctypes
import queue
import statistics
import threading
import time
from dataclasses import dataclass

import gxipy as gx
from gxipy.gxwrapper import GxFrameBuffer, gx_dq_buf, gx_q_buf


# ------------------------- 可调参数 -------------------------
TARGET_MODELS = ("MER2-301-125U3C", "MER-301-125U3C")
EXPOSURE_TIME_US = 4500.0        # 曝光时间(微秒)
GAIN_DB = 24.0                   # 增益(dB)
GET_IMAGE_TIMEOUT_MS = 1000      # 取图超时(毫秒)
ACQ_BUFFER_NUM = 15              # 采集缓冲区数量，参考 Galaxy Viewer
STREAM_TRANSFER_SIZE = 1048576   # U3V 单次传输数据块大小，参考 Galaxy Viewer
STREAM_TRANSFER_URB = 64         # U3V 传输数据块数量，参考 Galaxy Viewer
TEST_FRAME_COUNT = 60000          # 测试轮数
TRIGGER_INTERVAL_SEC = 0.0      # 每轮软触发间隔，需大于曝光+读出时间
CSV_FILE = "dual_camera_sync_results.csv"
ACQUIRE_METHOD = "raw_dq"        # get_image: 兼容路径；raw_dq: 底层 SDK buffer 元数据路径
CAPTURE_MODE = "soft_trigger"    # soft_trigger: 软触发测试；continuous: 连续采集软配对测试
# ----------------------------------------------------------


def parse_args():
    parser = argparse.ArgumentParser(description="双大恒 USB3.0 相机软触发同步测试")
    parser.add_argument("-n", "--frames", type=int, default=TEST_FRAME_COUNT,
                        help="测试轮数/帧数，默认 %(default)s")
    parser.add_argument("-i", "--interval", type=float, default=TRIGGER_INTERVAL_SEC,
                        help="每轮软触发间隔(秒)，默认 %(default)s")
    parser.add_argument("--csv", default=CSV_FILE,
                        help="CSV 输出文件路径，默认 %(default)s")
    parser.add_argument("--method", choices=("get_image", "raw_dq"), default=ACQUIRE_METHOD,
                        help="取图方法：get_image 为原 gxipy 高级接口；raw_dq 为底层 DQ/Q buffer 元数据路径，默认 %(default)s")
    parser.add_argument("--mode", choices=("soft_trigger", "continuous"), default=CAPTURE_MODE,
                        help="测试模式：soft_trigger 为软触发同步；continuous 为连续采集最近邻配对，默认 %(default)s")
    args = parser.parse_args()

    if args.frames <= 0:
        parser.error("--frames 必须大于 0")
    if args.interval < 0:
        parser.error("--interval 不能小于 0")

    return args


@dataclass
class CameraState:
    name: str
    model: str
    sn: str
    camera: object


def try_set(feature_setter, value, name):
    try:
        feature_setter(value)
    except Exception as exc:  # noqa: BLE001 - 相机功能可用性因型号而异
        print("[WARN] 设置 %s=%s 失败或不支持: %s" % (name, value, exc))


def try_set_feature(owner, feature_name, value):
    feature = getattr(owner, feature_name, None)
    if feature is None:
        print("[WARN] 当前 gxipy 对象未暴露 %s，跳过设置。" % feature_name)
        return
    try_set(feature.set, value, feature_name)


def configure_camera(camera, capture_mode):
    """配置相机为连续采集，按模式打开或关闭软件触发。"""
    try_set(camera.AcquisitionMode.set, gx.GxAcquisitionModeEntry.CONTINUOUS, "AcquisitionMode")
    try_set(camera.DeviceLinkThroughputLimitMode.set, gx.GxSwitchEntry.OFF,
        "DeviceLinkThroughputLimitMode")
    try_set(camera.PixelFormat.set, gx.GxPixelFormatEntry.BAYER_RG8, "PixelFormat")
    if capture_mode == "continuous":
        try_set(camera.TriggerMode.set, gx.GxSwitchEntry.OFF, "TriggerMode")
    else:
        try_set(camera.TriggerMode.set, gx.GxSwitchEntry.ON, "TriggerMode")
        try_set(camera.TriggerSource.set, gx.GxTriggerSourceEntry.SOFTWARE, "TriggerSource")
    try_set(camera.AcquisitionFrameRateMode.set, gx.GxSwitchEntry.OFF, "AcquisitionFrameRateMode")
    try_set(camera.ExposureAuto.set, gx.GxAutoEntry.OFF, "ExposureAuto")
    try_set(camera.GainAuto.set, gx.GxAutoEntry.OFF, "GainAuto")
    try_set(camera.ExposureTime.set, EXPOSURE_TIME_US, "ExposureTime")
    try_set(camera.Gain.set, GAIN_DB, "Gain")
    try_set(camera.data_stream[0].set_acquisition_buffer_number, ACQ_BUFFER_NUM,
            "AcquisitionBufferNumber")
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
        opened.append(CameraState(model_prefix, model_name, sn, camera))

    return opened


def start_cameras(camera_states, capture_mode):
    for state in camera_states:
        configure_camera(state.camera, capture_mode)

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


def acquire_with_raw_dq(device_handle, success_status):
    ptr_frame_buffer = ctypes.POINTER(GxFrameBuffer)()
    status = gx_dq_buf(device_handle, ctypes.byref(ptr_frame_buffer), GET_IMAGE_TIMEOUT_MS)
    if status == gx.GxStatusList.TIMEOUT:
        return False, None, None, None, None, "dq_buf timeout"
    if status != gx.GxStatusList.SUCCESS:
        return False, None, None, None, None, "dq_buf status=%s" % status

    frame_buffer = ptr_frame_buffer.contents
    try:
        ok = frame_buffer.status == success_status
        error = "" if ok else "incomplete frame status=%s" % frame_buffer.status
        return (
            ok,
            frame_buffer.frame_id,
            frame_buffer.timestamp,
            frame_buffer.width,
            frame_buffer.height,
            error,
        )
    finally:
        gx_q_buf(device_handle, ptr_frame_buffer)


def acquire_with_get_image(stream, success_status):
    image = stream.get_image(timeout=GET_IMAGE_TIMEOUT_MS)
    if image is None:
        return False, None, None, None, None, "get_image timeout"

    frame_data = image.frame_data
    ok = frame_data.status == success_status
    error = "" if ok else "incomplete frame status=%s" % frame_data.status
    return (
        ok,
        frame_data.frame_id,
        frame_data.timestamp,
        frame_data.width,
        frame_data.height,
        error,
    )


def camera_worker(state, start_barrier, result_queue, stop_event, frame_count, acquire_method):
    camera = state.camera
    stream = camera.data_stream[0]
    camera_name = state.name
    trigger_software = camera.TriggerSoftware
    success_status = gx.GxFrameStatusList.SUCCESS
    device_handle = get_device_handle(camera) if acquire_method == "raw_dq" else None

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
                ok, frame_id, timestamp, width, height, error = acquire_with_raw_dq(
                    device_handle, success_status)
            else:
                ok, frame_id, timestamp, width, height, error = acquire_with_get_image(
                    stream, success_status)
            received_ns = time.perf_counter_ns()

            result_queue.put((camera_name, index, ok, trigger_ns, received_ns,
                              frame_id, timestamp, width, height, error))
        except Exception as exc:  # noqa: BLE001
            received_ns = time.perf_counter_ns()
            result_queue.put((camera_name, index, False, trigger_ns, received_ns,
                              None, None, None, None, str(exc)))


def collect_iteration_results(result_queue, index, camera_names):
    results = {}
    deadline = time.perf_counter() + (GET_IMAGE_TIMEOUT_MS / 1000.0) + 2.0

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


def run_sync_test(camera_states, frame_count, trigger_interval_sec, csv_file_path, acquire_method):
    camera_names = [state.name for state in camera_states]
    start_barrier = threading.Barrier(len(camera_states) + 1)
    result_queue = queue.Queue()
    stop_event = threading.Event()
    threads = []

    for state in camera_states:
        thread = threading.Thread(
            target=camera_worker,
            args=(state, start_barrier, result_queue, stop_event, frame_count, acquire_method),
            daemon=True,
        )
        thread.start()
        threads.append(thread)

    camera_index = {name: index for index, name in enumerate(camera_names)}
    frame_results = [[None for _ in camera_names] for _ in range(frame_count)]
    trigger_deltas = []
    receive_deltas = []
    signed_receive_deltas = []
    trigger_to_receive = {name: [] for name in camera_names}
    receive_later_counts = {name: 0 for name in camera_names}
    image_error_counts = {name: 0 for name in camera_names}
    schedule_lateness = []
    pair_total_latencies = []
    trigger_periods = []
    successful_rows = 0

    try:
        for index in range(frame_count):
            cycle_start_ns = time.perf_counter_ns()
            release_start = time.perf_counter()

            try:
                start_barrier.wait()
            except threading.BrokenBarrierError:
                print("[ERROR] 同步 Barrier 已断开，停止测试。")
                break

            release_time = time.perf_counter()
            schedule_lateness.append((release_time - release_start) * 1000.0)

            results = collect_iteration_results(result_queue, index, camera_names)
            for result in results:
                if result is None:
                    continue
                frame_results[index][camera_index[result[0]]] = result

            cycle_end_ns = time.perf_counter_ns()
            pair_total_latencies.append((cycle_end_ns - cycle_start_ns) / 1_000_000.0)

            if trigger_interval_sec > 0 and index < frame_count - 1:
                time.sleep(trigger_interval_sec)
    finally:
        stop_event.set()
        try:
            start_barrier.abort()
        except Exception:  # noqa: BLE001
            pass

        for thread in threads:
            thread.join(timeout=1.0)

    for name in camera_names:
        previous_trigger_ns = None
        cam_index = camera_index[name]
        for index in range(frame_count):
            result = frame_results[index][cam_index]
            if result is None or not result[2] or result[3] is None:
                continue
            if previous_trigger_ns is not None:
                actual_interval_ms = (result[3] - previous_trigger_ns) / 1_000_000.0
                trigger_periods.append(actual_interval_ms)
            previous_trigger_ns = result[3]

    with open(csv_file_path, "w", newline="", encoding="utf-8-sig") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow([
            "index",
            "ok",
            "trigger_delta_ms",
            "program_receive_delta_ms",
            "%s_minus_%s_receive_delta_signed_ms" % (camera_names[0], camera_names[1]),
            "receive_later_camera",
            "pair_total_latency_ms",
            "%s_trigger_to_receive_ms" % camera_names[0],
            "%s_trigger_to_receive_ms" % camera_names[1],
            "barrier_release_ms",
            "camera_timestamp_delta_raw",
            "%s_frame_id" % camera_names[0],
            "%s_frame_id" % camera_names[1],
            "%s_camera_timestamp" % camera_names[0],
            "%s_camera_timestamp" % camera_names[1],
            "%s_trigger_error" % camera_names[0],
            "%s_trigger_error" % camera_names[1],
            "%s_error" % camera_names[0],
            "%s_error" % camera_names[1],
        ])

        for index in range(frame_count):
            left = frame_results[index][0]
            right = frame_results[index][1]

            ok = (left is not None and right is not None and left[2] and right[2])

            trigger_delta = ""
            if left is not None and right is not None:
                if left[3] is not None and right[3] is not None:
                    trigger_delta = result_delta_ms(left[3], right[3])

            receive_delta = ""
            receive_delta_signed = ""
            receive_later_camera = ""
            if left is not None and right is not None:
                if left[4] is not None and right[4] is not None:
                    receive_delta = result_delta_ms(left[4], right[4])
                    receive_delta_signed = signed_delta_ms(left[4], right[4])
                    if receive_delta_signed > 0:
                        receive_later_camera = camera_names[0]
                    elif receive_delta_signed < 0:
                        receive_later_camera = camera_names[1]
                    else:
                        receive_later_camera = "same"

            left_trigger_to_receive = ""
            if left is not None and left[3] is not None and left[4] is not None:
                left_trigger_to_receive = result_delta_ms(left[4], left[3])

            right_trigger_to_receive = ""
            if right is not None and right[3] is not None and right[4] is not None:
                right_trigger_to_receive = result_delta_ms(right[4], right[3])

            camera_timestamp_delta = ""
            if left is not None and right is not None:
                if left[6] is not None and right[6] is not None:
                    camera_timestamp_delta = abs(left[6] - right[6])

            if trigger_delta != "":
                trigger_deltas.append(trigger_delta)
            if ok and receive_delta != "":
                receive_deltas.append(receive_delta)
                signed_receive_deltas.append(receive_delta_signed)
                receive_later_counts[receive_later_camera] += 1
            if left is not None and not left[2]:
                image_error_counts[camera_names[0]] += 1
            if right is not None and not right[2]:
                image_error_counts[camera_names[1]] += 1
            if left is None:
                image_error_counts[camera_names[0]] += 1
            if right is None:
                image_error_counts[camera_names[1]] += 1
            if left_trigger_to_receive != "" and left is not None and left[2]:
                trigger_to_receive[camera_names[0]].append(left_trigger_to_receive)
            if right_trigger_to_receive != "" and right is not None and right[2]:
                trigger_to_receive[camera_names[1]].append(right_trigger_to_receive)
            if ok:
                successful_rows += 1

            left_trigger_error = "missing trigger" if left is None else ""
            right_trigger_error = "missing trigger" if right is None else ""
            left_image_error = "missing image" if left is None else left[9]
            right_image_error = "missing image" if right is None else right[9]

            writer.writerow([
                index + 1,
                ok,
                "%.6f" % trigger_delta if trigger_delta != "" else "",
                "%.6f" % receive_delta if receive_delta != "" else "",
                "%.6f" % receive_delta_signed if receive_delta_signed != "" else "",
                receive_later_camera,
                "%.6f" % pair_total_latencies[index] if index < len(pair_total_latencies) else "",
                "%.6f" % left_trigger_to_receive if left_trigger_to_receive != "" else "",
                "%.6f" % right_trigger_to_receive if right_trigger_to_receive != "" else "",
                "%.6f" % schedule_lateness[index] if index < len(schedule_lateness) else "",
                camera_timestamp_delta,
                None if left is None else left[5],
                None if right is None else right[5],
                None if left is None else left[6],
                None if right is None else right[6],
                left_trigger_error,
                right_trigger_error,
                left_image_error,
                right_image_error,
            ])

            if ok:
                print("[%03d] trigger Δ=%.3f ms | receive Δ=%.3f ms (%s later) | t2r %s=%.3f ms %s=%.3f ms | frame_id %s=%s %s=%s | ts Δ(raw)=%s" % (
                    index + 1,
                    trigger_delta,
                    receive_delta,
                    receive_later_camera,
                    camera_names[0],
                    left_trigger_to_receive,
                    camera_names[1],
                    right_trigger_to_receive,
                    camera_names[0],
                    left[5],
                    camera_names[1],
                    right[5],
                    camera_timestamp_delta,
                ))
            else:
                print("[%03d] ERROR | %s trig:%s img:%s | %s trig:%s img:%s" % (
                    index + 1,
                    camera_names[0],
                    left_trigger_error or "ok",
                    left_image_error or "ok",
                    camera_names[1],
                    right_trigger_error or "ok",
                    right_image_error or "ok",
                ))

    print("\n========== 同步测试统计 ==========")
    print("有效轮数: %d/%d" % (successful_rows, frame_count))
    print_summary(schedule_lateness, "Barrier 释放耗时")
    print_summary(pair_total_latencies, "每轮从触发前到双相机都收到图像总耗时")
    print_summary(trigger_periods, "单相机实际触发周期")
    print_summary(trigger_deltas, "软触发发送时间差")
    print_summary(receive_deltas, "程序收到帧时间差")
    print_summary([abs(value) for value in signed_receive_deltas], "程序收到帧有符号差绝对值")
    for name in camera_names:
        print_summary(trigger_to_receive[name], "%s 触发到程序收到图像耗时" % name)
    print("收到图像更晚次数: %s=%d, %s=%d" % (
        camera_names[0], receive_later_counts[camera_names[0]],
        camera_names[1], receive_later_counts[camera_names[1]]))
    print("图像错误/缺失次数: %s=%d, %s=%d" % (
        camera_names[0], image_error_counts[camera_names[0]],
        camera_names[1], image_error_counts[camera_names[1]]))
    print("CSV 已保存: %s" % csv_file_path)
    print("==================================")


def continuous_worker(state, start_barrier, result_queue, stop_event, frame_count, acquire_method):
    camera = state.camera
    stream = camera.data_stream[0]
    camera_name = state.name
    success_status = gx.GxFrameStatusList.SUCCESS
    device_handle = get_device_handle(camera) if acquire_method == "raw_dq" else None

    try:
        start_barrier.wait()
    except threading.BrokenBarrierError:
        return

    for index in range(frame_count):
        if stop_event.is_set():
            break

        try:
            if acquire_method == "raw_dq":
                ok, frame_id, timestamp, width, height, error = acquire_with_raw_dq(
                    device_handle, success_status)
            else:
                ok, frame_id, timestamp, width, height, error = acquire_with_get_image(
                    stream, success_status)
            received_ns = time.perf_counter_ns()
            result_queue.put((camera_name, index, ok, None, received_ns,
                              frame_id, timestamp, width, height, error))
        except Exception as exc:  # noqa: BLE001
            received_ns = time.perf_counter_ns()
            result_queue.put((camera_name, index, False, None, received_ns,
                              None, None, None, None, str(exc)))


def pair_frames_by_receive_time(left_frames, right_frames):
    left_ok = [frame for frame in left_frames if frame is not None and frame[2]]
    right_ok = [frame for frame in right_frames if frame is not None and frame[2]]
    left_ok.sort(key=lambda frame: frame[4])
    right_ok.sort(key=lambda frame: frame[4])

    if not left_ok or not right_ok:
        return [], 0, None

    min_pair_count = max(3, min(len(left_ok), len(right_ok)) // 2)
    max_offset = min(100, max(len(left_ok), len(right_ok)) - 1)
    best_offset = 0
    best_score = None

    for offset in range(-max_offset, max_offset + 1):
        deltas = []
        for left_index, left in enumerate(left_ok):
            right_index = left_index + offset
            if 0 <= right_index < len(right_ok):
                deltas.append(abs(left[4] - right_ok[right_index][4]) / 1_000_000.0)

        if len(deltas) < min_pair_count:
            continue

        score = statistics.median(deltas)
        if best_score is None or score < best_score:
            best_score = score
            best_offset = offset

    pairs = []
    for left_index, left in enumerate(left_ok):
        right_index = left_index + best_offset
        if 0 <= right_index < len(right_ok):
            pairs.append((left, right_ok[right_index]))

    return pairs, best_offset, best_score


def frame_periods(frames):
    ok_frames = [frame for frame in frames if frame is not None and frame[2]]
    ok_frames.sort(key=lambda frame: frame[4])
    periods = []
    frame_id_jumps = 0
    for index in range(1, len(ok_frames)):
        periods.append((ok_frames[index][4] - ok_frames[index - 1][4]) / 1_000_000.0)
        previous_frame_id = ok_frames[index - 1][5]
        current_frame_id = ok_frames[index][5]
        if previous_frame_id is not None and current_frame_id is not None:
            if current_frame_id != previous_frame_id + 1:
                frame_id_jumps += 1
    return periods, frame_id_jumps


def run_continuous_test(camera_states, frame_count, csv_file_path, acquire_method):
    camera_names = [state.name for state in camera_states]
    start_barrier = threading.Barrier(len(camera_states) + 1)
    result_queue = queue.Queue()
    stop_event = threading.Event()
    threads = []
    frames_by_camera = {name: [] for name in camera_names}

    for state in camera_states:
        thread = threading.Thread(
            target=continuous_worker,
            args=(state, start_barrier, result_queue, stop_event, frame_count, acquire_method),
            daemon=True,
        )
        thread.start()
        threads.append(thread)

    start_ns = time.perf_counter_ns()
    try:
        start_barrier.wait()
        expected_count = frame_count * len(camera_states)
        collected_count = 0

        while collected_count < expected_count:
            if not any(thread.is_alive() for thread in threads) and result_queue.empty():
                break
            try:
                result = result_queue.get(timeout=0.5)
            except queue.Empty:
                continue
            frames_by_camera[result[0]].append(result)
            collected_count += 1
    finally:
        stop_event.set()
        try:
            start_barrier.abort()
        except Exception:  # noqa: BLE001
            pass
        for thread in threads:
            thread.join(timeout=1.0)
    end_ns = time.perf_counter_ns()

    left_name, right_name = camera_names[0], camera_names[1]
    pairs, pairing_offset, pairing_score = pair_frames_by_receive_time(
        frames_by_camera[left_name], frames_by_camera[right_name])

    host_abs_deltas = []
    host_signed_deltas = []
    timestamp_raw_deltas = []
    receive_later_counts = {left_name: 0, right_name: 0}

    with open(csv_file_path, "w", newline="", encoding="utf-8-sig") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow([
            "pair_index",
            "%s_seq" % left_name,
            "%s_seq" % right_name,
            "%s_frame_id" % left_name,
            "%s_frame_id" % right_name,
            "%s_host_receive_ns" % left_name,
            "%s_host_receive_ns" % right_name,
            "%s_minus_%s_host_receive_signed_ms" % (left_name, right_name),
            "host_receive_abs_delta_ms",
            "receive_later_camera",
            "%s_camera_timestamp" % left_name,
            "%s_camera_timestamp" % right_name,
            "camera_timestamp_delta_raw",
        ])

        for pair_index, (left, right) in enumerate(pairs, start=1):
            signed_delta = signed_delta_ms(left[4], right[4])
            abs_delta = abs(signed_delta)
            later_camera = left_name if signed_delta > 0 else right_name if signed_delta < 0 else "same"
            timestamp_delta = ""
            if left[6] is not None and right[6] is not None:
                timestamp_delta = abs(left[6] - right[6])

            host_signed_deltas.append(signed_delta)
            host_abs_deltas.append(abs_delta)
            if timestamp_delta != "":
                timestamp_raw_deltas.append(timestamp_delta)
            if later_camera in receive_later_counts:
                receive_later_counts[later_camera] += 1

            writer.writerow([
                pair_index,
                left[1],
                right[1],
                left[5],
                right[5],
                left[4],
                right[4],
                "%.6f" % signed_delta,
                "%.6f" % abs_delta,
                later_camera,
                left[6],
                right[6],
                timestamp_delta,
            ])

    print("\n========== 连续采集软配对统计 ==========")
    total_seconds = (end_ns - start_ns) / 1_000_000_000.0
    print("采集耗时: %.3f s" % total_seconds)
    print("配对数量: %d" % len(pairs))
    print("配对偏移: %s_seq = %s_seq %+d，中位时间差 %.3f ms" % (
        right_name, left_name, pairing_offset, pairing_score if pairing_score is not None else 0.0))
    for name in camera_names:
        frames = frames_by_camera[name]
        ok_count = sum(1 for frame in frames if frame[2])
        error_count = len(frames) - ok_count
        periods, frame_id_jumps = frame_periods(frames)
        print("%s: 收到 %d/%d 帧，错误 %d，frame_id 跳变 %d" % (
            name, ok_count, frame_count, error_count, frame_id_jumps))
        print_summary(periods, "%s 连续收图周期" % name)
        if periods:
            print("%s 按收图周期估算 FPS: %.2f" % (name, 1000.0 / statistics.mean(periods)))

    print_summary(host_abs_deltas, "连续采集最近邻配对主机时间差")
    print_summary([abs(value) for value in host_signed_deltas], "连续采集有符号差绝对值")
    print_summary(timestamp_raw_deltas, "连续采集相机 timestamp 原始差")
    print("收到图像更晚次数: %s=%d, %s=%d" % (
        left_name, receive_later_counts[left_name], right_name, receive_later_counts[right_name]))
    print("CSV 已保存: %s" % csv_file_path)
    print("注意：连续采集配对使用主机收到时间最近邻，不代表真实曝光同步。")
    print("========================================")


def main():
    args = parse_args()
    device_manager = gx.DeviceManager()
    camera_states = []

    try:
        camera_states = open_target_cameras(device_manager)
        start_cameras(camera_states, args.mode)

        if args.mode == "continuous":
            print("\n开始连续采集软配对测试：每台目标 %d 帧，曝光 %.1f us，取图方法 %s" % (
                args.frames, EXPOSURE_TIME_US, args.method))
            print("配对规则：按主机收到时间最近邻配对；该时间差不等于真实曝光同步差。\n")
            run_continuous_test(camera_states, args.frames, args.csv, args.method)
        else:
            print("\n开始软触发同步测试：%d 轮，间隔 %.3f s，曝光 %.1f us，取图方法 %s" % (
                args.frames, args.interval, EXPOSURE_TIME_US, args.method))
            print("测试字段说明：receive Δ 是程序读取到两帧的主机时间差；trigger Δ 是两线程发送软触发命令的主机时间差。\n")
            run_sync_test(camera_states, args.frames, args.interval, args.csv, args.method)
    finally:
        stop_cameras(camera_states)


if __name__ == "__main__":
    main()