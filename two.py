#!/usr/bin/python
# -*- coding:utf-8 -*-
"""
双大恒 USB3.0 相机软触发同步测试。

目标相机：
    - MER2-301-125U3C
    - MER-301-125U3C

测试方法：
    1. 枚举 USB3.0(U3V) 相机；
    2. 按型号前缀找到两台相机；
    3. 两个线程用同一个 Barrier 同步释放；
    4. 每个线程释放后立即发送软触发并 get_image；
    5. 主线程收齐两台结果后等待指定间隔，再触发下一轮。

说明：软件触发无法保证硬件级同步；本脚本用于评估当前程序/SDK/USB链路下的软触发与取图时间差。
如需严格同步，应使用同一路硬件触发信号同时触发两台相机。
"""

import argparse
import csv
import queue
import statistics
import threading
import time
from dataclasses import dataclass

import gxipy as gx


# ------------------------- 可调参数 -------------------------
TARGET_MODELS = ("MER2-301-125U3C", "MER-301-125U3C")
EXPOSURE_TIME_US = 5000.0        # 曝光时间(微秒)
GAIN_DB = 24.0                    # 增益(dB)
GET_IMAGE_TIMEOUT_MS = 1000      # 取图超时(毫秒)
ACQ_BUFFER_NUM = 5               # 采集缓冲区数量
TEST_FRAME_COUNT = 1000           # 测试轮数
TRIGGER_INTERVAL_SEC = 0.0      # 每轮软触发间隔，需大于曝光+读出时间
CSV_FILE = "dual_camera_sync_results.csv"
# ----------------------------------------------------------


def parse_args():
    parser = argparse.ArgumentParser(description="双大恒 USB3.0 相机软触发同步测试")
    parser.add_argument("-n", "--frames", type=int, default=TEST_FRAME_COUNT,
                        help="测试轮数/帧数，默认 %(default)s")
    parser.add_argument("-i", "--interval", type=float, default=TRIGGER_INTERVAL_SEC,
                        help="每轮软触发间隔(秒)，默认 %(default)s")
    parser.add_argument("--csv", default=CSV_FILE,
                        help="CSV 输出文件路径，默认 %(default)s")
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


def configure_camera(camera):
    """配置相机为连续采集 + 软件触发。"""
    try_set(camera.AcquisitionMode.set, gx.GxAcquisitionModeEntry.CONTINUOUS, "AcquisitionMode")
    try_set(camera.TriggerMode.set, gx.GxSwitchEntry.ON, "TriggerMode")
    try_set(camera.TriggerSource.set, gx.GxTriggerSourceEntry.SOFTWARE, "TriggerSource")
    try_set(camera.ExposureAuto.set, gx.GxAutoEntry.OFF, "ExposureAuto")
    try_set(camera.GainAuto.set, gx.GxAutoEntry.OFF, "GainAuto")
    try_set(camera.ExposureTime.set, EXPOSURE_TIME_US, "ExposureTime")
    try_set(camera.Gain.set, GAIN_DB, "Gain")
    try_set(camera.data_stream[0].set_acquisition_buffer_number, ACQ_BUFFER_NUM,
            "AcquisitionBufferNumber")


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


def start_cameras(camera_states):
    for state in camera_states:
        configure_camera(state.camera)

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


def camera_worker(state, start_barrier, result_queue, stop_event, frame_count):
    camera = state.camera
    stream = camera.data_stream[0]
    camera_name = state.name
    trigger_software = camera.TriggerSoftware
    success_status = gx.GxFrameStatusList.SUCCESS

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
            image = stream.get_image(timeout=GET_IMAGE_TIMEOUT_MS)
            received_ns = time.perf_counter_ns()

            if image is None:
                result_queue.put((camera_name, index, False, trigger_ns, received_ns,
                                  None, None, None, None, "get_image timeout"))
                continue

            frame_data = image.frame_data
            if frame_data.status != success_status:
                result_queue.put((camera_name, index, False, trigger_ns, received_ns,
                                  frame_data.frame_id, frame_data.timestamp,
                                  frame_data.width, frame_data.height,
                                  "incomplete frame status=%s" % frame_data.status))
                continue

            result_queue.put((camera_name, index, True, trigger_ns, received_ns,
                              frame_data.frame_id, frame_data.timestamp,
                              frame_data.width, frame_data.height, ""))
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


def run_sync_test(camera_states, frame_count, trigger_interval_sec, csv_file_path):
    camera_names = [state.name for state in camera_states]
    start_barrier = threading.Barrier(len(camera_states) + 1)
    result_queue = queue.Queue()
    stop_event = threading.Event()
    threads = []

    for state in camera_states:
        thread = threading.Thread(
            target=camera_worker,
            args=(state, start_barrier, result_queue, stop_event, frame_count),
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
    trigger_periods = []
    successful_rows = 0

    try:
        for index in range(frame_count):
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


def main():
    args = parse_args()
    device_manager = gx.DeviceManager()
    camera_states = []

    try:
        camera_states = open_target_cameras(device_manager)
        start_cameras(camera_states)

        print("\n开始同步测试：%d 轮，间隔 %.3f s，曝光 %.1f us" % (
            args.frames, args.interval, EXPOSURE_TIME_US))
        print("测试字段说明：receive Δ 是程序读取到两帧的主机时间差；trigger Δ 是两线程发送软触发命令的主机时间差。\n")

        run_sync_test(camera_states, args.frames, args.interval, args.csv)
    finally:
        stop_cameras(camera_states)


if __name__ == "__main__":
    main()