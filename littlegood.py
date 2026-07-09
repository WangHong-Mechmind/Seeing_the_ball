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
    5. 主线程统计每轮两台相机的触发发送时间差、程序收到帧时间差。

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
TARGET_MODELS = ("MER-301-125U3C", "MER2-301-125U3C")
EXPOSURE_TIME_US = 5000.0        # 曝光时间(微秒)
GAIN_DB = 24.0                    # 增益(dB)
GET_IMAGE_TIMEOUT_MS = 1000      # 取图超时(毫秒)
ACQ_BUFFER_NUM = 5               # 采集缓冲区数量
TEST_FRAME_COUNT = 1000           # 测试轮数
TRIGGER_INTERVAL_SEC = 0.01      # 每轮软触发间隔，需大于曝光+读出时间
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
    if args.interval <= 0:
        parser.error("--interval 必须大于 0")

    return args


@dataclass
class CameraState:
    name: str
    model: str
    sn: str
    camera: object


@dataclass
class FrameResult:
    camera_name: str
    index: int
    ok: bool
    trigger_ns: int
    received_ns: int
    frame_id: int | None
    camera_timestamp: int | None
    width: int | None
    height: int | None
    error: str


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
    for index in range(frame_count):
        if stop_event.is_set():
            break

        try:
            start_barrier.wait()
        except threading.BrokenBarrierError:
            break

        trigger_ns = time.perf_counter_ns()
        try:
            state.camera.TriggerSoftware.send_command()
            image = state.camera.data_stream[0].get_image(timeout=GET_IMAGE_TIMEOUT_MS)
            received_ns = time.perf_counter_ns()

            if image is None:
                result_queue.put(FrameResult(
                    state.name, index, False, trigger_ns, received_ns,
                    None, None, None, None, "get_image timeout"))
                continue

            if image.get_status() != gx.GxFrameStatusList.SUCCESS:
                result_queue.put(FrameResult(
                    state.name, index, False, trigger_ns, received_ns,
                    image.get_frame_id(), image.get_timestamp(), image.get_width(), image.get_height(),
                    "incomplete frame status=%s" % image.get_status()))
                continue

            result_queue.put(FrameResult(
                state.name, index, True, trigger_ns, received_ns,
                image.get_frame_id(), image.get_timestamp(), image.get_width(), image.get_height(), ""))
        except Exception as exc:  # noqa: BLE001
            received_ns = time.perf_counter_ns()
            result_queue.put(FrameResult(
                state.name, index, False, trigger_ns, received_ns,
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

        if result.index != index:
            print("[WARN] 收到非当前轮结果: expect=%d got=%d camera=%s" % (
                index, result.index, result.camera_name))
            continue
        results[result.camera_name] = result

    return [results.get(name) for name in camera_names]


def result_delta_ms(left_ns, right_ns):
    return abs(left_ns - right_ns) / 1_000_000.0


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

    trigger_deltas = []
    receive_deltas = []
    successful_rows = 0
    next_trigger_time = time.perf_counter()

    with open(csv_file_path, "w", newline="", encoding="utf-8-sig") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow([
            "index",
            "ok",
            "trigger_delta_ms",
            "program_receive_delta_ms",
            "camera_timestamp_delta_raw",
            "%s_frame_id" % camera_names[0],
            "%s_frame_id" % camera_names[1],
            "%s_camera_timestamp" % camera_names[0],
            "%s_camera_timestamp" % camera_names[1],
            "%s_error" % camera_names[0],
            "%s_error" % camera_names[1],
        ])

        try:
            for index in range(frame_count):
                now = time.perf_counter()
                if now < next_trigger_time:
                    time.sleep(next_trigger_time - now)
                next_trigger_time = time.perf_counter() + trigger_interval_sec

                try:
                    start_barrier.wait()
                except threading.BrokenBarrierError:
                    print("[ERROR] 同步 Barrier 已断开，停止测试。")
                    break

                results = collect_iteration_results(result_queue, index, camera_names)
                if any(result is None for result in results):
                    print("[%03d] ERROR: 未收到两台相机完整结果" % (index + 1))
                    writer.writerow([index + 1, False, "", "", "", "", "", "", "",
                                     "missing result", "missing result"])
                    continue

                left, right = results
                ok = left.ok and right.ok
                trigger_delta = result_delta_ms(left.trigger_ns, right.trigger_ns)
                receive_delta = result_delta_ms(left.received_ns, right.received_ns)

                camera_timestamp_delta = ""
                if left.camera_timestamp is not None and right.camera_timestamp is not None:
                    camera_timestamp_delta = abs(left.camera_timestamp - right.camera_timestamp)

                if ok:
                    trigger_deltas.append(trigger_delta)
                    receive_deltas.append(receive_delta)
                    successful_rows += 1

                writer.writerow([
                    index + 1,
                    ok,
                    "%.6f" % trigger_delta,
                    "%.6f" % receive_delta,
                    camera_timestamp_delta,
                    left.frame_id,
                    right.frame_id,
                    left.camera_timestamp,
                    right.camera_timestamp,
                    left.error,
                    right.error,
                ])

                if ok:
                    print("[%03d] trigger Δ=%.3f ms | receive Δ=%.3f ms | frame_id %s=%s %s=%s | ts Δ(raw)=%s" % (
                        index + 1,
                        trigger_delta,
                        receive_delta,
                        left.camera_name,
                        left.frame_id,
                        right.camera_name,
                        right.frame_id,
                        camera_timestamp_delta,
                    ))
                else:
                    print("[%03d] ERROR | %s: %s | %s: %s" % (
                        index + 1,
                        left.camera_name,
                        left.error,
                        right.camera_name,
                        right.error,
                    ))
        finally:
            stop_event.set()
            try:
                start_barrier.abort()
            except Exception:  # noqa: BLE001
                pass

            for thread in threads:
                thread.join(timeout=1.0)

    print("\n========== 同步测试统计 ==========")
    print("有效轮数: %d/%d" % (successful_rows, frame_count))
    print_summary(trigger_deltas, "软触发发送时间差")
    print_summary(receive_deltas, "程序收到帧时间差")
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