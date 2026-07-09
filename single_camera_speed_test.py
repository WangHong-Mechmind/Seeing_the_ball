#!/usr/bin/python
# -*- coding:utf-8 -*-
"""
单台大恒 USB3.0 相机软触发速度测试。

测试内容：
    - 每轮发送一次软触发；
    - 阻塞等待 get_image 返回；
    - 统计 trigger -> get_image 返回的程序侧耗时；
    - 统计实际触发周期、frame_id 连续性和错误/超时；
    - 输出 CSV。
"""

import argparse
import csv
import statistics
import time

import gxipy as gx


# ------------------------- 可调参数 -------------------------
DEFAULT_MODEL_PREFIX = "MER-301-125U3C"  # 默认测试这台；可用 --model 或 --sn 覆盖
EXPOSURE_TIME_US = 1000.0                 # 曝光时间(微秒)
GAIN_DB = 24.0                             # 增益(dB)
GET_IMAGE_TIMEOUT_MS = 1000               # 取图超时(毫秒)
ACQ_BUFFER_NUM = 5                        # 采集缓冲区数量
TEST_FRAME_COUNT = 1000                   # 测试轮数
TRIGGER_INTERVAL_SEC = 0.0                # 每次收到图后额外等待时间；0 表示尽快触发下一帧
CSV_FILE = "single_camera_speed_results.csv"
# ----------------------------------------------------------


def parse_args():
    parser = argparse.ArgumentParser(description="单台大恒 USB3.0 相机软触发速度测试")
    parser.add_argument("-n", "--frames", type=int, default=TEST_FRAME_COUNT,
                        help="测试轮数/帧数，默认 %(default)s")
    parser.add_argument("-i", "--interval", type=float, default=TRIGGER_INTERVAL_SEC,
                        help="每次收到图后额外等待时间(秒)，默认 %(default)s")
    parser.add_argument("--model", default=DEFAULT_MODEL_PREFIX,
                        help="按型号前缀选择相机，默认 %(default)s")
    parser.add_argument("--sn", default=None,
                        help="按序列号选择相机；指定后优先于 --model")
    parser.add_argument("--csv", default=CSV_FILE,
                        help="CSV 输出文件路径，默认 %(default)s")
    args = parser.parse_args()

    if args.frames <= 0:
        parser.error("--frames 必须大于 0")
    if args.interval < 0:
        parser.error("--interval 不能小于 0")

    return args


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


def select_device(dev_info_list, model_prefix, sn):
    if sn:
        for info in dev_info_list:
            if info.get("sn") == sn:
                return info
        raise RuntimeError("未找到 SN=%s 的 USB3.0 相机" % sn)

    for info in dev_info_list:
        model_name = info.get("model_name") or ""
        if model_name.startswith(model_prefix):
            return info

    raise RuntimeError("未找到型号前缀为 %s 的 USB3.0 相机" % model_prefix)


def open_camera(device_manager, model_prefix, sn):
    dev_info_list = list_u3v_devices(device_manager)
    info = select_device(dev_info_list, model_prefix, sn)
    model_name = info.get("model_name")
    serial_number = info.get("sn")
    print("打开相机: model=%s  sn=%s" % (model_name, serial_number))
    return model_name, serial_number, device_manager.open_device_by_sn(serial_number)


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


def run_speed_test(camera, frame_count, interval_sec, csv_file_path):
    trigger_to_receive_ms = []
    trigger_period_ms = []
    receive_period_ms = []
    error_count = 0
    timeout_count = 0
    frame_id_jump_count = 0
    previous_trigger_ns = None
    previous_receive_ns = None
    previous_frame_id = None

    with open(csv_file_path, "w", newline="", encoding="utf-8-sig") as csv_file:
        writer = csv.writer(csv_file)
        writer.writerow([
            "index",
            "ok",
            "trigger_to_receive_ms",
            "trigger_period_ms",
            "receive_period_ms",
            "frame_id",
            "frame_id_jump",
            "camera_timestamp",
            "width",
            "height",
            "error",
        ])

        for index in range(frame_count):
            if interval_sec > 0 and index > 0:
                time.sleep(interval_sec)

            trigger_ns = time.perf_counter_ns()
            trigger_period = ""
            if previous_trigger_ns is not None:
                trigger_period = (trigger_ns - previous_trigger_ns) / 1_000_000.0
                trigger_period_ms.append(trigger_period)
            previous_trigger_ns = trigger_ns

            ok = False
            elapsed_ms = ""
            receive_period = ""
            frame_id = ""
            frame_id_jump = ""
            camera_timestamp = ""
            width = ""
            height = ""
            error = ""

            try:
                camera.TriggerSoftware.send_command()
                image = camera.data_stream[0].get_image(timeout=GET_IMAGE_TIMEOUT_MS)
                received_ns = time.perf_counter_ns()
                elapsed_ms = (received_ns - trigger_ns) / 1_000_000.0

                if previous_receive_ns is not None:
                    receive_period = (received_ns - previous_receive_ns) / 1_000_000.0
                    receive_period_ms.append(receive_period)
                previous_receive_ns = received_ns

                if image is None:
                    timeout_count += 1
                    error_count += 1
                    error = "get_image timeout"
                elif image.get_status() != gx.GxFrameStatusList.SUCCESS:
                    error_count += 1
                    frame_id = image.get_frame_id()
                    camera_timestamp = image.get_timestamp()
                    width = image.get_width()
                    height = image.get_height()
                    error = "incomplete frame status=%s" % image.get_status()
                else:
                    ok = True
                    frame_id = image.get_frame_id()
                    camera_timestamp = image.get_timestamp()
                    width = image.get_width()
                    height = image.get_height()
                    trigger_to_receive_ms.append(elapsed_ms)

                    if previous_frame_id is not None and frame_id != previous_frame_id + 1:
                        frame_id_jump = "%s->%s" % (previous_frame_id, frame_id)
                        frame_id_jump_count += 1
                    previous_frame_id = frame_id
            except Exception as exc:  # noqa: BLE001
                received_ns = time.perf_counter_ns()
                elapsed_ms = (received_ns - trigger_ns) / 1_000_000.0
                error_count += 1
                error = str(exc)

            writer.writerow([
                index + 1,
                ok,
                "%.6f" % elapsed_ms if elapsed_ms != "" else "",
                "%.6f" % trigger_period if trigger_period != "" else "",
                "%.6f" % receive_period if receive_period != "" else "",
                frame_id,
                frame_id_jump,
                camera_timestamp,
                width,
                height,
                error,
            ])

            if ok:
                print("[%04d] t2r=%.3f ms | frame_id=%s | size=%sx%s" % (
                    index + 1, elapsed_ms, frame_id, width, height))
            else:
                print("[%04d] ERROR t2r=%s ms | %s" % (
                    index + 1,
                    "%.3f" % elapsed_ms if elapsed_ms != "" else "",
                    error,
                ))

    effective_fps = 0.0
    if receive_period_ms:
        effective_fps = 1000.0 / statistics.mean(receive_period_ms)

    print("\n========== 单相机速度测试统计 ==========")
    print("有效帧数: %d/%d" % (len(trigger_to_receive_ms), frame_count))
    print("错误次数: %d, timeout 次数: %d, frame_id 跳变次数: %d" % (
        error_count, timeout_count, frame_id_jump_count))
    print_summary(trigger_to_receive_ms, "触发到程序收到图像耗时")
    print_summary(trigger_period_ms, "实际触发周期")
    print_summary(receive_period_ms, "实际收图周期")
    print("按收图周期估算有效 FPS: %.2f" % effective_fps)
    print("CSV 已保存: %s" % csv_file_path)
    print("========================================")


def main():
    args = parse_args()
    device_manager = gx.DeviceManager()
    camera = None

    try:
        model_name, serial_number, camera = open_camera(device_manager, args.model, args.sn)
        configure_camera(camera)
        camera.stream_on()
        try:
            camera.data_stream[0].flush_queue()
        except Exception as exc:  # noqa: BLE001
            print("[WARN] flush_queue 失败或不支持: %s" % exc)

        print("\n开始单相机速度测试：model=%s sn=%s" % (model_name, serial_number))
        print("测试轮数: %d, 收图后额外间隔: %.3f s, 曝光: %.1f us" % (
            args.frames, args.interval, EXPOSURE_TIME_US))
        print("说明：t2r = TriggerSoftware.send_command() 前后到 get_image 返回的程序侧耗时。\n")

        run_speed_test(camera, args.frames, args.interval, args.csv)
    finally:
        if camera is not None:
            try:
                camera.stream_off()
            except Exception:  # noqa: BLE001
                pass
            camera.close_device()


if __name__ == "__main__":
    main()