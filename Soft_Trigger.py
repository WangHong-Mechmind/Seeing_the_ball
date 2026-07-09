#!/usr/bin/python
# -*- coding:utf-8 -*-
"""
大恒（Daheng / Galaxy）相机高频软触发采集并实时显示示例。

流程：
    1. 枚举并打开第一台相机；
    2. 配置为连续采集 + 软触发（TriggerSource = Software）；
    3. 开流后循环执行「发送软触发 -> 取图 -> 显示」；
    4. 窗口中按 q 或 ESC 退出。

依赖：gxipy(随附于本工程)、numpy、opencv-python。
"""

import time

try:
    import msvcrt
except ImportError:
    msvcrt = None

import cv2
import numpy as np

import gxipy as gx

# ------------------------- 可调参数 -------------------------
EXPOSURE_TIME_US = 1000.0      # 曝光时间(微秒)，越小可达到的触发频率越高
GAIN_DB = 24.0                  # 增益(dB)
GET_IMAGE_TIMEOUT_MS = 1000    # 取图超时(毫秒)
ACQ_BUFFER_NUM = 5             # 采集缓冲区数量
TARGET_FPS = 25.0              # 软触发目标帧率
STOP_KEY = "q"                 # 按这个键中断采集
WINDOW_NAME = "Daheng Software Trigger (press q/ESC to quit)"
# ----------------------------------------------------------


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


def should_stop():
    """检测 OpenCV 窗口或终端中的退出按键。"""
    key = cv2.waitKey(1) & 0xFF
    if key == 27:
        return True
    if key != 255 and chr(key).lower() == STOP_KEY.lower():
        return True

    if msvcrt is None:
        return False

    while msvcrt.kbhit():
        char = msvcrt.getwch()
        if char in ("\x00", "\xe0"):
            if msvcrt.kbhit():
                msvcrt.getwch()
            continue
        if char == "\x1b" or char.lower() == STOP_KEY.lower():
            return True

    return False


def main():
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

    target = dev_info_list[0]
    print("打开: model=%s  sn=%s" % (target.get("model_name"), target.get("sn")))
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
        print("开始采集，目标 %.1f FPS，按 %s 或 ESC 中断。" % (TARGET_FPS, STOP_KEY))

        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)

        frame_count = 0
        fail_count = 0
        fps = 0.0
        t_start = time.time()
        next_trigger_time = time.perf_counter()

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
                # 短暂让出 CPU，避免空转
                if should_stop():
                    break
                continue

            frame_count += 1

            # 每 25 帧刷新一次 FPS 统计
            if frame_count % 25 == 0:
                now = time.time()
                fps = 25.0 / (now - t_start) if now > t_start else 0.0
                t_start = now

            # 叠加 FPS 文本
            display = image if image.ndim == 3 else cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
            cv2.putText(display, "FPS: %.1f  Frame: %d" % (fps, frame_count),
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

            cv2.imshow(WINDOW_NAME, display)

            if should_stop():
                break

        print("采集结束，共取得 %d 帧，失败 %d 次。" % (frame_count, fail_count))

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
