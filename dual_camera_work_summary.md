# 双大恒 USB3.0 双相机项目工作总结

生成日期：2026-07-10

本文档是当前 `f:\python_scripts` 工作区的整体阶段总结，覆盖标定、软触发采集、同步测试、60Hz/10ms 流水线、黄色小球检测和双目测量相关脚本。重点不是逐行解释代码，而是说明各脚本在整个工作链路中的角色、目前验证到的效果、主要瓶颈和推荐后续方向。

## 1. 项目目标

当前目标是使用两台大恒 USB3.0 工业相机构建双目视觉链路，为后续 10ms 周期任务提供黄色小球的位置/视差信息。

当前主要设备：

- `MER2-301-125U3C-S-CF40`，SN: `FCM21070830`
- `MER-301-125U3C`，SN: `NX0190080183`

当前依赖：

- Windows
- 大恒 Galaxy SDK / Galaxy Viewer
- 本目录内 `gxipy/` SDK 封装
- `opencv-python`
- `numpy`
- 虚拟环境：`f:\python_scripts\mechmind_wh\Scripts\python.exe`

## 2. 当前总体结论

- 60Hz 异步处理流水线是当前最稳的基础方案，12000 周期测试中采集和处理均无丢弃。
- 双相机 10ms 软触发流水线已经跑通，是在 60Hz 基础上的高频冲刺方案。
- 双相机软件触发同步可以做到约 `0.03ms ~ 0.05ms` 平均触发差。
- `oldest_first_overwrite` 是目前实测最适合实时性的 SDK buffer 策略。
- 黄色小球检测本身耗时较低，当前不是主要瓶颈。
- 全幅 3MP 双相机 100Hz 短测可以稳定，但 10000 帧长跑曾出现右相机滞后累积，说明全幅传输余量不足。
- 使用 `1600x1200 offset=(224,168)` 硬件 ROI 后，10000 帧长跑达到稳定状态，是当前推荐工程基线。
- `StreamTransferSize` / `StreamTransferNumberUrb` 在当前运行对象中未暴露，传参后未实际生效。
- 如果后续做真实 3D 解算，硬件 ROI 会改变像素坐标原点，必须处理 ROI offset。

## 3. 脚本地图

### 3.1 标定相关

| 脚本 | 角色 | 当前状态 |
| --- | --- | --- |
| `main.py` | 单相机内参标定，使用 BDB-5 非对称圆点板 | 单目标定主脚本 |
| `stereo.py` | 双目外参标定，加载两台相机内参后计算 `R/T/E/F` | 双目标定主脚本 |
| `paint.py` | 用 matplotlib 生成标定流程图 | 文档/说明辅助脚本 |

`main.py` 用于生成两台相机各自的内参文件，例如：

- `MER2-301-125U3C_calibration_bdb5.npz`
- `MER-301-125U3C_calibration_bdb5.npz`
- 对应 `.yaml` 文件

`stereo.py` 用于在内参基础上进行双目标定，输出：

- `stereo_extrinsics_bdb5.npz`
- `stereo_extrinsics_bdb5.yaml`

这些文件是后续立体校正、视差计算和 3D 重建的基础。

### 3.2 基础采集和软触发示例

| 脚本 | 角色 | 当前状态 |
| --- | --- | --- |
| `Soft_Trigger.py` | 单相机软触发实时显示示例 | 基础连通性/显示验证 |
| `single_camera_speed_test.py` | 单相机软触发速度测试 | 用于拆分单相机能力 |
| `dual_camera_sync_test.py` | 双相机软触发/连续采集同步测试，支持 `raw_dq` | 当前同步测试主脚本 |
| `littlegood.py` | 早期双相机软触发同步测试，使用 `get_image` | 历史/参考脚本 |
| `two.py` | 早期双相机软触发同步测试变体 | 历史/参考脚本 |

这些脚本主要用于验证相机能否正常打开、触发、显示，以及单相机和双相机链路的基础能力。

### 3.3 性能流水线脚本

| 脚本 | 角色 | 当前状态 |
| --- | --- | --- |
| `dual_camera_15ms_pipeline.py` | 60Hz 软触发 + 异步处理流水线，文件名保留 `15ms` | 异步结构参考 |
| `dual_camera_10ms_pipeline.py` | 当前 100Hz / 10ms 双相机主测试流水线 | 当前主力脚本 |

`dual_camera_15ms_pipeline.py` 当前默认是 60Hz，不只是历史脚本。它代表当前更稳的基础方案：采集主循环按固定周期触发，两台相机工作线程取图，处理线程异步做黄色检测和结果整理。它同时也是以后把 10ms 管线改成异步视觉处理的结构参考。

`dual_camera_10ms_pipeline.py` 是当前最重要的性能验证脚本，已包含：

- 绝对时间表 10ms 触发调度。
- 两台相机独立触发线程。
- 两台相机独立 `raw_dq` 取图线程。
- 按 `frame_id` 配对左右图。
- 黄色小球检测。
- `oldest_first_overwrite` buffer 策略。
- 可选硬件 ROI。
- 检测耗时、SDK buffer 持有耗时、帧年龄等统计。

### 3.4 双目测量与目标检测

| 脚本 | 角色 | 当前状态 |
| --- | --- | --- |
| `measure_blue_ball.py` | 加载双目标定结果，实时检测黄色圆形目标并计算 3D 坐标 | 可视化/3D 测量验证 |

说明：文件名仍是 `blue_ball`，但当前阈值和逻辑实际是黄色目标检测。该脚本更适合验证标定、立体校正和 3D 显示，不是 100Hz 性能主脚本。

### 3.5 其他脚本和目录

| 项目 | 说明 |
| --- | --- |
| `gxipy/` | 大恒 Galaxy Python SDK 封装，不作为业务脚本逐个总结 |
| `test.py` | 简单 Python 函数测试占位脚本 |
| `*.csv` | 各轮测试输出数据 |
| `*.npz` / `*.yaml` | 单目/双目标定结果和参数文件 |

## 4. 当前推荐主流程

```text
单目标定 main.py
    -> 生成两台相机内参
双目标定 stereo.py
    -> 生成 stereo_extrinsics_bdb5.npz / yaml
基础同步测试 dual_camera_sync_test.py / single_camera_speed_test.py
    -> 判断单相机和双相机链路能力
60Hz 异步管线 dual_camera_15ms_pipeline.py
    -> 参考异步采集/处理结构
10ms 管线 dual_camera_10ms_pipeline.py
    -> 当前 100Hz 黄色小球检测主方案
measure_blue_ball.py
    -> 验证双目校正和 3D 测量显示
```

当前实际推进重点已经从“能不能采集”转向两条线并行：一条是 60Hz 基础稳定方案，另一条是 10ms / 100Hz 极限冲刺方案。

## 5. 60Hz 基础方案当前状态

`dual_camera_15ms_pipeline.py` 文件名保留了 `15ms`，但当前默认周期是：

```python
PERIOD_SEC = 1.0 / 60.0
```

该脚本的价值在于提供一个更稳、更有余量的采集与处理分离结构：

- 主循环按绝对 60Hz 时间表运行。
- 两台相机工作线程同步释放软触发并取图。
- 处理线程异步处理上一周期图像/元数据。
- 支持 `raw_dq` 和 `get_image` 两种取图方式。
- 支持黄色圆检测，参数仍兼容旧的 `--detect-blue-circle` / `--blue-*` 命令别名。
- 输出采集 CSV 和处理 CSV。

当前 60Hz 数据文件：

- `dual_camera_60hz_acquisition.csv`
- `dual_camera_60hz_processing.csv`

从现有 12000 周期数据看，60Hz 基础方案非常稳定：

| 指标 | 结果 |
| --- | --- |
| 有效采集周期 | 12000 / 12000 |
| 处理完成周期 | 12000 / 12000 |
| 处理队列丢弃 | 0 |
| 实际周期 | avg 16.667ms, p99 17.175ms |
| 双相机收图总耗时 | avg 13.951ms, p99 14.284ms |
| overrun | p99 0ms，最大 12.411ms |
| 软触发发送时间差 | avg 0.040ms, p99 0.095ms |
| 程序收到图像时间差 | avg 0.129ms, p99 0.315ms |
| MER2 触发到收图 | avg 13.754ms, p99 14.026ms |
| MER 触发到收图 | avg 13.753ms, p99 14.033ms |
| 处理耗时 | avg 1.529ms, p99 2.223ms |
| 处理队列延迟 | avg 0.060ms, p99 0.260ms |

结论：60Hz 是当前最稳的基础能力验证。它比 10ms 方案留有更多周期余量，适合作为基础视觉链路、长期稳定测试和异步处理结构参考。

同目录中还保留了 `dual_camera_15ms_acquisition.csv` / `dual_camera_15ms_processing.csv`，对应约 15ms 周期、12000 周期测试：

| 指标 | 结果 |
| --- | --- |
| 有效采集周期 | 12000 / 12000 |
| 处理队列丢弃 | 0 |
| 实际周期 | avg 15.000ms, p99 15.615ms |
| 双相机收图总耗时 | avg 13.723ms, p99 14.073ms |
| 软触发发送时间差 | avg 0.053ms, p99 0.132ms |
| 程序收到图像时间差 | avg 0.157ms, p99 0.410ms |
| 处理耗时 | avg 1.699ms, p99 2.349ms |

这个结果说明 15ms 左右周期也有较好稳定性，但余量已经明显小于 60Hz；10ms 则属于进一步压榨链路的冲刺方案。

## 6. 10ms 管线当前状态

`dual_camera_10ms_pipeline.py` 的当前关键默认值：

```python
PERIOD_SEC = 0.010
TEST_FRAME_COUNT = 3000
EXPOSURE_TIME_US = 5000.0
GAIN_DB = 23.0
ACQ_BUFFER_NUM = 3
STREAM_BUFFER_MODE = "oldest_first_overwrite"
YELLOW_SCALE = 0.25
YELLOW_MIN_AREA = 20.0
YELLOW_ROI_SIZE = 400
```

已完成的重要改动：

- 修复 `try_get_feature()` 返回 `None` 的错误。
- 修复 `frame_id` 与 `trigger_index` 对齐逻辑，避免缺帧后统计整体错位。
- 默认 buffer 策略改为 `oldest_first_overwrite`。
- 黄色检测缩放从 `0.5` 降到 `0.25`，并配套降低最小面积阈值。
- 增加硬件 ROI 参数：`--camera-roi WIDTH HEIGHT OFFSET_X OFFSET_Y`。
- 增加 `yellow_detect_ms` 和 `buffer_hold_after_receive_ms` 统计。
- 增加黄色检测成功率、视差、中心 Y、平均半径统计。
- 增加 USB stream 参数入口，但当前运行对象未暴露对应 feature。

## 7. 10ms 关键测试结果

### 7.1 全幅 3000 周期，开启黄色检测

命令：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:/python_scripts/dual_camera_10ms_pipeline.py --frames 3000 --detect-yellow-circle --stream-buffer-mode oldest_first_overwrite --progress-every 1000
```

结果摘要：

| 指标 | 结果 |
| --- | --- |
| 配对数 | 3000 / 3000 |
| frame_id 区间缺失 | 0 |
| 实际触发周期 | avg 10.000ms, std 0.232ms |
| 软触发发送时间差 | avg 0.041ms |
| 配对帧收到时间差 | avg 0.138ms, max 0.499ms |
| MER2 触发到收图 | avg 11.922ms |
| MER 触发到收图 | avg 11.991ms |
| 帧年龄 | 约 1.19 cycles |
| 双目黄色检测成功率 | 100.0% |

结论：全幅短测非常稳定，适合调试完整视野和短时间验证。

### 7.2 全幅 10000 周期，开启黄色检测

结果曾出现：

| 指标 | 现象 |
| --- | --- |
| 配对数 | 约 9997 / 10000 |
| pair_receive_delta | 中后段可接近 10ms 级别 |
| MER2 帧年龄后段 | 约 3.3 cycles |
| MER 帧年龄后段 | 约 4.3 cycles |
| 黄色检测成功率 | 约 99.8% |

结论：全幅长跑会出现传输/排队滞后累积，右相机更明显。黄色检测耗时不高，因此主要瓶颈不是 OpenCV 检测，而是全幅双相机传输余量不足。

### 7.3 USB stream 参数测试

尝试命令：

```powershell
--stream-transfer-size 1048576 --stream-transfer-urb 64
```

运行时出现：

```text
当前 gxipy 对象未暴露 StreamTransferSize，跳过设置。
当前 gxipy 对象未暴露 StreamTransferNumberUrb，跳过设置。
```

结论：当前环境下该参数没有实际生效，暂不作为主要优化路线。

### 7.4 `1600x1200` 硬件 ROI，10000 周期，开启黄色检测

推荐命令：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:/python_scripts/dual_camera_10ms_pipeline.py --frames 10000 --detect-yellow-circle --stream-buffer-mode oldest_first_overwrite --progress-every 1000 --camera-roi 1600 1200 224 168
```

结果摘要：

| 指标 | 结果 |
| --- | --- |
| 配对数 | 10000 / 10000 |
| frame_id 区间缺失 | 0 |
| 实际触发周期 | avg 10.000ms, std 0.238ms |
| 软触发发送时间差 | avg 0.038ms |
| 配对帧收到时间差 | avg 0.151ms, max 0.830ms |
| MER2 触发到收图 | avg 11.890ms |
| MER 触发到收图 | avg 11.970ms |
| 帧年龄 | 约 1.19 cycles |
| 双目黄色检测成功率 | 100.0% |

结论：这是目前最好的长周期结果。硬件 ROI 明显降低了 USB 传输压力，10000 帧下没有出现全幅长跑的延迟累积。

## 8. 当前瓶颈判断

当前主要瓶颈出现在 10ms / 100Hz 全幅双相机冲刺方案中，本质是全幅双 3MP 100Hz 传输余量不足。Bayer8 情况下，全幅传输量大约为：

```text
约 3 MB/frame * 100 fps * 2 cameras = 约 600 MB/s 原始图像流
```

USB3.0 理论带宽看似足够，但实际还受到 Host Controller 共享、驱动调度、SDK buffer、Windows 非实时调度和内存访问等影响。60Hz 数据说明链路基础能力稳定；全幅 100Hz 长跑中右相机逐渐滞后，说明问题来自高频全幅场景下工程余量不足。

黄色检测当前不是主要瓶颈：

- 黄色检测平均约 `0.7ms ~ 1.2ms`。
- SDK buffer 收图后持有时间通常约 `1ms`。
- ROI 长跑中同样开启黄色检测，仍能 10000 帧稳定运行。

## 9. 硬件 ROI 与坐标系

当前最推荐的传输优化方式是固定硬件 ROI，而不是每帧动态硬件 ROI。

推荐配置：

```text
1600x1200 offset=(224,168)
```

原因：

- 硬件 ROI 会真实减少 USB 传输数据量。
- 固定 ROI 不会频繁扰动相机流状态。
- 当前 10000 帧长跑已经验证稳定。

注意：硬件 ROI 会改变图像坐标原点。后续如果要做真实双目 3D 解算，应区分：

```text
yellow_cx_roi / yellow_cy_roi
yellow_cx_full = yellow_cx_roi + roi_offset_x
yellow_cy_full = yellow_cy_roi + roi_offset_y
```

如果左右相机 ROI offset 相同，水平视差数值不受共同 offset 影响；但立体校正、3D 重建和控制输出仍应明确坐标系。

不建议每帧动态修改硬件 ROI，原因是可能造成 stream 状态扰动、frame_id 跳变、buffer flush、延迟尖峰，并且目标跑出 ROI 后无法从全幅找回。

## 10. 对后续环节的建议

60Hz 方案是当前基础稳定方案，10ms 方案是高频冲刺方案。无论采用哪一档，视觉结果都不是零延迟。当前 10ms ROI 长跑下典型数据年龄约为：

```text
trigger_to_receive avg ≈ 11.9ms
frame_age_cycles avg ≈ 1.19 cycles
```

如果后续环节必须 10ms 周期运行，建议采用“每 10ms 读取最新已完成视觉结果”，而不是阻塞等待当前周期图像处理完成。如果后续对延迟和稳定性要求更高，60Hz 基础方案可以作为保守版本，10ms ROI 方案作为高频版本继续验证。

推荐每个视觉结果携带：

- `frame_id`
- `trigger_send_ns`
- `receive_ns`
- `vision_done_ns`
- `age_ms`
- 左右检测成功标志
- 左右圆心 ROI 坐标和全幅坐标
- 视差
- ROI offset

这样后续环节可以明确知道自己使用的是多旧的数据。

## 11. 当前推荐运行方式

### 60Hz 基础稳定方案

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:/python_scripts/dual_camera_15ms_pipeline.py -n 12000 --detect-yellow-circle --progress-every 1000
```

该命令运行当前默认 60Hz 周期，适合验证基础稳定性、异步处理结构和长期运行可靠性。

如果需要使用旧别名，也可以写成：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:/python_scripts/dual_camera_15ms_pipeline.py -n 12000 --detect-blue-circle --blue-roi-size 400 --progress-every 1000
```

### 15ms 中间档测试

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:/python_scripts/dual_camera_15ms_pipeline.py -n 12000 -p 0.015 --detect-yellow-circle --progress-every 1000
```

15ms 介于 60Hz 和 10ms 之间，适合观察周期压缩后余量变化。

### 10ms 长周期稳定测试/工程推荐

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:/python_scripts/dual_camera_10ms_pipeline.py --frames 10000 --detect-yellow-circle --stream-buffer-mode oldest_first_overwrite --progress-every 1000 --camera-roi 1600 1200 224 168
```

推荐观察：

- `配对数` 是否等于触发数。
- `frame_id 区间缺失` 是否为 0。
- `配对帧程序收到时间差 avg/max` 是否保持低位。
- `frame_age_cycles` 是否稳定在约 1.2 cycles。
- `黄色检测成功率` 是否接近 100%。

### 10ms 全幅短时间调试

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:/python_scripts/dual_camera_10ms_pipeline.py --frames 3000 --detect-yellow-circle --stream-buffer-mode oldest_first_overwrite --progress-every 1000
```

适用于观察完整视野、确认黄色小球运动范围和调试检测阈值。

### 标定与测量验证

单目标定：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:\python_scripts\main.py
```

双目标定：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:\python_scripts\stereo.py
```

双目测量显示：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:\python_scripts\measure_blue_ball.py --fps 60 --npz stereo_extrinsics_bdb5.npz
```

## 12. 后续优先事项

高优先级：

1. 在 `dual_camera_10ms_pipeline.py` 中补充 ROI 坐标和全幅坐标双输出。
2. 使用 `1600x1200` ROI 继续做更长周期测试，例如 30000 或 60000 帧。
3. 检查两台相机是否挂在不同 USB Host Controller 上。
4. 将 10ms 管线输出整理成后续控制模块可直接消费的数据结构。

中优先级：

1. 为 CSV 或离线分析增加 p50/p90/p99 统计。
2. 评估硬件触发，提升曝光同步确定性。
3. 如果后续处理变重，再参考 `dual_camera_15ms_pipeline.py` 将检测从取图线程拆到后级处理线程。

暂缓：

1. 每帧动态修改硬件 ROI。
2. 继续调当前未生效的 USB stream 参数。
3. 在没有数据证明必要前大幅重构 10ms 管线。

## 13. 当前阶段结论

当前工作已经完成从单相机标定、双目标定、软触发同步测试、60Hz 基础异步流水线，到 10ms 双相机黄色小球检测流水线的完整闭环验证。

60Hz 方案的意义是提供基础稳定能力：12000 周期采集和处理均完整，收图同步和处理队列都很稳。

10ms 方案的意义是冲击 100Hz 高频视觉输入。它在全幅短测中表现很好，但全幅长跑会暴露传输余量不足；加入 `1600x1200` 硬件 ROI 后，10000 帧测试达到稳定。

目前最可靠的 10ms 工程基线是：

```text
脚本：dual_camera_10ms_pipeline.py
周期：10ms / 100Hz
曝光：5ms
SDK buffer：oldest_first_overwrite
采集 buffer：3
黄色检测：开启
检测 scale：0.25
硬件 ROI：1600x1200 offset=(224,168)
```

该配置在 10000 帧测试中达到：

```text
配对数：10000/10000
frame_id 区间缺失：0
左右收图差：avg 约 0.15ms
trigger_to_receive：avg 约 11.9ms
frame_age：avg 约 1.19 cycles
双目黄色检测成功率：100%
```

这说明当前系统在固定硬件 ROI 下已经具备较好的 100Hz 视觉输入能力，可以继续向后续 10ms 控制/计算环节对接。
