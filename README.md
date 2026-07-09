# Python Scripts Workspace

这个目录主要用于大恒 USB3.0 双相机采集、标定、同步测试、蓝色圆形目标检测与双目测量。当前主要相机型号为：

- `MER2-301-125U3C`
- `MER-301-125U3C`

依赖环境：

- Windows
- 大恒 Galaxy SDK / Galaxy Viewer
- 本目录内 `gxipy/` Python SDK 封装
- `opencv-python`
- `numpy`

推荐使用虚拟环境运行：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe <script.py>
```

## 推荐主流程

### 1. 单目标定：`main.py`

用途：对单台大恒 USB3.0 相机使用 BDB-5 非对称圆点标定板进行内参标定。

标定板参数：

- BDB-5
- 5 行 x 8 逻辑列
- 实际每行 4 个圆点，共 20 点
- 间距 20 mm

主要功能：

- 只枚举 USB3.0/U3V 相机
- 软件触发采图
- BDB-5 非对称圆点阵检测
- 按键保存有效样本
- 从第 12 张开始临时标定并输出内参收敛趋势
- 保存相机内参结果

常用运行：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:\python_scripts\main.py
```

按键：

- `s`：检测并保存当前有效样本
- `d`：删除最后一张样本
- `k`：计算并保存标定结果
- `q` / `ESC`：退出

典型输出文件：

- `MER2-301-125U3C_calibration_bdb5.npz`
- `MER-301-125U3C_calibration_bdb5.npz`
- 对应 `.yaml` 文件

### 2. 双目标定：`stereo.py`

用途：在两台相机已经完成单目标定后，使用 BDB-5 标定板进行双目外参标定。

主要功能：

- 同时打开 `MER2-301-125U3C` 与 `MER-301-125U3C`
- 加载左右相机内参
- 同步软触发采集左右图
- 检测左右 BDB-5 圆点阵
- 保存有效双目标定样本
- 临时 stereoCalibrate 评估 R/T 收敛
- 计算并保存双目外参
- 可切换极线校正视图检查标定质量

常用运行：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:\python_scripts\stereo.py
```

按键：

- `s`：保存一对有效样本
- `d`：撤销最后一对样本
- `k`：执行最终双目标定
- `r`：切换极线校正视图
- `q` / `ESC`：退出

典型输出文件：

- `stereo_extrinsics_bdb5.npz`
- `stereo_extrinsics_bdb5.yaml`

### 3. 双目蓝色目标测量：`measure_blue_ball.py`

用途：加载双目标定结果，对左右图像中的蓝色圆形目标进行检测，并通过双目几何计算 3D 坐标和距离。

主要功能：

- 加载 `stereo_extrinsics_bdb5.npz`
- 软触发同步采集左右图
- 立体校正
- HSV 蓝色分割
- 蓝色圆心检测
- ROI 跟踪：上一帧检测成功后，下一帧优先使用 400x400 ROI；跟丢后自动回到全图检测
- 利用 `Q` 矩阵从视差恢复 3D 坐标
- 实时显示左右图和检测结果

常用运行：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:\python_scripts\measure_blue_ball.py
```

可选参数：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:\python_scripts\measure_blue_ball.py --fps 60 --npz stereo_extrinsics_bdb5.npz
```

## 同步与性能测试脚本

### `dual_camera_sync_test.py`

用途：双相机同步采集测试脚本，用于量化软触发或连续采集模式下的时间差。

主要功能：

- 支持软触发同步测试
- 支持连续采集最近邻配对测试
- 支持 `get_image` 与底层 `raw_dq` 两种取图方法
- 记录每轮：
  - 两台软触发发送时间差
  - 两台程序收到图像时间差
  - 每台触发到收到图像耗时
  - frame_id / timestamp
  - 错误和缺失统计
- 输出 CSV

常用软触发测试：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:\python_scripts\dual_camera_sync_test.py -n 1000 -i 0.01 --method raw_dq
```

连续采集测试：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:\python_scripts\dual_camera_sync_test.py --mode continuous -n 5000 --method raw_dq
```

说明：

- `raw_dq` 使用底层 `GXDQBuf/GXQBuf` 读取帧元数据，避免 `get_image()` 的额外图像拷贝。
- 连续采集模式使用主机收到时间最近邻配对，不代表真实曝光同步。
- 真实严格同步仍建议使用硬件触发。

### `single_camera_speed_test.py`

用途：单台相机软触发速度测试，用于判断单相机在当前曝光、分辨率、USB 链路下的极限采集能力。

主要功能：

- 选择单台相机，默认按型号前缀
- 循环软触发采集
- 统计 `TriggerSoftware.send_command()` 到 `get_image()` 返回的耗时
- 统计实际触发周期、收图周期、有效 FPS、frame_id 连续性
- 输出 CSV

常用运行：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:\python_scripts\single_camera_speed_test.py -n 1000 --model MER2-301-125U3C
```

按 SN 指定：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:\python_scripts\single_camera_speed_test.py --sn FCM21070830
```

### `dual_camera_15ms_pipeline.py`

用途：当前推荐的双相机 60Hz 软触发采集 + 异步处理流水线脚本。

虽然文件名保留了 `15ms`，当前默认周期已经改为 60Hz：

```python
PERIOD_SEC = 1.0 / 60.0
```

主要功能：

- 以绝对时间表运行 60Hz 周期
- 同步释放两台相机软触发
- 使用 `raw_dq` 获取 SDK buffer
- 支持蓝色圆形 ROI 检测
- 处理线程执行蓝色检测及圆心后处理
- 记录采集主循环耗时、overrun、两台触发/收图时间差
- 记录处理耗时、队列延迟、蓝色目标检测结果
- 输出采集 CSV 与处理 CSV

常用运行：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:\python_scripts\dual_camera_15ms_pipeline.py -n 12000 --detect-blue-circle --blue-roi-size 400 --progress-every 1000
```

关闭中途进度打印：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:\python_scripts\dual_camera_15ms_pipeline.py -n 12000 --detect-blue-circle --blue-roi-size 400 --progress-every 0
```

临时改回 15ms 周期：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:\python_scripts\dual_camera_15ms_pipeline.py -n 12000 -p 0.015 --detect-blue-circle --blue-roi-size 400
```

输出文件：

- `dual_camera_60hz_acquisition.csv`
- `dual_camera_60hz_processing.csv`

重点字段：

- `actual_cycle_period_ms`：相邻两轮采集启动间隔
- `pair_total_latency_ms`：本轮从触发前到双相机都收到图像的耗时
- `overrun_ms`：超过当前周期的超时量
- `trigger_delta_ms`：两台相机软触发发送时间差
- `receive_delta_ms`：两台图像到达程序时间差
- `process_ms`：处理线程本轮耗时
- `image_stage_ms_before_qbuf`：归还 SDK buffer 前的图像处理阶段耗时
- `post_buffer_process_ms`：归还 SDK buffer 后的非图像处理耗时
- `*_blue_cx / *_blue_cy / *_blue_radius`：蓝色圆检测结果

## 采集与显示示例

### `Soft_Trigger.py`

用途：单台大恒相机软触发实时显示示例。

主要功能：

- 枚举 USB3.0 相机
- 配置软触发
- 按固定 FPS 软触发采图
- 实时显示图像
- 按 `q` / `ESC` 退出

常用运行：

```powershell
& f:\python_scripts\mechmind_wh\Scripts\python.exe f:\python_scripts\Soft_Trigger.py
```

注意：

- 当前主要用于调试相机曝光、增益和画面显示。
- 如果要测速，不建议用它，因为显示和颜色转换会影响性能。

## 旧版/实验脚本

### `littlegood.py`

用途：早期双相机软触发同步测试版本。

特点：

- 使用 `get_image()` 高级接口
- 通过 Barrier 同步两台软触发
- 统计触发/收图时间差

当前建议：

- 保留作历史参考。
- 新测试优先使用 `dual_camera_sync_test.py`。

### `two.py`

用途：早期双相机软触发同步测试版本，逻辑接近旧版 `dual_camera_sync_test.py`。

当前建议：

- 保留作历史参考。
- 新测试优先使用 `dual_camera_sync_test.py` 或 `dual_camera_15ms_pipeline.py`。

### `test.py`

用途：简单 Python 函数测试示例，仅包含 `add()` 和断言测试。

当前建议：

- 与相机项目无直接关系，可作为 Python 环境冒烟测试。

## SDK 目录

### `gxipy/`

大恒 Galaxy SDK 的 Python 封装目录。

常用模块：

- `DeviceManager.py`：设备枚举和打开
- `Device.py`：相机设备对象和 feature 封装
- `DataStream.py`：图像流、`get_image()`、`dq_buf()`、`q_buf()` 等接口
- `gxwrapper.py`：底层 C SDK 函数和结构体封装
- `gxidef.py`：枚举常量，如像素格式、触发源、开关状态
- `ImageProc.py`：RawImage/RGBImage 等图像对象和转换

注意：

- 该目录是 SDK 封装，不建议随意改动。
- 本项目中为了兼容 numpy 2.x，曾对 `DeviceManager.py` 的 `numpy.compat.long` 导入做过兼容修复。

## 标定结果与数据文件

当前目录中常见 `.npz` 标定结果：

- `MER2-301-125U3C_calibration_bdb5.npz`：MER2 单目内参
- `MER-301-125U3C_calibration_bdb5.npz`：MER 单目内参
- `stereo_extrinsics_bdb5.npz`：双目外参和校正参数
- `camera_calibration1_bdb5.npz`：历史/实验单目标定结果

常见 CSV 输出：

- `dual_camera_sync_results.csv`
- `dual_camera_60hz_acquisition.csv`
- `dual_camera_60hz_processing.csv`
- `single_camera_speed_results.csv`

## 常见问题

### 相机打开失败：The device has been open

说明相机已被其他程序占用，常见为 Galaxy Viewer。

处理方式：

- 关闭 Galaxy Viewer
- 确认没有其他 Python 脚本仍占用相机
- 重新运行脚本

### 100 FPS 下某台相机掉队

现象：

- `receive_delta_ms` 线性变大
- 某台相机 `get_image timeout` 或 `missing image`

通常原因：

- 全分辨率 3MP 双相机 USB 带宽压力过大
- 某台相机所在 USB 控制器/链路吞吐不足
- Python + SDK 高级接口无法跟上高频

建议：

- 使用 `raw_dq`
- 降低 ROI / 分辨率
- 确保 Bayer8 / Mono8，不要 RGB8
- 两台相机分到不同 USB3 控制器
- 使用硬触发做严格同步

### 60Hz 周期不是严格 16.6667ms

Windows + Python 的 `sleep()` 和线程调度不是实时系统。当前脚本使用绝对时间表，短期会有 jitter，但不会明显累计漂移。运动估计建议使用实际时间戳/实际 `dt`，不要假设每帧都严格是 `1/60` 秒。
