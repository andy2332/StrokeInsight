# StrokeInsight 中文说明

StrokeInsight 是一个基于 `ESP32-S3 + MPU6050 + SD 卡 + WS2812` 的出杆动作采集与分析项目。

项目当前目标是围绕推杆动作完成以下能力：

- 采集 `ax ay az gx gy gz`
- 识别出杆动作范围
- 记录每次出杆数据
- 分析出杆速度
- 判断出杆是否直
- 为出杆习惯矫正提供数据基础

## 当前功能

- 单击按键开始录制
- 连续双击按键停止录制
- 开始录制时 `WS2812` 亮蓝灯
- 停止录制时 `WS2812` 熄灭
- 上电自动执行 `RGB` 自检
- 串口输出 `VOFA+` 可视化数据
- 数据写入 `SD` 卡
- 每次录制结束后，自动生成出杆范围识别结果文件

## 硬件组成

- 主控：`ESP32-S3`
- 传感器：`MPU6050`
- 存储：`Micro SD`
- 指示灯：板载 `WS2812 RGB`
- 按键：一端接 `GPIO20`，另一端接 `GND`

## 当前默认引脚

### SDMMC

- `CMD -> GPIO35`
- `CLK -> GPIO36`
- `D0 -> GPIO37`
- `D1 -> GPIO38`
- `D2 -> GPIO33`
- `D3 -> GPIO34`

### MPU6050

- `SDA -> GPIO8`
- `SCL -> GPIO9`
- `AD0 -> GND`
- `VCC -> 3.3V`
- `GND -> GND`

### 按键

- `GPIO20 -> 按键 -> GND`

程序内启用内部上拉，按下为低电平，松开为高电平。

### WS2812

- `WS2812 data -> GPIO48`

## WS2812 指示逻辑

- 上电自检：红 -> 绿 -> 蓝 -> 灭
- 录制中：亮蓝灯
- 停止录制：熄灭

如果灯不亮，优先检查：

- `sdkconfig` 中 `WS2812 data GPIO number` 是否为 `48`
- 当前目标是否为 `esp32s3`
- 板载灯是否已通过单独 `RMT WS2812` demo 验证

## 录制逻辑

### 按键控制

- 单击一次：开始录制
- 连续双击：停止录制

### 文件编号

程序上电后会先扫描 `SD` 卡中已有的编号文件：

```text
0001.csv
0002.csv
0003.csv
```

然后创建一个占位文件，真实录制从下一个编号开始。

例如：

```text
已有 0001.csv ~ 0005.csv
上电后创建占位 0006.csv
第一次真实录制写入 0007.csv
```

### 数据文件格式

数据文件首行为表头：

```text
ax,ay,az,gx,gy,gz
```

后续每一行为一帧数据：

```text
0.012,-0.031,0.998,1.527,-0.412,0.076
```

含义：

- `ax ay az` 单位为 `g`
- `gx gy gz` 单位为 `dps`

## VOFA+ 输出格式

串口输出为：

```text
d:ax,ay,az,gx,gy,gz
```

例如：

```text
d:0.012,-0.031,0.998,1.527,-0.412,0.076
```

可以直接用于 `VOFA+` 观察动作波形。

## 出杆范围识别

每次录制结束后，会生成一个范围识别文件：

```text
0007.csv.range.txt
```

示例内容：

```text
range_found=1
start_sample=52
end_sample=93
peak_sample=81
peak_gyro_mag_dps=429.031
```

含义：

- `range_found=1`：识别到有效出杆
- `start_sample`：出杆开始采样点
- `end_sample`：出杆结束采样点
- `peak_sample`：角速度峰值采样点
- `peak_gyro_mag_dps`：角速度合量峰值

## 当前识别算法

当前使用的是基于角速度合量的轻量级状态机：

- 连续 `3` 个采样点 `|gyro| >= 80 dps` 判定开始
- 连续 `5` 个采样点 `|gyro| <= 40 dps` 判定结束

其中：

```text
|gyro| = sqrt(gx^2 + gy^2 + gz^2)
```

该算法的目的是先把出杆范围找准，后续再继续扩展：

- 出杆速度估计
- 杆头轨迹分析
- 是否直线出杆
- 习惯矫正指标

## 编译与烧录

在项目目录下执行：

```sh
idf.py set-target esp32s3
idf.py build
idf.py -p PORT flash monitor
```

如果已经配置过目标，一般执行：

```sh
idf.py build flash monitor
```

## menuconfig 配置路径

主要配置项位于：

```text
SD/MMC Example Configuration
```

可以调整：

- SDMMC 引脚
- SDMMC 总线宽度
- MPU6050 I2C 引脚
- MPU6050 I2C 地址
- WS2812 数据引脚

## 当前已知情况

- 当前已可以稳定采集多次出杆数据
- 已可自动识别主要出杆范围
- 部分录制中出现传感器量程打满

这意味着后续如果要更准确分析：

- 出杆峰值速度
- 是否直线出杆
- 左右偏摆程度

还需要继续优化：

- MPU6050 量程设置
- 传感器安装姿态标定
- 采样频率与滤波策略

## 建议的后续工作

1. 增加出杆速度估计算法
2. 增加“是否直”的评价指标
3. 增加每次动作评分
4. 增加动作矫正建议
5. 将特征数据统一输出成结构化结果

## 目录结构

```text
StrokeInsight/
├── components/
├── data/
├── main/
│   ├── sd_card_example_main.c
│   ├── led_strip_encoder.c
│   └── led_strip_encoder.h
├── sdkconfig
├── sdkconfig.defaults
├── README.md
└── README_zh.md
```
