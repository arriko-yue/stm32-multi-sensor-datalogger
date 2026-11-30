# STM32 多传感器数据记录仪 (DShanMCU-103)

基于 **STM32F103C8T6 + FreeRTOS** 的多传感器数据记录仪：实时采集板载传感器数据，屏幕分页显示，本地 Flash 环形存储，并可通过串口一键导出 CSV 到电脑分析。

> 开发板：韦东山 DShanMCU-103（STM32F103C8T6，64KB Flash / 20KB RAM）

---

## 功能特性

| 功能 | 说明 |
|---|---|
| 多传感器采集 | DHT11 温湿度、MPU6050 六轴姿态、HC-SR04 超声波测距、光敏（ADC） |
| 分页显示 | OLED 128×64，4 页：环境数据 / 姿态角度 / 距离 / 系统信息 |
| 数据记录 | 写入 W25Q64（SPI Flash），**环形存储**，写满自动覆盖最旧数据 |
| 数据完整性 | 帧头 + 校验和，脏数据自动跳过；擦除失败可检测并告警 |
| 采样可调 | 1 / 2 / 5 / 10 秒，遥控器实时切换 |
| 数据导出 | 串口 115200 输出标准 CSV，Excel 直接打开 |
| 实时监控 | 串口实时打印当前读数（1 Hz） |
| 人机交互 | 红外遥控 + RGB 状态灯 + 蜂鸣器提示 |

---

## 硬件与接线

| 器件 | 接口 | 引脚 |
|---|---|---|
| OLED 128×64 | I2C1 | PB6(SCL) / PB7(SDA)，地址 0x78 |
| MPU6050 | I2C1 | 与 OLED 共总线 |
| DHT11 | 单总线 | PA1（开漏 + 上拉） |
| HC-SR04 | GPIO | Trig=PB9 / Echo=PB8 |
| 光敏传感器 | ADC1 | PA3 |
| W25Q64 | SPI1 | SCK=PA5 / MISO=PA6 / MOSI=PA7 / CS=PB9 |
| 红外接收 HS0038 | EXTI | PB10 |
| RGB LED | TIM2 PWM | PA15 / PB3 / PA2 |
| 无源蜂鸣器 | TIM1 PWM | PA8 |
| 串口 | USART1 | TX=PA9 / RX=PA10 |

> ⚠️ **注意**：PB9 同时用作 W25Q64 片选和超声波 Trig，因此"写 Flash"与"测距"不能同时进行（本工程为单任务顺序执行，不存在冲突）。

---

## 遥控器按键

| 按键 | 功能 |
|---|---|
| `LEFT` / `RIGHT` | 上一页 / 下一页 |
| `PLAY` | 开始 / 停止录制（开始时清空旧数据，绿灯亮） |
| `RETURN` | 清空全部记录（红灯提示） |
| `MENU` | 串口导出 CSV |
| `+` / `-` | 采样更快 / 更慢（10→5→2→1 秒） |
| `TEST` | 打开 / 关闭实时串口输出 |

屏幕最后一行显示：`REC/STP  N:已存帧数  最后按键`

---

## 目录结构

```
datalogger-open/
├── Core/                     # 应用代码与 CubeMX 生成的初始化代码
│   ├── Src/freertos.c        # ★ 主程序（任务、采集、存储、导出）
│   ├── Src/main.c            # 外设初始化入口
│   └── Inc/                  # 头文件（含 FreeRTOSConfig.h）
├── Drivers/
│   ├── DShanMCU-F103/        # ★ 板级驱动（OLED/DHT11/MPU6050/SR04/W25Q64/红外…）
│   ├── STM32F1xx_HAL_Driver/ # ST HAL 库
│   └── CMSIS/                # Cortex-M3 内核与器件头文件
├── Middlewares/Third_Party/FreeRTOS/   # FreeRTOS 内核
├── STM32CubeIDE/             # ★ STM32CubeIDE 工程（打开这个）
│   ├── .project / .cproject
│   ├── CubeIDE_cmsisdap.cfg  # DAP-Link(OpenOCD) 烧录配置
│   └── STM32F103C8TX_FLASH.ld
├── CubeIDE.ioc               # CubeMX 配置
├── LICENSE                   # GPL-3.0
└── README.md
```

---

## 快速开始

### 1. 环境

- STM32CubeIDE 1.13 及以上（本工程在 1.18 验证）
- DAP-Link 或 ST-Link 调试器
- USB 转 TTL 模块（用于导出数据）

### 2. 导入工程

```
File → Import → General → Existing Projects into Workspace
→ Browse 选择 STM32CubeIDE 目录 → 勾选 CubeIDE → Finish
```

> 不要用 `Open Projects from File System`，本工程是 Non-Under-Root 结构。

### 3. 编译

工具栏锤子图标（Build），产物：`STM32CubeIDE/Debug/CubeIDE.elf`

### 4. 烧录（DAP-Link）

```
右键工程 → Debug As → Debug Configurations → CubeIDE Debug
→ Debugger 标签：
   Debug Probe       = ST-LINK (OpenOCD)
   Configuration Script = User Defined → 选 CubeIDE_cmsisdap.cfg
→ Apply → Debug
```

> **未接 nRESET 线时**，烧录前需手动按一下板子复位键，否则可能出现 `target not halted`。
> 若已连接 RST，可把 cfg 中 `reset_config none separate` 改为
> `reset_config srst_only srst_nogate connect_assert_srst`，并设 `CONNECT_UNDER_RESET 1`。

### 5. 导出数据

USB-TTL：`RXD→PA9`、`TXD→PA10`、`GND→GND`（**不要接 VCC**）。
打开串口助手（115200, 8N1），按 `MENU` 导出：

```
# DATALOGGER CSV
tick_s,temp_C,hum_pct,light,angle,dist_mm
1,25,50,1200,3,145
2,25,50,1180,4,143
# END frames=20
```

保存为 `.csv` 即可用 Excel 分析。

---

## 设计说明

### 软件架构

```
应用层   main_task：按键 → 采集 → 存帧 → 刷屏
         MPU6050_Task：后台读姿态 → 队列
驱动层   OLED / DHT11 / MPU6050 / SR04 / 光敏 / W25Q64 / 红外 / 蜂鸣器 / RGB
内核层   FreeRTOS：任务、队列、互斥量
底层     STM32 HAL + CubeMX
```

### 数据帧格式（20 字节）

| 字段 | 长度 | 说明 |
|---|---|---|
| magic | 2 | 帧头 0xA55A |
| seq | 2 | 序号 |
| tick_s | 4 | 录制开始后的秒数 |
| temp / hum | 2 / 2 | 温度 / 湿度 |
| light | 2 | 光强 |
| angle | 2 | 倾角 |
| dist | 2 | 距离(mm) |
| crc | 2 | 累加校验和 |

### 存储策略

- 记录区：Flash 起始 64KB（16 个 4KB 扇区），约 3200 帧（1 秒间隔 ≈ 54 分钟）
- 环形覆盖：进入新扇区先擦除；一帧不跨扇区，避免写入未擦除区域
- 读取时校验帧头 + 校验和，无效帧自动跳过

### 关键问题与解决

1. **OLED 首行乱码** → SSD1306 的 COM 配置误用顺序模式(0x02)，128×64 应使用替代模式(0x12)
2. **擦除"失败"误判** → `W25Q64_Erase()` 成功时返回长度而非 0，判断条件应为 `< 0`
3. **红外收不到数据** → 该版驱动数据走 FreeRTOS 队列，`IRReceiver_Read()` 读的是已废弃环形缓冲区，应改用 `xQueueReceive(GetQueueIR(), ...)`
4. **I2C 总线竞争** → OLED 与 MPU6050 共用 I2C1，屏幕刷新需加互斥量保护
5. **DHT11 读数异常** → 手册要求两次读取间隔 ≥ 1 秒，超频读取会失败

---

## 常见问题

**Q：烧录提示 `target not halted` / `failed erasing sectors`？**
A：DAP 未接 RST 线，先按板子复位键再烧录。

**Q：屏幕显示乱码？**
A：确认 OLED 初始化使用 128×64 的 COM 配置；另检查任务栈是否足够（本工程 2048 字节）。

**Q：录满会怎样？**
A：自动覆盖最旧数据，不会停止或写坏。

**Q：Flash 占用多少？**
A：固件约 56KB / 64KB（87%）；如需更多空间可改用 Release 编译。

---

## 致谢

- 板级驱动与开发板资料来自 **百问网 / 韦东山**（[100ask.net](https://www.100ask.net)），版权归原作者所有
- FreeRTOS 内核版权归 Amazon.com, Inc. 或其关联公司
- STM32 HAL / CMSIS 版权归 STMicroelectronics / ARM

## 许可证

本项目基于 **GPL-3.0** 发布（因板级驱动采用 GPL-3.0）。
使用时请保留原作者版权声明。