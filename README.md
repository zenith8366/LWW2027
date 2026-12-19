# 智能车光电象棋对抗 · 工程结构

> **仓库**：<https://github.com/zenith8366/LWW2027>　（克隆：`git clone https://github.com/zenith8366/LWW2027.git`）

本仓库 = **五份方案文档 + 一份官方规程 + 两套代码骨架**。文档说明"为什么"，代码骨架说明"在哪写"。

```
光赛/
├── README.md               # 本文件：结构索引 + 三条硬规则 + 上手命令
├── 00-项目总文档.md         # 入口：目标、里程碑、分工、风险（先看这篇）
├── deploy_to_pi.sh         # 一键把 pi/ 与 firmware/ 同步到树莓派
│
├── docs/                   # 全部文档，按主题分五类
│   ├── 01-规程/
│   │   └── 第十五届全国大学生光电设计大赛通知（第一轮）.pdf   # 唯一权威，冲突时以它为准
│   ├── 02-硬件电控/
│   │   └── 小车搭建.md                      # 电源、驱动、引脚、开关与装配检查表
│   ├── 03-软件通信/
│   │   ├── 树莓派 5 ↔ STM32 通信接口规范.md  # 帧格式、指令、坐标系、故障码
│   │   └── 树莓派内部软件接口规范.md         # 分层、数据结构、失败模式
│   ├── 04-视觉算法/
│   │   └── 智能车光电象棋对抗——视觉算法完整实施方案.md
│   └── 05-开发环境/
│       └── 智能车视觉算法开发环境配置指南（WSL2 + RTX 5060 Laptop）.md
│   └── 06-项目管理/
│       └── 三人分工与进度计划.md            # 2026-12-06 → 2027-03-07 逐周排期
│
├── pi/                     # 树莓派 5 侧（与 WSL ~/vision_project 同构的扁平结构）
│   ├── main.py             # 【WSL 已有】实机主入口：--mode still|motion|auto
│   ├── camera_test.py      # 【WSL 已有】相机自检
│   ├── camera/             # 【WSL 已有】camera_manager.py（picamera2/CV2 双后端）、motion_capture.py
│   ├── preprocess/         # 【WSL 已有】image_process.py（letterbox）、undistort.py
│   ├── tools/              # 【WSL 已有】collect.py、auto_capture.py、focus_calibrate.py
│   │   ├── calibrate_homography.py   # 新增：四点以上解单应性，出 RMS 残差
│   │   └── export_model.py           # 新增：best.pt → best.onnx，校验 4+14 通道
│   ├── common.py           # 【WSL 已有】PROJECT_ROOT / load_yaml / setup_logging
│   ├── pieces.py           # 新增：类别/阵营/棋子枚举，class_id = side*7 + type-1
│   ├── geometry.py         # 新增：像素→场地→车身 坐标变换
│   ├── config_loader.py    # 新增：读 board.yaml / strategy.yaml + 规程自检
│   ├── config/
│   │   ├── camera.yaml     # 【WSL 已有】双 CSI 相机参数
│   │   ├── model.yaml      # 【WSL 已有】检测输入尺寸、阈值、权重路径
│   │   ├── board.yaml      # 新增：场地/棋子/车体硬约束（来自 PDF）
│   │   └── strategy.yaml   # 新增：跟踪、位姿、决策、通信、故障阈值
│   ├── dataset/chess14.yaml# 【WSL 已有】14 类，顺序即模型输出通道
│   ├── yolo/               # 新增：detector.py（onnxruntime 前处理/NMS）、class_mapping.py
│   ├── tracking/tracker.py # 新增：单应性投影 + 最近邻关联 + LOST 状态
│   ├── decision/           # 新增：scoring.py（计分与风险）、planner.py（选目标）、arbiter.py（簇仲裁 + 两条分支）
│   │   └── state_machine.py# 新增：推棋状态机（IDLE→TRACK→ALIGN→PUSH→VERIFY）
│   ├── motion/             # 新增：kinematics.py / purepursuit.py / pid.py / push.py / safety.py
│   ├── communication/      # 新增：protocol.py（帧/CRC/载荷）、link.py（三线程 + ACK 重传）
│   ├── pipeline.py         # 新增：把上面串起来的 dry-run / 实机通路
│   ├── tools/policy_lab/   # 新增：蒙特卡洛仿真台（单枚 vs 簇 / 拔分 / 造簇）＋ motion_demo.py
│   ├── tests/              # 新增：unittest，协议/几何/类别/评分/状态机/仲裁/运动
│   ├── calibration/        # 标定输出目录（front/rear 单应性、内参）
│   └── requirements.txt
│
└── firmware/               # STM32F405RGT6（C / HAL）
    ├── Makefile
    ├── README.md
    └── Core/
        ├── Inc/  proto.h motor.h
        └── Src/  main.c proto.c motor.c
```

## 三条硬规则

1. **参数只改 `pi/config/`**，代码里不许出现魔法数字；改完把对应 yaml 的 `schema_version` patch +1。
2. **接口契约不可私改**：坐标系（像素 / 场地 F / 车身 B）、类别 ID（`side*7 + type-1`）、UART 帧格式。改动必须两边同时改（`pi/communication/protocol.py` ↔ `firmware/Core/Src/proto.c`）。
3. **规则以 PDF 为准**：车体 ≤300×300×300 mm、<2.5 kg、**己方棋子进己方球门才计分**、120 s + 60 s 金球。

## 硬件接线

完整接线、引脚表和装车检查见[小车搭建](docs/02-硬件电控/小车搭建.md)。电机驱动直接使用经 SW3 和 F_MOTOR 的电池电压。P23C 给 Pi 与 STM32 分别供电，DCP3512 的 5 V 通道给 ToF 供电。

## 上手

```bash
# 只跑逻辑（不需要相机、不需要 STM32）
cd pi
python -m unittest discover -s tests -p "test_*.py"   # 62 个用例，应全绿（缺 PyYAML 时 2 例 skip）
python pipeline.py --dry-run --frames 3       # 假数据跑一遍决策，打印下发指令

# 真机（WSL 里那份完整工程）
cd ~/vision_project
taskset -c 0-2 python main.py --mode auto
```

## 当前完成度

| 模块 | 状态 |
|---|---|
| 帧协议 / CRC / 解析器、坐标变换、类别映射、计分与规划 | ✅ 已实现，有单测（62 例） |
| 检测（ONNX 推理）、跟踪、位姿融合 | 🟡 代码骨架在，等权重与标定数据 |
| 决策：簇枚举 + 分/秒仲裁 + 两条分支（推簇 / 收尾拔分） | ✅ 已实现，有单测与 100 局仿真台 |
| 运动层：差速运动学、纯跟踪、推棋三段、安全联锁 | ✅ 已实现，有单测与假 STM32 闭环自检 |
| 相机取流、运动触发拍照 | ✅ WSL `~/vision_project` 里已实现，本副本未复制 |
| 固件（电机斜坡 / 协议 / 超时 / STATUS） | 🟡 骨架，等 CubeMX 生成 HAL 初始化 |
| 机械结构 | ❌ 未画（前后双推板、280–300 mm 板宽、10 mm 离地） |

## 分支与提交

- `main` 只放能跑的版本；每天收工前 push。
- 提交信息：`<模块>: <做了什么>`，例如 `vision: 单应性标定改为 17 mm 平面`。
- 赛前冻结：打 tag `freeze-YYYYMMDD`，之后只修"改完立刻能验证"的 bug。

## 现在怎么跑（2026-12-11）

```bash
# 0) 依赖：树莓派上跑全链路才需要；只跑算法单测可以什么都不装
pip install -r pi/requirements.txt          # 含 pyyaml / opencv / numpy

# 1) 全量单测（8 个文件；没装 PyYAML 时读配置的 2 例会 skip，不算失败）
cd pi
PYTHONPATH=. python -m unittest discover -s tests -p "test_*.py"

# 2) 决策层仿真台：三张表就是方案书附表里的数（不连硬件）
PYTHONPATH=. python -m tools.policy_lab --games 200
#    表1 单枚 24.4 / 三枚 43.2 —— 一趟一簇的收益
#    表2 全场拔分 -0.9、95 s 后才拔 +6.3 —— 干扰只在收尾做
#    表3 积极造簇 +1.9、捡现成的 +6.0 —— 造簇不划算

# 3) 运动层自检（假 STM32，不出门）
python tools/motion_demo.py --json

# 4) 主链路干跑（无相机、无串口；会读 board/strategy 配置，需要 pyyaml）
python pipeline.py --dry-run --frames 30
```

### 决策层怎么接

* 入口是 `decision/planner.Planner`：`choose()` 选目标、`plan()` 出 `MotionStep` 序列。
  `Planner(cluster_mode=True)` 按“一趟能带走几枚”评分（默认开）；`cluster_mode=False` 回退到逐枚评分，方便 A/B。
* 想换自己的策略：只改 `decision/planner.py`，或直接实现一个 `choose()/plan()` 同名对象塞进 `pipeline.py`；
  数据只用 `pieces.py` 里的 `BoardSnapshot / PoseSnapshot / MotionStep`，不碰串口与相机。
* 纯仲裁版（吐整条 `MotionPlan`）在 `decision/arbiter.py`，带 12 例单测；它和 `planner` 的差别是
  多了一层“簇几何 + 拔分窗口”，可直接替换。
* 仿真台在 `tools/policy_lab/`（core/sim/pack/pack2），改完策略先在这里跑 200 局再上车。

