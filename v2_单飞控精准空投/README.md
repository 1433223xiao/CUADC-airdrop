# CUADC 2026 无人机定点空投——ArduPlane 单飞控精准空投系统

本目录为面向 **CUADC 2026《无人机定点空投》** 规则（并面向 2027 赛季规则变化模块化预留）全新重构的 **v2.0 单飞控架构**。  
相比旧版 `抛投控制器/`（STC32G 分控 + 双 2.4G 数传 + VB6 上位机），本方案直接基于 **CUAV V5 Nano + ArduPlane 4.5/4.6 原生 Lua 脚本**，实现**更轻空重（死守 4000 g 挂 8 弹红线）、更高可靠性（根除旧分控 14 项致命缺陷中的 12 项）、更高精度（EKF3 三维速度 + 空速计实时风场 + RK2 阻尼弹道）**，支持按 **桌面联调 → 电动测试机 → 3.5cc 甲醇减速油机** 三阶段平滑落地。

---

## 1. 目录结构与保留英文配置说明

```text
v2_单飞控精准空投/
├── README.md                                   # [保留英文] 本手册：架构、硬件选型、接线、通道表、部署与参数详解
├── 飞控脚本/
│   └── airdrop_2026.lua                        # [保留英文] ArduPlane 原生 50Hz Lua 核心空投脚本（拷入 SD 卡 /APM/scripts/）
├── 飞控参数/
│   ├── 01_electric_testbed.param               # [保留英文] 阶段1：电动测试机安全基线参数（含围栏、失控、空速、UBX、ET16 Pro、Lua）
│   ├── 02_nitro_35cc_overlay.param             # [保留英文] 阶段2：3.5cc 甲醇减速油机增量覆盖参数（ICE、FFT 陷波、齐投减重保护）
│   └── 03_airdrop_script_defaults.param        # [保留英文] AIRD_* 自定义 Lua 参数默认参考表（共 32 项）
├── 技术文档与报告/
│   ├── CUADC2026_v1至v2飞控架构与硬件重构技术论证报告.docx  # 专家顾问正式版 Word 技术论证报告（仅含 v1 与 v2）
│   ├── CUADC2026_v1至v2飞控架构与硬件重构技术论证报告.md    # 同源内联图文 Markdown 报告
│   └── 报告配图/                               # 图01 ~ 图10 高清工程原理图与实测统计图
└── 仿真测试/                                   # Docker 官方 ArduPlane SITL 新旧飞控对比仿真套件
    ├── Dockerfile / docker-compose.yml         # [保留英文] 官方 ArduPlane 稳定版 SITL 镜像构建与一键编排配置
    ├── legacy_stc32g.py                        # [保留英文] 1:1 复现旧版抛投控制器 STC32G 固件逻辑
    ├── run_comparison.py / plot_report.py      # [保留英文] 6 风场 + 7 项安全红线对比主控与绘图脚本
    ├── mc_runner.py / plot_mc_report.py        # [保留英文] 200 组严格同种子配对蒙特卡洛主控与绘图脚本
    ├── mc_v2_tuned.py                          # [保留英文] v2 零偏校准 200 组对比脚本
    ├── plot_v1_report.py / gen_report_diagrams.py # [保留英文] v1 独立报告绘图与原理架构图生成脚本
    └── 仿真结果/                               # 六风场对比报告、200 组配对报告、v2 零偏校准报告、原理架构图（原始 .json 保留英文供脚本复绘）
```

> **为什么 `.lua`、`.param`、`Dockerfile`、`docker-compose.yml`、`*.py`、`*.json` 保留英文命名？**  
> ArduPilot SD 卡 FATFS/Lua 脚本引擎、Mission Planner 参数加载器、Docker CLI 标准配置名及 Python 模块 `import` 均要求纯 ASCII 英文文件名，**请勿将上述文件改为中文**；其余供团队查阅的目录、文档、表格与图片均已全部优化为直观中文。根目录原 `v1_旧版双板分控/` 历史文件保持原样归档。

---

## 2. 系统架构与核心硬件选型

### 2.1 系统拓扑

- **核心飞控**：CUAV V5 Nano（STM32F765，运行 ArduPlane 4.5.x / 4.6.x，开启 EKF3 与 Lua 脚本引擎 `SCR_ENABLE=1`）
- **高精度定位**：C-RTK 9Ps GNSS（**切换为 u-blox 原生 UBX 二进制协议 10 Hz**，直接接入飞控 `GPS&SAFETY` / `SERIAL3`，不再拆接分控板）
- **数字空速计（必选核心传感）**：
  - 首推 **MS4525DO**（I2C，参数 `ARSPD_TYPE=1`）或抗温漂更好的 **DLVR-L10D**（I2C，参数 `ARSPD_TYPE=7`）空速计 + 空速管。
  - **安装硬要求**：空速管须伸出主翼前缘或机身侧面清晰自由流区，**彻底避开 3.5cc 减速大桨滑流区**，否则空速与 EKF3 风速估计会被螺旋桨滑流污染。
- **遥控系统**：**天地飞 WFLY ET16 Pro（16 通道，SBUS）**，接飞控 `SBUS/RCIN` 口，全功能零冲突映射。
- **无线数传（单套 2.4 GHz A28 抗干扰规范）**：
  - 砍掉原抛投板第二套数传，全机仅保留 **1 套 A28-T2G4A27D1a** 接飞控 `TELEM1`（`SERIAL1`，MAVLink2，115200 bps）。
  - **2.4 GHz 同频共存四项硬要求**（通则 8.5 规定无线电干扰申诉不予受理）：
    1. **焊定模式脚**：将 A28 模组 `MD0/MD1` 明确焊至**全双工工作模式**（参考 `soft_asds/ASDS使用说明.pdf` 确认 `0,1` 或 `1,0`，严禁像旧版那样悬空焊盘导致休眠断链）；
    2. **天线物理隔离**：A28 数传天线与 ET16 Pro 接收机双天线**间距 ≥ 30~50 cm**，并采用**正交极化布置**（如接收机天线横放/V 型、数传天线竖放）；
    3. **合理控制发射功率**：A28 设为中档（如 18~20 dBm），避免高功率近场阻塞同机 2.4 GHz 接收机前端；
    4. **备赛升级建议**：进入 3.5cc 正式比赛前，强烈建议将飞控数传更换为 **915 MHz / 433 MHz**（如 CUAV P9 / SiK 915），彻底避开赛场密集的 2.4 GHz 频段。
- **电源隔离架构**：
  - 飞控 + GNSS + 空速计 + 数传：由 **CUAV HV_PM 电流计模块** 接入 `Power1` 供电，同时开启 `BATT_MONITOR=4` 实时监测电压/电流。
  - 舵面舵机 + 抛投释放舵机：由**独立 5V/6V ≥ 5A UBEC** 接入 V5 Nano 舵机供电轨（或单独直供抛投大扭力舵机，仅与飞控共地 GND 与信号线 S），**彻底杜绝大扭力舵机堵转拉垮飞控 5V 引发空中复位**。
  - 3.5cc 机载行星减速启动电机：独立高倍率电池供电，通过电子开关/单向电调受 V5 Nano `AUX5`（`SERVO13`）控制。

---

## 3. CUAV V5 Nano 硬件接线总表

| V5 Nano 接口 | 连接设备 | 关键接线与配置说明 |
| :--- | :--- | :--- |
| **`Power1`** | CUAV HV_PM 电流计 | 监测电动动力电池 / 油机航电总电（`BATT_MONITOR=4`） |
| **`GPS&SAFETY`** (`SERIAL3`) | C-RTK 9Ps UART2 + I2C 罗盘 | `TX↔RX` 交叉；`GPS1_TYPE=2` (uBlox UBX), `GPS_AUTO_CONFIG=1`, 115200 bps |
| **`I2C1` / `I2C2`** | MS4525DO / DLVR 空速计 | 4 线 I2C（5V/GND/SCL/SDA），如与外置罗盘共用 I2C 可用 I2C 分线板 |
| **`TELEM1`** (`SERIAL1`) | 单套 A28 2.4G 数传 | 仅接 `5V/GND/TX/RX` 四线（`BRD_SER1_RTSCTS=0`），MAVLink2 @ 115200 bps |
| **`SBUS` / `RCIN`** | WFLY ET16 Pro 接收机 | SBUS 单线输出；**务必在接收机设置失控保护 CH3 = 900 μs** |
| **`MAIN 1`** (`SERVO1`) | 副翼舵机 | `SERVO1_FUNCTION = 4`（双副翼独立舵机可将 `MAIN 6` 也设为 `4`） |
| **`MAIN 2`** (`SERVO2`) | 升降舵机 | `SERVO2_FUNCTION = 19` |
| **`MAIN 3`** (`SERVO3`) | 油门（电调 / 3.5cc 化油器舵机） | `SERVO3_FUNCTION = 70` |
| **`MAIN 4`** (`SERVO4`) | 方向舵机 | `SERVO4_FUNCTION = 21` |
| **`MAIN 5`** (`SERVO5`) | 前三点前轮转向舵机 | `SERVO5_FUNCTION = 26`（`GroundSteering`，无前轮转向的电动测试机改 `0`） |
| **`AUX 1`** (`SERVO9`) | **主抛投释放舵机（2026 一次齐投）** | `SERVO9_FUNCTION = 94`（`Scripting1`），**独立 UBEC 供电** |
| **`AUX 2~4`** (`SERVO10~12`) | 备用双锁 / 2027 错峰多舱门 | `95/96/97`（`Scripting2~4`），2026 单路齐投不接即可 |
| **`AUX 5`** (`SERVO13`) | 3.5cc 机载行星启动电机开关 | 油机版 `SERVO13_FUNCTION = 69`（`ICE Starter`，空中禁启动） |
| **`AUX 6`** (`SERVO14`) | 3.5cc 电热塞点火开关（可选） | 油机版 `SERVO14_FUNCTION = 67`（`ICE Ignition`） |

---

## 4. 天地飞 ET16 Pro 16 通道映射总表（零冲突）

| 通道 | 建议拨杆/摇杆 | 飞控参数 | 功能与档位定义 |
| :---: | :--- | :--- | :--- |
| **CH1~4** | 双摇杆（美国手） | 默认 | CH1 副翼、CH2 升降、CH3 油门、CH4 方向 |
| **CH5** | 远端二段安全开关 | `RC5_OPTION = 153` | **解锁 / 上锁**（已禁用易误触的摇杆解锁 `ARMING_RUDDER=0`） |
| **CH6** | 常用三段开关（如 SE） | `FLTMODE_CH = 6`, `RC6_OPTION = 0` | **飞行模式**：低 = `MANUAL(0)` / 中 = `FBWA(5)` / 高 = `AUTO(10)` |
| **CH7** | 独立二段开关（如 SF） | `RC7_OPTION = 4` | **一键返航（RTL）**，任意模式下危急瞬间直接接管返航 |
| **CH8** | 三段开关（如 SG） | `RC8_OPTION = 300` | **空投自动授权开关（对应规则 5.4.2 裁判同意）**：<br>• 低 (<1300)：**安全锁定 & 复位已投锁存**<br>• 中 (1300~1700)：**就绪预备**（算弹道、发遥测，**不开舱**）<br>• 高 (>1700)：**裁判已同意·授权自动投放** |
| **CH9** | 保护/独立二段开关 | `RC9_OPTION = 301` | **强制应急开舱**（高位 >1750 无条件开舱；与飞行模式彻底解耦，RC 失联时自动失效防误投） |
| **CH10** | 按钮或远端二段开关 | `RC10_OPTION = 302` | **地面一键 RTK 录靶心**（仅**未解锁地面态**高位保持 ≥1 秒有效，空中彻底屏蔽） |
| **CH11** | 三段开关（油机启用） | `RC11_OPTION = 179`, `ICE_START_CHAN = 11` | **3.5cc 油机管理**：低 (<1300) = **熄火停桨** / 中 = **怠速运行** / 高 (>1700) = **机载电启动** |
| **CH12** | 二段开关 | `RC12_OPTION = 11` | 地理围栏开关（默认常开，仅极特殊着陆应急时允许临时关闭） |
| **CH13~16** | 预留 | `0` | 留给 2027 规则扩展（如 `AUTOTUNE`、空速计校准、多弹仓等） |

---

## 5. 飞控部署与参数导入步骤

> **重要提示（ArduPlane 条件参数两遍导入法）**：  
> 当 `SCR_ENABLE`、`BATT_MONITOR`、`ICE_ENABLE`、`FFT_ENABLE`、`INS_HNTCH_ENABLE` 从 `0` 首次开启时，飞控必须**先写入并重启一次**才会暴露其子参数（如 `SCR_HEAP_SIZE`、`BATT_FS_LOW_ACT`、`ICE_*`、`INS_HNTCH_*`）。因此导入参数文件时请严格执行**两遍导入**。

### 第一步：部署 Lua 空投脚本
1. 取出 CUAV V5 Nano 的 MicroSD 卡（或通过 Mission Planner MAVFTP），新建目录 `/APM/scripts/`。
2. 将 [airdrop_2026.lua](file:///c:/飞控/飞控/自动空投/v2_单飞控精准空投/飞控脚本/airdrop_2026.lua) 拷贝至 `/APM/scripts/airdrop_2026.lua`。

### 第二步：导入阶段 1 参数（电动测试机基线）
1. 用 USB 连接 V5 Nano 与 Mission Planner，进入 **配置/调试 → 全部参数表**。
2. 点击 **从文件加载**，选择 [01_electric_testbed.param](file:///c:/飞控/飞控/自动空投/v2_单飞控精准空投/飞控参数/01_electric_testbed.param) → **写入参数** → **重启飞控**。
3. 重启后再加载一次 `01_electric_testbed.param` → **写入参数** → **重启飞控**（确保 `SCR_HEAP_SIZE`、`BATT_FS_LOW_ACT` 生效）。
4. 在地面站 **消息（Messages）** 栏看到：
   `AIRD: CUADC2026 Lua Loaded (50Hz RK2)`  
   且在全部参数表搜索 `AIRD_` 能看到全部 **32 个**自定义参数，即部署成功！
5. **完成本机物理校准**：加速度计/水平校准、ET16 Pro 16 通道遥控校准（确认 `RC3_TRIM ≈ RC3_MIN`）、舵面方向检查（`SERVOx_REVERSED`）、空速计静压校零、HV_PM 电压电流校核。

### 第三步：迁移至 3.5cc 甲醇油机（阶段 2）
在电动测试机跑通所有飞行模式与自动空投后，装机上 3.5cc 油机时：
1. 在已完成上述步骤的基础上，叠加加载 [02_nitro_35cc_overlay.param](file:///c:/飞控/飞控/自动空投/v2_单飞控精准空投/飞控参数/02_nitro_35cc_overlay.param) → **写入 → 重启 → 再加载一遍 → 写入 → 重启**（确保 `ICE_*`、`FFT_*`、`INS_HNTCH_*` 全部生效）。
2. 参考 [技术论证报告（第七章落地路线图）](file:///c:/飞控/飞控/自动空投/v2_单飞控精准空投/技术文档与报告/CUADC2026_v1至v2飞控架构与硬件重构技术论证报告.md) 完成油机地面怠速/熄火标定与首飞 FFT 振动频谱复核。

---

## 6. `airdrop_2026.lua` 核心算法与 `AIRD_*` 参数详解

### 6.1 弹道与过零触发原理
1. **3-DOF 耦合二次气动阻力 + 风场 RK2 积分**（步长 $\Delta t = 0.15\text{ s}$，实测对比 1 ms RK4 误差 `< 1 cm`）：
   $$\vec{a} = \vec{g} - k \left|\vec{v} - \vec{W}\right|(\vec{v} - \vec{W}), \quad k = \frac{\rho C_d A}{2m}$$
   - 自动纳入 EKF3 融合三维速度（含升降率 $V_d$）、实时风速矢量 $\vec{W}$、机械开舱延迟 `AIRD_OPEN_MS`、安装偏心 `AIRD_ARM_OFF` 以及规则 6.4 的**沙袋触地滑滚修正 `AIRD_ROLL_DIST`**。
2. **局部 NED 有符号沿程过零触发（50 Hz / 20 ms）**：
   - 将预计静止点到靶心的 WGS-84 精确 NED 矢量投影至地速航迹方向，得到**沿程剩余距离 `DRP_S`**（未到投弹点 $>0$，过顶瞬间 $=0$）与**横向侧偏 `DRP_XT`**。
   - 状态机要求先连续 3 帧稳定接近（`1.5 m < DRP_S < 80 m` 且 `|DRP_XT| <= AIRD_GATE_XT` 且 6 重联锁全绿）进入 `APPROACH`，随后 `DRP_S <= 0` 瞬间精准触发开舱，彻底杜绝单点毛刺误投，触发延迟 `< 20 ms`（`< 0.3 m`）。
3. **一次性齐投保开防卡弹机制**：
   - 触发后进入 `RELEASING`，**强制保持开舱 `AIRD_HOLD_MS`（默认 3500 ms）**，不受飞出靶圈或切模式打断；
   - 默认 `AIRD_POST_REL=0`（保开结束后继续保持开舱，直到飞手手动将 CH8 拨回低位才复位关门），彻底杜绝半程回关夹卡 2 kg 沙袋导致整架次归零（规则 7.1.10）。

### 6.2 两种高精度靶心设定方式（精度 1.1 cm，零浮点截断）
- **方式 A（推荐，Mission Planner 航点法，`AIRD_TGT_SRC = 0`）**：在 Mission Planner「飞行计划」绘制过靶投放航线，将靶心设为第 `N` 号航点（如 WP #2），把 `AIRD_TGT_WP` 设为 `2` 即可自动读取精确 `int32` 靶心经纬度。
- **方式 B（赛场一键 RTK 实测法，`AIRD_TGT_SRC = 1`）**：将带 RTK 的飞机（未解锁状态）放在靶心处，把 ET16 Pro **CH10 拨至高位保持 1 秒**，飞控自动将当前高精度经纬度拆分保存至 `AIRD_LAT_D/F`、`AIRD_LON_D/F` 并自动切为 `AIRD_TGT_SRC = 1`（亦可在参数表手工输入）。

### 6.3 地面站实时遥测与联锁阻断码（`DRP_BLK`）
在 Mission Planner 飞行数据页 **Quick 面板** 双击自定义显示以下 6 个实时量：
- `DRP_ST`：状态机（`0` 锁定 / `1` 就绪 / `2` 已授权等进近 / `3` 进近锁定 / `4` 正在释放保开 / `5` 已投锁存 / `6` CH9 应急强开）
- `DRP_S`：距最佳投弹点沿程剩余距离（m，归零瞬间开舱）
- `DRP_XT`：横向侧偏误差（m）
- `DRP_H`：当前相对靶面高度（m）
- `DRP_WND`：当前参与解算的风速大小（m/s）
- `DRP_BLK`：六重安全联锁阻断位掩码（**`0` 表示全部绿灯可投**；非零按二进制位相加）：

| 位值 | 阻断原因 | 对应 2026 规则与排查 |
| :---: | :--- | :--- |
| **+1** | 未解锁或未处于 `AUTO` 模式 | 规则 6.2.3（切 CH6 高位 `AUTO`；初期测试可临时设 `AIRD_REQ_AUTO=0`） |
| **+2** | AHRS 异常或 GPS 未 3D 定位 / 搜星 < 6 | 检查 C-RTK 定位状态 |
| **+4** | 相对高度不在 `[AIRD_MIN_ALT, AIRD_MAX_ALT]` | 规则 5.4.1 >30 m 红线（建议投放航线设 38 m） |
| **+8** | 地速 `< AIRD_MIN_SPD` 或姿态超过 `MAX_ROLL/PITCH` | 飞机未拉平或处于转弯坡度中 |
| **+16** | 当前航向与起飞航向夹角 `> AIRD_MAX_HDG` | 规则 5.4.1 ≤45° 红线（检查起飞方向与投放航线是否同向） |
| **+32** | 预测落点落入安全区侧或距安全线 `< AIRD_SAFE_BUF` | 规则 7.4.3 禁入安全区防取消资格保护 |

### 6.4 `AIRD_*` 全量参数速查（详见 [03_airdrop_script_defaults.param](file:///c:/飞控/飞控/自动空投/v2_单飞控精准空投/飞控参数/03_airdrop_script_defaults.param)）

| 参数组 | 关键参数与默认值 | 说明与 2027 扩展预留 |
| :--- | :--- | :--- |
| **目标源** | `AIRD_ENABLE=1`, `AIRD_TGT_SRC=0`, `AIRD_TGT_WP=2`, `AIRD_LAT_D/F`, `AIRD_LON_D/F`, `AIRD_TGT_ALT=0` | 支持航点读取、CH10 实测一键录入与坡地高程差补偿 |
| **弹道物理** | `AIRD_DRAG_K=0.0085`, `AIRD_ROLL_DIST=1.2`, `AIRD_OPEN_MS=120`, `AIRD_ARM_OFF=0` | `DRAG_K` 与 `ROLL_DIST` 通过外场 3 次静风实投标定 |
| **规则联锁** | `AIRD_MIN_ALT=35`, `AIRD_MAX_ALT=120`, `AIRD_MIN_SPD=7`, `AIRD_MAX_ROLL=12`, `AIRD_MAX_PITCH=15`, `AIRD_GATE_XT=8`, `AIRD_TKF_HDG=-1`, `AIRD_MAX_HDG=20`, `AIRD_SAFE_SIDE=0`, `AIRD_SAFE_BUF=10`, `AIRD_REQ_AUTO=1` | 2027 若改最低高度、靶径、允许航向角，直接改对应参数即可 |
| **执行机构** | `AIRD_PWM_CLOSE=1100`, `AIRD_PWM_OPEN=1900`, `AIRD_HOLD_MS=3500`, `AIRD_NUM_CH=1`, `AIRD_STAG_MS=0`, `AIRD_POST_REL=0` | 2026 单路一次齐投用 `NUM_CH=1, STAG_MS=0`；2027 若改多仓错峰防缠绕只需改 `NUM_CH=2~4, STAG_MS=80~150` |
| **风场源** | `AIRD_WIND_SRC=1`, `AIRD_WIND_SPD=0`, `AIRD_WIND_DIR=0` | 有空速计时设 `1` 直读 EKF3 实时风速；初期无空速计可暂设 `0` 手输风速风向 |

---

## 7. Docker 容器 SITL 仿真与新旧飞控对比复现

本目录内置开箱即用的 **Docker ArduPlane SITL 对比仿真环境**（[仿真测试/](file:///c:/飞控/飞控/自动空投/v2_单飞控精准空投/仿真测试/)），容器内运行官方 Linux 稳定版 `arduplane`（含完整 EKF3、气动风场与原生 Lua 虚拟机），用于将旧版（`v1_旧版双板分控/1.param` + 1:1 复现的 `抛投控制器/` STC32G 固件）与新版（v2 参数 + 原生 `airdrop_2026.lua`）在同一套 2026 规则物理真值裁判模型下对比评测。

### 一键复现命令（Windows PowerShell）

```powershell
cd c:\飞控\飞控\自动空投\v2_单飞控精准空投\仿真测试
docker compose up --abort-on-container-exit
```

若仅调整图表样式无需重跑 23 轮飞行，可直接重绘报告：

```powershell
docker compose run --rm ardupilot-airdrop-sim python /sim/plot_report.py
```

### 已生成的仿真结果与可视化报告（`仿真测试/仿真结果/`）
- **六风场 + 七红线图文网页报告（推荐浏览器双击打开）**：[v1与v2六风场对比报告.html](file:///c:/飞控/飞控/自动空投/v2_单飞控精准空投/仿真测试/仿真结果/v1与v2六风场对比报告.html) ｜ [Markdown 版](file:///c:/飞控/飞控/自动空投/v2_单飞控精准空投/仿真测试/仿真结果/v1与v2六风场对比报告.md)
- **200 组严格同种子配对蒙特卡洛报告（400 架次）**：[200组蒙特卡洛配对对比报告.html](file:///c:/飞控/飞控/自动空投/v2_单飞控精准空投/仿真测试/仿真结果/200组蒙特卡洛配对/200组蒙特卡洛配对对比报告.html) ｜ [200组配对汇总表.csv](file:///c:/飞控/飞控/自动空投/v2_单飞控精准空投/仿真测试/仿真结果/200组蒙特卡洛配对/200组配对汇总表.csv)
- **v2 零偏校准 200 组对比报告**：[v2零偏校准200组报告.html](file:///c:/飞控/飞控/自动空投/v2_单飞控精准空投/仿真测试/仿真结果/v2零偏校准200组/v2零偏校准200组报告.html)
- **原始明细数据**：[六风场对比汇总表.csv](file:///c:/飞控/飞控/自动空投/v2_单飞控精准空投/仿真测试/仿真结果/六风场对比汇总表.csv)、[raw_results.json](file:///c:/飞控/飞控/自动空投/v2_单飞控精准空投/仿真测试/仿真结果/raw_results.json)

---

## 8. 后续衔接步骤

- 完整技术论证、源码对照、外场校准步骤与 3.5cc 油机迁移规划，请阅读 [CUADC2026_v1至v2飞控架构与硬件重构技术论证报告.docx](file:///c:/飞控/飞控/自动空投/v2_单飞控精准空投/技术文档与报告/CUADC2026_v1至v2飞控架构与硬件重构技术论证报告.docx)（或同目录内联图文 `.md` 版）。
- 后续接入 **Mission Planner 联机 SITL** 或进入阶段 1 电动测试机实飞时，直接复用 `飞控脚本/airdrop_2026.lua` 与 `飞控参数/01_electric_testbed.param` 即可，参数与脚本零改动。
