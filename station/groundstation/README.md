# UnderwaterRobotGroundControl Core

简称：URGC。

这是常驻地面站核心，支持遥测、会话记录及显式启用的手动控制。默认监听板端 TCP 客户端使用的
`192.168.57.100:8800`，复用 `contcp_t.py` 的解析规则接收 `$UGEKF`、
`$UGCTL`、`$UGWRM`、`$UGBAT`、`$UGRDS`、`$UGPS`、`$UGIO`，再把最新状态发布到共享状态。

建立连接后分级发送 `MSG_STREAM_CONTROL`：基础主题 `0x0D` → 电池 `0x1D` → 北斗 `0x3D`；
启用RAW时再发 `0x7D`，续订只发最终掩码。旧固件拒绝扩展位时仍保留已接受的基础遥测。
电池、北斗、IO接收时效分别为3秒、2秒、2秒；电池还检查板端样本年龄500ms与有效性。
主页“定位/北斗”页签提供GPS与EKF位置、模块信号和短信结果。PID、参数写入及校准启动仍未开放。
默认直连模式下 URGC 是设备 socket 的唯一所有者，因此不要同时启动 `contcp_t.py`，否则两个程序会
竞争同一个 8800 端口。需要 CLI 控制、网页观察时改用 `URGC_SOURCE=contcp`，见“数据入口”一节。

UGWRM 兼容 schema2 的原 30 字段和 schema3 的 41 字段。schema3 在原字段后追加
roll 脉冲、两端位置、跨度、百分比、有效位、阶段/失败原因，以及整次校准状态/失败原因/保持位。
旧版没有的字段为 null，CSV 新增尾列为空；旧 CSV 原列名及顺序保持不变。
新固件的 UGWRM 默认 5Hz，订阅仍为原 WRM 位，不增加主题或网页控制接口。

单独运行 `python -B station/contcp_t.py` 时，`calib` 同时启动 pitch 与 roll 校准，
`calibstop` 取消两轴。pitch 从 PB4 释放后建立前端 0%，跨度为 281321；roll 每次从
PB3 释放点 0% 测到 PB5 释放点 100%，再回到 50%。只有两轴都成功才报告整次完成。
完成、失败或取消后需新中立命令重新接管；auto_sti 会先发中立并等待保持位解除。
校准没有通信租约，断链不代表停止。roll 为开环脉冲估算，50% 不代表艇体水平；参考只存 RAM。

## UART7 原始行采集与 GPS 离线分析

配套原始采集固件支持独立 `RAW=0x40` 订阅，默认关闭。采集复用现有设备连接；CLI与Web选择一种运行。它记录天线经过UART7送到控制板的文本行，不要求内层NMEA校验正确；原文用HEX转发，保留CR/NUL/非ASCII，按LF分行，单行保留上限384字节。

在仓库根启动终端地面站：

```powershell
D:/xinjian/python.exe -B station/contcp_t.py
```

连接控制板后输入 `rawon` 开始，输入 `rawoff` 停止。实验记录必须已成功启动；启用命令发送成功表示已请求采集，实际收到 `$UGRAW` 才确认固件支持。数据进入该次实验目录的 `telemetry_ugraw.csv` 与 `events.jsonl`，目录由控制台显示，默认在 `station/logs/control/experiments/` 下。退出时等待日志收尾。

选择Web核心采集时，在新PowerShell窗口、仓库根执行：

```powershell
$env:URGC_DEVICE_LINK_ENABLED = '1'
$env:URGC_RECORDING_ENABLED = '1'
$env:URGC_RAW_CAPTURE_ENABLED = '1'
Set-Location station
.\.venv\Scripts\python.exe -B -m groundstation
```

原始行写入本次 `station/logs/sessions/` 会话目录的 `uart7_raw_时间戳.csv` 和 `raw.log`；`URGC_LOG_DIR` 可改变根目录。没有新增网页按钮或GPS专页。若关闭记录却开启RAW，核心会提示只接收、不落盘。采集每5秒续租，板端15秒无续租自动停止；基础遥测优先，原始流预算2048线字节/秒，队列溢出计数随帧保存。

外层格式与字段含义见 [估计模块说明](../../software/Glider-App/estimation/README.md#uart7-原始报文采集与离线分析)。共享解析器 `raw_telemetry.ugraw_parse()` 只校验外层合同，内层坏NMEA仍然记录。`rx_us/tx_us` 是板端组行/准备转发时间，PC的 `t_ns` 是单调收包时间；不能直接跨时钟相减推测GNSS绝对延迟。

使用采集日志后，在仓库根运行：

```powershell
D:/xinjian/python.exe -B station/tools/analyze_gnss_capture.py "实际会话目录" --output-dir "分析输出目录"
```

若此次实验明确保持天线静止，再追加 `--static`。输出 `summary.json` 和 `epochs.csv`；先看采集损失/截断、有效位置比例、NO_FIX、重复/乱序，再看报文到达与独立UTC频率、定位间断和恢复。静止统计描述相对采样中心的重复性，不自动作为EKF位置方差或绝对精度。GGA/GST的出现只作为后续质量接入依据，当前板端定位输入仍是严格合格的GNRMC。

## GPS、EKF 与 IMU 气压实验图表

对 `contcp_t` 的实验目录，可用 `station/tools/analyze_gps_ekf.py` 生成同一时间轴的离线报告。需要 Python 环境已有 numpy、pandas、matplotlib、openpyxl；复用原绘图工具的中文样式与站端气压有效性规则。在仓库根目录运行：

```powershell
D:/xinjian/python.exe -B station/tools/analyze_gps_ekf.py station/logs/control/experiments/20261128_101945_588410_dd4a5609 --output-dir station/logs/control/analysis/20261128_101945_gps_ekf --condition "10:19开始，已下水；具体下潜/上浮时刻未记录"
```

输出目录包含 `report.html`、`comparison.xlsx`、`summary.json` 和五张 PNG：水平轨迹、北东位置/定位年龄、深度/姿态、IMU气压、GPS差值/更新间隔。Excel 的“GPS_EKF逐历元”把经纬度、GPS北东位置、EKF北东位置及差值放在同一行；“IMU气压独立样本”保留压力、参考压力、温度、高度、序号与年龄。

`read_topic()` 从原 CSV 的 `row_json` 读取完整字段；`build_epochs()` 按独立UTC去重，并按同一启动段、原点和GPS样本序号匹配第一条新鲜UGEKF。NO_FIX、缓存旧位置不算新定位，重锚前后轨迹断开。差值是更新后/传播后的EKF与同帧GPS的一致程度，不能当作绝对定位误差。当前整份报告只接受单启动段、单地理原点，检测到变化时要求拆分记录后分析。

气压图按专属 `imu_baro_seq` 去重，过滤无效或超过1000ms的样本，绘制压力与参考压力、压差、温度、高度四组曲线，保留设备原值。气压高度不能代替外接水压计的下潜深度。横轴采用板端启动时间；短信准备状态及重锚事件在相关图中标出。没有UGRAW也可分析遥测，但逐条NMEA校验/丢行仍需上节原始采集。

脚本只读原实验目录，输出必须放在其外部。输入文件SHA256写入 `summary.json`。回归检查：`D:/xinjian/python.exe -B -m unittest discover -s station/tools -p test_gps_ekf_analysis.py -v`。

## 网页手柄只读预览（G0）

工作台侧栏的“手柄输入”页复用现有 `gamepad_control.py`，由核心的
`GamepadPreview` 托管 `GamepadService`。手柄应连接到运行核心的 Windows 电脑，
并非任意浏览器所在电脑。启动核心时才加载 XInput 和启动采集，退出核心时停止采集；
缺少 XInput 或没有手柄不会阻止遥测页面工作。

仅检查手柄、不监听控制板的方式（在仓库根目录、新 PowerShell 窗口执行）：

```powershell
$env:URGC_DEVICE_LINK_ENABLED = '0'
Set-Location station
.\.venv\Scripts\python.exe -B -m groundstation
```

打开 `http://127.0.0.1:8000`，选择“手柄输入”和槽位 0～3。需先在
`station/frontend` 执行 `npm run build`，核心才会托管最新页面。
重新启用设备监听前关闭此核心，并删除该环境变量或在新终端按原方式启动；
不要在同一个设备端口上同时运行 URGC 与 `contcp_t.py`。

- `GET /api/v1/input/gamepad` 提供只读预览；同一份结构也附在 `/api/v1/state`
  与现有 WebSocket 状态的 `gamepad` 字段，不新增设备连接或写接口。
- 采集沿用约 50Hz，网页状态推送上限 10Hz。使用核心单调时钟判断输入年龄，
  网页继续累加年龄；默认超过 200ms、拔出、采集退出或核心失联时撤销有效预览。
- 选槽位只改变查看对象。推力百分比、pitch/roll RPM、尾舵目标变化率来自原映射函数，
  配置限幅沿用当前 `GamepadConfig`，不是实测推力、转速或舵角。
- Y/A 和十字键按住有对应意图，松开/同按为零；左摇杆只左右偏转不原地转。
  RT/LT 松开表示停止改变尾舵目标而非回中；B/X 分别显示回中/退出意图，但本页不执行。
- G0 不调用 `run_auto_sti_mode`，不发送 CONTROL、PID、校准、中立或释放指令，
  不积分舵角、不实现 B 后等待释放的控制会话逻辑，也不将手柄输入写入实验控制日志。
  后续共享控制会话及租约完成后再开放真实控制，不能用预览替代实机验收。

可设置 `$env:URGC_GAMEPAD_ENABLED = '0'` 完全禁用手柄采集；其余遥测功能保持可用。

## 自身 GPS 与 EKF 融合诊断（UGPS schema1/2）

配套新固件在 EKF 订阅打开时约 1Hz 推送独立 `$UGPS`；沿用原有 EKF 订阅位，
不改变 `$UGEKF` 字段，不新增 GPS 订阅命令。旧固件未上报时显示“未上报；旧固件可能不支持”，
UGPS 不列为必需主题。它来自本机 GNSS，地面目标坐标和 RDSS 缓存坐标不作为自身定位。

CLI 仍由 `contcp_t.receive_thread` 独占板端接收；`monitor.py` 读取现有 8801 快照。
面板分开显示自身经纬度、NE 测量、当前 NE 估计、测量有效、位置锚定和速度可信。
schema2 还显示速度来源、速度测量/估计、最近恢复原因、恢复前后的位置/速度及恢复年龄。
“恢复后锚点”是一次历史恢复记录；当前估计显示在另一行，后续预测不会改写该历史记录。
新诊断帧到达不表示新定位，也不表示 EKF 接受了该定位；判断接受需结合 `accept_count`、
`fuse_age_ms`、状态与有效位。`reference_verified=0` 明示“安装杆臂/真北未实测确认”，
`aiding_valid=1` 也不表示导航已经就绪。此诊断不发执行器命令或改变控制权限。

报文为 `$UGPS,<十进制整数字段>*HH\r\n`；HH 是 `$` 与 `*` 之间 ASCII 的逐字节异或。
schema1 为33字段，schema2 为原33字段加26字段，共59字段；均不含 UGPS 前缀。
严格解析定义在 `station/gps_telemetry.py:ugps_parse`，按版本独立检查字段数、枚举和有效位。
旧帧保留原字段，新字段显示“旧协议未上报”，记录为空列，不补成有效零值。
原33字段顺序不变：

```text
schema,seq,t_ms,state,reason,flags,sample_seq,rx_age_ms,fuse_age_ms,
utc_date,utc_ms,lat_e7,lon_e7,origin_id,origin_lat_e7,origin_lon_e7,
meas_n_mm,meas_e_mm,est_n_mm,est_e_mm,innov_n_mm,innov_e_mm,nis_milli,
r_var_cm2,pnn_cm2,pne_cm2,pee_cm2,accept_count,reject_count,reset_count,
duplicate_count,drop_count,input_reject_count
```

schema2 尾部依次追加：

```text
quality_source,velocity_source,vel_fuse_age_ms,no_fix_count,
meas_vn_mmps,meas_ve_mmps,est_vn_mmps,est_ve_mmps,vel_nis_milli,
vel_r_var_cm2ps2,pvn_cm2ps2,pvne_cm2ps2,pve_cm2ps2,vel_accept_count,
vel_reject_count,recovery_reason,reset_before_n_mm,reset_before_e_mm,
reset_before_vn_mmps,reset_before_ve_mmps,reset_after_n_mm,reset_after_e_mm,
reset_after_vn_mmps,reset_after_ve_mmps,reset_age_ms,reset_valid_mask
```

- `schema/seq/t_ms` 标识诊断快照，`sample_seq` 标识定位样本；重复快照不刷新 CLI/Web 接收新鲜度。
  诊断主题超过 3000ms 未更新、设备断连或换会话后，不显示旧值为当前值。
- `rx_age_ms/fuse_age_ms` 为板端快照时的接收/位置融合年龄，`vel_fuse_age_ms/reset_age_ms`
  分别为速度融合和最近恢复的年龄；`4294967295` 表示未知。未知速度先验不刷新速度融合年龄。
  `utc_date` 为 YYYYMMDD，`utc_ms` 为 UTC 日内毫秒，不当作 MCU 单调时钟。
- 经纬度除以 `1e7` 得到度，NE 位置/创新除以 `1000` 得到米，NIS 除以 `1000`；
  R/P 除以 `10000` 得到 m²。`pne_cm2` 是允许负数的交叉协方差。
  schema1 的 `r_var_cm2` 是配置的观测方差；schema2 按 `quality_source` 区分配置与设备报告来源。
  它是本次使用的观测方差，不是实际定位误差；当前 RMC 未报告 HACC，通常使用配置方差。
- `*_mmps` 除以1000为 m/s；速度 R/P 的 `*_cm2ps2` 除以10000为 m²/s²；
  `pvne_cm2ps2` 允许负数。恢复前后的位置和速度均为有符号整数。
- schema1 `state` 沿用：0 等待定位、1 质量观察、2 融合中、3 失锁推算、4 重新捕获、5 等待 EKF。
  schema2 `state` 为：0 WAIT_FIX、1 POSITION_ONLY（仅位置锚定）、2 TRACKING（连续跟踪）、
  3 DR_UNTRUSTED（推算不可信）、4 REACQUIRING、5 WAIT_EKF。两个版本按各自语义显示。
- `reason` 0～11沿用：无、输入无效、重复、时间倒退、过期、未就绪、质量观察、
  跳点、创新超限、数值异常、水平重置、IMU过期；schema2 增加12无定位、13速度创新超限、14质量不足。
- `flags` bit0～7：地理原点有效、已锚定、辅助有效、参考经实测确认、协方差有效、
  测量有效、创新有效、本轮滤波器曾融合。schema2 追加 bit8速度可信、bit9本样本速度有效、
  bit10曾有恢复记录、bit11速度协方差有效、bit12速度创新有效。
  无效位下可能保留最后有限历史值，缺失或数值溢出时用 0 占位；
  面板均依有效位显示不可用，原始日志保留收到的整数，不能把历史值或占位零当作当前定位。
- `quality_source`：0配置/未知、1设备报告；`velocity_source`：0未知、1 RMC、2位置更新逐渐约束。
  `recovery_reason`：0无、1首次定位、2辅助失锁、3滤波器重启、4数值恢复、5连续拒绝恢复。
  `reset_valid_mask` 低8位依次对应恢复前 N/E/Vn/Ve、恢复后 N/E/Vn/Ve；每个值单独判有效。
- `reject_count` 为导航门控/算法拒绝，`input_reject_count` 为输入解析拒绝；
  重复、丢样、重置另计。schema2 的 `no_fix_count` 单列无定位事件，
  `vel_accept_count/vel_reject_count` 单列速度更新，不和位置接受/拒绝计数混用。

CLI 默认实验目录新增 `telemetry_ugps.csv`，原 CSV 列顺序保留，GPS 列追加到尾部；
`row_json` 与 `events.jsonl` 保留原值，坏帧和断连残片保留原文及解析失败状态。
URGC 共用同一个严格解析器和字段有效性，状态 API 可读 `telemetry.ugps`，
会话目录增加 `gps_日期_时间.csv`。两种CSV都使用包含schema2的列超集，混合旧帧时新增列为空。
schema2 最大行长上限1024字符，schema1仍限512；沿用现有接收拆包与设备socket。
本阶段不新增网页 GPS 专页。完整schema2诊断保留在快照和日志中，monitor只显示定位核心字段。

例如恢复帧上报 `reset_before_n_mm=500000`、`reset_after_n_mm=1200`、`reset_age_ms=300`，
日志表示300ms前从 N=500m恢复到 N=1.2m；`est_n_mm` 是当前估计，可随之后的预测继续变化。
若恢复后速度采用未知先验，速度可信位仍为0、速度融合年龄仍未知，不把该先验显示成有效速度测量。

## contcp_t 双终端监控（旧主题无需更新固件）

在仓库根目录分别打开两个终端：

```powershell
# 终端一：沿用控制台、手柄与日志
python -B station/contcp_t.py
```

```powershell
# 终端二：只读固定面板，默认每秒刷新5次；Ctrl+C退出面板
python -B station/monitor.py
```

`contcp_t` 自动提供本机 `http://127.0.0.1:8801/snapshot`，monitor 仅从这里读取。
仍只有 contcp_t 的接收线程访问板端连接；无需启动网页后端，也不需要 FastAPI 或额外安装包。
监控可先于板端连接启动；关闭或卡住 monitor 不会发送控制命令、改变订阅或关闭板端连接。
contcp_t 退出后面板显示不可用，并等待它再次启动；contcp_t 本身仍沿用单次 accept 的连接流程。

端口冲突时原控制台继续工作，监控接口会提示不可用。可在终端一先设置
`$env:UG_MONITOR_PORT = '8802'`，终端二使用 `python -B station/monitor.py --port 8802`。
`python -B station/monitor.py --once` 只打印一次，适合检查接口或重定向输出。

| 面板项目 | 数据含义与限制 |
| --- | --- |
| Pitch 百分比 | UGWRM；ref_kind=2 为校准行程，1 只能表示本次观测范围且标为未校准；无参考/跨度无效/反馈过期时不可用 |
| Roll 百分比、校准状态 | UGWRM schema3；schema2 没有的字段显示未上报；roll 百分比依赖自己的有效位 |
| 姿态与深度 | 有效 UGEKF 的 pitch/roll/yaw（°）和深度（m），不使用 PID OFF 时的清零占位值 |
| EKF/GPS 坐标 | 最多四行：定位状态/原点ID/接收与融合年龄、GPS经纬度、EKF XY、GPS XY；X=北/Y=东，XY单位m，经纬度7位小数。没有有效坐标时合并为一行。优先使用45/52字段UGEKF；旧固件有独立UGPS时整组回退，不重复列诊断 |
| IMU 气压 | 两行显示UGEKF 52字段的pressure、pressure_contrast、temperature、height原值和年龄；不依赖EKF就绪位。超过1000ms标历史，无数据时合并一行；设备单位未核定，不作换算 |
| 电池 | UGBAT 滤波总电压（V）和有效性；考虑 valid、板端样本年龄及本机停流超时，无 SOC 估算 |
| 北斗 | 一行显示UGRDS信号和短信结果（空闲/待发/模块确认/失败等）；模块确认不等于对端送达 |
| 实验记录 | 顶部显示连接状态、记录状态和丢记录数；实际记录错误额外显示一行，长目录不常驻 |
| 尾舵指令 | 有发送记录才显示一行：最近一次 `sendall` 成功的角度（°）、直控/释放、年龄；这是发送指令。超过2.5s标“历史/超龄”，断连保留历史标识，旧连接/无效值隐藏 |
| 四个限位 | UGWRM.limit_bits：bit0=PB3/Roll 0%，bit1=PB4/Pitch机头，bit2=PB5/Roll 100%，bit3=PD7/Pitch机尾；0触发、1释放；未知不显示成释放 |
| PID | 一行显示模式、ARM和故障；非零核心故障保留。运行时增加一行目标深度/Pitch和有效算法设定，深度模式另标下潜/上浮 |

GPS与气压只有各自样本超龄时保留数值并标“历史”；本机EKF遥测停流过期、断链、旧连接或
接口失败时隐藏这些值。新字段仍经 `contcp_t.receive_thread → MonitorBridge.publish → /snapshot`
送到面板，不新增设备连接。更新Python后重启monitor即可；板端需已运行对应的坐标/气压扩展固件。

面板移除了重复GPS诊断、原点经纬度、累计计数、CRC、长路径和常驻解释；
这些已上报字段仍保留在原HTTP快照及日志中。未提供读回的整套PID参数、最终PWM不再占行。

默认逐层请求 EKF/CTL/WRM（0x0D）、含 BAT 的0x1D、再含 RDSS 的0x3D。
每次包含 RDSS 的订阅更新/恢复都会先发送兼容掩码，旧固件拒绝未知位时仍能保留支持的主题。
发送成功不代表板端支持某主题，以收到有效遥测为准。
保留显式 `ekfoff/wormoff` 的含义，面板随后显示过期。面板5Hz刷新不改变板端采样/上报频率；
实时主题接收超时500ms、电池3000ms、北斗2000ms，重复帧不续期；断连、缺失、无效数据不填假0。
旧固件是否具备 roll/BAT/RDSS 取决于实际烧录版本，本机源码包含这些功能不等于板上已经运行。
紧凑面板最多18行，80列×24行窗口可显示全部常用字段；无定位或无气压时进一步收缩。

### 尾舵 DS820MG：网线指令、记录与 Ozone 调试

当前标称总行程90°，以中位为0°，软件允许−45°～+45°，不是中位两侧各90°。
需要配套烧录已放开到±45°的固件；旧版板端仍可能把请求限制在±10°。
先确认机构两端无干涉，再扩大实际测试范围；这里是舵机轴的名义角度，连杆后的尾舵角需标定。

键盘 `auto` 中 R/F 按一次持续增大/减小目标，速度10°/s；V停止改变目标并保持，T回中，
Z清零所有目标，Q/ESC发中立和释放后退出。R/F松开不会自动停止，端点为±45°。

手柄 `auto_sti` 中 RT 增大尾舵目标、LT 减小，按压量越大变化越快，满按30°/s。
两扳机各有10%死区，死区外线性映射到0～30°/s；例如单扳机55%对应15°/s。
松开两扳机或两者同时超过死区时保持当前目标，端点为±45°。
B直接将目标设为0°，不加软件回中限速；按过B后，必须B、LT、RT全部松开才恢复扳机控制。
B只回中尾舵，推进、pitch和roll仍按原输入控制。X/ESC则发送全中立和释放并退出。
进入模式前须摇杆回中、Y/A/十字键左右/B松开、LT/RT分别处于死区内；准备阶段只发送中立。
控制循环以约50Hz积分目标，以10Hz发送绝对角度；B回中和扳机停止改变目标立即发送。
这是目标角度变化速度，三线舵机没有实际舵角/转速反馈。位置指令仍由舵机按自身能力跟随。
沿用现有CONTROL21协议及尾舵固件，本次手柄映射只需更新PC代码。
连接后输入 `auto_sti`，或 `auto_sti 0 20` 指定槽位0和推进上限20%（不改变尾舵30°/s）。
单独检查手柄输入可运行 `python -B station/tools/gamepad_monitor.py`，它不会连接控制板或发送指令。

monitor的“尾舵指令”行显示实际成功发送的字段，不用板端PWM反推实测角度，也不新增设备连接。
“历史/超龄”的2.5s是PC显示阈值，不证明板端收包、租约超时或实际舵机位置。
旧19字节中立/释放包没有尾舵字段，按其撤销偏角语义显示0°；释放后其他来源可能接管。

每次连接的 `commands.csv` 保留 `rudder_angle_cdeg`（百分之一度），并追加易读列
`rudder_angle_deg`（度）；筛选 `success=True` 查看成功提交的指令，`False`表示失败/可能部分发送。
结合 `source`、`phase`、`seq`、`host_iso`、`tx_start_ns/tx_end_ns`定位动作；面板记录目录给出完整路径。
手柄模式来源为 `auto_sti`；`input_json`同时保存LT/RT、B及回中序号、积分使用的目标变化速度
`rudder_rate_deg_s`和等待松开的标志`rudder_wait_release`，角度以实际编码发送字段为准。
未下发控制包时不会凭空生成0°记录；旧CSV没有新增列时仍可将cdeg除以100。

Ozone调试使用新固件的 `g_rudder_debug.enabled` 和 `target_angle_cdeg`，默认都为0。
先退出AUTO、关闭PID并确认无校准；常规仲裁为OFF且泵未启用才允许调试。
遥控保持中立可以保留，运动命令或开泵会撤销调试使能。
先写 `target_angle_cdeg=1000`（+10°），再写 `enabled=1`，恢复程序运行；
`+4500/0/-4500`分别表示+45°/中位/−45°。观察 `g_rudder_state.source=3` 和
`applied_pulse_us`确认下发命令，不把它们当角度反馈；旧 `g_dbg_servo_pulse_us` 与
`g_rudder_state` 都是观察量，不用它们发指令。
写目标0回中，`enabled=0`交还正常控制；DIRECT、PID、SBUS手动或校准接管会清除enabled。
Ozone暂停时任务不会消费新目标，必须Resume；PWM可能继续保持旧目标，暂停不等于停舵。
Ozone直接改变的目标并非PC发送包，因此不会出现在monitor的“上位机指令”或commands.csv中。

## CLI 实验记录与 pitch / roll 响应复核

`contcp_t.py` 建立连接后自动记录，无须额外启动采集进程。每次连接建立独立目录：
`station/logs/control/experiments/日期_时间_会话编号/`。默认 CLI 的遥测 CSV 统一写入此目录，
不再同步逐行写旧的 ekf/control/battery 目录；历史文件保留。网页的会话记录机制不变。

| 文件 | 用途 |
| --- | --- |
| `commands.csv` | 每一次发送，包括不变的心跳、松键停止、中立/释放和发送失败；记录实际编码字段、UGCP序号、发送起止时间、模式和输入 |
| `telemetry_ugwrm.csv` 等 | 原始主题字段；pitch/roll脉冲、RPM、有效位等直接展开为列，`row_json`保留完整字段；缺项留空 |
| `events.jsonl` | 完整发送、接收和模式/链路事件，用于重新分析；坏帧和断连时未完整接收的片段保留 |
| `session.json` | 会话参数、目录、记录数量、关闭状态及完整性；`complete=true`只表示记录器正常收尾，不表示硬件验收 |

UGRDS 另有独立日志，按用户指定的 **rsdd** 拼写保存至：
`D:\ForSTM32\xinjian\Underwater-Glider\station\logs\rsdd\rsdd_日期_时间_会话编号.log`。
每行是一条 JSON，含 `host_iso`、`t_ns`、`raw`、`complete`、`parsed`；`raw`保留接收文本，
行尾以 JSON 转义表示。坏校验和断连残片同样保存；仅完整且校验通过的数据进入有效面板。
该路径会在记录器启动时自动创建，与实验会话同步关闭，真实实验日志不作临时文件清理。

发送时间紧贴 `sendall()`，接收时间在唯一 `recv()` 返回后采集；同一批收包的多帧共享时间，
不会用解析/写盘时间伪造分辨率。墙钟带时区，用于对应现场笔记；时间差使用 PC 单调时钟。
发送失败可能已经发出部分字节；成功也只表示本机提交发送，不是执行确认。
文件由有界队列和独立线程批量写入；满队列、磁盘故障和收尾超时均报告不完整，停止指令仍照常执行。
正常退出控制台后再分析；突然终止进程或断电不能保证最后一批数据落盘。

下午重点测试 pitch/roll 时，进入 `auto_sti` 的 ACTIVE 阶段后静止约1秒，然后单轴按住动作，
松开后再保持静止约1秒，重复数次。每段至少留出3个有效 UGWRM 样本；避免同时改变其他执行器，
以便判断变化来源。沿用现有操作映射、转速和联锁；本次记录功能不自动发送实验动作。

正常退出后，在仓库根运行（替换为控制台显示的真实会话目录）：

```powershell
python -B station/tools/analyze_response.py --input-dir "station/logs/control/experiments/实际会话目录"
```

输出在该目录的 `response_analysis/`：`response_summary.csv`、中文 `summary.txt` 和可直接打开的
`response_timeline.svg`。分析只使用标准库，不需要安装绘图库。默认变化阈值为1脉冲、连续确认3样本、
允许最大样本间隔0.6秒、搜索窗口8秒；可用 `--pitch-threshold`、`--roll-threshold`、
`--consecutive-samples`、`--max-gap-s`、`--window-s` 调整，先结合静止噪声决定阈值。

结果是 **PC观测到开始/停止变化的时间区间**，包含通信、采样与遥测等待，不能宣称是纯机械延迟。
当前源码UGWRM名义5Hz，实际间隔由记录计算。Pitch优先看编码器脉冲；板端`cmd_rpm`已做安装方向转换，
不能假定与PC逻辑RPM同号。Roll仅输出脉冲估算，不能证明真实机械运动或排除失步。
PID OFF时UGCTL的部分测量字段是清零占位，不用于本分析。缺基线、坏帧、重复/批量同时间戳、
长缺口、校准/来源变化、日志不完整会标记未确认；非零转速之间的改变暂不计算延迟，仍保留曲线和原始数据。
命令前最后两个位置样本已经稳定时，停止响应标为 `precommand_stop_ambiguous`，避免把触限位等提前停止误判为松键效果。
`pulse_rate_per_s`为首次变化/稳定样本至连续确认结束之间的平均脉冲变化率，`rate_window_s`给出窗口长度；不换算成未标定的毫米速度。

后续恢复烧录后再考虑（本版未实现，也不会发送新查询）：

- `pid_control_service.c/.h`：保存成功应用的参数表，增加一致快照读回；
- `thruster_driver.c/.h`、`main.c:StartServoTask`：记录最终已写 PWM、来源和有效性；
- `ethernet_uart_driver.c/.h`：新增只读参数查询/应答，并扩展 UGCTL 上报最终推进输出及当前阶段深度目标。

验证使用本机模拟遥测，不连接真实设备：

```powershell
python -B -m unittest discover -s station/tools -p 'test_monitor*.py' -v
```

## 启动

日常使用：双击 `station/URGC.cmd`。启动器自动使用项目 `.venv`，启动核心并在健康检查通过后打开网页。
管理窗口提供“打开地面站 / 查看运行日志 / 退出核心”，使用现有 Redbird 图标。
关闭浏览器只关闭界面；退出核心请点击管理窗口的“退出核心”或关闭该窗口，等待连接与记录收尾。
如果收尾仍未完成，窗口继续等待；若记录出错，窗口保留错误，确认后再关闭。

再次双击会先确认本机 8000 上的服务身份；确认是 URGC 后只打开已有网页，不创建第二个设备核心。
由终端启动的既有核心仍在原终端用 Ctrl+C 退出。其他程序占用端口时显示错误，不会替你结束该程序。
启动日志保存在 `station/logs/launcher/`。

观察使用 `URGC.cmd`；台架手动控制使用 `URGC-Control.cmd`（设置 `URGC_CONTROL_ENABLED=1`）。
切换前先退出已有核心；重复启动只复用原核心，不会改变其控制开关。
进入主页“遥控”，选择网页点动或手柄及槽位、推进上限，然后点击“接管”。默认推进上限20%；
pitch/roll沿用当前100/300 RPM配置，推进上限不改变这两个轴的速度。
接管先等待输入回中，再发送中立并等待新的PID OFF、校准非运行及保持解除反馈；满足后显示“控制中”。
网页按钮按住才动、松开停止；尾舵松开保持目标角，回中按钮返回0°。退出控制会发中立/释放。
手柄映射仍为左摇杆推进、Y/A俯仰轴、十字键横滚轴、RT/LT尾舵、B回中、X退出。
切换页签、窗口失焦、页面隐藏/关闭、输入或遥测超时、设备重连都会退出，恢复后须重新点击接管。

控制软件已做主机和浏览器模拟验证，实际方向、停止响应、手柄与板端联调仍需现场逐轴验收。

需要设备网卡配置或无设备预览时，可以先在 PowerShell 设置本节环境变量，再执行 `.\URGC.cmd`；
启动器继承该终端环境。资源管理器双击通常使用默认配置，默认设备监听与手柄预览均开启。

首次安装依赖时，在 station 目录执行（已有 `.venv` 时不必重建）：

    python -m venv .venv
    .\.venv\Scripts\python.exe -m pip install -r groundstation/requirements.txt

保留原终端启动方式：

    .\.venv\Scripts\python.exe -B -m groundstation

设备网卡地址或端口不同时，可在 PowerShell 中先设置：

    $env:URGC_DEVICE_HOST = "192.168.57.100"
    $env:URGC_DEVICE_PORT = "8800"
    .\URGC.cmd

只查看网页骨架、不监听设备端口时：

    $env:URGC_DEVICE_LINK_ENABLED = "0"
    .\URGC.cmd

服务默认只监听 127.0.0.1:8000：

- GET /api/v1/health：后端进程健康状态；
- GET /api/v1/state：完整只读状态快照；
- GET /api/v1/input/gamepad：核心手柄采样、质量及基础映射意图；
- GET /api/v1/recording：本次设备会话的记录目录、文件、行数及写入错误；
- GET /api/v1/sessions：分页历史会话；`/{source}/{name}`读取文件列表，`/files/{filename}`下载原文件；
- WS /api/v1/ws/state：遥测与手柄共享推送，按 100ms 周期合并变更/发送新鲜度心跳；
- WS /api/v1/ws/control：本机页面的单操作者控制连接，`acquire/heartbeat/release`，默认关闭；
- WS /api/v1/ws/mission：八桨有线任务命令，仅 `URGC_SOURCE=rov`、艇型 `auv8` 且显式设置
  `URGC_MISSION_ENABLED=1` 时可用；仅本机 Origin，同时一个操作者；
- /docs：FastAPI 自动接口文档。

## 有线数据入口（2026-12-11）

`URGC_SOURCE` 一次只选一个入口，换入口前先在管理窗口“退出核心”，再在新的 PowerShell 窗口设置变量。
以下命令按注明的目录运行。本轮 Windows 地面站已与控制仓 `9272b15` 联调，通过离线 H7 快照、Hippo 仿真录包，以及 Vue 页面到八桨 C++ 模拟执行器的任务试验。真实艇载执行器及现场拔线仍待验收。

| `URGC_SOURCE` | 数据从哪来 | 设备端口 | 手柄/网页手控 | 站端会话记录 |
|---|---|---|---|---|
| `direct`（默认） | URGC 自己监听板端 TCP | 独占 8800 | 按原规则，`URGC-Control.cmd` 开启 | 原 raw/CSV/质量记录 |
| `contcp` | `contcp_t.py` 的本机 `127.0.0.1:8801/snapshot` | CLI 独占 8800，URGC 不监听 | 关闭 | 不重复记录，显示 CLI 实验记录状态 |
| `rov` | 艇端 `rov_groundstation_bridge` 的 TCP 逐行 JSON | 默认 `127.0.0.1:8810` | 关闭 | `raw.log` 存艇端原帧，`events.jsonl` 存会话起止 |

**滑翔机：CLI 控制、网页观察。**

    # 窗口一（仓库根目录）：CLI 独占 8800
    python -B station/contcp_t.py

    # 窗口二（station 目录）
    $env:URGC_SOURCE = "contcp"
    .\URGC.cmd

CLI 改用其他快照端口时，两个窗口都设 `$env:UG_MONITOR_PORT`。CLI 未运行时网页显示断开；
CLI 在而板端未连时，显示 CLI 报告的板端状态。

**Hippo（四桨）只读遥测。** 艇端先启动 `ros2 launch rov_bringup wired_telemetry.launch`
（命令与话题见控制仓 `ROV_Control/README.md` §18）。网关默认只监听艇端回环，笔记本另开窗口做 SSH 转发：

    ssh -N -o ServerAliveInterval=2 -o ServerAliveCountMax=3 -o ExitOnForwardFailure=yes `
      -L 8810:127.0.0.1:8810 -L 8811:127.0.0.1:8811 pi@192.168.50.2

用户名和有线 IP 按实际替换。然后：

    $env:URGC_SOURCE = "rov"
    .\URGC.cmd
    Invoke-RestMethod http://127.0.0.1:8000/api/v1/state | ConvertTo-Json -Depth 8

本项目的 Hippo 仿真录包使用 `origin:=bag use_odometry:=true source_clock:=sim`，播放时指定 `--topics /uuv00/odometry`，站端设 `$env:URGC_ORIGIN = "bag"`。

| 变量 | 默认 | 含义 |
|---|---|---|
| `URGC_ROV_HOST` / `URGC_ROV_PORT` | `127.0.0.1` / `8810` | 网关地址；网关直接监听有线 IP 时改为该 IP |
| `URGC_VEHICLE_ID` / `URGC_VEHICLE_TYPE` | `hippo` / `hippo4` | 须与艇端 `vehicle_id`/`vehicle_type` 一致，否则拒收并在 `device_link.last_error` 说明 |
| `URGC_ORIGIN` | `live` | `live/sim/bag/fixture`；`fixture` 只允许连本机回环 |
| `URGC_MISSION_ENABLED` / `URGC_MISSION_PORT` | `0` / `8811` | 八桨任务会话，只连本机 `127.0.0.1` 上的端口（经 SSH 转发到艇端） |
| `URGC_STATION_ID` | 主机名哈希 | 艇端区分台站；字母、数字、`-`、`_`，最长 96 |

站端判定：1 s 内没有新的有效帧即为断开，所有样本不再标实时；连接在、某一路停更时只有那一路过期。
艇端 `boot_id` 改变或重新连接时开新会话目录。

**八桨夹具。** 夹具遥测 `tools/fixture_auv8.py` 无参启动即监听 `127.0.0.1:8810`、5 Hz，
`vehicle_id=auv8-test`、`origin=fixture`，只能绑回环。启动后打印台站变量并进入交互命令（`help`）：
`stall/resume <传感器>` 单路停更，`drop <秒>` 整链断开，`hold <秒>` 连接保持但不发帧，
`dvl unlock` 失锁，`restart` 换 `boot_id`。任务服务在 WSL 运行，艇 ID 须与夹具一致：
`ros2 launch rov_bringup wired_mission.launch vehicle_id:=auv8-test origin:=fixture fixture_duration_s:=300.0`。这样一次模拟任务会持续超过 120 秒，便于验证执行中断网。

    .\.venv\Scripts\python.exe -B tools\fixture_auv8.py          # 窗口一

    $env:URGC_SOURCE = "rov"; $env:URGC_VEHICLE_ID = "auv8-test"; $env:URGC_VEHICLE_TYPE = "auv8"
    $env:URGC_ORIGIN = "fixture"; $env:URGC_MISSION_ENABLED = "1"
    .\URGC.cmd                                                     # 窗口二

ROV 来源时网页侧栏为“艇况总览 / 会话记录”。八桨且任务会话在线时，“艇况总览”内出现任务面板；
页面持有 `/api/v1/ws/mission` 连接即持有操作权，同一时刻只允许一个。`/api/v1/state` 的 `mission_link`
显示会话、最后确认时间和艇端任务记录；`state.capabilities.autonomous_mission` 只在夹具且会话在线时为 true。
命令消息格式：

| `op` | 字段（不得多也不得少） |
|---|---|
| `start` | `request_id`、`mission_id`、`goal={"frame_id":"home","x_m":…,"y_m":…,"z_m":…}` |
| `stop` | `request_id`、`mission_id` |
| `stop_active` | `request_id` |
| `query` | `mission_id` |

脚本示例见控制仓 README §18.9。写出后掉线时应答为 `result_unconfirmed_query_by_id`，用同一任务号查询，
不要换请求号重发。操作连接打开后任务链路若重连过，`start` 返回 `mission_session_changed`，需重新打开连接。艇端 `origin=live` 时 `start` 一律返回 `executor_unavailable`。
艇端失联规则：120 s 内恢复有效心跳则任务继续；满 120 s 艇端先请求停止，停止确认后请求上浮，
“已请求上浮”和“已上浮”分开记录。夹具回报不代表推进器动作。

frontend/dist 存在时会由核心托管；开发阶段可单独运行 Vite。不要使用多 worker：设备 TCP
socket 必须只有一个所有者，多 worker 会产生多个互相竞争的核心实例。

## 会话记录

默认自动记录到 station/logs/sessions 下的独立会话目录。每次设备 TCP 连接建立新目录：

- raw.log：主机收包时间和收到的完整文本行，包含未通过解析的行；不是逐字节抓包。
- events.jsonl：会话建立、断开原因。
- control.jsonl：控制接管/阶段/退出、实际发送结果及对应输入；首次控制事件创建。
  `send_start_ns/send_end_ns`包围实际sendall，`success`只表示该次socket写入结果；
  每条绑定设备session_id与control_id。退出中立和释放分别记录，磁盘故障不会阻断停止发送。
- ekf_日期_时间.csv、ctl_日期_时间.csv、worm_日期_时间.csv：复用旧 CLI 的列定义，
  相应主题首次到达时创建。host_iso 使用实际接收时的 UTC 时间。
- battery/rdss/gps/io/uart7_raw_日期_时间.csv：相应主题首次到达时创建，保留协议原值。
- telemetry_quality.jsonl：旁路质量记录，以 `topic/csv_file/row_index` 关联 CSV 数据行（不含表头，从1起）。
  `frame` 保存本次报文的字段有效性；`state` 保存同锁发布后核心保留样本的年龄、有效性和 `duplicate`。
  重传仍完整进入原始行与 CSV，但不会刷新核心最新值；同身份载荷冲突时，`frame` 与 `state` 可不同。
  `received_ns` 为该批字节实际收包时的主机单调时间，后台写盘等待不会改变它。
  RAW 维持独立原文记录，不生成质量行；独立调用记录器但没有发布状态时 `state=null`，不虚构新鲜度。

CSV 可以交给原绘图工具，输入目录需指定到对应会话目录；旧默认目录不会自动递归查找 sessions。
记录由有界队列和单独磁盘线程完成。写入失败或队列溢出会报告 error/dropped_records，
不会伪装为完整记录。当前按行 flush，不保证操作系统或机器突然掉电时最后数据已物理落盘。
原始数据/CSV保留故障 nan，网页快照将非有限值转换成 null 并附无效原因。

可用环境变量 URGC_LOG_DIR 指定目录；URGC_RECORDING_ENABLED=0 可禁用记录。
禁用设备链路时也不会创建日志。“会话记录→历史会话”统一浏览Web的logs/sessions与CLI的
logs/control/experiments，分页查看完整性并下载原文件；旧实验目录和格式不迁移、不重写。
历史曲线回放尚未实现。

## 手动控制模块

`station/manual_control.py`是CLI与Web共享的纯状态机；`step()`接收输入和CTL/WRM快照，
返回订阅/发送意图，`begin_send/complete_send`记录发送尝试及结果。尾舵积分、短B回中、
接管条件和中立/释放数据都由该模块定义。
`control_service.py`托管20ms循环，每次只取最新输入；操作者500ms租约、浏览器100ms心跳，
手柄与网页输入均受200ms输入超时约束。`EthernetRealtimeLink.send_manual_packet()`
在同一发送锁内重新检查连接身份及发送资格，不保留待重放运动队列。
原有板端STREAM租约约2.5秒；请求/已发送/板端状态/机械响应分别呈现。
核心默认只接受本机工作台来源，控制WS断开会撤销所属会话，其他观察窗口不能释放它。

## 数据质量

state.required_topics / missing_topics 说明本阶段期望的三个主题是否齐备。
fresh 仅表示接收时间满足阈值；quality 和 invalid_fields 表示字段有效性，
不能把任何一个标志单独当作允许控制的依据。数值有限但板端判为无效时，原数保留供诊断，
正常监视面板应显示不可用。网页另用本地时钟检测推送中断，不依赖下一条后台心跳才变灰。

后端与网页现已对齐 PID 计算反馈、pitch 校准参考/驱动反馈、roll 独立参考和 EKF uint32 有效位规则。
PID 请求目标与故障诊断原值仍保留；GPS/IMU 气压的独立有效性规则不受此改动影响。
同主题、同来源、同会话的连续相同 `(schema, seq, t_ms)` 帧不刷新值、接收年龄或状态版本；
缺失合法身份时不去重，连接新会话/清空状态后重新接收。这是连续重传检测，不按板时大小推断乱序或重启。

后续实施和验收安排统一记录在仓库根目录的本地 `project_status.md`（不随 Git 分发）。

## 本地验证

在仓库根目录，使用已装 requirements 的 station/.venv：

    station\.venv\Scripts\python.exe -B -m unittest discover -s station/tools -p 'test_groundstation_*.py' -v
    station\.venv\Scripts\python.exe -B -m unittest discover -s station/tools -p 'test_frontend_*.py' -v
    station\.venv\Scripts\python.exe -X utf8 -B station/tools/verify_groundstation_workbench.py
    station\.venv\Scripts\python.exe -X utf8 -B station/tools/verify_groundstation_control.py

浏览器项需要先构建前端，默认使用 Windows 已安装的 Edge，可用 --edge 指定浏览器路径。
它只运行明确标记的本地测试夹具，验证三个视口的五个页面、纯黑/渐变/导航样式、
关键表格完整可见、长记录路径、缺失有效位、非有限数、遥测停流、恢复和核心断开；
另验证假手柄按住/松开、槽位选择保持、无板端预览、手柄独立过期及全程无HTTP写请求。
截图默认输出到仓库 `.buildtmp/urgc-workbench-check`，检查完清理本次产物。
不会启动设备 8800 监听，也不代表真实板端或控制功能验收通过。
控制夹具使用真实核心状态机和纯内存发送端，覆盖pointer松开/触摸取消、失焦/隐藏/切页、
租约与再次接管及合成手柄拔出；输出目录为`.buildtmp/urgc-control-check`或指定`--output`。
