# 台架 PLC 位置环（CSV 速度模式）— 已接入说明

> 状态：**已接入 `WASR_TC.cpp`**，由 `TestScriptConfig.h` 的 `POSLOOP_ENABLE` 开关控制。
> 默认 `0`（关闭），此时行为与原 CSP 路径**完全一致**。
> 算法：`FeedPosLoop.h`，照 6C 工程 `MC_POSCONTROL`：`v_cmd = Kp×误差 + Kff×参考速度`。

---

## 1. 改了哪几处

| 文件 | 改动 |
|---|---|
| `TestScriptConfig.h` | 末尾新增 `POSLOOP_*` 配置块（开关 + 7 个参数） |
| `FeedPosLoop.h` | 新增（header-only 纯算法，不依赖任何工程类型） |
| `WASR_TC.cpp` 顶部 | `#include "FeedPosLoop.h"`；文件级 `g_posLoop[]` / `g_posLoopEnable` / `EnsurePosLoopInit()` |
| `WASR_TC.cpp` `DriveOutput_Run` | 加 `effMode`；CSV 分支里位置环接管；`SpdCmd` 回读改为实际下发值 |
| `WASR_TC.cpp` `CiA402_Update` | 位置环模式下 6060h 强制 9，**轴 1..3 也从 CSP 改 CSV** |
| `WASR_TC.cpp` 状态回显 | `Driver_Modes_of_operation` 跟着显示 9 |

**没有改**：`CWASR_TC` 的数据成员、`WASR_TC.tmc`、`tsproj`、版本号。
状态放文件级 static，所以**不用升 TMC 版本、不用改 tsproj 的 ClassFactoryId**。

---

## 2. 开关怎么用

只改一个宏：

```c
// TestScriptConfig.h
#define POSLOOP_ENABLE            0     // 0 = 原 CSP 路径；1 = CSV + PLC 位置环
```

它不是 `#if`，而是包成 `const bool`：

```cpp
static const bool g_posLoopEnable = (POSLOOP_ENABLE != 0);
```

好处是**代码只有一套**，`0` 时编译器把 `if` 分支当死代码折叠，行为和原来一致；
不用维护两套分支，也不会因为忘了同步 `#else` 出现“关不干净”。

> ⚠ 这是**编译期**开关。要在线切必须加 TMC 字段（要升版本 + 改 tsproj 两处），
> 当前没做。验证阶段改一次编译一次即可。

---

## 3. 参数（都在 `TestScriptConfig.h`）

| 宏 | 默认 | 含义 |
|---|---|---|
| `POSLOOP_KP` | 30.0 | 位置环增益 [1/s]，125µs 下 30~70 一般可用 |
| `POSLOOP_KFF` | 1.0 | 速度前馈比例，1.0 = 全给（前馈量已含增益和机械方向） |
| `POSLOOP_FF_SIGN` | +1.0 | 前馈方向；60FF 与 60B1 反向时填 -1 |
| `POSLOOP_FF_FILTER_SEC` | 0.0 | 前馈低通，0 = 不过滤 |
| `POSLOOP_VMAX_UNIT` | 0.0 | 速度指令限幅 [指令单位/s]，**0 = 不限** |
| `POSLOOP_SLEW_UNIT_PER_S2` | 0.0 | 速度变化率限制，0 = 不限 |
| `POSLOOP_DEADBAND_UNIT` | 0.0 | 保位死区 [指令单位]，0 = 无 |

**建议第一次上机时给 `POSLOOP_VMAX_UNIT` 一个软限**，防止原点没对齐时猛冲：

```
350 m/min：5833 mm/s × 42941 ≈ 2.5e8，给 1.5 倍 ≈ 3.8e8
```

---

## 4. 数据从哪来（不用额外接线）

| 位置环输入 | 取自 | 单位 |
|---|---|---|
| 参考位置 | `feedActPos0[n] + feedCmdMm[n] × feedMmToUnit[n]` | 指令单位 |
| 实际位置 | `m_afActPosUnits[n]`（已 unwrap 的单调 double） | 指令单位 |
| 速度前馈 | `feedVelFf[n]`（已含增益 + 机械方向） | 指令单位/s |
| 输出 | `Outputs->Target_velocity`（60FF） | 指令单位/s |

参考位置**故意不用 `posCmdOut`**：它在非 CSP 分支不一定每拍刷新。
`feedActPos0 + feedCmdMm × feedMmToUnit` 和 CSP 下发 607A 的公式同源
（`SpeedTestSequencer.cpp:1259`），所以两种模式下参考轨迹完全一致，可以直接对比。

---

## 5. 上机顺序

### 第 1 步：纯 P，验方向

```c
#define POSLOOP_ENABLE   1
#define POSLOOP_KP       10.0
#define POSLOOP_KFF      0.0     // ★ 先关前馈
```

**先 `Enable=0`，改宏，重新编译下载，再 `Enable=1`。**

跑 100 m/min 小凸轮，Trace 看：

| 量 | 期望 |
|---|---|
| `m_afActPosUnits` | 跟着凸轮走，不发散 |
| `Status.SpdCmd` | 跟从轴速度同形状，方向与 `fActVelocity` 一致 |
| `Target_velocity`（60FF） | 与 SpdCmd 同向 |

**如果误差越跑越大 → 方向反了**，不是改 Kp 符号，而是确认 60FF 与位置通道是否同向。

### 第 2 步：加前馈

```c
#define POSLOOP_KFF      1.0
```

误差变小 → 方向对；反而变大 → `POSLOOP_FF_SIGN` 改 `-1.0`。

### 第 3 步：加 Kp

`10 → 20 → 30 → 50 → 70`，每档看同步段误差和高频抖动。

### 第 4 步：A/B 对照

`POSLOOP_ENABLE=0`（CSP + 60B1）跑一遍，`=1`（CSV + 位置环）跑一遍，
同凸轮同速度，把误差曲线叠起来。这是这个实验真正的产出。

---

## 6. 回退

```c
#define POSLOOP_ENABLE   0
```

重新编译下载即回到原 CSP 路径。`FeedPosLoop.h` 留着不影响任何东西。

---

## 7. 四个必须知道的点

**① 切换只能在 Enable=0 时做。**
CSP↔CSV 运行中切换，60FF 从 0 跳到位置环输出 = 一次速度阶跃；
反向切换时 607A 还是旧值，驱动器会猛追。

**② 位置回绕必须用 `m_afActPosUnits`。**
它是 unwrap 后的单调 double。拿 6064 原始 int32 相减，跨 2^31 会得到 ±4e9 的假误差，
乘 Kp 直接飞车。

**③ 60B1 已清零，不要重复加。**
位置环已经把前馈算进 60FF 了，CSV 分支里 `Velocity_offset = 0` 是刻意的。
如果改成 `feedVelFf`，就是双份前馈 → 反向超调。

**④ 转矩前馈（60B2）在 CSV 分支被清 0。**
这版只验证速度环。要同时验转矩前馈，把 `Torque_offset` 改成 `feedTorFf[nAxis]`，
但要先确认 60B2 在 CSV 下不被驱动器忽略。
