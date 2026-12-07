# FeedPosLoop 接入说明（TwinCAT 台架 / CSV 速度模式）

> 目标：用**速度模式（CSV）**跑送纸凸轮，位置闭环由 PLC 侧自己算，验证效果。
> 算法：`FeedPosLoop.h`，照搬 6C 工程 `MC_POSCONTROL` 的 `v_cmd = Kp×误差 + Kff×参考速度`。
> 改动：**新增 1 个文件 + 改 3 处**，全部可一键回退。

---

## 0. 为什么这么改

| 项 | CSP（现在） | CSV + FeedPosLoop（改后） |
|---|---|---|
| 6060h | 8 | **9** |
| 607Ah | 每拍下发 | **不发**（CSV 下无效） |
| 60FFh | 恒 0 | **位置环输出** |
| 位置闭环在哪 | 驱动器内部 | **PLC（本模块）** |
| 60B1h | 速度前馈 | 清 0（前馈已并入 60FF） |
| 60B2h | 转矩前馈 | 清 0（本版不验证转矩前馈） |

前馈不用重做：`m_testSeq.feedVelFf[]` 本来就是"凸轮速比×主轴速度×增益×方向"，
直接喂给位置环的 `refVelUnit` 即可，单位一致（都是指令单位/s）。

---

## 1. 新增文件

把 `FeedPosLoop.h` 放到 `WASR_TC` 工程目录（和 `MiniSpdLoop.h` 同级）。
**header-only，不用加到工程文件列表**，只要 include 得到就行。

---

## 2. 改动一：`WASR_TC.cpp` 顶部加 include

在现有 include 之后加一行：

```cpp
#include "FeedPosLoop.h"
```

---

## 3. 改动二：加文件级实例（**放在文件顶部 include 之后**）

> ⚠ 位置必须在 `DriveOutput_Run`（约 2156 行）之前，否则编译报“未声明”。
> 放文件顶部最稳，也最显眼。

```cpp
///////////////////////////////////////////////////////////////////////////////
// PLC 位置环（CSV 速度模式验证）
//
// 为什么放文件级 static 而不是 CWASR_TC 的成员：
//   加数据成员会改 TMC 布局 → 要升版本号 + 改 tsproj 两处 ClassFactoryId
//   + 重新编译 tmx（踩过的坑）。台架只有一个模块实例，static 完全够用。
///////////////////////////////////////////////////////////////////////////////
static FeedPosLoop g_posLoop[SITE_AXIS_MAX];
static bool        g_posLoopInit = false;

// ★ 总开关：false = 完全走原来的 CSP 路径（默认，行为不变）
//   验证时改成 true，但**必须先 Enable=0**，否则运行中切模式 = 指令跳变。
static bool g_posLoopEnable = false;

static void EnsurePosLoopInit()
{
	if (g_posLoopInit) {
		return;
	}
	for (int i = 0; i < SITE_AXIS_MAX; i++) {
		g_posLoop[i].SetDefaults();
		g_posLoop[i].kp             = 30.0;   // 1/s，先从 30 起，别一上来给 100
		g_posLoop[i].kff            = 1.0;    // 前馈全给
		g_posLoop[i].ffSign         = 1.0;    // 60FF 与 60B1 反向时改 -1
		g_posLoop[i].ffFilterSec    = 0.0;
		g_posLoop[i].vMaxUnit       = 0.0;    // 0 = 不限。建议先给软限，见第 6 节
		g_posLoop[i].vSlewUnitPerS2 = 0.0;    // 0 = 不限
		g_posLoop[i].deadbandUnit   = 0.0;
	}
	g_posLoopInit = true;
}
```

---

## 4. 改动三：`DriveOutput_Run`（约 2156~2214 行）

把整个函数体的分支部分替换成下面这段（结构不变，只加了 `effMode` 和位置环分支）：

```cpp
void CWASR_TC::DriveOutput_Run(ServoIO* pServo, int nAxis, float fSpdCmd, bool bOpEnabled)
{
	if (pServo == NULL) {
		return;
	}
	int nSlot = SlotOfServo(m_apServo, pServo);

	// PLC 位置环打开时：强制走 CSV，完全接管输出
	// （6060 那边在 CiA402_Update 里同步强制 CSV，两处必须一致）
	const int effMode = g_posLoopEnable
		? (int)SpeedTestSequencer::DRIVE_CSV
		: (int)m_testSeq.driveMode;

	if (effMode == (int)SpeedTestSequencer::DRIVE_CSP) {
		// ---- 原样不动：CSP 分支 ----
		double fPos = m_testSeq.posCmdOut[0];
		if ((nAxis >= 0) && (nAxis < SITE_AXIS_MAX)) {
			fPos = m_testSeq.posCmdOut[nAxis];
		}
		pServo->Outputs->Target_position = PosToLong(fPos);
		pServo->Outputs->Target_velocity = 0;
		pServo->Outputs->Target_torque   = 0;
		pServo->Outputs->Velocity_offset =
			PosToLong(((nAxis >= 0) && (nAxis < SITE_AXIS_MAX)) ? m_testSeq.feedVelFf[nAxis] : 0.0);
		double fTorFf = ((nAxis >= 0) && (nAxis < SITE_AXIS_MAX)) ? m_testSeq.feedTorFf[nAxis] : 0.0;
		if (fTorFf >  32767.0) { fTorFf =  32767.0; }
		if (fTorFf < -32768.0) { fTorFf = -32768.0; }
		pServo->Outputs->Torque_offset = (SHORT)fTorFf;
		pServo->Status.TorCmd_PcSend     = 0.0f;

	} else if (effMode == (int)SpeedTestSequencer::DRIVE_CST) {
		// ---- 原样不动：CST 分支 ----
		float torCmd = (bOpEnabled && (nAxis == 0)) ? m_testSeq.torCmdOut : 0.0f;
		if (torCmd >  (float)WASR_TC_TORLIM) torCmd =  (float)WASR_TC_TORLIM;
		if (torCmd < -(float)WASR_TC_TORLIM) torCmd = -(float)WASR_TC_TORLIM;
		SHORT torOut = (SHORT)torCmd;
		pServo->Outputs->Target_velocity = 0;
		pServo->Outputs->Target_torque   = torOut;
		pServo->Outputs->Velocity_offset = 0;
		pServo->Outputs->Torque_offset   = 0;
		pServo->Status.TorCmd_PcSend     = (float)torOut;

	} else {
		// ---- CSV ----
		double velUnit = 0.0;

		if (g_posLoopEnable && (nAxis >= 0) && (nAxis < SITE_AXIS_MAX)) {
			// 位置环接管
			EnsurePosLoopInit();
			FeedPosLoop& lp = g_posLoop[nAxis];

			// 参考位置：与 CSP 下发的 607A 同源
			//   原点 + 凸轮位移(mm) × 换算(指令单位/mm)
			// 不用 posCmdOut 是因为它在非 CSP 分支不一定刷新；
			// 这三个量是凸轮状态机的原始输出，每拍都更新。
			const double refUnit = m_testSeq.feedActPos0[nAxis]
			                     + m_testSeq.feedCmdMm[nAxis] * m_testSeq.feedMmToUnit[nAxis];
			// 实际位置：必须是 unwrap 后的单调 double，不能用 6064 原始 int32
			const double actUnit = m_afActPosUnits[nAxis];
			// 速度前馈：指令单位/s，已含增益和机械方向
			const double ffUnit  = m_testSeq.feedVelFf[nAxis];

			lp.Step(m_dtSec, bOpEnabled, refUnit, actUnit, ffUnit);
			velUnit = lp.velCmdUnit;
		} else {
			// 原 CSV 逻辑：只有轴0 跟速度曲线
			velUnit = (nAxis == 0) ? (double)(fSpdCmd / m_speedScaleServo[nSlot]) : 0.0;
		}

		pServo->Outputs->Target_velocity = (LONG)velUnit;
		pServo->Outputs->Target_torque   = 0;
		pServo->Outputs->Velocity_offset = 0;   // 前馈已并入 60FF，60B1 必须清 0
		pServo->Outputs->Torque_offset   = 0;
		pServo->Status.TorCmd_PcSend     = 0.0f;
	}

	pServo->Status.SpdCmd = (nAxis == 0) ? fSpdCmd : 0.0f;
}
```

> **注意**：`Velocity_offset = 0` 这一句在位置环模式下是关键安全点。
> 位置环已经把前馈算进 60FF 了，如果 60B1 还留着非零值，就是双份前馈。

---

## 5. 改动四：`CiA402_Update` 的模式选择（约 2288 / 2309 行）

**① 2288 行附近**

```cpp
	SHORT modeDrive = g_posLoopEnable
		? DriveModeCode(SpeedTestSequencer::DRIVE_CSV)
		: DriveModeCode(m_testSeq.driveMode);
```

**② 2309 行**

```cpp
	// 原：轴0 跟实验模式，轴1..3 固定 CSP（只跑凸轮）
	// 改：位置环模式下 4 根轴全部走 CSV，否则轴1..3 的位置环输出没人接
	SHORT mode = g_posLoopEnable
		? modeDrive
		: ((a == 0) ? modeDrive : DriveModeCode(SpeedTestSequencer::DRIVE_CSP));
```

---

## 6. 上机顺序（顺序错了会白跑）

### 第 1 步：纯 P，不接前馈，验方向

```cpp
g_posLoopEnable = true;      // 但先 Enable=0 再改，改完再 Enable=1
kp  = 10.0;                  // 小一点
kff = 0.0;                   // ★ 先关前馈
```

跑 100 m/min 小凸轮，看 Trace：

| 录什么 | 期望 |
|---|---|
| `posErrUnit` | 加速段正（落后）、减速段负，量级几十万指令单位（≈几 mm） |
| `velCmdUnit` | 跟从轴速度同形状，方向与 `A1.fActVelocity` 一致 |
| `m_afActPosUnits` | 跟着凸轮走，不发散 |

**方向错了会立刻发散**（误差越来越大、速度指令撞限幅）。这时把 `ffSign` 留着不动，
先把 `kp` 改成 -10 试一拍——如果 -10 收敛，说明位置通道方向与 60FF 相反，
**不是改 kp 符号，而是要在 CSV 分支给 `velUnit` 乘 -1**（或改 `feedFfDir`）。

> 更快的判断：CSP 下 607A 增加时 6064 增加；CSV 下给 60FF 正值时看 6064 增加还是减少。
> 两者一致就不用管方向。

### 第 2 步：加前馈

```cpp
kff = 1.0;
```

如果误差立刻变小、同步段接近 0 → 前馈方向对。
如果误差反而变大（甚至反向）→ `ffSign = -1.0` 再试。

> 原因：`feedVelFf` 已经乘过 `feedFfDir`（机械反转轴填了 -1），那是给 60B1 用的。
> 60FF 的方向定义不一定和 60B1 一致，所以要单独确认一次。

### 第 3 步：加 Kp

```
10 → 20 → 30 → 50 → 70
```

每档看两件事：
- 同步段误差有没有继续变小
- 有没有出现高频抖动 / 电流噪声（有就退回上一档）

125µs 下延迟约 1~2 拍，Kp 到 70~100 一般还稳；到 150 以上开始容易叫。

### 第 4 步：A/B 对照

同一凸轮、同一速度，CSP+60B1 跑一遍，CSV+位置环跑一遍，把 `posErrUnit`
（换算成 mm）叠在一起看。这是这个实验真正的产出。

---

## 7. 软限幅怎么给（"限制不要写太死"）

`vMaxUnit` 默认 0 = 不限幅。验证阶段建议给一个**宽松但不失控**的值：

```
vMaxUnit = 从轴最高速度(指令单位/s) × 1.5
         = 5833 mm/s × 42941 × 1.5 ≈ 3.8e8      (350 m/min 工况)
```

给 0 的风险：原点没对齐、使能瞬间误差很大时，`Kp×误差` 可以到几千万，
电机会猛冲一下。给 1.5 倍只是防"明显不合理"，不影响正常跟踪。

同理 `vSlewUnitPerS2` 默认 0（不限）。**不建议一上来就开**——斜率限制会让
位置环跟不上凸轮，误差反而变大。

---

## 8. 回退

```cpp
g_posLoopEnable = false;   // Enable=0 时改，改完再 Enable=1
```

一行回到原 CSP 路径，`FeedPosLoop.h` 留着不影响任何东西。

---

## 9. 三个已知限制（这版故意不做）

| 项 | 为什么不做 |
|---|---|
| 转矩前馈（60B2） | CSV 分支清 0 了。要验证的话把 `Torque_offset` 改成 `feedTorFf[nAxis]`，但要先确认 60B2 在 CSV 下不被驱动器忽略 |
| 积分项 | 6C 原版就是纯 P。凸轮连续运动，静差由前馈补；加 I 会在零速保位时积分饱和 |
| 位置保持 | 未使能时输出 0。CSP 下靠 `607A=6064` 冻结，CSV 下没有等价物；停机阶段请让序列器把 `feedCmdMm` 停在终点（它现在就是这么做的） |

---

## 10. 一个必须记住的坑

**模式切换只能在 Enable=0 时做。**

CSP↔CSV 运行中切换，驱动器会重新解释 607A/60FF：
- CSP→CSV：60FF 从 0 变成位置环输出，如果此时误差不为 0，就是一次速度阶跃
- CSV→CSP：607A 可能还是切走之前的旧值，驱动器会按旧目标猛追

正确顺序永远是：`Enable=0` → 等所有轴 IDLE → 改 `g_posLoopEnable` → `Enable=1`。
