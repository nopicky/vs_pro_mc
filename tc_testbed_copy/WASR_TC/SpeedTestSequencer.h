///////////////////////////////////////////////////////////////////////////////
// SpeedTestSequencer.h
// @brief  实验序列器: 按 ExperimentType_T 生成速度指令 / 转矩指令。
//
// 实验 (激励参数见 TestScriptConfig.h, 频点表见 TestScanTables.h):
//   Manual            不启动实验, 速度指令由 PLC 直接给; SigOffset 是负载侧基准转矩。
//   StepResponse      SigOffset (中心) ± SigAmp 的阶跃, 时序 STEP_TEST_*。
//   WaveResponse      SigOffset (基础速度) + SigAmp × 波形, 频率 SigFreq;
//                     0 Hz 只给基础速度, 运行中可改。
//   VelocitySweep     SigOffset + SigAmp × 正弦, 频点 SweepFreqTable, SigFreq 回读当前频点。
//   TorqueSweep       上位机速度环稳住 SigOffset, SigAmp [0.1% 额定] 扫频正弦叠加在
//                     转矩输出上, SigFreq 回读当前频点。
//   LoadDisturbScan   驱动侧速度载波 (LOADSCAN_TEST_*) + 负载侧转矩
//                     SigOffset + 正弦 (频率/幅度见 LoadScanFreqTable 与 LOADSCAN_TEST_AMP_*),
//                     SigFreq / SigAmp 回读当前段。
//   PosLoopWave       伺服工作在 CSP(8): 目标位置 = SigOffset (原点) + SigAmp × 波形,
//                     频率 SigFreq; 全程指令单位, 0 Hz 冻结相位。
//   VelocityClosedLoopPRBS  速度闭环 PRBS: 先到 SigOffset (基础速度), 静置后
//                     叠加 PRBS (±SigAmp, 位速率 = SigFreq), 只输出激励序列,
//                     不对频响做任何在线计算 (离线用录波数据做 FFT)。
//   FeedCamTest       送纸凸轮: 伺服 CSP(8), 虚拟主轴相位驱动 4 条五次曲线凸轮,
//                     SigOffset = 主轴线速度 [m/min],
//                     SigAmp = 主轴正弦扰动幅值 [mm/s 绝对] (0 = 不加扰动;
//                              对标 100 m/min→500 mm/s、260 m/min→260 mm/s),
//                     SigFreq = 扰动频率 [Hz]: FEED_DIST_SWEEP_ENABLE=0 时是用户输入,
//                     =1 时自动扫频、SigFreq 变成当前频点回读 (每档驻留 DWELL_S 秒,
//                     换档对齐凸轮圈末)。扰动**只对虚拟主轴有效** —— 真实主轴
//                     由机械驱动, 没有注入入口 (会置 feedDistIgnored 并打 Trace)。
//                     启停用 **bFeedStart** (1=送纸/续送, 0=停止)。
//                     轴号≠槽位号: 对拖时轴0 在 Servo1, 对应关系见 Status.AxisNSlot。
//
// 注入信号统一口径: SigFreq [Hz] / SigAmp / SigOffset, 单位随实验:
//   速度实验 (Step/Wave/Sweep/TorqueSweep): SigAmp [rpm], SigOffset [rpm]
//   转矩扫频:  SigAmp [0.1% 额定转矩], SigOffset 是基础速度 [rpm]
//   负载扫描:  SigOffset [0.1% 额定转矩] 是负载侧基准转矩, SigAmp 回读 [% 负载额定]
//   位置环波形: SigAmp [指令单位], SigOffset [指令单位] (原点)
//   PRBS:      SigAmp [rpm], SigOffset [rpm], SigFreq [Hz] 是 PRBS 位速率
//   送纸凸轮:  SigOffset [m/min] 线速度, SigFreq [Hz]/SigAmp [mm/s] 是主轴正弦扰动,
//              启停走独立位 bFeedStart
//   SigFreq 在扫频类实验里是回读 (序列器写), 其余实验是用户输入。
//
// 驱动侧模式 driveMode: 0 = CSV(9) 伺服自带速度环 (其余实验与 Manual),
//                       1 = CST(10) + 上位机速度环 (仅转矩扫频及其停机斜坡),
//                       2 = CSP(8) 位置指令 (位置环波形 / 送纸凸轮)。
// 停机: 实验结束或 Enable = 0 时按 TEST_RAMP_RATE 减速到 0 再禁用驱动器
//       (位置环波形为目标回基准位置, 保持 POSWAVE_TEST_HOLD_DUR 后禁用;
//        送纸凸轮为原地保持当前指令, 不回原点)。
//
// 用法 (每周期, 在 CiA402_Update 之前):
//   SpeedTestSequencer seq;
//   seq.Init(dtSec, 总惯量, 额定转矩, 转矩限幅);
//   seq.Update(m_Status.ExperimentType, &m_Status.Enable, &spdCmd,
//              spdFb, driveReady,
//              &m_Status.SigFreq, &m_Status.SigAmp, &m_Status.SigOffset,
//              &m_Status.bFeedStart, m_afActPosUnits);
///////////////////////////////////////////////////////////////////////////////
#pragma once

#include <math.h>

// 实验类型枚举 (ExperimentType_T)
#include "WASR_TCServices.h"
// 实验激励参数宏
#include "TestScriptConfig.h"
// 模块级配置 (主轴源 / 扰动幅值上限 / 耗时统计等)
#include "WASR_ControlConfig.h"
// 频点表
#include "TestScanTables.h"
// 转矩扫频用的上位机速度环
#include "MiniSpdLoop.h"
// 送纸凸轮实验 (FeedCamTest): 工艺状态机 / 虚拟主轴 / 负载谱
#include "FeedSequencer.h"
#include "VirtualMaster.h"
#include "LoadProfiler.h"
// 转矩前馈换算（60B2 通道的纯计算类，与 LMS 同文件不耦合）
#include "TorFfAdapt.h"
// 站点表: 送纸轴数上限 (SITE_AXIS_MAX)
#include "SiteConfig.h"

struct SpeedTestSequencer
{
    enum Mode {
        IDLE = 0,           // 空闲, 等待 Enable 上升沿
        SWEEP_TEST,         // 速度扫频
        TOR_SWEEP_TEST,     // 转矩扫频
        WAVE_TEST,          // 定频波形
        STEP_TEST,          // 阶跃
        LOAD_SCAN_TEST,     // 负载侧扰动转矩扫描
        POS_WAVE_TEST,      // 位置环定频波形 (CSP)
        PRBS_TEST,          // 速度闭环 PRBS + 增量频响
        FEED_CAM_TEST,      // 送纸凸轮: 虚拟主轴 + 4 轴五次曲线 (CSP)
        STOPPING,           // 减速到 0 / 幅值淡出, 准备禁用
        DONE                // 实验结束, 等待 Enable 释放
    };

    enum DriveMode {
        DRIVE_CSV = 0,      // 9  周期同步速度 (伺服自带速度环)
        DRIVE_CST = 1,      // 10 周期同步转矩 (上位机速度环)
        DRIVE_CSP = 2       // 8  周期同步位置 (本模块给目标位置)
    };

    enum SweepSub {
        SWEEP_ACTIVE = 0,   // 正弦输出中
        SWEEP_FINISHING,    // 完成当前整周期
        SWEEP_GAP,          // 频点间基础速度保持
        SWEEP_STANDBY,      // 启动: 0 rpm 保持
        SWEEP_RAMP_UP       // 启动: 匀加速到基础速度
    };

    enum WaveSub {
        WAVE_STANDBY = 0,   // 启动: 0 rpm 保持
        WAVE_RAMP_UP,       // 启动: 匀加速到基础速度
        WAVE_ACTIVE         // 基础速度 + 波形 (0 Hz 只给基础速度)
    };

    enum TorSweepSub {
        TOR_SWEEP_STANDBY = 0,  // 启动: 0 速保持 → 匀加速 → 基础速度保持
        TOR_SWEEP_MEASURE,      // 测量段 (仅一次): 测速度环平均转矩
        TOR_SWEEP_SETTLE,       // 静置段: 过渡到平均转矩
        TOR_SWEEP_ACTIVE,       // 震荡段: 平均转矩 + 扫频正弦
        TOR_SWEEP_FINISHING,    // 完成当前整周期
        TOR_SWEEP_RECOVER       // 恢复段: 交还速度环输出
    };

    enum LoadScanSub {
        LOAD_SCAN_STANDBY = 0,  // 启动: 0 速保持
        LOAD_SCAN_RAMP,         // 启动: 匀加速到载波中心速度
        LOAD_SCAN_GAP,          // 间隔段: 仅载波, 不注入扰动
        LOAD_SCAN_ACTIVE        // 当前 (频率, 幅度) 段: 载波 + 扰动
    };

    enum PosWaveSub {
        POS_WAVE_STANDBY = 0,   // 启动: 先只给原点并保持
        POS_WAVE_ACTIVE         // 原点 + 波形 (0 Hz 冻结相位)
    };

    enum PrbsSub {
        PRBS_STANDBY = 0,       // 启动: 0 rpm 保持
        PRBS_RAMP_UP,           // 启动: 匀加速到基础速度
        PRBS_SETTLE,            // 基础速度保持 (等速度环进稳态)
        PRBS_ACTIVE             // 基础速度 + PRBS (±幅值)
    };

    // Init 写入
    float dtSec;                  // 控制周期 [s]
    float torLim;                 // 转矩限幅 [0.1% 额定]

    // 公共状态
    Mode    mode;
    uint8_t prevEnable;
    float   elapsed;         // 当前相位计时 [s]

    // 速度扫频
    SweepSub sweepSub;
    uint8_t  sweepFreqIdx;          // SweepFreqTable 下标
    float    sweepSegElapsed;       // 当前频点计时 [s]
    int      sweepPrevCycle;        // 上一整周期序号
    uint16_t sweepCompletedCycles;  // 当前频点已完成整周期数
    float    sweepSubElapsed;       // GAP / FINISHING 计时 [s]

    // 阶跃
    uint8_t  stepPhase;             // 0=0 rpm, 1=base+Amp, 2=base-Amp

    // 定频波形
    WaveSub  waveSub;
    uint8_t  waveType;              // 1=正弦 2=三角 3=梯形 (宏固定)
    float    waveSubElapsed;        // 当前子相位计时 [s]
    float    wavePhase;             // 波形相位累积 [rad]

    // 位置环波形 (CSP)
    PosWaveSub posWaveSub;
    uint8_t    posWaveType;         // 1=正弦 2=三角 3=梯形 (宏固定)
    float      posWaveSubElapsed;   // 启动保持计时 [s]
    float      posWavePhase;        // 波形相位累积 [rad]
    // 已完成的完整周期数 (相位每回绕一次加 1, 用于 POSWAVE_TEST_CYCLES 自动结束)
    uint32_t   posWaveCycles;
    // 波形中心 [指令单位]: 宏给定的绝对位置, 运行中不变
    LONG       posCenter;
    // 停机保持计时 [s] (目标回基准位置后计时, 到 POSWAVE_TEST_HOLD_DUR 禁用)
    float      posStopElapsed;
    // 本拍各轴目标位置 [指令单位] (driveMode = DRIVE_CSP 时写入各轴 607Ah)
    // 用 double 累加: 绝对位置可达 2^31, float 尾数只有 24 位, 大位置下会丢小增量
    // [0] 同时供位置环波形等单轴实验使用; 送纸凸轮用到 [0..3]
    double     posCmdOut[SITE_AXIS_MAX];

    // 转矩扫频
    TorSweepSub torSweepSub;
    uint8_t     torSweepStartPhase;     // 启动段子相位: 0=0 速, 1=匀加速, 2=基础速度保持
    uint8_t     torSweepFreqIdx;        // TorSweepFreqTable 下标
    float       torSweepSegElapsed;     // 当前频点计时 [s]
    int         torSweepPrevCycle;      // 上一整周期序号
    uint16_t    torSweepCompletedCycles;// 当前频点已完成整周期数
    float       torSweepSubElapsed;     // 各子相位计时 [s]
    float       torSweepBlend;          // 速度环输出权重 [-] (1=纯速度环, 0=纯平均转矩)
    float       torSweepSine;           // 本拍扫频正弦 [0.1% 额定转矩]
    float       torSweepBaseTorque;     // 测量段平均转矩 [0.1% 额定转矩]
    float       torSweepMeasAccum;      // 测量段累加值 [0.1% 额定转矩]
    uint32_t    torSweepMeasCount;      // 测量段采样数

    // 负载侧扰动扫描
    uint16_t    loadScanFreqIdx;        // LoadScanFreqTable 下标
    uint8_t     loadScanAmpIdx;         // 幅度步序号
    uint8_t     loadScanAmpSteps;       // 幅度步数 (LOADSCAN_TEST_AMP_STEPS)
    uint8_t     loadScanStarted;        // 1 = 起始驻留已结束
    uint8_t     loadScanGapNext;        // GAP 后去向: 0=同频下一幅度, 1=下一频率
    LoadScanSub loadScanSub;
    float       loadScanSubElapsed;     // GAP / ACTIVE 计时 [s]
    float       loadScanSegElapsed;     // 当前段计时 [s]
    int         loadScanPrevCycle;      // 上一整周期序号
    uint16_t    loadScanCycles;         // 当前段已完成整周期数
    float       driveWavePhase;         // 载波相位 [rad]
    float       distPhase;              // 扰动相位 [rad] (每段从 0 起)
    float       loadTorInj;             // 负载侧注入转矩 [0.1% 额定], 其余实验为 0

    // 速度闭环 PRBS
    PrbsSub  prbsSub;
    float    prbsSubElapsed;        // 启动/静置计时 [s]
    float    prbsSegElapsed;        // PRBS 段计时 [s]
    uint16_t prbsReg;               // LFSR 状态 (0 会卡死, 用全 1 初始化)
    float    prbsAcc;               // 当前 bit 已计时 [s]
    float    prbsBit;               // 当前 bit 输出 [-1, +1]

    // 送纸凸轮实验 (FEED_CAM_TEST): 虚拟主轴 + 凸轮状态机
    // 轴数由站点表 (Status.SiteProfile) 决定: 1~4 个驱动轴各跑一条凸轮,
    // 每轴位置指令进 posCmdOut[0..3], 由挂载层按槽位下发
    CFeedSequencer feedSeq;         // 送纸工艺状态机 (含 4 轴凸轮)
    CVirtualMaster feedMaster;      // 虚拟主轴
    // ---- 真实主轴编码器（2026-11-26 主轴编码器方案）----
    // 相位源二选一（WASR_ControlConfig.h 的 MASTER_SRC 编译期宏决定）：
    //   feedUseExtMaster=false: 虚拟积分主轴（台架仿真，feedMaster.tick 老路径）
    //   feedUseExtMaster=true : 挂载层每拍把 MasterEnc 算好的周期相位写进
    //                           feedExtMasterPhase，本层直接取用（不调 feedMaster）
    // 本层不碰 6064/PDO，挂载层不碰凸轮 —— 主轴来源对凸轮算法透明。
    bool   feedUseExtMaster = false;
    double feedExtMasterPhase = 0.0;  // 真实主轴周期相位 [mm]，挂载层每拍填
    CLoadProfiler  feedLoad;        // 负载谱 (v1 占位, bLoadSideEnable=false 不用)
    // mm→指令单位 换算系数, 每轴一份 (轴电机不同则不同, 0 = 未挂载)
    double feedMmToUnit[SITE_AXIS_MAX];
    // 前馈方向系数, 每轴一份 (+1 正转 / -1 反转, 站点表 afFfDir)
    // ★ 只乘在 60B1/60B2 输出上, 不碰位置通道(607A/6064/actMm):
    //   机械上"电机反转 = 物料正走"的轴, 驱动器已把位置方向适配好
    //   (否则飞车), 但维控反转参数不翻 60B1/60B2 这两路 offset →
    //   前馈方向反, 电机被往反向推、位置环硬拉 → 大而不发散的偏差(实测 60mm)。
    double feedFfDir[SITE_AXIS_MAX];
    // 进实验时各轴 6064h 实际位置 [指令单位] (指令原点, 防跳变)
    double feedActPos0[SITE_AXIS_MAX];
    double feedCmdMm[SITE_AXIS_MAX];// 本拍各轴位置指令 [mm]
    // 本拍速度前馈 [指令单位/s] —— 直接写驱动器 60B1h (Velocity offset)
    //   = 凸轮轴速度(mm/s) × mm→指令单位 × g_cfgFeed.fVelFfGain
    //   每拍在 Update 开头清零, 只有送纸凸轮 CAM_RUN 期间才填 —— 残留的前馈 = 电机自己转
    double feedVelFf[SITE_AXIS_MAX];

    // ---- 方案 C：转矩前馈（写驱动器 60B2h Torque offset）----
    // 物理：T_ff = J_total × α，α = a[mm/s²] × 2π / 每转mm[turn]
    // 为什么单开一块数据而不塞进 feedVelFf：两者量纲、来源、更新频率都不同。
    //   下面三个是"机械/电机属性"，只在 InitControl 里按轴填一次；
    //   feedTorFf 是"每拍结果"，在 Update 里算。
    // 分开存的好处：换电机/换辊只动前三个，算转矩的公式一个字不用改。
    double feedMmPerRev[SITE_AXIS_MAX]; // 该轴电机每转的工艺行程 [mm]（站点表 afMmPerMotorRev）
    double feedJmotor[SITE_AXIS_MAX];   // 该轴电机转子惯量 [kg·m²]（电机规格表 InertiaBase）
    double feedTrated[SITE_AXIS_MAX];   // 该轴额定转矩 [N·m]（电机规格表）
    // ↑ 只存"电机自身"的参数；负载惯量比 R 不存这里，
    //   每拍从 g_cfgFeed.fInertiaRatio[i] 现取 —— 这样现场在线改 R 立即生效，
    //   不用重新 InitControl（标定时就是这么用的：边跑边改 R 看 T_ff 变化）
    double feedTorFf[SITE_AXIS_MAX];    // 本拍转矩前馈 [0.1% 额定]（挂载层原样写 60B2）
    // ↑ 上面三组基准量任一为 0/负 → 该轴转矩前馈恒 0。
    //   宁可不出力，也不能拿错的惯量去出力（那是直接往机械上加错误的力）。
    // 转矩前馈限幅 [0.1% 额定]，由挂载层给（模块级安全参数，不写死在本层）
    //   <=0 表示不限幅。独立于 Init() 的 torLim：那个是 CST 转矩指令的限幅，
    //   语义不同，混用会让"改一个影响另一个"。
    double feedTorFfLim;
    // 1 = 上一拍驱动未全部 Operation Enabled, 凸轮被冻结
    //   冻结期间指令始终贴在 6064h 上, 并使 feedActPos0 每拍重取 (等于持续重新标原点);
    //   解除冻结的那一拍整体 init 一次 (posBase 归零 / 状态机回 IDLE / 相位重新起算)
    //   这里给默认值: Init 之前若被调用, 宁可按"冻结"处理 (安全侧)
    bool   feedStalled = false;

    // ---- 两级跳闸（2026-11-26，FAE 拍板"偏差大也要继续运行"）----
    // 一级（fMaxFollowErrMm）：虚拟主轴下冻结主轴（老行为，防虚轴发散）；
    //   真实主轴下只报警（feedErrAlarm=1），不停送。
    // 二级（fMaxFollowErrStopMm）：报警 + 撤 bFeedStart，本轮自然走完不续送。
    // 挂载层（WASR_TC）每拍把这两个值抄进 Status 回显。
    uint8_t feedErrAlarm = 0;          // 0=正常 / 1=超一级继续跑 / 2=超二级已停送(含位置超限)
    float   feedMaxFollowErrMm = 0.0f; // 本次启动最大 |理想偏差| [mm]（重启清零）
    bool    feedStartWasOn = false;    // 上一拍 bFeedStart（上升沿清最大值用）

    // ---- 电子齿轮模式（2026-12-01，bGearOnly）----
    // 速比 1 直接跟主轴相位：无凸轮周期、无停等/加减速段、全程匀速，
    //   专供扫频/扰动注入测试。与凸轮互斥：模式只在"未送纸"时允许切换
    //   （运行中切 = 指令跳变 = 飞车）。607A 位置累积无圈末停等窗口，
    //   ~48.9m 顶 int32 上限触发二级停送——高速长时间测试前留意。
    bool   feedGearOnly = false;       // 请求开关（挂载层从 Status 每拍刷）
    bool   feedGearMode = false;       // 实际生效（未送纸时才允许切换，运行中不跳变）
    bool   feedGearPrevStart = false;  // 上一拍 bFeedStart（上升沿锁原点用）
    bool   feedGearPrevValid = false;  // 相位解缠首拍基准已对齐
    double feedGearPrevPhase = 0.0;    // 上一拍主轴相位
    double feedGearPhase = 0.0;        // 解缠后的单调相位 [mm]
    double feedGearOrigin = 0.0;       // 齿轮原点相位 [mm]（bFeedStart 上升沿锁存）
    double feedGearVelMmS = 0.0;       // 主轴差分速度 [mm/s]
    double feedGearAccMmS2 = 0.0;      // 主轴差分加速度 [mm/s²]
    FEED_MONITOR_T feedGearMon = {};   // 齿轮模式的监视量（挂载层录波用）

    // ---- 算法旁路开关（2026-12-01，任务总时间 A/B 测量用）----
    // 挂载层每拍从 Status.bFeedAlgoDisable 刷进来：true = 位置超前 / 速度前馈 /
    //   转矩前馈全部不计算、输出 0（纯凸轮 = PLC 原生就有的部分）。
    //   与 LMS 的旁路（WASR_TC 侧 bAdaptOn 让路）配合构成完整 A/B。
    bool feedAlgoDisable = false;

    // ---- 转矩前馈换算耗时统计（2026-12-01）----
    // 本层是机器侧（不移植），但 CTorFfCalc 是可移植模块，单独给它打一段。
    // 注入与 FeedSequencer 同一个计时源，挂载层统一读数。
    void setPerfTick(PFN_FEED_PERF_TICK pfn) { m_pfnPerfTick = pfn; }
    void getPerfTorFfCalc(FEED_PERF_T* pOut) const { if (pOut) { *pOut = m_perfTorFfCalc; } }
    void resetPerfTorFfCalc(void) { m_perfTorFfCalc.nMin = 0; m_perfTorFfCalc.nMax = 0;
                                    m_perfTorFfCalc.nSum = 0; m_perfTorFfCalc.nCount = 0;
                                    PerfHistClear(m_perfTorFfCalc.nHist); }
private:
    PFN_FEED_PERF_TICK m_pfnPerfTick = 0;   // 计时源（NULL = 不打点）
    FEED_PERF_T        m_perfTorFfCalc = {0, 0, 0, 0};
public:

    // ---- 送纸凸轮保护 (2026-11-23: 跟随偏差跳闸 + 主轴限速) ----
    // 为什么要有: 虚拟主轴是纯积分器 (VirtualMaster::tick 只做 phase += v*dt),
    //   完全不看电机跟不跟得上。对拖负载拖不动 / 机械卡住时, 主轴照样按线速度往前冲,
    //   偏差无界发散 (实测 572km = 2929 圈), 而驱动器可能只是"使能着不跟随", 面板不报错。
    // feedTrip: 1 = 已跳闸 —— bFeedStart 被自动清 0、主轴已停 (相位冻结)。
    //   复位: 用户把 bFeedStart 重新置 1, 且此刻各轴偏差已回落到阈值内 (防一按就又飞)。
    //   ★ 不在 ADS Status 里开新字段 (动 tmc 要改接口版本), 现场靠三点确认跳闸:
    //     bFeedStart 自己掉了 / FeedMasterPhase 不再增长 / AxisNFollowErr 停住
    uint8_t feedTrip = 0;
    // 跳闸原因: 0 = 未跳闸, 1 = 跟随偏差超限, 2 = 绝对位置顶 int32 上限
    //   (2 的处理办法完全不同: 必须去驱动器侧把绝对位置清零, 不是调参数能解决的)
    uint8_t feedTripCode = 0;
    // 跳闸瞬间的偏差 [mm] 与轴号 (留作后续上 ADS / 日志, 现在只能断点看)
    double  feedTripErrMm = 0.0;
    uint8_t feedTripAxis = 0;
    // 1 = 本拍 SigOffset 超 fMaxLineSpeedMMin 被夹紧 (已回写, 界面直接看到变小)
    uint8_t feedSpdClamped = 0;

    // ---- 虚拟主轴正弦扰动 / 扫频（2026-11-30）----
    //   SigFreq [Hz] = 频率；SigAmp [mm/s 绝对值] = 幅值（★ 不是百分比：
    //   260 m/min 要 6% → 填 260；100 m/min 要 30% → 填 500）。
    //   只对虚拟主轴有效，真实主轴(feedUseExtMaster)下强制 0。
    //   下面两个是"本拍实际生效值"（夹紧后），挂载层每拍抄进 Trace 便于确认：
    //   界面上写了 1500，实际可能是 1000，说明被上限夹了。
    //   ★ 2026-12-01 起 FEED_DIST_SWEEP_ENABLE=0（手动定频），SigFreq 不再被表覆盖。
    double feedDistAmpMmS = 0.0;    // 实际注入幅值 [mm/s]
    double feedDistHz     = 0.0;    // 实际注入频率 [Hz]，0 = 未注入
    // 自动扫频状态（FEED_DIST_SWEEP_ENABLE=1 时才动）：
    //   T     = 本档已驻留时间 [s]（只算送纸中；换档对齐圈末，故实际多出 <1 圈）
    //   Idx/N = 当前档号 / 总档数（N=0 表示手动定频或表为空；挂载层打 i/N 提示用）
    //   Cycle = 上一拍的已完成圈数，用来识别"圈末"这个换档时刻
    //   HzTab/N = 归一化后的频点表（排序/去重/裁掉超上限，见 BuildDistTable）
    double  feedDistSweepT     = 0.0;
    uint8_t feedDistSweepIdx   = 0;
    uint8_t feedDistSweepN     = 0;
    int     feedDistSweepCycle = 0;
    double  feedDistDwellS     = 0.0;   // 当前档的驻留时间 [s]（固定或自适应，回显用）
    double  feedDistHzTab[FEED_DIST_SWEEP_MAX];
    uint8_t feedDistN          = 0;
    // 1 = 用户给了扰动但当前主轴源不支持（真实编码器主轴），已忽略。
    //   挂载层据此在 Trace 打一条明确提示 —— 否则现场调半天以为"扰动没效果"。
    uint8_t feedDistIgnored = 0;

    // 停机
    float    lastSpdCmd;            // 上一拍速度指令 [rpm]
    uint8_t  stopClearFreq;         // 1 = 停机完成时把 SigFreq 清 0
    uint8_t  stopFromFeedCam;       // 1 = 本次停机来自送纸凸轮 (保持指令位置, 不回原点)

    // 上位机速度环 (仅 driveMode = DRIVE_CST 时运行)
    MiniSpdLoop spdLoop;
    // 驱动侧模式: DRIVE_CSV(9) / DRIVE_CST(10) / DRIVE_CSP(8)
    uint8_t  driveMode;
    // 本拍驱动侧转矩指令 [0.1% 额定转矩] (已限幅, driveMode = DRIVE_CST 时写入 6071h)
    float    torCmdOut;

    /**
     * 初始化
     * @param dt          控制周期 [s]
     * @param inertia     总惯量 (转子惯量 × (1 + 惯量比)) [kg·m^2]
     * @param ratedTorque 电机额定转矩 [N·m]
     * @param lim         转矩限幅 [0.1% 额定转矩]
     */
    void Init(float dt, float inertia, float ratedTorque, float lim);

    /**
     * 配置某轴的转矩前馈基准参数（方案 C，60B2h）
     *
     * 只存基准量、不算结果 —— 结果在 Update 里按凸轮加速度每拍算。
     * 由挂载层在 InitControl 里按站点表 + 电机规格表调用一次；换机型/换辊重调一次即可。
     *
     * @param nAxis    轴号 0..3
     * @param mmPerRev 该轴电机每转的工艺行程 [mm]（站点表 afMmPerMotorRev）
     * @param jMotor   该轴电机转子惯量 [kg·m²]（电机规格表，不含负载）
     * @param trated   该轴电机额定转矩 [N·m]（电机规格表）
     * @param lim      转矩前馈限幅 [0.1% 额定转矩]，<=0 表示不限幅
     *
     * 注意这里传的是「电机自身」的惯量，负载惯量比 R 不在这里定 ——
     * R 在 Update 里每拍从 g_cfgFeed.fInertiaRatio[] 现取，所以在线改 R 立即生效。
     *
     * 三个量任一非正 → 该轴转矩前馈恒 0（安全侧：宁可不出力，也不能按错惯量出力）
     */
    void SetTorFfAxis(int nAxis, double mmPerRev, double jMotor, double trated, double lim);

    /**
     * 归一化主轴正弦扫频的频点表（Init 里调一次）
     *
     * 读 DistSweepTable.h 里的 g_afDistSweepHz[]，做四件事：
     *   排序 / 去重 / 丢掉负数 / 裁掉 > FEED_DIST_FREQ_MAX_HZ，再截到 FEED_DIST_SWEEP_MAX。
     * 为什么要归一化：表是手写的，换表时写乱序、写重、写超范围都很正常，
     *   与其要求"必须从小到大"然后现场出错，不如一次排好 —— 表怎么改都不会跑飞。
     * 结果放 feedDistHzTab[]/feedDistN，Update 里只用归一化结果。
     */
    void BuildDistTable();

    /**
     * 写速度指令并记录 (停机斜坡从当前指令开始)
     * @param spdCmd 速度指令指针
     * @param v      速度指令 [rpm]
     */
    void SetSpdCmd(float* spdCmd, float v);

    /**
     * 复位上位机速度环
     */
    void ResetSpdLoop();

    /**
     * 本拍驱动侧转矩指令
     * @return torCmdOut [0.1% 额定转矩]
     */
    float GetTorCmd() const;

    /**
     * 每周期更新 (在 CiA402_Update 之前调用)
     * @param experiment  m_Status.ExperimentType [in]
     * @param enable      m_Status.Enable [in/out]
     * @param spdCmd      速度指令 [in/out]; 转矩扫频中它是速度环参考速度
     * @param spdFb       驱动侧速度反馈 [rpm] (606Ch), 供上位机速度环
     * @param driveReady  已挂载的驱动轴**全部** Operation Enabled = 1 (0 = 未就绪)
     *                    速度扫频: 0 时上位机速度环不积分;
     *                    送纸凸轮: 0 时冻结凸轮并让指令贴住实际位置 (见 FEED_CAM_TEST)
     *                    用上一拍状态即可 (CiA402_Update 在本函数之后跑)
     * @param sigFreq     m_Status.SigFreq [in/out] [Hz]: 波形/PRBS 实验为输入; 扫频/
     *                    转矩扫频/负载扫描回读当前频率 (间隔段 0);
     *                    送纸凸轮 = 虚拟主轴正弦扰动频率 (输入, 0=关闭)
     * @param sigAmp      m_Status.SigAmp [in/out]: 幅值 (单位随实验, 见文件头);
     *                    负载扫描回读当前幅度 [% 负载额定]; 位置环波形超
     *                    POSWAVE_TEST_AMP_MAX 时夹紧并回读;
     *                    送纸凸轮 = 扰动幅值 [mm/s 绝对] (输入, 0=关闭;
     *                    超 1000 mm/s 或 50% 线速度时夹紧并回写)
     * @param sigOffset   m_Status.SigOffset [in/out]: 偏置 (单位随实验, 见文件头)
     * @param feedStart   m_Status.bFeedStart [in]: 送纸启动位 (1=送纸/续送, 0=停止)。
     *                    只在送纸凸轮实验里用; 原来是借 SigAmp 的上升沿当触发, 已废弃
     * @param afActPosUnits 各驱动轴 6064h 实际位置 [指令单位], 长度 SITE_AXIS_MAX
     *                    (送纸凸轮: 指令原点/跟随监视; 其余实验只用 [0])
     */
    void Update(ExperimentType_T experiment,
                uint8_t* enable, float* spdCmd, float spdFb,
                uint8_t driveReady,
                float* sigFreq, float* sigAmp, float* sigOffset,
                uint8_t* feedStart,
                const double* afActPosUnits);

};
