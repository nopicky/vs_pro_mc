///////////////////////////////////////////////////////////////////////////////
// SpeedTestSequencer.cpp
// @brief  实验序列器实现 (声明见 SpeedTestSequencer.h)
///////////////////////////////////////////////////////////////////////////////

#include "TcPch.h"
#pragma hdrstop

#include "SpeedTestSequencer.h"
// 主轴正弦扫频的频点表（换频率只改那个文件，见其注释）
#include "DistSweepTable.h"

// 三角波: 输出 [-1, 1], 周期 2π
static float WaveTriangle(float phase)
{
    // 相位回绕到 [0, 2π)
    float p = fmodf(phase, 6.283185307f);
    if (p < 0.0f) {
        p += 6.283185307f;
    }
    const float halfPi = 1.570796327f;
    if (p < halfPi) {
        // 上升沿 0 -> +1
        return p / halfPi;
    }
    if (p < 3.0f * halfPi) {
        // 下降沿 +1 -> -1
        return 2.0f - p / halfPi;
    }
    // 上升沿 -1 -> 0
    return p / halfPi - 4.0f;
}

// 梯形波: 输出 [-1, 1], 周期 2π, 斜坡占 WAVE_TEST_TRAP_SLOPE 个周期
static float WaveTrapezoid(float phase)
{
    // 相位回绕到 [0, 2π)
    float p = fmodf(phase, 6.283185307f);
    if (p < 0.0f) {
        p += 6.283185307f;
    }
    const float period = 6.283185307f;
    // 单个斜坡时长 [rad]
    const float slope  = WAVE_TEST_TRAP_SLOPE * period;
    // 半周期 [rad]
    const float half   = period * 0.5f;
    if (p < slope) {
        // 上升沿 -1 -> +1
        return -1.0f + 2.0f * (p / slope);
    }
    if (p < half) {
        // 顶部平顶 +1
        return 1.0f;
    }
    if (p < half + slope) {
        // 下降沿 +1 -> -1
        return 1.0f - 2.0f * ((p - half) / slope);
    }
    // 底部平顶 -1
    return -1.0f;
}

// 位置波形梯形波的上升段比例 (宏 POSWAVE_TEST_TRAP_RISE), 夹到 [0, 1]
//   1 → 没有平顶, 退化为三角波; 0 → 上升段瞬时, 退化为阶跃
static float PosTrapRise(void)
{
    // 上升段占半周期的比例 [-]
    float r = POSWAVE_TEST_TRAP_RISE;
    if (r < 0.0f) {
        r = 0.0f;
    }
    if (r > 1.0f) {
        r = 1.0f;
    }
    return r;
}

// 梯形波 (位置波形): 输出 [-1, 1], 周期 2π, 上升段占半周期的比例为 rise
// @param phase 相位 [rad]
// @param rise  上升段占半周期的比例 [0, 1]
static float WaveTrapezoidRise(float phase, float rise)
{
    // 相位回绕到 [0, 2π)
    float p = fmodf(phase, 6.283185307f);
    if (p < 0.0f) {
        p += 6.283185307f;
    }
    // 半周期 [rad]
    const float half = 3.141592654f;
    // 上升段时长 [rad]
    const float ramp = rise * half;
    if (p < half) {
        // 前半周期: 上升段 -1 → +1, 之后平顶 +1 (ramp = 0 时直接 +1)
        if (ramp <= 0.0f) {
            return 1.0f;
        }
        if (p < ramp) {
            return -1.0f + 2.0f * (p / ramp);
        }
        return 1.0f;
    }
    // 后半周期: 下降段 +1 → -1, 之后平顶 -1 (ramp = 0 时直接 -1)
    if (ramp <= 0.0f) {
        return -1.0f;
    }
    if (p < half + ramp) {
        return 1.0f - 2.0f * ((p - half) / ramp);
    }
    return -1.0f;
}

// 波形值 [-1, 1]: 1=正弦 2=三角 3=梯形 (其它按正弦)
// 梯形用位置波形的上升段比例 POSWAVE_TEST_TRAP_RISE (见 TestScriptConfig.h)
static float WaveValue(uint8_t type, float phase)
{
    switch (type) {
    case 2:
        return WaveTriangle(phase);
    case 3:
        return WaveTrapezoidRise(phase, PosTrapRise());
    default:
        return sinf(phase);
    }
}

// PRBS 移位一拍 (Galois 型 LFSR), 并更新当前 bit 输出 ±1
// @param reg LFSR 状态 (必须非 0)
// @param bit 输出: 本拍 bit 值 [-1, +1]
static void PrbsShift(uint16_t* reg, float* bit)
{
    // 移出位 = 反馈
    uint16_t lsb = (uint16_t)(*reg & 1u);
    *reg = (uint16_t)(*reg >> 1);
    if (lsb != 0) {
        *reg = (uint16_t)(*reg ^ (uint16_t)PRBS_TEST_LFSR_MASK);
    }
    // 逻辑 0/1 映射到 -1/+1 (均值为 0, 不抬基础速度)
    *bit = (lsb != 0) ? -1.0f : 1.0f;
}

///////////////////////////////////////////////////////////////////////////////
// 每档驻留时间 [s]
//   固定模式（FEED_DIST_DWELL_MODE=0）：所有频点同一个时长，与 FAE 的 CODESYS
//     版本口径一致，便于和他们的数据逐点对齐；
//   自适应模式（=1）：按"每档至少 N 个激励周期"给，clamp(N/f, MIN, MAX)。
//     为什么值得有这个模式：0.5 Hz 要 40 s 才有 20 个周期，120 Hz 只要 0.17 s；
//     固定给 30 s 在 33 点时总时长 16.5 min，自适应只要 3.5 min。
///////////////////////////////////////////////////////////////////////////////
static double DistDwellFor(double fHz)
{
#if (FEED_DIST_DWELL_MODE != 0)
    if (fHz <= 0.0) {
        return (double)FEED_DIST_DWELL_MIN_S;      // 0 Hz 基线档：给下限就够
    }
    double t = (double)FEED_DIST_DWELL_PERIODS / fHz;
    if (t < (double)FEED_DIST_DWELL_MIN_S) { t = (double)FEED_DIST_DWELL_MIN_S; }
    if (t > (double)FEED_DIST_DWELL_MAX_S) { t = (double)FEED_DIST_DWELL_MAX_S; }
    return t;
#else
    (void)fHz;
    return (double)FEED_DIST_SWEEP_DWELL_S;
#endif
}

///////////////////////////////////////////////////////////////////////////////
// 频点表归一化：排序 / 去重 / 丢负数 / 裁上限 / 截长度
// 表是手写的（DistSweepTable.h），换表时写乱序、写重、写超范围都很正常。
// 与其在注释里要求"必须从小到大"，不如一次排好 —— 以后怎么改表都不会跑飞。
///////////////////////////////////////////////////////////////////////////////
void SpeedTestSequencer::BuildDistTable()
{
    feedDistN = 0;

    const int nSrc = (int)(sizeof(g_afDistSweepHz) / sizeof(g_afDistSweepHz[0]));
    for (int k = 0; k < nSrc; k++) {
        double f = g_afDistSweepHz[k];
        if (f < 0.0) { continue; }                          // 负数无意义
        if (f > (double)FEED_DIST_FREQ_MAX_HZ) { continue; } // 超上限（按采样率/机械定）
        if (feedDistN >= FEED_DIST_SWEEP_MAX) { break; }     // 表太长，截断

        // 去重（浮点容差）：同一个频点写两遍只会浪费一倍时间
        bool bDup = false;
        for (int j = 0; j < (int)feedDistN; j++) {
            if (fabs(feedDistHzTab[j] - f) < 1.0e-6) { bDup = true; break; }
        }
        if (bDup) { continue; }

        // 插入排序：边收边排，天然得到升序表
        int j = (int)feedDistN;
        while ((j > 0) && (feedDistHzTab[j - 1] > f)) {
            feedDistHzTab[j] = feedDistHzTab[j - 1];
            j--;
        }
        feedDistHzTab[j] = f;
        feedDistN++;
    }

    feedDistSweepIdx   = 0;
    feedDistSweepT     = 0.0;
    feedDistSweepCycle = 0;
    feedDistSweepN     = 0;      // 由 Update 每拍按实际表长回填
}

///////////////////////////////////////////////////////////////////////////////
// 初始化 (控制周期/机械参数/转矩限幅)
// @param dt          控制周期 [s]
// @param inertia     总惯量 (电机转子惯量, 已含惯量比) [kg·m^2]
// @param ratedTorque 电机额定转矩 [N·m]
// @param lim         转矩限幅 [0.1% 额定转矩]
///////////////////////////////////////////////////////////////////////////////
void SpeedTestSequencer::Init(float dt, float inertia, float ratedTorque, float lim)
{
    dtSec        = dt;
    torLim       = lim;
    mode         = IDLE;
    prevEnable   = 0;
    elapsed      = 0.0f;

    // 主轴正弦扫频：频点表只在这里归一化一次（换表要重编译，Init 一定会再跑到）
    BuildDistTable();
    feedDistAmpMmS  = 0.0;
    feedDistHz      = 0.0;
    feedDistIgnored = 0;

    sweepSub             = SWEEP_ACTIVE;
    sweepFreqIdx         = 0;
    sweepSegElapsed      = 0.0f;
    sweepPrevCycle       = 0;
    sweepCompletedCycles = 0;
    sweepSubElapsed      = 0.0f;

    stepPhase = 0;

    waveSub        = WAVE_STANDBY;
    waveType       = WAVE_TEST_SIGNAL_TYPE;
    waveSubElapsed = 0.0f;
    wavePhase      = 0.0f;
    // SigFreq/SigAmp/SigOffset 初值由模块按 ExperimentType 写入, 这里不改

    posWaveSub        = POS_WAVE_STANDBY;
    posWaveType       = POSWAVE_TEST_SIGNAL_TYPE;
    posWaveSubElapsed = 0.0f;
    posWavePhase      = 0.0f;
    posWaveCycles     = 0;
    posCenter         = 0;
    posStopElapsed    = 0.0f;
    for (int i = 0; i < SITE_AXIS_MAX; i++) {
        posCmdOut[i] = 0.0;
    }

    // 送纸凸轮: 换算未挂载 (=0) 时位置指令保持指令原点, 电机不动 (安全)
    //   基准量 (feedMmPerRev/feedJmotor/feedTrated) 不在这里清:
    //   它们由 SetTorFfAxis 管, InitControl 每次都会重填; 清结果就够。
    for (int i = 0; i < SITE_AXIS_MAX; i++) {
        feedMmToUnit[i] = 0.0;
        feedFfDir[i]    = 1.0;   // 默认正转；反转轴由挂载层按站点表 afFfDir 覆盖
        feedActPos0[i]  = 0.0;
        feedCmdMm[i]    = 0.0;
        feedVelFf[i]    = 0.0;
        feedTorFf[i]    = 0.0;
    }
    feedTorFfLim = 0.0;
    feedStalled = false;

    torSweepSub             = TOR_SWEEP_STANDBY;
    torSweepStartPhase      = 0;
    torSweepFreqIdx         = 0;
    torSweepSegElapsed      = 0.0f;
    torSweepPrevCycle       = 0;
    torSweepCompletedCycles = 0;
    torSweepSubElapsed      = 0.0f;
    torSweepBlend           = 1.0f;
    torSweepSine            = 0.0f;
    torSweepBaseTorque      = 0.0f;
    torSweepMeasAccum       = 0.0f;
    torSweepMeasCount       = 0;

    loadScanFreqIdx     = 0;
    loadScanAmpIdx      = 0;
    loadScanAmpSteps    = 0;
    loadScanStarted     = 0;
    loadScanGapNext     = 0;
    loadScanSub         = LOAD_SCAN_STANDBY;
    loadScanSubElapsed  = 0.0f;
    loadScanSegElapsed  = 0.0f;
    loadScanPrevCycle   = 0;
    loadScanCycles      = 0;
    driveWavePhase      = 0.0f;
    distPhase           = 0.0f;
    loadTorInj          = 0.0f;

    prbsSub        = PRBS_STANDBY;
    prbsSubElapsed = 0.0f;
    prbsSegElapsed = 0.0f;
    // 全 1 初值: LFSR 全 0 会永久卡死
    prbsReg        = (uint16_t)((1u << PRBS_TEST_LFSR_BITS) - 1u);
    prbsAcc        = 0.0f;
    prbsBit        = 1.0f;

    lastSpdCmd    = 0.0f;
    stopClearFreq = 0;
    stopFromFeedCam = 0;

    // 驱动侧默认 CSV, 只有转矩扫频置 CST, 位置环波形置 CSP
    driveMode = DRIVE_CSV;
    torCmdOut = 0.0f;

    // 转矩扫频速度环 (参数见 MiniSpdLoop.h)
    spdLoop.Init(dt, inertia, ratedTorque, torLim);
}

///////////////////////////////////////////////////////////////////////////////
// 方案 C：转矩前馈基准参数（每轴一份）
//
// 只存基准量，不算结果 —— 真正的转矩前馈在 Update 里按凸轮加速度每拍算。
// 这样分层的好处：换电机/换辊/重新标惯量，只改这几个数，算法一个字不动。
//
// 三个量任一非正 → 把该轴整组基准清零，转矩前馈恒 0。
// 安全侧考虑：惯量填错时"不出力"最多是效果差，而"按错惯量出力"是直接
// 往机械上加一份错误的力，可能激起共振或过载。
///////////////////////////////////////////////////////////////////////////////
void SpeedTestSequencer::SetTorFfAxis(int nAxis, double mmPerRev, double jMotor, double trated,
                                      double lim)
{
    if ((nAxis < 0) || (nAxis >= SITE_AXIS_MAX)) {
        return;
    }
    feedTorFfLim = lim;     // 模块级安全参数，每轴都能覆盖成同一个值（重入无害）
    if ((mmPerRev > 0.0) && (jMotor > 0.0) && (trated > 0.0)) {
        feedMmPerRev[nAxis] = mmPerRev;
        feedJmotor[nAxis]   = jMotor;
        feedTrated[nAxis]   = trated;
    } else {
        feedMmPerRev[nAxis] = 0.0;
        feedJmotor[nAxis]   = 0.0;
        feedTrated[nAxis]   = 0.0;
        feedTorFf[nAxis]    = 0.0;
    }
}

///////////////////////////////////////////////////////////////////////////////
// 写速度指令并记录 (停机斜坡从当前指令开始)
// @param spdCmd 速度指令指针
// @param v      速度指令 [rpm]
///////////////////////////////////////////////////////////////////////////////
void SpeedTestSequencer::SetSpdCmd(float* spdCmd, float v)
{
    *spdCmd    = v;
    lastSpdCmd = v;
}

///////////////////////////////////////////////////////////////////////////////
// 复位上位机速度环
///////////////////////////////////////////////////////////////////////////////
void SpeedTestSequencer::ResetSpdLoop()
{
    spdLoop.Reset();
}

///////////////////////////////////////////////////////////////////////////////
// 本拍驱动侧转矩指令
// @return 转矩指令 [0.1% 额定转矩]
///////////////////////////////////////////////////////////////////////////////
float SpeedTestSequencer::GetTorCmd() const
{
    return torCmdOut;
}

///////////////////////////////////////////////////////////////////////////////
// 每周期更新 (在 CiA402_Update 之前调用), 参数说明见 SpeedTestSequencer.h
///////////////////////////////////////////////////////////////////////////////
void SpeedTestSequencer::Update(ExperimentType_T experiment,
            uint8_t* enable, float* spdCmd, float spdFb,
            uint8_t driveReady,
            float* sigFreq, float* sigAmp, float* sigOffset,
            uint8_t* feedStart,
            const double* afActPosUnits)
{
    // 外部 Enable 快照 (下面可能改写 *enable)
    uint8_t extEnable = *enable;

    // 速度前馈每拍清零: 只有送纸凸轮 CAM_RUN 期间才重新填值。
    // 这一句是安全底线 —— 60B1h 是速度环前面的偏置, 残留任何非零值都会让电机自己转:
    // 停机/切实验/驱动掉使能/凸轮走完, 全靠这句保证前馈归零
    // ★ 2026-12-09：转矩前馈 feedTorFf 一并清零。
    //   原来只清 feedVelFf，feedTorFf 靠下面那个 if/else 每拍重写。正常路径没问题，
    //   但任何"本拍没走到计算块"的情况（新增分支、提前 return、异常退出）都会
    //   让 60B2 留着上一拍的力 —— 转矩通道没有位置环兜底，残留比速度残留更危险。
    //   清零点在计算块之前，不影响正常赋值。
    for (int i = 0; i < SITE_AXIS_MAX; i++) {
        feedVelFf[i] = 0.0;
        feedTorFf[i] = 0.0;
    }

    uint8_t rising = (prevEnable == 0 && extEnable != 0);
    prevEnable = extEnable;

    // 负载侧基准转矩 [0.1% 额定]: Manual / 负载扫描用 SigOffset, 其余实验为 0
    float loadBase = 0.0f;
    if (experiment == ExperimentType_Manual ||
        experiment == ExperimentType_LoadDisturbScan) {
        loadBase = (sigOffset != NULL) ? *sigOffset : 0.0f;
    }

    // 每拍默认值: 注入/转矩指令/扫频分量全部清零, 只有对应实验会写入
    torCmdOut     = 0.0f;
    torSweepSine  = 0.0f;
    torSweepBlend = 1.0f;
    // 位置指令默认停在原点: 位置实验之外不用它, 各位置分支会按需覆盖
    // 例外: 送纸凸轮（含其停机保持段）不回原点——回了就是 680mm 反向冲击,
    //       所以保持上一拍指令不动, 由 FEED_CAM_TEST 分支自己写
    uint8_t holdFeedPos = ((mode == FEED_CAM_TEST) || (stopFromFeedCam != 0)) ? 1 : 0;
    if (!holdFeedPos) {
        for (int i = 0; i < SITE_AXIS_MAX; i++) {
            posCmdOut[i] = (double)posCenter;
        }
    }
    // 负载侧注入转矩默认只有基准值; 仅 LOAD_SCAN_TEST 按 (频率,幅度) 段再叠加
    loadTorInj    = loadBase;
    // 只有 LOAD_SCAN_TEST 把 SigAmp 当回读; 波形/位置实验中是用户输入, 不清零
    if (sigAmp != NULL && mode == LOAD_SCAN_TEST) {
        *sigAmp = 0.0f;
    }

    // Enable = 0: 不立即停机, 先按 TEST_RAMP_RATE 减速到 0 再禁用
    if (extEnable == 0 && mode != IDLE && mode != DONE && mode != STOPPING) {
        // 保持使能, 斜坡减速
        *enable = 1;
        // 位置环波形: 停机段幅值淡出计时从 0 起
        posStopElapsed = 0.0f;
        // 送纸凸轮停机: 原地保持当前指令 (不回原点)
        stopFromFeedCam = (mode == FEED_CAM_TEST) ? 1 : 0;
        // 频率回读只在扫频/转矩扫频/负载扫描中清零 (波形实验是用户输入)
        stopClearFreq = (mode == SWEEP_TEST || mode == TOR_SWEEP_TEST ||
                         mode == LOAD_SCAN_TEST) ? 1 : 0;
        if (stopClearFreq && sigFreq != NULL) {
            *sigFreq = 0;
        }
        mode = STOPPING;
        // 落入下面的 STOPPING, 指令保持连续
    }

    // Enable 上升沿: 按 ExperimentType 进入实验 (STOPPING 中忽略, 先停完)
    if (rising && mode != STOPPING) {
        // 默认交还伺服速度环, 转矩扫频改 CST, 位置环波形改 CSP
        driveMode       = DRIVE_CSV;
        // 新实验开始: 清掉上一次的送纸停机保持标志
        stopFromFeedCam = 0;

        switch (experiment) {

        case ExperimentType_StepResponse: {
            // 阶跃: 中心 SigOffset ± SigAmp (每周期取, 运行中可改)
            mode      = STEP_TEST;
            stepPhase = 0;
            elapsed   = 0.0f;
            break;
        }

        case ExperimentType_VelocitySweep: {
            // 速度扫频: 0 rpm 保持后开始扫频
            mode                 = SWEEP_TEST;
            sweepSub             = SWEEP_STANDBY;
            sweepFreqIdx         = 0;
            sweepSegElapsed      = 0.0f;
            sweepPrevCycle       = 0;
            sweepCompletedCycles = 0;
            sweepSubElapsed      = 0.0f;
            break;
        }

        case ExperimentType_TorqueSweep: {
            // 转矩扫频: 上位机速度环稳住 SigOffset, 伺服走 CST
            mode                    = TOR_SWEEP_TEST;
            torSweepSub             = TOR_SWEEP_STANDBY;
            torSweepStartPhase      = 0;
            torSweepFreqIdx         = 0;
            torSweepSegElapsed      = 0.0f;
            torSweepPrevCycle       = 0;
            torSweepCompletedCycles = 0;
            torSweepSubElapsed      = 0.0f;
            torSweepBlend           = 1.0f;
            torSweepSine            = 0.0f;
            torSweepBaseTorque      = 0.0f;
            torSweepMeasAccum       = 0.0f;
            torSweepMeasCount       = 0;
            if (sigFreq != NULL) {
                *sigFreq = 0;
            }
            // 速度环从零状态起步
            ResetSpdLoop();
            driveMode = DRIVE_CST;
            break;
        }

        case ExperimentType_LoadDisturbScan: {
            // 负载扰动扫描: 驱动侧载波 + 负载侧 (频率 × 幅度) 二维扰动
            mode               = LOAD_SCAN_TEST;
            loadScanFreqIdx    = 0;
            loadScanAmpIdx     = 0;
            loadScanAmpSteps   = (uint8_t)LOADSCAN_TEST_AMP_STEPS;
            if (loadScanAmpSteps < 1) {
                loadScanAmpSteps = 1;
            }
            loadScanStarted    = 0;
            loadScanGapNext    = 0;
            loadScanSub        = LOAD_SCAN_STANDBY;
            loadScanSubElapsed = 0.0f;
            loadScanSegElapsed = 0.0f;
            loadScanPrevCycle  = 0;
            loadScanCycles     = 0;
            driveWavePhase     = 0.0f;
            distPhase          = 0.0f;
            loadTorInj         = loadBase;
            if (sigFreq != NULL) {
                *sigFreq = 0;
            }
            // 幅度回读清零
            if (sigAmp != NULL) {
                *sigAmp = 0.0f;
            }
            break;
        }

        case ExperimentType_WaveResponse: {
            // 定频波形: SigOffset + SigAmp × 波形, 频率/幅值每周期读取
            mode           = WAVE_TEST;
            waveType       = WAVE_TEST_SIGNAL_TYPE;
            waveSub        = WAVE_STANDBY;
            waveSubElapsed = 0.0f;
            wavePhase      = 0.0f;
            break;
        }

        case ExperimentType_PosLoopWave: {
            // 位置环波形: 伺服走 CSP(8), 原点/幅值/频率每周期从 Sig* 读取
            mode              = POS_WAVE_TEST;
            posWaveType       = POSWAVE_TEST_SIGNAL_TYPE;
            posWaveSub        = POS_WAVE_STANDBY;
            posWaveSubElapsed = 0.0f;
            posWavePhase      = 0.0f;
            posWaveCycles     = 0;
            posStopElapsed    = 0.0f;
            if (sigOffset != NULL) {
                posCenter = (LONG)(*sigOffset);
            }
            posCmdOut[0] = (double)posCenter;
            // 位置上不使用速度指令 (CSP 下 60FFh 写 0)
            SetSpdCmd(spdCmd, 0.0f);
            driveMode = DRIVE_CSP;
            break;
        }

        case ExperimentType_VelocityClosedLoopPRBS: {
            // 速度闭环 PRBS: 0 速保持 → 基础速度 → 静置 → PRBS + 增量频响
            mode           = PRBS_TEST;
            prbsSub        = PRBS_STANDBY;
            prbsSubElapsed = 0.0f;
            prbsSegElapsed = 0.0f;
            // 全 1 初值: LFSR 全 0 会永久卡死
            prbsReg        = (uint16_t)((1u << PRBS_TEST_LFSR_BITS) - 1u);
            prbsAcc        = 0.0f;
            prbsBit        = 1.0f;
            // SigFreq 是用户输入 (PRBS 位速率), 保持不动
            break;
        }

        case ExperimentType_FeedCamTest: {
            // 送纸凸轮: 伺服走 CSP(8); 虚拟主轴 + 4 轴五次曲线
            // 启动逻辑整圈对齐 (对齐 FAE 工程02); SigOffset = 线速度 [m/min],
            // bFeedStart = 送纸启动位 (1=送, 0=停)
            if (!feedSeq.init(&g_cfgFeed)) {
                // 参数非法: 不启动实验, 检查 g_cfgFeed (nAxisCount / afSyncLen 等)
                break;
            }
            mode = FEED_CAM_TEST;
            feedMaster.setVelocity(((sigOffset != NULL) ? (double)*sigOffset : 0.0) * 1000.0 / 60.0);
            feedMaster.start();
            // 指令原点 = 各轴当前实际位置 (6064h): 凸轮位置作为相对偏移叠加, 防使能跳变;
            // posCenter 同步为轴0 原点 (STOPPING 公共段复用: 停机回原点保持后禁用)
            for (int i = 0; i < SITE_AXIS_MAX; i++) {
                feedActPos0[i] = (afActPosUnits != NULL) ? afActPosUnits[i] : 0.0;
                posCmdOut[i]   = feedActPos0[i];
            }
            // (double)→LONG 在超出 int32 时是未定义行为 (MSVC 常给 INT_MIN)，
            // 一旦发生 posCmdOut 会跳到 -2.1e9 —— 比"钉住不动"危险得多。
            // 2026-12-02 起统一走 FeedPosWrapToLong（模 2^32 回绕），与 607A 一致。
            {
                // 回绕模式下 feedActPos0 是 unwrap 后的单调值（可能到 2e11），
                // 直接 (LONG) 会溢出 —— 走同一个回绕实现点。
                posCenter = (LONG)FeedPosWrapToLong(feedActPos0[0]);
            }
            feedStalled    = false;
            // 新实验起点: 清掉上一轮的跳闸锁存 (Enable 上升沿 / 切实验类型都会走到这里)
            feedTrip       = 0;
            feedTripCode   = 0;
            feedTripErrMm  = 0.0;
            feedTripAxis   = 0;
            feedSpdClamped = 0;
            SetSpdCmd(spdCmd, 0.0f);
            driveMode      = DRIVE_CSP;
            break;
        }

        case ExperimentType_Manual:
        default:
            // 其它取值不启动实验, 保持 IDLE
            break;
        }
    }

    // 按当前模式推进
    switch (mode) {

    case IDLE:
        return;

    case SWEEP_TEST: {
        float freq      = SweepFreqTable[sweepFreqIdx];
        // 基础速度与幅值 (每周期取 SigOffset / SigAmp, 运行中可改)
        float baseSpd   = (sigOffset != NULL) ? *sigOffset : 0.0f;
        float ampl      = (sigAmp != NULL) ? *sigAmp : 0.0f;
        float twoPiFreq = 6.283185307f * freq;

        switch (sweepSub) {

        case SWEEP_STANDBY: {
            // 0 rpm 保持
            if (sigFreq != NULL) {
                *sigFreq = 0;
            }
            SetSpdCmd(spdCmd, 0.0f);
            sweepSubElapsed += dtSec;
            if (sweepSubElapsed >= SWEEP_TEST_STANDBY_DUR) {
                sweepSub        = SWEEP_RAMP_UP;
                sweepSubElapsed = 0.0f;
            }
            return;
        }

        case SWEEP_RAMP_UP: {
            // 匀加速到基础速度
            *sigFreq = 0;
            float rampDir = (baseSpd >= 0.0f) ? 1.0f : -1.0f;
            float rampSpd = rampDir * TEST_RAMP_RATE * sweepSubElapsed;
            // 斜坡时长 [s]
            float rampDur = fabsf(baseSpd) / TEST_RAMP_RATE;

            if ((baseSpd >= 0.0f && rampSpd >= baseSpd) ||
                (baseSpd < 0.0f && rampSpd <= baseSpd)) {
                rampSpd = baseSpd;
            }
            SetSpdCmd(spdCmd, rampSpd);
            sweepSubElapsed += dtSec;

            // 到位后间隔 GAP 再开始首频点
            if (sweepSubElapsed >= rampDur + SWEEP_TEST_GAP_DUR) {
                sweepSub             = SWEEP_ACTIVE;
                sweepSegElapsed      = 0.0f;
                sweepPrevCycle       = 0;
                sweepCompletedCycles = 0;
                sweepSubElapsed      = 0.0f;
            }
            return;
        }

        case SWEEP_ACTIVE: {
            // 基础速度 + 正弦
            *sigFreq = freq;
            SetSpdCmd(spdCmd, baseSpd + ampl * sinf(twoPiFreq * sweepSegElapsed));
            sweepSegElapsed += dtSec;

            // 整周期边界
            int curCycle = (int)(sweepSegElapsed * freq);
            if (curCycle > sweepPrevCycle) {
                sweepCompletedCycles += (uint16_t)(curCycle - sweepPrevCycle);
                sweepPrevCycle = curCycle;
                if (sweepSegElapsed >= SWEEP_TEST_MIN_DUR &&
                    sweepCompletedCycles >= SWEEP_TEST_MIN_CYCLES) {
                    sweepSub        = SWEEP_GAP;
                    sweepSubElapsed = 0.0f;
                    return;
                }
            }

            // 条件在中途满足: 等当前整周期结束
            if (sweepSegElapsed >= SWEEP_TEST_MIN_DUR &&
                sweepCompletedCycles >= SWEEP_TEST_MIN_CYCLES) {
                sweepSub        = SWEEP_FINISHING;
                sweepSubElapsed = 0.0f;
            }
            return;
        }

        case SWEEP_FINISHING: {
            // 继续正弦直到整周期结束
            *sigFreq = freq;
            SetSpdCmd(spdCmd, baseSpd + ampl * sinf(twoPiFreq * sweepSegElapsed));
            sweepSegElapsed += dtSec;
            sweepSubElapsed += dtSec;

            int curCycle = (int)(sweepSegElapsed * freq);
            if (curCycle > sweepPrevCycle) {
                sweepCompletedCycles += (uint16_t)(curCycle - sweepPrevCycle);
                sweepPrevCycle = curCycle;
                sweepSub        = SWEEP_GAP;
                sweepSubElapsed = 0.0f;
                return;
            }

            // 超时保护: 一个周期 + 0.5 s
            float period = 1.0f / freq;
            if (sweepSubElapsed >= (period + 0.5f)) {
                sweepSub        = SWEEP_GAP;
                sweepSubElapsed = 0.0f;
            }
            return;
        }

        case SWEEP_GAP: {
            // 频点间: 只给基础速度
            *sigFreq = 0;
            SetSpdCmd(spdCmd, baseSpd);
            sweepSubElapsed += dtSec;
            if (sweepSubElapsed >= SWEEP_TEST_GAP_DUR) {
                sweepFreqIdx++;
                if (sweepFreqIdx >= SWEEP_TEST_NUM_FREQS) {
                    // 全部频点完成: 斜坡停机
                    *sigFreq = 0;
                    stopClearFreq  = 1;
                    mode           = STOPPING;
                    return;
                }
                sweepSub             = SWEEP_ACTIVE;
                sweepSegElapsed      = 0.0f;
                sweepPrevCycle       = 0;
                sweepCompletedCycles = 0;
                sweepSubElapsed      = 0.0f;
            }
            return;
        }
        }
        return;
    }

    case TOR_SWEEP_TEST: {
        // 输出 = blend·速度环 + (1-blend)·平均转矩 + 正弦
        // 基础速度 [rpm] 与正弦幅值 [0.1% 额定转矩] (每周期取, 运行中可改)
        float base  = (sigOffset != NULL) ? *sigOffset : 0.0f;
        float amp   = (sigAmp != NULL) ? *sigAmp : 0.0f;
        // 参考速度
        float ref   = base;
        // 速度环输出权重
        float blend = 1.0f;
        // 本拍扫频正弦 [0.1% 额定转矩]
        float sine  = 0.0f;

        switch (torSweepSub) {

        case TOR_SWEEP_STANDBY: {
            // 启动: 0 速保持 → 匀加速 → 基础速度保持
            *sigFreq = 0;
            if (torSweepStartPhase == 0) {
                ref = 0.0f;
            } else if (torSweepStartPhase == 1) {
                // 匀加速
                ref = base * (torSweepSubElapsed / TOR_SWEEP_TEST_RAMP_DUR);
            }
            break;
        }

        case TOR_SWEEP_MEASURE: {
            // 测量段: 速度环输出直通, 累加后求平均
            *sigFreq = 0;
            break;
        }

        case TOR_SWEEP_SETTLE: {
            // 静置段: 前 SETTLE_RAMP 比例内从速度环过渡到平均转矩
            *sigFreq = 0;
            // 过渡时长 [s]
            float rampDur = TOR_SWEEP_TEST_SETTLE_DUR * TOR_SWEEP_TEST_SETTLE_RAMP;
            blend = 0.0f;
            if (rampDur > 0.0f && torSweepSubElapsed < rampDur) {
                // 1 -> 0
                blend = 1.0f - torSweepSubElapsed / rampDur;
            }
            break;
        }

        case TOR_SWEEP_ACTIVE:
        case TOR_SWEEP_FINISHING: {
            // 震荡段: 平均转矩 + 扫频正弦
            blend = 0.0f;
            // 当前频点 [Hz]
            float freq = TorSweepFreqTable[torSweepFreqIdx];
            sine = amp * sinf(6.283185307f * freq * torSweepSegElapsed);
            *sigFreq = freq;
            break;
        }

        case TOR_SWEEP_RECOVER: {
            // 恢复段: 前 RECOVER_RAMP 比例内从平均转矩交还速度环
            *sigFreq = 0;
            // 过渡时长 [s]
            float rampDur = TOR_SWEEP_TEST_RECOVER_DUR * TOR_SWEEP_TEST_RECOVER_RAMP;
            blend = 1.0f;
            if (rampDur > 0.0f && torSweepSubElapsed < rampDur) {
                // 0 -> 1
                blend = torSweepSubElapsed / rampDur;
            }
            break;
        }
        }

        SetSpdCmd(spdCmd, ref);

        // 速度环只在驱动侧使能时积分 (未使能时冻结)
        float loopOut = 0.0f;
        if (driveReady) {
            loopOut = spdLoop.Step(ref, spdFb);
        }

        // 测量段: 累加速度环输出
        if (torSweepSub == TOR_SWEEP_MEASURE) {
            torSweepMeasAccum += loopOut;
            torSweepMeasCount++;
        }

        // 合成 + 限幅
        float torCmd = blend * loopOut + (1.0f - blend) * torSweepBaseTorque + sine;
        if (torCmd >  torLim) torCmd =  torLim;
        if (torCmd < -torLim) torCmd = -torLim;
        torCmdOut     = torCmd;
        torSweepBlend = blend;
        torSweepSine  = sine;

        // 时序推进
        switch (torSweepSub) {

        case TOR_SWEEP_STANDBY:
            torSweepSubElapsed += dtSec;
            if (torSweepStartPhase == 0 &&
                torSweepSubElapsed >= TOR_SWEEP_TEST_ZERO_DUR) {
                torSweepStartPhase = 1;
                torSweepSubElapsed = 0.0f;
            } else if (torSweepStartPhase == 1 &&
                       torSweepSubElapsed >= TOR_SWEEP_TEST_RAMP_DUR) {
                torSweepStartPhase = 2;
                torSweepSubElapsed = 0.0f;
            } else if (torSweepStartPhase == 2 &&
                       torSweepSubElapsed >= TOR_SWEEP_TEST_STANDBY_DUR) {
                // 进入首频点测量段
                torSweepSub        = TOR_SWEEP_MEASURE;
                torSweepSubElapsed = 0.0f;
                torSweepMeasAccum  = 0.0f;
                torSweepMeasCount  = 0;
                torSweepBaseTorque = 0.0f;
            }
            return;

        case TOR_SWEEP_MEASURE:
            torSweepSubElapsed += dtSec;
            if (torSweepSubElapsed >= TOR_SWEEP_TEST_MEASURE_DUR) {
                if (torSweepMeasCount > 0) {
                    torSweepBaseTorque = torSweepMeasAccum / (float)torSweepMeasCount;
                }
                // 进入静置段
                torSweepSub        = TOR_SWEEP_SETTLE;
                torSweepSubElapsed = 0.0f;
            }
            return;

        case TOR_SWEEP_SETTLE:
            torSweepSubElapsed += dtSec;
            if (torSweepSubElapsed >= TOR_SWEEP_TEST_SETTLE_DUR) {
                // 进入震荡段
                torSweepSub             = TOR_SWEEP_ACTIVE;
                torSweepSegElapsed      = 0.0f;
                torSweepPrevCycle       = 0;
                torSweepCompletedCycles = 0;
                torSweepSubElapsed      = 0.0f;
            }
            return;

        case TOR_SWEEP_ACTIVE: {
            // 当前频点 [Hz]
            float freq = TorSweepFreqTable[torSweepFreqIdx];
            torSweepSegElapsed += dtSec;

            // 整周期边界检测 (f*t 整数穿越)
            int curCycle = (int)(torSweepSegElapsed * freq);
            if (curCycle > torSweepPrevCycle) {
                torSweepCompletedCycles += (uint16_t)(curCycle - torSweepPrevCycle);
                torSweepPrevCycle = curCycle;
                // 最小驻留时间与最小周期数同时满足 → 进入恢复段
                if (torSweepSegElapsed >= TOR_SWEEP_TEST_MIN_DUR &&
                    torSweepCompletedCycles >= TOR_SWEEP_TEST_MIN_CYCLES) {
                    torSweepSub        = TOR_SWEEP_RECOVER;
                    torSweepSubElapsed = 0.0f;
                    return;
                }
            }
            // 条件在周期中途满足 → 完成当前周期再切换
            if (torSweepSegElapsed >= TOR_SWEEP_TEST_MIN_DUR &&
                torSweepCompletedCycles >= TOR_SWEEP_TEST_MIN_CYCLES) {
                torSweepSub        = TOR_SWEEP_FINISHING;
                torSweepSubElapsed = 0.0f;
            }
            return;
        }

        case TOR_SWEEP_FINISHING: {
            // 继续输出 基础转矩 + 正弦 直至当前周期自然结束
            // 当前频点 [Hz]
            float freq = TorSweepFreqTable[torSweepFreqIdx];
            torSweepSegElapsed += dtSec;
            torSweepSubElapsed += dtSec;

            // 周期边界 → 进入恢复段
            int curCycle = (int)(torSweepSegElapsed * freq);
            if (curCycle > torSweepPrevCycle) {
                torSweepPrevCycle  = curCycle;
                torSweepSub        = TOR_SWEEP_RECOVER;
                torSweepSubElapsed = 0.0f;
                return;
            }

            // 安全超时: 一个周期 + 0.05s
            float period = 1.0f / freq;
            if (torSweepSubElapsed >= (period + 0.05f)) {
                torSweepSub        = TOR_SWEEP_RECOVER;
                torSweepSubElapsed = 0.0f;
            }
            return;
        }

        case TOR_SWEEP_RECOVER:
            torSweepSubElapsed += dtSec;
            if (torSweepSubElapsed >= TOR_SWEEP_TEST_RECOVER_DUR) {
                torSweepFreqIdx++;
                if (torSweepFreqIdx >= TOR_SWEEP_TEST_NUM_FREQS) {
                    // 全部频点完成: 速度斜坡停机 (期间速度环继续出转矩)
                    *sigFreq  = 0;
                    stopClearFreq = 1;
                    mode          = STOPPING;
                    return;
                }
                // 下一频点: 直接进入静置段 (基础转矩沿用起始测量段结果)
                torSweepSub        = TOR_SWEEP_SETTLE;
                torSweepSubElapsed = 0.0f;
            }
            return;
        }
        return;
    }

    case WAVE_TEST: {
        // 基础速度 [rpm]: 每周期取 SigOffset, 运行中可改
        float baseSpd = (sigOffset != NULL) ? *sigOffset : 0.0f;
        // 幅值 [rpm]: 每周期取 SigAmp, 运行中可改
        float ampl    = (sigAmp != NULL) ? *sigAmp : 0.0f;

        // 波形类型 (1=正弦 2=三角 3=梯形)
        if (waveType < 1 || waveType > 3) {
            waveType = 1;
        }

        switch (waveSub) {

        case WAVE_STANDBY: {
            // 0 rpm 保持
            SetSpdCmd(spdCmd, 0.0f);
            waveSubElapsed += dtSec;
            if (waveSubElapsed >= WAVE_TEST_STANDBY_DUR) {
                waveSub        = WAVE_RAMP_UP;
                waveSubElapsed = 0.0f;
            }
            return;
        }

        case WAVE_RAMP_UP: {
            // 匀加速到基础速度
            float rampDir = (baseSpd >= 0.0f) ? 1.0f : -1.0f;
            float rampSpd = rampDir * TEST_RAMP_RATE * waveSubElapsed;
            // 斜坡时长 [s]
            float rampDur = fabsf(baseSpd) / TEST_RAMP_RATE;

            if ((baseSpd >= 0.0f && rampSpd >= baseSpd) ||
                (baseSpd < 0.0f && rampSpd <= baseSpd)) {
                rampSpd = baseSpd;
            }
            SetSpdCmd(spdCmd, rampSpd);
            waveSubElapsed += dtSec;

            // 到位后开始波形, 相位从 0 起
            if (waveSubElapsed >= rampDur) {
                waveSub        = WAVE_ACTIVE;
                waveSubElapsed = 0.0f;
                wavePhase      = 0.0f;
            }
            return;
        }

        case WAVE_ACTIVE: {
            // 频率每周期取 SigFreq [Hz], 0 = 只给基础速度
            float freq = *sigFreq;
            float cmd  = baseSpd;
            if (freq > 0.0f) {
                // 相位累加, 改频率时波形连续
                wavePhase += 6.283185307f * freq * dtSec;
                switch (waveType) {
                case 2:
                    cmd = baseSpd + ampl * WaveTriangle(wavePhase);
                    break;
                case 3:
                    cmd = baseSpd + ampl * WaveTrapezoid(wavePhase);
                    break;
                default:
                    // 正弦
                    cmd = baseSpd + ampl * sinf(wavePhase);
                    break;
                }
            }
            SetSpdCmd(spdCmd, cmd);
            waveSubElapsed += dtSec;
            return;
        }
        }
        return;
    }

    case POS_WAVE_TEST: {
        // 波形原点 [指令单位]: 每周期取 SigOffset (运行中可改)
        if (sigOffset != NULL) {
            posCenter = (LONG)(*sigOffset);
        }
        // 波形原点 (double 累加, 绝对位置可达 2^31)
        double center = (double)posCenter;
        // 幅值每周期取 SigAmp [指令单位], 超范围夹紧并回读
        float ampCnt = (sigAmp != NULL) ? *sigAmp : 0.0f;
        if (ampCnt >  POSWAVE_TEST_AMP_MAX) ampCnt =  POSWAVE_TEST_AMP_MAX;
        if (ampCnt < -POSWAVE_TEST_AMP_MAX) ampCnt = -POSWAVE_TEST_AMP_MAX;
        if (sigAmp != NULL) {
            *sigAmp = ampCnt;
        }

        // 波形类型 (1=正弦 2=三角 3=梯形)
        if (posWaveType < 1 || posWaveType > 3) {
            posWaveType = 1;
        }

        switch (posWaveSub) {

        case POS_WAVE_STANDBY: {
            // 先只给原点: 波形开始前不叠加任何偏移
            posCmdOut[0] = (double)posCenter;
            posWaveSubElapsed += dtSec;
            if (posWaveSubElapsed >= POSWAVE_TEST_STANDBY_DUR) {
                posWaveSub        = POS_WAVE_ACTIVE;
                posWaveSubElapsed = 0.0f;
                // 波形相位从 0 起 (正弦/三角在该相位波形值为 0);
                // 梯形波在 0 相位处是 -1, 改从上升段中点起步 (波形值 0),
                // 避免目标位置出现阶跃; 上升比例为 0 时是阶跃, 相位仍从 0 起
                posWavePhase = 0.0f;
                if (posWaveType == 3) {
                    posWavePhase = 0.5f * PosTrapRise() * 3.141592654f;
                }
            }
            return;
        }

        default:
            break;   // POS_WAVE_ACTIVE
        }

        // 频率每周期取 SigFreq [Hz], 0 = 冻结相位, 保持当前目标位置
        float freq = (sigFreq != NULL) ? *sigFreq : 0.0f;
        if (freq > 0.0f) {
            // 相位累加后回绕, 长时间运行不丢精度 (改频率时波形连续)
            posWavePhase += 6.283185307f * freq * dtSec;
            if (posWavePhase >= 6.283185307f) {
                posWavePhase -= 6.283185307f;
                // 相位每回绕一次算一个完整周期
                posWaveCycles++;
            }
        }
        // 本拍波形值 [-1, 1]
        float wave = WaveValue(posWaveType, posWavePhase);
        posCmdOut[0] = center + (double)(ampCnt * wave);
        posWaveSubElapsed += dtSec;

        // 跑满设定的周期数: 目标直接给基准位置, 保持 HOLD 后禁用 (不做淡出)
        if ((POSWAVE_TEST_CYCLES > 0) &&
            (posWaveCycles >= (uint32_t)POSWAVE_TEST_CYCLES)) {
            posStopElapsed  = 0.0f;
            posCmdOut[0]    = (double)posCenter;
            SetSpdCmd(spdCmd, 0.0f);
            mode = STOPPING;
        }
        return;
    }

    case FEED_CAM_TEST: {
        // 虚拟主轴线速度 [m/min] → [mm/s]: 每周期取 SigOffset, 运行中可改
        float lineMMin = (sigOffset != NULL) ? *sigOffset : 0.0f;

        // ---- 主轴限速: 夹住并回写 ----
        // 虚拟主轴是纯积分器, 给它多少速度就跑多少, 没有任何物理约束;
        // 超 fMaxLineSpeedMMin 是静默的 (只有相位差分求速度估计那条路 clamp,
        // 只影响前馈, 不影响主轴本身)。这里把输入直接夹到设计上限并回写,
        // 让界面上 SigOffset 立刻变小 —— 一眼看出被限了, 不用翻代码
        feedSpdClamped = 0;
        if (lineMMin < 0.0f) {
            lineMMin = 0.0f;                                  // 单向送纸, 反向不支持
            feedSpdClamped = 1;
        }
        if ((g_cfgFeed.fMaxLineSpeedMMin > 0.0) &&
            (lineMMin > (float)g_cfgFeed.fMaxLineSpeedMMin)) {
            lineMMin = (float)g_cfgFeed.fMaxLineSpeedMMin;
            feedSpdClamped = 1;
        }
        if (feedSpdClamped && (sigOffset != NULL)) {
            *sigOffset = lineMMin;                            // 回写实际生效值
        }

        feedMaster.setVelocity((double)lineMMin * 1000.0 / 60.0);

        // ---- 驱动未全部 Operation Enabled: 冻结凸轮, 指令贴住实际位置 ----
        // 为什么必须冻结: 607A 是绝对目标位置, 驱动器没使能时"指令照样在走"。
        // 凸轮每转累加 680mm, 几秒就能把指令甩出几米; 一旦驱动器进入 CSP 使能,
        // 它会以最大加速度去追这个偏差 —— 实测出现过 4080mm(4 米)的差,
        // 等同于飞车。原来只在 Enable 上升沿复位 posBase, 挡不住"驱动掉使能
        // (报警/急停/总线断)但模块还在跑"这条路径。
        // 冻结期间每拍把指令原点重设为当前实际位置, 所以使能那一拍 607A == 6064,
        // 物理上不存在跳变; 手动盘车、编码器漂移也都自动吃掉。
        // 注意必须 return: 主轴相位、状态机、位移基准一个都不能推进。
        if (driveReady == 0) {
            for (int i = 0; i < SITE_AXIS_MAX; i++) {
                // 只对已挂载轴重取原点 (未挂载轴保持 0, 反正不输出)
                if (afActPosUnits != NULL && feedMmToUnit[i] > 0.0) {
                    feedActPos0[i] = afActPosUnits[i];
                }
                posCmdOut[i] = feedActPos0[i];
            }
            {
                // 回绕模式下 feedActPos0 是 unwrap 后的单调值（可能到 2e11），
                // 直接 (LONG) 会溢出 —— 走同一个回绕实现点。
                posCenter = (LONG)FeedPosWrapToLong(feedActPos0[0]);
            }
            feedStalled = true;
            SetSpdCmd(spdCmd, 0.0f);
            return;
        }

        // ---- 驱动刚全部进入 Operation Enabled: 整体复位一次 ----
        // 凸轮基准归零 / 状态机回 IDLE / 相位重新起算, 从这一刻这个位置开始计数。
        // bFeedStart 不在这里改, 下面照常取当前值 —— 用户先置 1 再使能也能直接跑 (等于锁存)
        if (feedStalled) {
            if (!feedSeq.init(&g_cfgFeed)) {
                feedStalled = true;   // 参数非法: 继续冻结, 宁可不动
                SetSpdCmd(spdCmd, 0.0f);
                return;
            }
            feedStalled = false;
            // 解除冻结 = 一次新的起点: 清跳闸锁存并确保主轴在跑
            // (跳闸时主轴被 stop 过; 这里不 restart 的话, 保护触发后再使能就永远不动)
            feedTrip = 0;
            feedTripCode = 0;
            feedMaster.start();
            // 电子齿轮模式同样要复位 (2026-12-01 审查发现)：
            //   冻结期间齿轮分支不执行, feedGearPrevStart 仍是 true、
            //   feedGearOrigin/feedGearPrevPhase 都是冻结前的旧值。不重置的话
            //   恢复后 feedCmdMm = 相位 − 旧原点, 把冻结期间主轴走的行程一次性
            //   补进指令 → 607A 跳变 = 飞车。清两个标志, 下一拍走"上升沿锁原点"
            //   分支, 从当前相位/当前实际位置重新起算 (与凸轮的 init 同语义)。
            feedGearPrevValid = false;
            feedGearPrevStart = false;
        }

        // Start 触发: bFeedStart 一位 (1=送纸/续送, 0=停止), 语义直白
        //   连续模式: 回 0 → 当前这张纸送完即停 (循环间隙回 0 则立即停, 不再续送)
        //   单次模式: 回 0 只释放启动标志, 不影响已完成的循环 (需重新置 1 再触发)
        //   (以前借 SigAmp 的 0→非0 上升沿, 数值型变量兼当开关, 容易误碰也难解释)
        feedSeq.setStart((feedStart != NULL) && (*feedStart != 0));

        // 各轴实际位置换算 [mm] (跟随偏差监视); 换算未挂载 (=0) 的轴不换算
        double actMm[SITE_AXIS_MAX] = {0.0};
        bool   bAnyAct = false;
        for (int i = 0; i < SITE_AXIS_MAX; i++) {
            if (feedMmToUnit[i] > 0.0 && afActPosUnits != NULL) {
                actMm[i] = (afActPosUnits[i] - feedActPos0[i]) / feedMmToUnit[i];
                bAnyAct  = true;
            }
        }
        const double* pAct = bAnyAct ? actMm : NULL;   // 一轴都没挂上就不监视

        // 在线调参: 把 g_cfgFeed 的补偿参数刷进序列器快照 (每拍一次)
        //   FeedSequencer 用的是 init 时的 m_cfg 拷贝, 不读全局 —— 这三项必须显式刷。
        //   LeadTimeMs 在 setLiveTuning 内部限速 0.05ms/拍, 传目标值即可自动斜坡。
        //   fVelFfGain / fMaxFollowErrMm 本文件直接读 g_cfgFeed, 不用刷;
        //   凸轮几何参数要重建凸轮对象, 只能 Enable 上升沿重新 init。
        feedSeq.setLiveTuning(g_cfgFeed.fLeadTimeMs,
                              g_cfgFeed.fLeadAccMs2,
                              g_cfgFeed.fVelFfAccGainMs,
                              g_cfgFeed.fDecelScale);
        // 自动停圈数：同补偿量一样每拍刷，在线改立即生效（0 = 不限，与原来一致）
        feedSeq.setAutoStopCycles(g_cfgFeed.nAutoStopCycles);

        // ---- 虚拟主轴正弦扰动 / 扫频（2026-11-30，频响 + DOB 实验）----
        // 借用 SigFreq / SigAmp（凸轮实验里原来一个回读 camX、一个闲置）:
        //   SigFreq = 扰动频率 [Hz]，SigAmp = 幅值 [mm/s 绝对值，不是百分比]。
        //   ★ 2026-11-30 已从"%线速度"改成绝对 mm/s（见 WASR_ControlConfig.h 的
        //     说明：FAE 对标 100m/min 用 30%≈500mm/s、260m/min 用 6%=260mm/s，
        //     两个档的绝对量同量级，可比的旋钮是绝对速度波动）。
        //     260 m/min 要 6% → SigAmp 填 260（不是 6）。
        //   camX 改看 Status.FeedMasterPhase（解缠后的单调相位，凸轮形状一模一样），
        //   跳闸改看 FeedErrAlarm / FeedMaxFollowErr / bFeedStart，比原来那套更清楚。
        // 只对虚拟主轴有意义：真实主轴是被机械带着转的，代码没有入口改它的转速，
        //   这里直接置 0，不假装做了（否则现场会以为"加了扰动没反应"）。
        {
            bool bFeeding = (feedStart != NULL) && (*feedStart != 0);
            double dFreqHz = (sigFreq != NULL) ? (double)(*sigFreq) : 0.0;

#if (FEED_DIST_SWEEP_ENABLE != 0)
            // ---- 自动扫频：按 DistSweepTable.h 的表换档，换档对齐凸轮圈末 ----
            // 表已由 BuildDistTable 归一化（排序/去重/裁超限），这里只管走索引。
            // 为什么不按圈数而按时间：现场口径就是"每个频点 30 s ~ 1 min"（与 FAE 的
            //   CODESYS 虚轴扫频一致），按时间各速度档好对齐录波的时间段。
            // 为什么换档必须对齐圈末：同步段中间突然改频率，对从轴是一个瞬变
            //   (速度指令斜率突变)，还会把这一圈的 LMS 学习样本污染掉 ——
            //   学的就变成"换频那一下"而不是该频点的稳态响应。
            //   代价：实际驻留比设定多出不到 1 圈（280 m/min 约 0.26 s），可忽略。
            // 为什么停送就回第 1 档：同一组参数连跑两次，录波时间段完全一致，可比。
            {
                const int nPts = (int)feedDistN;
                feedDistSweepN = (uint8_t)nPts;
                if (nPts <= 0) {
                    // 表空/全被裁掉：退回手动定频，别让"扫频开着却一档都没有"
                    feedDistSweepN = 0;
                    feedDistDwellS = 0.0;
                } else {
                    if ((int)feedDistSweepIdx >= nPts) {
                        feedDistSweepIdx = (uint8_t)(nPts - 1);   // 换表变短后防越界
                    }
                    const int    nDone  = feedSeq.getDoneCycles();
                    double       dDwell = DistDwellFor(feedDistHzTab[feedDistSweepIdx]);

                    // ---- 2026-12-02：齿轮模式按时间换档 ----
                    // 齿轮分支不进 CFeedSequencer，getDoneCycles() 恒 0 → 原来只能靠
                    //    bStuck(3×驻留) 兜底，实际每档 90 s 且永远"不对齐"。齿轮是纯
                    //    匀速，没有圈末可对齐，时间到就换即可。
                    //
                    // ---- 驻留按剩余行程截断（只在「不回绕」模式下有意义）----
                    // ★ 2026-12-02 位置自然回绕后整块关掉：607A 现在合法翻负，
                    //   "剩余行程"这个概念不存在了；而且 dPosMax 是 unwrap 后的单调
                    //   累计值，第一档起步就从 0 算，dLeft=41.6m → 30s 会被截成 9.6s，
                    //   33 档 x 30s 直接跑不出来。回绕模式下驻留就是表里的设定值。
#if (FEED_POS_WRAP_ENABLE == 0)
                    {
                        double dMu     = 0.0;   // 各轴换算相同，取第一个非零即可
                        double dPosMax = 0.0;   // 已挂载轴里最大的 |607A|
                        for (int i = 0; i < SITE_AXIS_MAX; i++) {
                            if (feedMmToUnit[i] > 0.0) {
                                double p = feedActPos0[i] + feedCmdMm[i] * feedMmToUnit[i];
                                if (fabs(p) > dPosMax) { dPosMax = fabs(p); }
                                if (dMu <= 0.0) { dMu = feedMmToUnit[i]; }
                            }
                        }
                        if (dMu > 0.0) {
                            const double dVelMmS = (double)lineMMin * 1000.0 / 60.0;
                            const double dLeftMm = (FEED_POS_LIMIT_UNIT * 0.85 - dPosMax) / dMu;
                            if (dLeftMm > 0.0) {
                                double dCap = dLeftMm / ((dVelMmS > 1.0) ? dVelMmS : 1.0);
                                if (dCap < 3.0) { dCap = 3.0; }   // 再短没意义，交给跳闸兜底
                                if (dCap < dDwell) { dDwell = dCap; }
                            }
                        }
                    }
#endif
                    feedDistDwellS = dDwell;   // 回读的是"实际生效"驻留，现场能看到被截断

                    if (bFeeding) {
                        feedDistSweepT += (double)dtSec;
                        // 换档门槛：
                        //   凸轮 —— 必须对齐圈末（同步段中间改频率会污染这一圈的 LMS 样本）；
                        //   齿轮 —— 没有圈概念，时间到即换（feedGearMode 时直接放行）。
                        // 兜底：万一圈数长时间不涨（凸轮没在走但 bFeedStart 仍是 1），
                        //   驻留超过 3 倍就强制换档，否则整轮扫频会卡死在这一档。
                        bool bNewCycle = feedGearMode ? true : (nDone != feedDistSweepCycle);
                        bool bStuck    = (feedDistSweepT > (dDwell * 3.0));
                        if ((feedDistSweepT >= dDwell) && (bNewCycle || bStuck)) {
                            if (((int)feedDistSweepIdx + 1) < nPts) {
                                feedDistSweepIdx++;
                                feedDistSweepT = 0.0;
                            } else {
                                // 最后一档驻留满了：可选自动收尾（一次启动 = 一整轮扫频）
#if (FEED_DIST_SWEEP_AUTOSTOP != 0)
                                if (feedStart != NULL) {
                                    *feedStart = 0;   // 等价"这张纸送完即停"，不停在半路
                                }
#endif
                                feedDistSweepT = 0.0; // 否则每拍都会再进这里
                            }
                        }
                    } else {
                        // 停送：回第 1 档，下次启动从头扫
                        feedDistSweepIdx = 0;
                        feedDistSweepT   = 0.0;
                    }
                    feedDistSweepCycle = nDone;

                    dFreqHz = feedDistHzTab[feedDistSweepIdx];    // 本档频率
                    if (sigFreq != NULL) {
                        *sigFreq = (float)dFreqHz;                // 回读当前频点
                    }
                }
            }
#else
            feedDistSweepN = 0;                                // 手动定频
            feedDistDwellS = 0.0;
#endif
            // ---- 幅值 [mm/s 绝对值] 与双侧夹紧 ----
            // 上限取小：绝对 FEED_DIST_AMP_MAX_MMS，相对 FEED_DIST_AMP_MAX_PCT(50%) 线速度。
            // 相对那条是安全线：A ≥ 线速度时主轴速度会变负、相位回退，
            //   解缠按 0 冻结相位 → 指令停住而实际还在转 → 偏差暴涨跳闸。
            double dAmpMmS = (sigAmp != NULL) ? (double)(*sigAmp) : 0.0;
            if (dAmpMmS < 0.0) { dAmpMmS = 0.0; }
            {
                double dCap = (double)lineMMin * 1000.0 / 60.0
                            * ((double)FEED_DIST_AMP_MAX_PCT * 0.01);
                if (dCap > (double)FEED_DIST_AMP_MAX_MMS) {
                    dCap = (double)FEED_DIST_AMP_MAX_MMS;
                }
                if (dAmpMmS > dCap) {
                    dAmpMmS = dCap;
                    if (sigAmp != NULL) { *sigAmp = (float)dAmpMmS; }  // 夹紧回写
                }
            }
            if (dFreqHz > (double)FEED_DIST_FREQ_MAX_HZ) {
                dFreqHz = (double)FEED_DIST_FREQ_MAX_HZ;
                if (sigFreq != NULL) { *sigFreq = (float)dFreqHz; }
            }
            if (!bFeeding || (dFreqHz <= 0.0)) {
                dAmpMmS = 0.0;              // 未送纸 / 频率 0(基线档) → 不注入
            }

            feedDistIgnored = 0;
            if (feedUseExtMaster) {
                // 真实主轴：相位来自机械编码器，没有注入入口。
                // 只置"被忽略"标志让上层打一条明确提示 —— 不能让现场以为加了扰动。
                if (dAmpMmS != 0.0) {
                    feedDistIgnored = 1;
                }
                dAmpMmS = 0.0;
            }
            feedMaster.setDisturbance(dAmpMmS, dFreqHz);

            // 实际生效值（夹紧后）留给挂载层打 Trace：填 500 实际是多少一眼能看到
            feedDistAmpMmS = dAmpMmS;
            feedDistHz     = (dAmpMmS != 0.0) ? dFreqHz : 0.0;
        }

        // 主轴相位源（2026-11-26 主轴编码器方案）：
        //   虚拟（默认）：feedMaster 积分，老路径一行不动；
        //   真实：挂载层每拍把 MasterEnc 算好的周期相位写在 feedExtMasterPhase，
        //         直接取用（不调 feedMaster，物理主轴不需要"启动/停止"）。
        //   feedSeq 的解缠对两种来源都兼容（它就是按"编码器循环值"设计的）。
        double fMasterPhase;
        if (feedUseExtMaster) {
            fMasterPhase = feedExtMasterPhase;
        } else {
            feedMaster.tick(dtSec);
            fMasterPhase = feedMaster.getPhase();
        }

        // ---- 电子齿轮 / 凸轮模式锁存（2026-12-01）----
        // 未送纸才允许切换：运行中切换会让指令从凸轮位置跳到齿轮位置 = 飞车。
        // 用户运行中切 bGearOnly 时"本轮走完后才生效"——不产生跳变，也不用回显拦。
        const bool bFeedingNow = (feedStart != NULL) && (*feedStart != 0);
        if (!bFeedingNow) {
            feedGearMode = feedGearOnly;
        }

        FEED_MONITOR_T mon;
        if (feedGearMode) {
            // ---- 电子齿轮（速比 1 跟主轴相位，扫频专用）----
            // 相位解缠：与 FeedSequencer::tick 同款半圈判据（编码器循环值/虚拟
            //   无界相位两种来源都兼容；反向按 0 冻结——单向送纸）。
            double fGearDelta = 0.0;
            if (!feedGearPrevValid) {
                feedGearPrevValid = true;
                feedGearPhase     = fMasterPhase;    // 首拍以输入值起算
            } else {
                fGearDelta = fMasterPhase - feedGearPrevPhase;
                const double fHalfCirc = 0.5 * g_cfgFeed.fMasterCircum;
                if (fGearDelta < -fHalfCirc) {
                    fGearDelta += g_cfgFeed.fMasterCircum;
                } else if (fGearDelta > fHalfCirc) {
                    fGearDelta -= g_cfgFeed.fMasterCircum;
                }
                if (fGearDelta < 0.0) { fGearDelta = 0.0; }
                feedGearPhase += fGearDelta;
            }
            feedGearPrevPhase = fMasterPhase;
            // 主轴速度/加速度（差分）：60B1/60B2 与监视共用
            const double fGearVelNew = (dtSec > 1e-9) ? (fGearDelta / dtSec) : 0.0;
            feedGearAccMmS2 = (dtSec > 1e-9) ?
                ((fGearVelNew - feedGearVelMmS) / dtSec) : 0.0;
            feedGearVelMmS  = fGearVelNew;

            // bFeedStart 上升沿：锁存相位原点，指令原点重取实际位置（起步无跳变）
            if (bFeedingNow && !feedGearPrevStart) {
                feedGearOrigin = feedGearPhase;
                for (int i = 0; i < SITE_AXIS_MAX; i++) {
                    if (afActPosUnits != NULL && feedMmToUnit[i] > 0.0) {
                        feedActPos0[i] = afActPosUnits[i];
                    }
                }
            }
            feedGearPrevStart = bFeedingNow;

            // 指令 = 相位增量 × 速比 1；撤启动保持最后指令（就地停住）
            for (int i = 0; i < SITE_AXIS_MAX; i++) {
                if (bFeedingNow) {
                    feedCmdMm[i] = feedGearPhase - feedGearOrigin;
                }
                posCmdOut[i] = feedActPos0[i] + feedCmdMm[i] * feedMmToUnit[i];
            }

            // 监视量：齿轮下没有凸轮曲线，理想 = 指令（IdealErr = FollowErr）
            mon.nState       = bFeedingNow ? FEED_CAM_RUN : FEED_IDLE;
            mon.fMasterPhase = feedGearPhase;
            mon.fMasterVelMmS = feedGearVelMmS;   /* 主轴实际速度（扫频录波形用） */
            mon.fCamX        = feedGearPhase - feedGearOrigin;
            for (int i = 0; i < SITE_AXIS_MAX; i++) {
                mon.afCmdPosMm[i]  = feedCmdMm[i];
                mon.afFollowErr[i] = feedCmdMm[i] - actMm[i];
                mon.afIdealErr[i]  = feedCmdMm[i] - actMm[i];
                mon.afVelFfMm[i]   = bFeedingNow ? feedGearVelMmS : 0.0;
                mon.afAccAxisMm[i] = bFeedingNow ? feedGearAccMmS2 : 0.0;
            }
            feedGearMon = mon;
        } else {
            // 算法旁路（任务总时间 A/B 测量）下传给凸轮层：超前/前馈整段不计算
            feedSeq.setAlgoDisabled(feedAlgoDisable);
            feedSeq.tick(fMasterPhase, dtSec, pAct, feedCmdMm);

            // ---- 自动停：跑够 N 个完整凸轮循环就撤销启动位 ----
            if ((g_cfgFeed.nAutoStopCycles > 0) && (feedStart != NULL) &&
                (feedSeq.getDoneCycles() >= g_cfgFeed.nAutoStopCycles)) {
                if (*feedStart != 0) {
                    *feedStart = 0;
                }
            }

            // 各轴指令: 指令原点 + 凸轮位置 × 换算 (double 累加, 同 POS_WAVE 精度处理)
            for (int i = 0; i < SITE_AXIS_MAX; i++) {
                posCmdOut[i] = feedActPos0[i] + feedCmdMm[i] * feedMmToUnit[i];
            }

            feedSeq.getMonitor(&mon);
        }

        // 速度前馈 [指令单位/s] 直接写 60B1h: 驱动器在位置环之后、速度环之前求和,
        // 位置环只修残差 → 稳态滞后不需要再靠指令超前(20.3ms)抵消
        //   量纲: mm/s × (指令单位/mm) = 指令单位/s, 与 60FF 同单位
        //   凸轮两端速比为 0 → 起停自动无冲击; 非 CAM_RUN 时 mon 里已经是 0
        {
            // 60B1 适配层换算（mm/s → 指令单位/s × 增益）。
            // ★ 这一行是平台适配（mmToUnit 进不了可移植模块），不计入算法耗时。
            //   旁路时整段输出 0（增益换算也跳过 —— A/B 测的是"算法开/关"）。
            if (!feedAlgoDisable) {
                // 60B1 输出总限幅（2026-12-04 防呆）：
                //   原来这里只乘增益、不做任何限制，手滑把 fVelFfGain 填成 10
                //   就是 10 倍速度前馈全量下发 —— 直接飞车。
                //   上限 = 1.5 × 主轴满速对应的指令单位速度（fMaxLineSpeedMMin）。
                //   fMaxLineSpeedMMin 配成 0/负（配置错）时不限幅，避免把功能关死。
                const double fRefUnit = g_cfgFeed.fMaxLineSpeedMMin * (1000.0 / 60.0) *
                                        FEED_VELFF_OUT_LIM_RATIO;
                for (int i = 0; i < SITE_AXIS_MAX; i++) {
                    // ×feedFfDir：机械反转轴的前馈取反（只翻 60B1，位置通道不动）
                    double fOut = mon.afVelFfMm[i] * feedMmToUnit[i] *
                                  g_cfgFeed.fVelFfGain * feedFfDir[i];
                    const double fLim = fRefUnit * feedMmToUnit[i];
                    if (fLim > 0.0) {
                        if (fOut >  fLim) { fOut =  fLim; }
                        if (fOut < -fLim) { fOut = -fLim; }
                    }
                    feedVelFf[i] = fOut;
                }
            } else {
                for (int i = 0; i < SITE_AXIS_MAX; i++) {
                    feedVelFf[i] = 0.0;
                }
            }

            // ---- 方案 C：转矩前馈 [0.1% 额定] → 60B2h ----
            //   公式已抽进 CTorFfCalc（TorFfAdapt.h，与 LMS 同文件不同类）：
            //     T_ff = J_total×α，α = a×2π/每转mm，下发 = T_ff/T_rated×1000×增益，限幅。
            //   为什么这个比"速度前馈加速度项(方案B)"更彻底:
            //     B 从速度环入口补，仍要经过速度环动态；C 直接在转矩环上把
            //     "加速需要的力"给掉，位置环连误差都不用攒。
            //   为什么同步段不受影响: 匀速段凸轮曲率=0 → a=0 → T_ff=0，自己消失。
            //   为什么 R 在每拍现取: 标定时边跑边改 R 看 T_ff 变化，存快照要重新 Enable。
            //   计时：这段是可移植算法（移植 PLC 要用），单独打一段。
            unsigned long long tPerfTor = 0;
            const bool bPerfTor = (m_pfnPerfTick != 0) && !feedAlgoDisable;
            if (bPerfTor) {
                tPerfTor = m_pfnPerfTick();
            }
            if (!feedAlgoDisable) {
                for (int i = 0; i < SITE_AXIS_MAX; i++) {
                    // ×feedFfDir：机械反转轴的转矩前馈取反（与 60B1 同一方向系数）
                    feedTorFf[i] = CTorFfCalc::computePct01(
                        mon.afAccAxisMm[i], feedMmPerRev[i], feedJmotor[i],
                        g_cfgFeed.fInertiaRatio[i], feedTrated[i],
                        g_cfgFeed.fTorFfGain, feedTorFfLim,
                        g_cfgFeed.fDecelScale, FEED_DECEL_REF_MMS2) * feedFfDir[i];
                }
            } else {
                for (int i = 0; i < SITE_AXIS_MAX; i++) {
                    feedTorFf[i] = 0.0;
                }
            }
            if (bPerfTor) {
                unsigned long long nDt = m_pfnPerfTick() - tPerfTor;
                if (m_perfTorFfCalc.nCount == 0) {
                    m_perfTorFfCalc.nMin = nDt;
                    m_perfTorFfCalc.nMax = nDt;
                } else {
                    if (nDt < m_perfTorFfCalc.nMin) { m_perfTorFfCalc.nMin = nDt; }
                    if (nDt > m_perfTorFfCalc.nMax) { m_perfTorFfCalc.nMax = nDt; }
                }
                m_perfTorFfCalc.nSum += nDt;
                m_perfTorFfCalc.nCount++;
                PerfHistAdd(m_perfTorFfCalc.nHist, nDt);
            }
            // SigFreq / SigAmp 现在都是**用户输入**（扰动频率/幅值，见上面那段），
            // 序列器不再往这两个里写：原来"回读 camX + 借 SigAmp 当跳闸回显"的写法
            // 会和扰动输入互相覆盖。跳闸信息已由 FeedErrAlarm / FeedMaxFollowErr
            // / bFeedStart 三个字段承担，camX 看 FeedMasterPhase。

            // ---- 两级跳闸（2026-11-26 语义调整，FAE 拍板"偏差大也要继续运行"）----
            // ★ 2026-12-01 误差口径修正：改用 afIdealErr（理想-实际），不再用
            //   afFollowErr（指令-实际）。开指令超前（LeadTimeMs）后，FollowErr 里
            //   恒含超前量（1ms 周期下 ≈4.7mm），FollowErr 会把"故意的超前"误判成
            //   "跟不上"——跳闸阈值被虚增、LMS 会被引向上限过补偿。
            //   IdealErr 才是物理上"从轴跟没跟上凸轮曲线"的度量，超前对其透明。
            // 一级（fMaxFollowErrMm）：
            //   虚拟主轴下 = 冻结主轴（老行为：虚轴开环积分，电机跟不上偏差无界发散，
            //     实测 572km）；
            //   真实主轴下 = 只报警（feedErrAlarm=1），继续送 —— 物理主轴停不了也不该停。
            // 二级（fMaxFollowErrStopMm）：报警 + 撤 bFeedStart，本轮自然走完不续送。
            // 位置超限（607A 顶 int32 上限）不分主轴来源，一律按二级停送处理（硬伤）。
            // 复位: 用户把 bFeedStart 重新置 1, 但要求此刻偏差已回到阈值内 ——
            //   否则一秒内又跳, 会变成"按一下抖一下"的假动作。
            if (!feedStalled) {
                // 每拍统计已挂载轴的最大 |理想偏差|：回显与两级判据共用
                double fMaxAbsErr = 0.0;
                for (int i = 0; i < SITE_AXIS_MAX; i++) {
                    if (feedMmToUnit[i] > 0.0) {
                        double fAbs = fabs(mon.afIdealErr[i]);
                        if (fAbs > fMaxAbsErr) { fMaxAbsErr = fAbs; }
                    }
                }
                if ((mon.nState == FEED_CAM_RUN) &&
                    (fMaxAbsErr > (double)feedMaxFollowErrMm)) {
                    feedMaxFollowErrMm = (float)fMaxAbsErr;
                }

                if (!feedTrip) {
                    for (int i = 0; i < SITE_AXIS_MAX; i++) {
                        if (feedMmToUnit[i] <= 0.0) {
                            continue;                        // 未挂载轴不判
                        }
                        // 条件 1: 绝对位置(607Ah)顶到 int32 可表示上限
                        //   607A = feedActPos0 + 凸轮位移。绝对位置是累积值,
                        //   越过上限后 PosToLong 会把目标钉死 → 电机不动但程序侧偏差疯长
                        //   (2026-11-23 实机: 6064=2000050025 已超原 2e9 钳位 1.165mm)
                        //   这条必须独立判, 因为此时跟随偏差可能还没超阈值 (电机"听话地"不动)
                        // ★ 2026-12-02 位置自然回绕：607A 合法翻负，这条判据失去意义
                        //   （fPosCmd 是 unwrap 后的单调值，跑 4.29km 后是 1.8e11，
                        //    每拍都超 2.1e9 → 一启动就跳）。回绕模式下置 false，
                        //    兜底改由跟随偏差（条件 2/3）负责。
                        const double fPosCmd = feedActPos0[i] + feedCmdMm[i] * feedMmToUnit[i];
#if (FEED_POS_WRAP_ENABLE != 0)
                        const bool bPosOver = false;
#else
                        const bool bPosOver = (fabs(fPosCmd) >= FEED_POS_LIMIT_UNIT);
#endif

                        // 条件 2: 二级阈值（本轮走完停送）
                        bool bErrStop =
                            (g_cfgFeed.fMaxFollowErrStopMm > 0.0) &&
                            (mon.nState == FEED_CAM_RUN) &&
                            (fabs(mon.afIdealErr[i]) > g_cfgFeed.fMaxFollowErrStopMm);

                        // 条件 3: 一级阈值 —— 虚拟主轴下跳闸（老行为）；
                        //   真实主轴下只报警（下面 feedErrAlarm 置 1，不进这里）
                        bool bErrL1 =
                            (g_cfgFeed.fMaxFollowErrMm > 0.0) &&
                            (mon.nState == FEED_CAM_RUN) &&
                            (!feedUseExtMaster) &&
                            (fabs(mon.afIdealErr[i]) > g_cfgFeed.fMaxFollowErrMm);

                        if (bPosOver || bErrStop || bErrL1) {
                            feedTrip      = 1;
                            feedTripAxis  = (uint8_t)i;
                            feedTripCode  = bPosOver ? 2 : 1;
                            // 位置超限时记目标位置(量级 2.1e9, 一眼能区分),
                            // 偏差超限时记偏差 mm —— 两者都回显到 SigAmp 便于区分
                            feedTripErrMm = bPosOver ? fPosCmd : mon.afIdealErr[i];
                            if (feedStart != NULL) {
                                *feedStart = 0;              // 撤销启动位
                            }
                            feedMaster.stop();               // 主轴停止积分
                                                           // (真实主轴下是无效操作, 无妨)
                            break;
                        }
                    }
                } else if ((feedStart != NULL) && (*feedStart != 0)) {
                    // 用户想重试: 先确认偏差已收回, 收不回就继续保持停机并清掉启动位
                    // 位置超限(feedTripCode==2)不能靠"再按一次启动"清掉 —— 那是绝对位置
                    // 顶了 int32 上限, 只能去驱动器侧清零, 否则按一次跳一次
                    bool bErrOk = (feedTripCode != 2);
                    if (bErrOk) {
                        for (int i = 0; i < SITE_AXIS_MAX; i++) {
                            if (fabs(mon.afIdealErr[i]) > g_cfgFeed.fMaxFollowErrMm) {
                                bErrOk = false;
                                break;
                            }
                        }
                    }
                    if (bErrOk) {
                        feedTrip     = 0;
                        feedTripCode = 0;
                        feedMaster.start();
                    } else {
                        *feedStart = 0;
                    }
                }

                // feedErrAlarm 每拍更新（回显用，不驱动任何动作）：
                //   跳闸（二级停送或位置超限）= 2；
                //   未跳闸但超一级 = 1（真实主轴下"报警但继续跑"的实况）；
                //   其余 = 0。
                if (feedTrip) {
                    feedErrAlarm = 2;
                } else if ((g_cfgFeed.fMaxFollowErrMm > 0.0) &&
                           (mon.nState == FEED_CAM_RUN) &&
                           (fMaxAbsErr > g_cfgFeed.fMaxFollowErrMm)) {
                    feedErrAlarm = 1;
                } else {
                    feedErrAlarm = 0;
                }

                // bFeedStart 上升沿清最大偏差统计（新一轮重新计）
                bool bStartNow = (feedStart != NULL) && (*feedStart != 0);
                if (bStartNow && !feedStartWasOn) {
                    feedMaxFollowErrMm = 0.0f;
                }
                feedStartWasOn = bStartNow;
            }
        }
        SetSpdCmd(spdCmd, 0.0f);   // CSP 下速度指令不用
        return;
    }

    case PRBS_TEST: {
        // 基础速度 [rpm] / 幅值 [rpm] / 分析带半宽 [Hz]: 每周期取, 运行中可改
        float baseSpd = (sigOffset != NULL) ? *sigOffset : 0.0f;
        float ampl    = (sigAmp != NULL) ? *sigAmp : 0.0f;
        float freq    = (sigFreq != NULL) ? *sigFreq : 0.0f;

        switch (prbsSub) {

        case PRBS_STANDBY: {
            // 0 rpm 保持
            SetSpdCmd(spdCmd, 0.0f);
            prbsSubElapsed += dtSec;
            if (prbsSubElapsed >= PRBS_TEST_STANDBY_DUR) {
                prbsSub        = PRBS_RAMP_UP;
                prbsSubElapsed = 0.0f;
            }
            return;
        }

        case PRBS_RAMP_UP: {
            // 匀加速到基础速度
            float rampDir = (baseSpd >= 0.0f) ? 1.0f : -1.0f;
            float rampSpd = rampDir * TEST_RAMP_RATE * prbsSubElapsed;
            // 斜坡时长 [s]
            float rampDur = fabsf(baseSpd) / TEST_RAMP_RATE;
            if ((baseSpd >= 0.0f && rampSpd >= baseSpd) ||
                (baseSpd < 0.0f && rampSpd <= baseSpd)) {
                rampSpd = baseSpd;
            }
            SetSpdCmd(spdCmd, rampSpd);
            prbsSubElapsed += dtSec;
            if (prbsSubElapsed >= rampDur) {
                prbsSub        = PRBS_SETTLE;
                prbsSubElapsed = 0.0f;
            }
            return;
        }

        case PRBS_SETTLE: {
            // 基础速度保持: 等速度环进入稳态再激励 (否则第一段被暂态污染)
            SetSpdCmd(spdCmd, baseSpd);
            prbsSubElapsed += dtSec;
            if (prbsSubElapsed >= PRBS_TEST_SETTLE_DUR) {
                prbsSub        = PRBS_ACTIVE;
                prbsSubElapsed = 0.0f;
                prbsSegElapsed = 0.0f;
                prbsAcc        = 0.0f;
                prbsBit        = 1.0f;
                // LFSR 每次从全 1 重新起 (序列可重复, 便于离线复用同一条激励)
                prbsReg        = (uint16_t)((1u << PRBS_TEST_LFSR_BITS) - 1u);
            }
            return;
        }

        default:
            break;   // PRBS_ACTIVE
        }

        // PRBS 位推进: 一个 bit 时长 = 1/SigFreq [s]
        if (freq > 0.0f) {
            // 一个 bit 的时长 [s]
            float bitDur = 1.0f / freq;
            prbsAcc += dtSec;
            if (prbsAcc >= bitDur) {
                prbsAcc -= bitDur;
                // 保护: 位速率高于控制频率时一拍照样只推一位
                if (prbsAcc >= bitDur) {
                    prbsAcc = 0.0f;
                }
                PrbsShift(&prbsReg, &prbsBit);
            }
        }

        // 基础速度 + PRBS (±幅值)
        SetSpdCmd(spdCmd, baseSpd + ampl * prbsBit);
        prbsSegElapsed += dtSec;

        // 时长到: 走通用斜坡停机
        if ((PRBS_TEST_DUR > 0.0f) && (prbsSegElapsed >= PRBS_TEST_DUR)) {
            mode = STOPPING;
        }
        return;
    }

    case STEP_TEST: {
        // 阶跃中心 [rpm] 与幅值 [rpm]: 每周期取 SigOffset / SigAmp
        float stepCenter = (sigOffset != NULL) ? *sigOffset : 0.0f;
        float stepAmp    = (sigAmp != NULL) ? *sigAmp : 0.0f;
        // 相位 0: 0 rpm; 1: 中心+幅值; 2: 中心-幅值
        if (stepPhase == 0) {
            SetSpdCmd(spdCmd, 0.0f);
            if (elapsed >= STEP_TEST_ZERO_DUR) {
                stepPhase = 1;
                elapsed   = 0.0f;
                // 本拍不计时, 各相位等长
                return;
            }
        } else if (stepPhase == 1) {
            // 高电平
            SetSpdCmd(spdCmd, stepCenter + stepAmp);
            if (elapsed >= STEP_TEST_SPD_DUR) {
                stepPhase = 2;
                elapsed   = 0.0f;
                return;
            }
        } else {
            // 低电平
            SetSpdCmd(spdCmd, stepCenter - stepAmp);
            if (elapsed >= STEP_TEST_RETURN_DUR) {
                // 阶跃结束
                *enable = 0;
                SetSpdCmd(spdCmd, 0.0f);
                mode    = DONE;
                return;
            }
        }
        elapsed += dtSec;
        return;
    }

    case LOAD_SCAN_TEST: {
        // 驱动侧载波中心速度与幅值 (固定宏, 不属于注入信号)
        float carrierBase = LOADSCAN_TEST_BASE_SPD;
        float carrierAmp  = LOADSCAN_TEST_AMP_SPD;
        // 启动: 0 速保持 → 匀加速到载波中心; 之后 GAP / ACTIVE
        switch (loadScanSub) {

        case LOAD_SCAN_STANDBY: {
            // 0 速保持
            SetSpdCmd(spdCmd, 0.0f);
            loadTorInj   = loadBase;
            *sigFreq = 0;
            loadScanSubElapsed += dtSec;
            if (loadScanSubElapsed >= LOADSCAN_TEST_STANDBY_DUR) {
                loadScanSub        = LOAD_SCAN_RAMP;
                loadScanSubElapsed = 0.0f;
            }
            return;
        }

        case LOAD_SCAN_RAMP: {
            // 匀加速到载波中心速度
            float rampDir  = (carrierBase >= 0.0f) ? 1.0f : -1.0f;
            float rampSpd  = rampDir * TEST_RAMP_RATE * loadScanSubElapsed;
            float rampDur  = fabsf(carrierBase) / TEST_RAMP_RATE;
            if ((carrierBase >= 0.0f && rampSpd >= carrierBase) ||
                (carrierBase < 0.0f && rampSpd <= carrierBase)) {
                rampSpd = carrierBase;
            }
            SetSpdCmd(spdCmd, rampSpd);
            loadTorInj   = loadBase;
            *sigFreq = 0;
            loadScanSubElapsed += dtSec;
            if (loadScanSubElapsed >= rampDur) {
                // 首个 GAP 后开始注入
                loadScanSub        = LOAD_SCAN_GAP;
                loadScanSubElapsed = 0.0f;
                driveWavePhase     = 0.0f;
            }
            return;
        }

        case LOAD_SCAN_GAP: {
            // 间隔段: 仅载波, 不注入扰动 (负载侧只有基准转矩)
            driveWavePhase += 6.283185307f * LOADSCAN_TEST_WAVE_FREQ * dtSec;
            SetSpdCmd(spdCmd, carrierBase + carrierAmp * sinf(driveWavePhase));
            loadTorInj   = loadBase;
            *sigFreq = 0;
            loadScanSubElapsed += dtSec;
            if (loadScanSubElapsed >= LOADSCAN_TEST_GAP_DUR) {
                if (loadScanStarted == 0) {
                    // 起始驻留结束, 进入首频点
                    loadScanStarted = 1;
                } else if (loadScanGapNext == 1) {
                    // 本频率扫完, 换下一频率
                    loadScanFreqIdx++;
                    if (loadScanFreqIdx >= LOADSCAN_TEST_NUM_FREQS) {
                        // 全部完成: 斜坡停机
                        *sigFreq  = 0;
                        stopClearFreq = 1;
                        mode          = STOPPING;
                        return;
                    }
                }
                // loadScanGapNext = 0: 同频率下一幅度
                loadScanSub        = LOAD_SCAN_ACTIVE;
                loadScanSubElapsed = 0.0f;
                loadScanSegElapsed = 0.0f;
                loadScanPrevCycle  = 0;
                loadScanCycles     = 0;
                distPhase          = 0.0f;
            }
            return;
        }

        default:
            break;   // LOAD_SCAN_ACTIVE
        }

        // 载波 + 当前 (频率, 幅度) 扰动
        driveWavePhase += 6.283185307f * LOADSCAN_TEST_WAVE_FREQ * dtSec;
        SetSpdCmd(spdCmd, carrierBase + carrierAmp * sinf(driveWavePhase));

        {
            float f = LoadScanFreqTable[loadScanFreqIdx];
            // 幅度 [% 负载额定], 在本频率内按步数均分
            float stepsF = (loadScanAmpSteps > 1) ? (float)(loadScanAmpSteps - 1) : 1.0f;
            float pct    = LOADSCAN_TEST_AMP_MIN_PCT +
                           (LOADSCAN_TEST_AMP_MAX_PCT - LOADSCAN_TEST_AMP_MIN_PCT) *
                               (float)loadScanAmpIdx / stepsF;
            distPhase += 6.283185307f * f * dtSec;
            // 负载侧转矩 = 基准 (SigOffset) + 注入正弦 [0.1% 额定]
            loadTorInj = loadBase + (pct * 10.0f) * sinf(distPhase);
            *sigFreq = f;
            // 幅度回读 [% 负载额定转矩]
            *sigAmp  = pct;

            // 整周期边界: 驻留时间与周期数都满足后换段
            loadScanSegElapsed += dtSec;
            int curCycle = (int)(loadScanSegElapsed * f);
            if (curCycle > loadScanPrevCycle) {
                loadScanCycles += (uint16_t)(curCycle - loadScanPrevCycle);
                loadScanPrevCycle = curCycle;
                if (loadScanSegElapsed >= LOADSCAN_TEST_MIN_DUR &&
                    loadScanCycles >= LOADSCAN_TEST_MIN_CYCLES) {
                    // 本段完成, 进 GAP, 由 loadScanGapNext 决定去向
                    loadScanAmpIdx++;
                    loadScanGapNext = (loadScanAmpIdx < loadScanAmpSteps) ? 0 : 1;
                    if (loadScanGapNext == 1) {
                        // 本频率扫完, 下一段回到最小幅度
                        loadScanAmpIdx = 0;
                    }
                    loadScanSub        = LOAD_SCAN_GAP;
                    loadScanSubElapsed = 0.0f;
                    loadTorInj         = loadBase;
                    *sigFreq       = 0;
                }
            }
        }
        return;
    }

    case STOPPING: {
        // 位置环波形: CSP 下不做速度斜坡, 目标位置直接给基准位置 (原点),
        // 保持 POSWAVE_TEST_HOLD_DUR 后禁用驱动器 (不再做幅值淡出)
        if (driveMode == DRIVE_CSP) {
            // 目标位置 = 基准位置 [指令单位]; 送纸凸轮例外: 保持在凸轮终点不动
            if (!holdFeedPos) {
                posCmdOut[0] = (double)posCenter;
            }

            // 保持期间使能, 速度指令保持 0 (CSP 下不使用)
            *enable = 1;
            SetSpdCmd(spdCmd, 0.0f);
            posStopElapsed += dtSec;

            // 保持完成: 禁用驱动器, 结束实验
            if (posStopElapsed >= POSWAVE_TEST_HOLD_DUR) {
                *enable = 0;
                mode    = DONE;
            }
            return;
        }

        // 以 TEST_RAMP_RATE 减速到 0
        float stopDir = (lastSpdCmd >= 0.0f) ? -1.0f : 1.0f;
        float stopSpd = lastSpdCmd + stopDir * TEST_RAMP_RATE * dtSec;

        // 斜坡期间保持使能
        *enable = 1;

        // 过 0 即到 0
        if ((lastSpdCmd >= 0.0f && stopSpd <= 0.0f) ||
            (lastSpdCmd < 0.0f && stopSpd >= 0.0f)) {
            stopSpd = 0.0f;
        }
        SetSpdCmd(spdCmd, stopSpd);

        // 转矩扫频: CST 下由上位机速度环按斜坡指令出制动转矩
        if (driveMode == DRIVE_CST) {
            float loopOut = 0.0f;
            if (driveReady) {
                loopOut = spdLoop.Step(stopSpd, spdFb);
            }
            if (loopOut >  torLim) loopOut =  torLim;
            if (loopOut < -torLim) loopOut = -torLim;
            torCmdOut = loopOut;
        }

        // 到 0: 禁用驱动器, 结束
        if (fabsf(stopSpd) <= TEST_RAMP_STOP_THRESH) {
            *enable = 0;
            SetSpdCmd(spdCmd, 0.0f);
            if (stopClearFreq) {
                *sigFreq = 0;
            }
            mode          = DONE;
            stopClearFreq = 0;
        }
        return;
    }

    case DONE:
        *enable = 0;
        SetSpdCmd(spdCmd, 0.0f);
        // Enable 释放后回到 IDLE
        if (extEnable == 0) {
            mode      = IDLE;
            driveMode = DRIVE_CSV;
        }
        return;
    }
}
