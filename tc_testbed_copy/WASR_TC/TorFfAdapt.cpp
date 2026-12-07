///////////////////////////////////////////////////////////////////////////////
// TorFfAdapt.cpp
// 转矩前馈增益 LMS 学习器（方案 A：分时 + 残差扣除法）。
// 纯数学，不依赖 TwinCAT/PDO/全局变量，可用历史 CSV 离线回归测试。
///////////////////////////////////////////////////////////////////////////////
#include "TcPch.h"
#pragma hdrstop

#include "TorFfAdapt.h"

#include <cmath>

CTorFfAdapt::CTorFfAdapt()
    : m_bEnable(false)
    , m_eState(TORFF_ADAPT_OFF)
    , m_nPrevCycles(-1)
    , m_fSumPhi2(0.0)
    , m_fSumPhiE(0.0)
    , m_nAccSamples(0)
    , m_nAccSeen(0)
    , m_bCycleSaturated(false)
    , m_fTheta(1.0)
    , m_fGainOut(0.7)
    , m_fLastResidMm(0.0)
    , m_nFreezeCnt(0)
    , m_nCyclesLearned(0)
    , m_nGainHistCnt(0)
    , m_nGainHistIdx(0)
    , m_nSatDropCycles(0)
{
    for (int k = 0; k < c_nGainHistN; k++) {
        m_afGainHist[k] = 0.0;
    }
    init(NULL);
}

void CTorFfAdapt::init(const TORFF_ADAPT_CFG_T* pCfg)
{
    if (pCfg == NULL) {
        m_cfg.nLearnAxis        = 0;
        m_cfg.fMu               = 0.1;
        m_cfg.fLeak             = 0.999;
        m_cfg.fGainMin          = 0.2;
        m_cfg.fGainMax          = 1.2;
        m_cfg.fMaxStepPerCycle  = 0.05;
        m_cfg.fKacc             = 2.0e-4;    /* 机台标定（2026-11-26，见头文件注释） */
        m_cfg.fAccMinMmS2       = 10000.0;
        m_cfg.fAccSkipSec       = 0.010;
        m_cfg.fMinAccSec        = 0.020;
        m_cfg.fErrMaxMm         = 300.0;   /* 只挡真野点；写 50 会与加速段残差同量级 → 死锁 */
        m_cfg.nFreezeCycles     = 3;
        m_cfg.fFreezeDelta      = 0.01;    /* 最近 5 圈 TF 极差 < 1% 才算收敛 */
    } else {
        m_cfg = *pCfg;
    }
    /* 参数合法性兜底 */
    if (m_cfg.fMu <= 0.0 || m_cfg.fMu > 1.0) { m_cfg.fMu = 0.1; }
    if (m_cfg.fLeak <= 0.0 || m_cfg.fLeak > 1.0) { m_cfg.fLeak = 0.999; }
    if (m_cfg.fGainMin <= 0.0)         { m_cfg.fGainMin = 0.2; }
    if (m_cfg.fGainMax <= m_cfg.fGainMin) { m_cfg.fGainMax = m_cfg.fGainMin + 0.1; }
    if (m_cfg.fMaxStepPerCycle <= 0.0) { m_cfg.fMaxStepPerCycle = 0.05; }
    if (m_cfg.fKacc <= 0.0)            { m_cfg.fKacc = 2.0e-4; }
    if (m_cfg.fAccMinMmS2 <= 0.0)      { m_cfg.fAccMinMmS2 = 10000.0; }
    if (m_cfg.fAccSkipSec <= 0.0)      { m_cfg.fAccSkipSec = 0.010; }
    if (m_cfg.fMinAccSec <= 0.0)       { m_cfg.fMinAccSec = 0.020; }
    if (m_cfg.fErrMaxMm <= 0.0)        { m_cfg.fErrMaxMm = 300.0; }
    if (m_cfg.fFreezeDelta <= 0.0)     { m_cfg.fFreezeDelta = 0.01; }
}

double CTorFfAdapt::clampD(double v, double lo, double hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

void CTorFfAdapt::reset(double fGainSeed)
{
    /* reset 即"开始一次新学习"：同时打开使能（与 VelFfAdapt 同款约定） */
    m_bEnable  = true;
    m_fGainOut = clampD(fGainSeed, m_cfg.fGainMin, m_cfg.fGainMax);
    m_fTheta   = clampD(1.0 / m_fGainOut,
                        1.0 / m_cfg.fGainMax, 1.0 / m_cfg.fGainMin);
    m_eState         = TORFF_ADAPT_LEARNING;
    m_nPrevCycles    = -1;
    m_fLastResidMm   = 0.0;
    m_nFreezeCnt     = 0;
    m_nCyclesLearned = 0;
    for (int k = 0; k < c_nGainHistN; k++) {
        m_afGainHist[k] = m_fGainOut;
    }
    m_nGainHistCnt = 0;
    m_nGainHistIdx = 0;
    m_nSatDropCycles = 0;
    clearCycleAccum();
}

void CTorFfAdapt::setEnable(bool bEnable)
{
    m_bEnable = bEnable;
    if (!bEnable) {
        m_eState = TORFF_ADAPT_OFF;
    }
}

void CTorFfAdapt::clearCycleAccum()
{
    m_fSumPhi2        = 0.0;
    m_fSumPhiE        = 0.0;
    m_nAccSamples     = 0;
    m_nAccSeen        = 0;
    m_bCycleSaturated = false;
}

void CTorFfAdapt::tick(bool bCamRun, int nDoneCycles,
                       double fErrMm, double fVelPartMm,
                       double fAccMmS2, bool bSaturated, double fDtSec)
{
    if (!m_bEnable) {
        return;
    }

    /* 时间 → 拍数换算（不同任务周期自适应；dt 异常时按 0.5ms 兜底） */
    double fDt = (fDtSec > 1e-9) ? fDtSec : 5.0e-4;
    int nSkipSamples = (int)ceil(m_cfg.fAccSkipSec / fDt);
    int nMinSamples  = (int)ceil(m_cfg.fMinAccSec  / fDt);
    if (nSkipSamples < 0) { nSkipSamples = 0; }
    if (nMinSamples  < 1) { nMinSamples  = 1; }

    /* 重新启动（圈数被清 0）：本圈累计作废 */
    if (nDoneCycles < m_nPrevCycles) {
        m_nPrevCycles = nDoneCycles;
        clearCycleAccum();
    }
    /* reset 后第一拍：对齐圈数，不触发更新 */
    if (m_nPrevCycles < 0) {
        m_nPrevCycles = nDoneCycles;
        clearCycleAccum();
    }

    /* 圈末：用刚走完的这圈做一次批式 LMS 更新 */
    if (nDoneCycles > m_nPrevCycles) {
        m_nPrevCycles = nDoneCycles;
        if (m_eState == TORFF_ADAPT_LEARNING) {
            updateCycle(nMinSamples);
        }
        clearCycleAccum();
        return;
    }

    if (!bCamRun) {
        m_nAccSeen = 0;
        return;
    }

    /* 特有红线 4：本圈 60B2 顶过限幅 → 整圈作废。
       顶限幅时误差不再随 TF 变化，学了就是"误以为 TF 没用"无限上调 */
    if (bSaturated) {
        m_bCycleSaturated = true;
    }

    /* ---- 加速段检测：运动学量（凸轮解析加速度），无噪声 ----
       ★ 2026-12-05 起只学加速段（α > 0），不再把减速段一起学：
         减速段的前馈量由 fDecelScale 单独打折（摩擦不对称，见 TorFfAdapt.h /
         FeedConfig.h 注释）。如果两段共用同一个增益学，减速段打折后残差变小，
         LMS 会误以为"还不够"把增益往上推 → 加速段反过来过补。
         分工：增益只由加速段定（物理上可靠），减速段由 fDecelScale 独立调。
         代价：样本减半（收敛圈数约翻倍），换来两个方向互不污染。 */
    if (fAccMmS2 < m_cfg.fAccMinMmS2) {
        m_nAccSeen = 0;
        return;
    }
    m_nAccSeen++;
    /* 跳过段首过渡（进加速/进减速那几拍误差还是上一段的尾巴） */
    if (m_nAccSeen <= nSkipSamples) {
        return;
    }

    /* 残差扣除：e_res = e − 速度项该占的部分 */
    const double fResMm = fErrMm - fVelPartMm;
    if (fabs(fResMm) > m_cfg.fErrMaxMm) {
        return;
    }

    /* φ = α·Kacc（这里 α 必为正 —— 减速段在段检测处已被排除，
       它的补偿由 fDecelScale 单独管，见上面的分工说明） */
    const double fPhi = fAccMmS2 * m_cfg.fKacc;
    m_fSumPhi2 += fPhi * fPhi;
    m_fSumPhiE += fPhi * fResMm;
    m_nAccSamples++;
}

void CTorFfAdapt::updateCycle(int nMinSamples)
{
    /* 样本不足：这圈不学、不计圈 */
    if (m_nAccSamples < nMinSamples) {
        return;
    }

    /* 本圈 60B2 顶过限幅（红线 4）：不用 LMS 学 —— 饱和段误差不再随 TF 变化，
       学了就是"误以为 TF 没用"无限上调的假值。
       ★ 2026-12-07 改：但"饱和"本身就是"给太多了"的**确定信号**，不用白不用 ——
         直接降一档自恢复。否则种子给太大（280m/min 下 TF=1.0 加速段就顶 98% 限幅）
         会死锁：每圈都饱和 → 每圈都不学 → TF 永远停在饱和的种子值
         （现场实测 TorFfAdaptState 一直 1、AutoTorFfGain 卡 1.0 就是这个）。
         降档（×0.95）后同步 θ=1/g 保持一致；降到不饱和下一圈就恢复 LMS 正常学。
         不进冻结窗口、不计学习圈数：这是"往回拉"，不是收敛。 */
    if (m_bCycleSaturated) {
        double gSat = m_fGainOut * 0.95;
        if (gSat < m_cfg.fGainMin) { gSat = m_cfg.fGainMin; }
        m_fGainOut = gSat;
        m_fTheta   = clampD(1.0 / gSat,
                            1.0 / m_cfg.fGainMax, 1.0 / m_cfg.fGainMin);
        m_nSatDropCycles++;                 /* 诊断：让挂载层能打"在降档"日志 */
        return;
    }

    /* 批式 LMS：
       模型 e_res = (1−θ·TF)·φ → y = φ − e_res = θ·TF·φ
       残差 res = Σφ·y − θ̂·TF·Σφ² = (A1 − A2) − θ̂·TF·A1
       （θ̂、TF 圈内不变，求和可直接搬出来） */
    const double fA1  = m_fSumPhi2;
    const double fA2  = m_fSumPhiE;
    const double fRes = (fA1 - fA2) - m_fTheta * m_fGainOut * fA1;
    const double dTheta = m_cfg.fMu * fRes / (fA1 + 1.0);

    /* 泄漏 + 更新 + theta 限幅 */
    m_fTheta = m_cfg.fLeak * m_fTheta + dTheta;
    m_fTheta = clampD(m_fTheta,
                      1.0 / m_cfg.fGainMax, 1.0 / m_cfg.fGainMin);

    /* 输出 TF = 1/θ̂，每圈步长限幅 */
    const double gTarget = 1.0 / m_fTheta;
    double       gStep   = gTarget - m_fGainOut;
    gStep = clampD(gStep, -m_cfg.fMaxStepPerCycle, m_cfg.fMaxStepPerCycle);
    const double gNew = clampD(m_fGainOut + gStep,
                               m_cfg.fGainMin, m_cfg.fGainMax);

    /* ---- 冻结判据（2026-12-05 改"极差窗口"，与 VelFfAdapt 同判据）----
       旧写法"连续 3 圈 |ΔTF| < 0.002"与 VelFfAdapt 是同一个坑：
       加减速段残差圈间抖 ±2mm 就让单圈步长越过 0.002，计数反复清零
       → 永远停在 LEARNING(1)；之前能进 state=2 多半是撞 1.2 上限送的假收敛。
       改看最近 c_nGainHistN 圈的极差：随机抖动→极差小→冻结；还在爬→极差大→继续学。 */
    m_afGainHist[m_nGainHistIdx] = gNew;
    m_nGainHistIdx = (m_nGainHistIdx + 1) % c_nGainHistN;
    if (m_nGainHistCnt < c_nGainHistN) {
        m_nGainHistCnt++;
    }
    if (m_nGainHistCnt >= c_nGainHistN) {
        if (getGainSpread() < m_cfg.fFreezeDelta) {
            if (++m_nFreezeCnt >= m_cfg.nFreezeCycles) {
                m_eState = TORFF_ADAPT_FROZEN;
            }
        } else {
            m_nFreezeCnt = 0;
        }
    }

    m_fGainOut      = gNew;
    m_fLastResidMm  = fRes;
    m_nCyclesLearned++;
}

/* 最近窗口内输出 TF 的极差（max − min）。窗口未填满时返回一个大值，
   判据自然不成立 —— 调用方不用再判窗口是否满。与 VelFfAdapt 同实现。 */
double CTorFfAdapt::getGainSpread() const
{
    if (m_nGainHistCnt <= 0) {
        return 1.0e9;
    }
    double lo = m_afGainHist[0];
    double hi = m_afGainHist[0];
    for (int k = 1; k < m_nGainHistCnt; k++) {
        if (m_afGainHist[k] < lo) { lo = m_afGainHist[k]; }
        if (m_afGainHist[k] > hi) { hi = m_afGainHist[k]; }
    }
    return hi - lo;
}
