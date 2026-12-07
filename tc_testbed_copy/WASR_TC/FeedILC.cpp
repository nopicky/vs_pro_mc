///////////////////////////////////////////////////////////////////////////////
// FeedILC.cpp
// @brief  ILC 迭代学习补偿实现。详见 FeedILC.h 头部注释。
//         纯数学、零 TwinCAT 依赖，可离线用 CSV 回放验证。
///////////////////////////////////////////////////////////////////////////////
#include "TcPch.h"
#pragma hdrstop

#include "FeedILC.h"
#include <math.h>
#include <string.h>

CFeedILC::CFeedILC()
{
    m_bEnable         = false;
    m_eState          = FEED_ILC_OFF;
    m_fPeriodMm       = 0.0;
    m_nPrevCycles     = -1;
    m_nCycleTicks     = 0;
    m_fCycleTimeSec   = 0.0;
    m_fPrevCycleVelMmS = 0.0;
    m_fPrevRmsMm      = 0.0;
    m_nFreezeCnt      = 0;
    m_nCyclesLearned  = 0;
    init(NULL, 0.0);   /* 默认参数 + 0 周期（init 里统一做合法性兜底） */
}

void CFeedILC::init(const FEED_ILC_CFG_T* pCfg, double fPeriodMm)
{
    /* 先填默认（全部来自设计文档第 3 节推荐值） */
    m_cfg.nSlots          = FEED_ILC_MAX_SLOTS;
    m_cfg.nAxisCount      = FEED_ILC_MAX_AXIS;
    m_cfg.fLearnGain      = 0.5;
    m_cfg.fCorrMaxMm      = 15.0;
    m_cfg.fLeak           = 0.999;
    m_cfg.fErrGateMm      = 0.06;
    m_cfg.fGateDecay      = 0.85;
    m_cfg.nFreezeCycles   = 4;
    m_cfg.fFreezeDeltaMm  = 0.05;
    m_cfg.fSpeedChangePct = 5.0;
    m_cfg.bUseQFilter     = 1;
    if (pCfg != NULL) {
        m_cfg = *pCfg;
    }
    /* 参数合法性兜底：非法就退回默认，宁可不学也不拿野参数学 */
    if (m_cfg.nSlots < 16)                    { m_cfg.nSlots = 16; }
    if (m_cfg.nSlots > FEED_ILC_MAX_SLOTS)    { m_cfg.nSlots = FEED_ILC_MAX_SLOTS; }
    if (m_cfg.nAxisCount < 1)                 { m_cfg.nAxisCount = 1; }
    if (m_cfg.nAxisCount > FEED_ILC_MAX_AXIS) { m_cfg.nAxisCount = FEED_ILC_MAX_AXIS; }
    if (m_cfg.fLearnGain <= 0.0 || m_cfg.fLearnGain >= 1.0) { m_cfg.fLearnGain = 0.3; }
    if (m_cfg.fCorrMaxMm <= 0.0)              { m_cfg.fCorrMaxMm = 15.0; }
    if (m_cfg.fLeak <= 0.0 || m_cfg.fLeak > 1.0)            { m_cfg.fLeak = 0.999; }
    if (m_cfg.fErrGateMm <= 0.0)              { m_cfg.fErrGateMm = 0.06; }
    if (m_cfg.fGateDecay <= 0.0 || m_cfg.fGateDecay > 1.0) { m_cfg.fGateDecay = 0.85; }
    if (m_cfg.nFreezeCycles < 1)              { m_cfg.nFreezeCycles = 4; }
    if (m_cfg.fFreezeDeltaMm <= 0.0)          { m_cfg.fFreezeDeltaMm = 0.05; }
    if (m_cfg.fSpeedChangePct <= 0.0)         { m_cfg.fSpeedChangePct = 5.0; }

    /* ★ 周期不变 → 保留表（重新 Enable 不丢学习成果）；变了 → 清表重学 */
    const bool bPeriodChanged =
        (fPeriodMm > 0.0) && (fabs(fPeriodMm - m_fPeriodMm) > 1e-6);
    if (fPeriodMm > 0.0) {
        m_fPeriodMm = fPeriodMm;
    }
    if (bPeriodChanged || m_nPrevCycles < 0) {
        clearTable();
        reset();
    }
    if (m_bEnable && m_eState == FEED_ILC_OFF) {
        m_eState = FEED_ILC_LEARNING;
    }
}

void CFeedILC::setEnable(bool bEnable)
{
    if (bEnable && !m_bEnable) {
        /* 关→开：进入学习态（表保留；要清表用 reset） */
        if (m_eState == FEED_ILC_OFF) {
            m_eState = FEED_ILC_LEARNING;
        }
    } else if (!bEnable && m_bEnable) {
        m_eState = FEED_ILC_OFF;
    }
    m_bEnable = bEnable;
}

void CFeedILC::reset()
{
    /* 保留已学的表不清（reset 是"重新学"不是"清掉"）；
       要清表是 clearTable()，由 init（换曲线）/updateCycle（变速）调 */
    if (m_bEnable) {
        m_eState = FEED_ILC_LEARNING;
    }
    m_nPrevCycles     = -1;   /* 等 tick 对齐当前圈数，防误触发一次假更新 */
    m_fPrevRmsMm      = 0.0;
    m_nFreezeCnt      = 0;
    m_nCyclesLearned  = 0;
    m_fPrevCycleVelMmS = 0.0;
    clearCycleAccum();
}

void CFeedILC::clearTable()
{
    memset(m_u, 0, sizeof(m_u));
    memset(m_errAcc, 0, sizeof(m_errAcc));
    memset(m_cnt, 0, sizeof(m_cnt));
}

void CFeedILC::clearCycleAccum()
{
    memset(m_errAcc, 0, sizeof(m_errAcc));
    memset(m_cnt, 0, sizeof(m_cnt));
    m_nCycleTicks   = 0;
    m_fCycleTimeSec = 0.0;
}

int CFeedILC::mapSlot(double camX) const
{
    if (m_fPeriodMm <= 0.0) {
        return 0;
    }
    /* camX ∈ [0, periodMm) → [0, nSlots)；越界钳位（圈末 camX 可能正好顶到周期） */
    double fPos = camX / m_fPeriodMm * (double)m_cfg.nSlots;
    int s = (int)floor(fPos);
    if (s < 0)                  { s = 0; }
    if (s >= m_cfg.nSlots)      { s = m_cfg.nSlots - 1; }
    return s;
}

void CFeedILC::tick(double camX, const double* afIdealErr, bool bCamRun,
                    int nDoneCycles, double fDtSec, bool bAllowLearn)
{
    if (!m_bEnable || afIdealErr == NULL) {
        return;
    }

    /* 重新启动（圈数被清 0）：本圈累计作废，等下一次圈末再学 */
    if (nDoneCycles < m_nPrevCycles) {
        m_nPrevCycles = nDoneCycles;
        clearCycleAccum();
    }
    /* reset/init 后第一拍：对齐圈数，不触发更新 */
    if (m_nPrevCycles < 0) {
        m_nPrevCycles = nDoneCycles;
        clearCycleAccum();
    }

    /* 圈末：用刚走完的这圈做一次批量更新（下一圈生效——"前两张纸不准"的来源） */
    if (nDoneCycles > m_nPrevCycles) {
        m_nPrevCycles = nDoneCycles;
        if (m_eState == FEED_ILC_LEARNING && bAllowLearn) {
            updateCycle();
        }
        clearCycleAccum();          /* 无论学不学，圈末都清累加器 */
        return;                     /* 圈末这一拍不再计入下一圈 */
    }

    /* 非凸轮运行段（停等/ARMED/STOPPING）：不学也不记 */
    if (!bCamRun) {
        return;
    }

    /* 记录：把本拍误差累加进当前相位槽（所有轴共用同一槽，camX 是凸轮公共相位） */
    const int s = mapSlot(camX);
    for (int a = 0; a < m_cfg.nAxisCount; a++) {
        m_errAcc[a][s] += afIdealErr[a];
    }
    m_cnt[s]++;
    m_nCycleTicks++;
    m_fCycleTimeSec += fDtSec;   /* 圈末统一算圈平均速度（变速清表用） */
}

void CFeedILC::updateCycle()
{
    /* ---- 变速清表：本圈平均速度 vs 上圈，变化超阈值就清表重学 ----
       圈平均速度 = 凸轮总长 / 本圈时长。camX 走一圈 = periodMm。
       表是按相位的，速度变了误差形状变，旧表失效 → 清掉重学。 */
    if (m_fCycleTimeSec > 1e-6 && m_fPeriodMm > 0.0) {
        const double fVel = m_fPeriodMm / m_fCycleTimeSec;   /* mm/s */
        if (m_fPrevCycleVelMmS > 1e-6) {
            const double fChangePct =
                fabs(fVel - m_fPrevCycleVelMmS) / m_fPrevCycleVelMmS * 100.0;
            if (fChangePct > m_cfg.fSpeedChangePct) {
                clearTable();            /* 变速 → 旧表作废 */
                m_nFreezeCnt     = 0;
                m_fPrevRmsMm     = 0.0;
                m_fPrevCycleVelMmS = fVel;
                return;                  /* 本圈不学，等下一圈重新积累 */
            }
        }
        m_fPrevCycleVelMmS = fVel;
    }

    /* ---- 学习更新：每槽误差均值 → u += L·e → 限幅 ----
       ★ 零误差门控（2026-12-05）：|e| 已很小的槽不学，改为 u ← fGateDecay·u。
         原因：u += L·e 在 e≈0 时等于"保持不动"，于是加速段学到的修正会被
         一路保持进误差≈0 的同步段（实测同步段凭空多 +0.25mm 推前量，
         误差从 0.19 涨到 0.24）。门控专治这个跨段泄漏：
         误差已小的槽每圈收 15%，10 圈把 0.25mm 收到 0.05mm；
         误差还大的槽（加减速段）照常按 L·e 学，不受影响。 */
    double fSumSq = 0.0;
    int    nSamples = 0;
    for (int s = 0; s < m_cfg.nSlots; s++) {
        if (m_cnt[s] <= 0) {
            continue;               /* 空槽不学，保持旧值 */
        }
        for (int a = 0; a < m_cfg.nAxisCount; a++) {
            const double fMean = m_errAcc[a][s] / (double)m_cnt[s];
            fSumSq += fMean * fMean;
            nSamples++;
            double fNew;
            if (fabs(fMean) < m_cfg.fErrGateMm) {
                /* 该槽误差已在门控以内：不再往上叠，按门控衰减收回 */
                fNew = m_u[a][s] * m_cfg.fGateDecay;
            } else {
                fNew = m_u[a][s] + m_cfg.fLearnGain * fMean;
            }
            if (fNew >  m_cfg.fCorrMaxMm) { fNew =  m_cfg.fCorrMaxMm; }
            if (fNew < -m_cfg.fCorrMaxMm) { fNew = -m_cfg.fCorrMaxMm; }
            m_u[a][s] = fNew;
        }
    }
    const double fRms = (nSamples > 0) ? sqrt(fSumSq / (double)nSamples) : 0.0;

    /* ---- Q 滤波：相邻槽 3 点滑动平均，抑制高频噪声进表 ---- */
    if (m_cfg.bUseQFilter) {
        smoothTable();
    }

    /* ---- 泄漏：每圈更新后整体衰减一点点，防噪声下漂移 ---- */
    for (int a = 0; a < m_cfg.nAxisCount; a++) {
        for (int s = 0; s < m_cfg.nSlots; s++) {
            m_u[a][s] *= m_cfg.fLeak;
        }
    }

    /* ---- 冻结判据：连续 nFreezeCycles 圈误差 RMS 变化 < 阈值 → 停学 ---- */
    if (fabs(fRms - m_fPrevRmsMm) < m_cfg.fFreezeDeltaMm) {
        if (++m_nFreezeCnt >= m_cfg.nFreezeCycles) {
            m_eState = FEED_ILC_FROZEN;
        }
    } else {
        m_nFreezeCnt = 0;
    }
    m_fPrevRmsMm = fRms;
    m_nCyclesLearned++;
}

void CFeedILC::smoothTable()
{
    /* 3 点滑动平均：(u[s-1] + u[s] + u[s+1])/3，周期回绕（s=N-1 的下一个是 0）。
       用一张临时表，避免边改边读污染。 */
    double fTmp[FEED_ILC_MAX_SLOTS];
    for (int a = 0; a < m_cfg.nAxisCount; a++) {
        for (int s = 0; s < m_cfg.nSlots; s++) {
            const int sPrev = (s == 0) ? (m_cfg.nSlots - 1) : (s - 1);
            const int sNext = (s == m_cfg.nSlots - 1) ? 0 : (s + 1);
            fTmp[s] = (m_u[a][sPrev] + m_u[a][s] + m_u[a][sNext]) / 3.0;
        }
        for (int s = 0; s < m_cfg.nSlots; s++) {
            m_u[a][s] = fTmp[s];
        }
    }
}

double CFeedILC::getCorrectionMm(double camX, int nAxisIdx) const
{
    if (!m_bEnable || m_fPeriodMm <= 0.0) {
        return 0.0;
    }
    if (nAxisIdx < 0 || nAxisIdx >= m_cfg.nAxisCount) {
        return 0.0;
    }
    /* 相邻槽线性插值，避免槽间跳变；周期回绕 */
    double fPos = camX / m_fPeriodMm * (double)m_cfg.nSlots;
    if (fPos < 0.0) { fPos = 0.0; }
    int s0 = (int)floor(fPos);
    double fFrac = fPos - (double)s0;
    if (s0 >= m_cfg.nSlots) { s0 = m_cfg.nSlots - 1; fFrac = 0.0; }
    const int s1 = (s0 == m_cfg.nSlots - 1) ? 0 : (s0 + 1);
    return m_u[nAxisIdx][s0] * (1.0 - fFrac) + m_u[nAxisIdx][s1] * fFrac;
}

double CFeedILC::getTableMaxAbsMm() const
{
    double fMax = 0.0;
    for (int a = 0; a < m_cfg.nAxisCount; a++) {
        for (int s = 0; s < m_cfg.nSlots; s++) {
            const double fAbs = fabs(m_u[a][s]);
            if (fAbs > fMax) { fMax = fAbs; }
        }
    }
    return fMax;
}
