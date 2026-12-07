#ifndef VIRTUAL_MASTER_H__20261117
#define VIRTUAL_MASTER_H__20261117

#include <cmath>

/* 虚拟主轴：相位积分器（mm），对拖阶段替代印刷滚筒编码器
   纯数学，零硬件依赖；现场可整体替换为真实编码器轴相位输入 */
class CVirtualMaster {
public:
    CVirtualMaster() {

        m_fPhase = 0.0;
        m_fVelocity = 0.0;
        m_bRunning = false;
        m_fDistAmp = 0.0;
        m_fDistFreq = 0.0;
        m_fDistPhase = 0.0;
    }

    /* 设定线速度：350 m/min → 5833.33 mm/s */
    void setVelocity(double fMmPerSec) {

        m_fVelocity = fMmPerSec;
    }
    void start() {

        m_bRunning = true;
    }
    void stop() {

        m_bRunning = false;
    }

    /* 每周期调用（125us）：相位 += 速度*dt，可叠加正弦速度扰动（频响/DOB 实验用）
       ★ 扰动相位用「增量累加」而不是 freq*time（2026-11-30 改）：
         扫频时频率是一档一档换的，freq*time 在换档那一拍会因 t 连续而让
         sin(2π·f·t) 出现相位跳变 → 速度指令阶跃，机械"咯"一下，
         测出来的频响里混进一个冲击。改成 phase += 2π·f·dt 后，
         换频只改变相位推进速度，波形本身连续。 */
    void tick(double fDtSec) {

        if (!m_bRunning) {
            return;
        }
        double fVel = m_fVelocity;
        if (m_fDistAmp != 0.0) {
            m_fDistPhase += 6.283185307179586 * m_fDistFreq * fDtSec;
            if (m_fDistPhase >= 6.283185307179586) {
                m_fDistPhase -= 6.283185307179586;   // 回绕, 长时间扫频不丢精度
            }
            fVel += m_fDistAmp * sin(m_fDistPhase);
        }
        m_fPhase += fVel * fDtSec;
    }

    double getPhase() const {

        return m_fPhase;
    }

    /* 扰动设置：幅值 mm/s、频率 Hz；幅值 0 = 关闭
       ★ 从"关"切到"开"时把正弦相位归 0（sin 0 = 0）：
         否则会从上次停下的任意相位起步，速度指令当场跳 A mm/s，
         相当于给机械一个冲击，掩盖真正的频率响应。 */
    void setDisturbance(double fAmpMmPerSec, double fFreqHz) {

        if (fAmpMmPerSec < 0.0) {
            fAmpMmPerSec = 0.0;
        }
        if ((m_fDistAmp == 0.0) && (fAmpMmPerSec != 0.0)) {
            m_fDistPhase = 0.0;
        }
        m_fDistAmp = fAmpMmPerSec;
        m_fDistFreq = (fFreqHz > 0.0) ? fFreqHz : 0.0;
    }

private:
    double m_fPhase;      /* 当前相位 mm */
    double m_fVelocity;   /* 设定速度 mm/s */
    bool   m_bRunning;    /* 运行标志 */
    double m_fDistAmp;    /* 扰动幅值 mm/s */
    double m_fDistFreq;   /* 扰动频率 Hz */
    double m_fDistPhase;  /* 扰动正弦相位 [rad] 0..2π (增量累加, 换频连续) */
};

#endif /* VIRTUAL_MASTER_H__20261117 */
