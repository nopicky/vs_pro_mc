#ifndef TOR_FF_ADAPT_H__20261127
#define TOR_FF_ADAPT_H__20261127

///////////////////////////////////////////////////////////////////////////////
// TorFfAdapt.h
// @brief  LMS 自动学「转矩前馈增益 fTorFfGain」—— 方案 A：分时学习 + 残差扣除法
//         （设计文档《前馈自适应方案设计.md》§17）。
//
// 原理：
//   速度前馈收敛后（θ̂ = 前馈有效系数 a 已知），加速段的跟随误差可以拆成两份：
//       e(t) = (1 − a·g)·v(t)/Kv  +  (1 − b·TF)·α(t)·Kacc
//              ── 速度项 ──            ── 加速度项 ──
//   第一项是"速度前馈没兑现的部分"（已由速度 LMS 收敛时学到），从实测误差里扣掉，
//   剩下的残差 e_res 就是"转矩前馈没补够的力"造成的滞后。
//   对 e_res = (1 − b·TF)·φ（φ = α·Kacc）做标量 LMS，收敛后 TF = 1/b。
//
// 为什么收敛点不怕 Kacc 标错：
//   残差为零时 Kacc 被约掉（θ̂·TF·φ = φ 与 Kacc 无关），Kacc 只影响收敛路径
//   和步长，不影响终点。标定值来自机台实测（g=1.0/TF=0：加速完成滞后 12.77mm，
//   速度项 ~4.65mm，α≈39000mm/s² → Kacc ≈ 2.0e-4 s²）。
//
// 为什么判据不能用过冲峰值/加速段均值（§17 结论）：
//   过冲是瞬态峰值，噪声大、不可微；段均值把减速段符号相反的量平均没了。
//   残差扣除法用全部加减速段样本，φ 带符号（加速+、减速−），φ·e_res 同号累加，
//   信噪比和激励覆盖都是最好的。
//
// 三条保命红线（与 VelFfAdapt 同款）：
//   1) 限幅：TF 夹在 [fGainMin, fGainMax]（默认 0.2~1.2）；
//   2) 泄漏：θ̂ 每圈乘 fLeak(0.999)；
//   3) 冻结：连续 nFreezeCycles 圈步长 < fFreezeDelta 停止更新。
//   ★ 第 4 条特有红线：本圈 60B2 顶过限幅（±1000）→ 不用 LMS 学（顶限幅时误差
//     不再随 TF 变化，任何学习律都会误以为"TF 没用"而无限上调）。
//     ★ 2026-12-07 改：但饱和圈不再是"作废不学"，而是"直接降一档 TF 自恢复"
//       （×0.95）—— 饱和本身就是"给太多"的确定信号。否则种子给太大（280m/min
//       TF=1.0 就顶限幅）会死锁：每圈都饱和 → 都不学 → TF 永远停在饱和种子值。
//
// 前置条件（由调用方 WASR_TC 把门）：
//   速度 LMS 已收敛（VelFfAdaptState=2）或速度增益已手动定好（bAutoVelFfGain=0）。
//   学习中的速度增益会让残差扣除失准——θ̂ 在变，扣出来的残差是脏的。
//
// 低耦合：纯数学，不依赖 TwinCAT/PDO/全局变量。θ̂/g/Kv 等速度侧参数由调用方
//   每拍换算成 fVelPartMm 传进来，本模块不认识 VelFfAdapt。
///////////////////////////////////////////////////////////////////////////////

/* 转矩前馈学习参数（init 时可整体覆盖；构造时先填好一组实测过的默认值） */
typedef struct tagTORFF_ADAPT_CFG_T {
    int    nLearnAxis;          /* 用哪根轴（默认 0，与速度 LMS 同轴，残差扣除才对得上） */
    double fMu;                 /* 学习步长（默认 0.1） */
    double fLeak;               /* 泄漏系数（默认 0.999） */
    double fGainMin;            /* TF 下限（默认 0.2：再小说明转矩前馈在这工况帮倒忙） */
    double fGainMax;            /* TF 上限（默认 1.2：实测 1.0 就撞限幅，1.2 已留诊断余量） */
    double fMaxStepPerCycle;    /* 每圈最大步长（默认 0.05） */
    double fKacc;               /* 加速度→位置滞后折算常数 [s^2]（机台标定 2.0e-4，
                                   换平台要重标；★ 只影响收敛路径，不影响终点） */
    /* ---- 加减速段检测（只在 |α| 够大的段学，同步/停等段不学） ---- */
    double fAccMinMmS2;         /* |α| 下限（默认 10000；290m/min 加减速约 ±39000） */
    double fAccSkipSec;         /* 进加减速段后跳过的时间 s（默认 0.010 = 10ms：
                                   跳过段首的过渡，上段的误差尾巴不能当本段样本。
                                   ★ 按时间不按拍数（2026-11-28），不同任务周期自适应） */
    double fMinAccSec;          /* 一圈加减速段最少有效时间 s（默认 0.020），
                                   不足则该圈不学；换算拍数随任务周期自动适应 */
    double fErrMaxMm;           /* 残差上限 mm（默认 300，2026-12-05 由 50 上调）
                                   ---- 为什么从 50 改成 300 ----
                                   它只是"野点剔除"门槛，不该和跳闸阈值同值。剔的是
                                   残差（e − 速度项），加速段 TF 欠补时残差可到
                                   20~50mm —— 正好压在 50 这条线上，大半样本被丢、
                                   整圈零样本直接 return → 与速度 LMS 同款死锁。
                                   真野点是几百 mm 量级，300 够挡；fMaxStepPerCycle
                                   还有一层保险。 */
    /* ---- 收敛冻结（2026-12-05 改"极差窗口"，与 VelFfAdapt 同判据）---- */
    int    nFreezeCycles;       /* 连续 N 次窗口判据成立即冻结（默认 3） */
    double fFreezeDelta;        /* 默认 0.01：最近 N 圈 TF 的**极差**
                                   ---- 为什么从"相邻步长 0.002"改成"极差 0.01" ----
                                   与 VelFfAdapt 同一个坑：280m/min 下加减速段残差
                                   圈间抖 ±2mm，单圈步长 Δθ≈0.002 正好压在阈值上
                                   → 计数反复清零 → 永远停在 LEARNING(1)。
                                   之前能进 state=2 多半是"撞 1.2 上限"送的假收敛
                                   （Δg 被夹成 0）。改看最近 5 圈极差：
                                     随机抖动 → 极差小 → 冻结；
                                     还在定向爬 → 极差大 → 继续学。 */
} TORFF_ADAPT_CFG_T;

/* 学习状态（与 VelFfAdapt 同编码） */
typedef enum tagTORFF_ADAPT_STATE_E {
    TORFF_ADAPT_OFF = 0,        /* 未使能（手调模式） */
    TORFF_ADAPT_LEARNING = 1,
    TORFF_ADAPT_FROZEN = 2      /* 已收敛冻结 */
} TORFF_ADAPT_STATE_E;

class CTorFfAdapt {
public:
    CTorFfAdapt();

    /* 覆盖学习参数；传 NULL = 保持构造时的默认值 */
    void init(const TORFF_ADAPT_CFG_T* pCfg);

    /* 重置学习并以 fGainSeed 为起点；reset 即"开始一次新学习"，同时打开使能 */
    void reset(double fGainSeed);

    /* 使能开关：false 时 tick() 直接返回，状态归 OFF */
    void setEnable(bool bEnable);

    /* 每拍喂数据：
       bCamRun    凸轮运行中
       nDoneCycles 完成圈数（圈末检测用）
       fErrMm     原始跟随偏差（mm，符号同 FollowErr：正=实际落后）
       fVelPartMm 速度项该占的部分 = (1−θ̂·g)·v/Kv（调用方按速度 LMS 当前参数算，
                  本模块不认识 VelFfAdapt——换实现不用改这里）
       fAccMmS2   凸轮运动学加速度（mm/s²，带符号：加速+、减速−）
       bSaturated 本拍 60B2 已顶限幅（本圈顶过一次 → 整圈不学，特有红线 4）
       fDtSec     用于把"跳过时间/最少时间"换算成拍数（不同任务周期自适应） */
    void tick(bool bCamRun, int nDoneCycles,
              double fErrMm, double fVelPartMm, double fAccMmS2,
              bool bSaturated, double fDtSec);

    double getGain() const { return m_fGainOut; }
    int    getState() const { return (int)m_eState; }
    int    getLearnAxis() const { return m_cfg.nLearnAxis; }
    double getTheta() const { return m_fTheta; }              /* 当前估计的 b */
    int    getCyclesLearned() const { return m_nCyclesLearned; }
    double getLastResidMm() const { return m_fLastResidMm; }  /* 上圈残差（诊断） */
    /* 最近 c_nGainHistN 圈的 TF 极差（诊断用，与 VelFfAdapt 同接口） */
    double getGainSpread() const;
    /* 饱和降档累计圈数（诊断：>0 说明 TF 曾大到顶限幅被往回拉，
       现场看到 TF 自己往下掉就是这个在起作用，不是 bug） */
    int getSatDropCycles() const { return m_nSatDropCycles; }

private:
    /* 冻结判据窗口长度（圈），与 VelFfAdapt 同值 */
    enum { c_nGainHistN = 5 };

    void updateCycle(int nMinSamples);
    void clearCycleAccum();
    static double clampD(double v, double lo, double hi);

    TORFF_ADAPT_CFG_T   m_cfg;
    bool                m_bEnable;
    TORFF_ADAPT_STATE_E m_eState;
    int                 m_nPrevCycles;
    /* ---- 本圈加减速段累计（批式 LMS：Σφ² 与 Σφ·e_res） ---- */
    double              m_fSumPhi2;         /* Σφ² */
    double              m_fSumPhiE;         /* Σφ·e_res */
    int                 m_nAccSamples;
    int                 m_nAccSeen;         /* 连续处于加减速窗口的拍数（跳段首过渡用） */
    bool                m_bCycleSaturated;  /* 本圈 60B2 顶过限幅（整圈作废） */
    /* ---- 学习状态量 ---- */
    double              m_fTheta;           /* 待估参数 b（转矩前馈有效系数） */
    double              m_fGainOut;         /* 当前输出 TF = 1/θ̂（限幅后） */
    double              m_fLastResidMm;     /* 上圈 LMS 残差（诊断） */
    int                 m_nFreezeCnt;
    int                 m_nCyclesLearned;

    /* ---- 冻结判据窗口：最近 c_nGainHistN 圈的输出 TF（与 VelFfAdapt 同结构） ---- */
    double              m_afGainHist[c_nGainHistN];
    int                 m_nGainHistCnt;
    int                 m_nGainHistIdx;
    int                 m_nSatDropCycles;   /* 饱和降档累计圈数（诊断） */
};

///////////////////////////////////////////////////////////////////////////////
// CTorFfCalc：转矩前馈换算（60B2 通道「算」的那一半，2026-12-01 抽取）
//
// 与 CTorFfAdapt（LMS 学增益）同文件、不同类、不耦合（约定同 CVelFfCalc）。
// 原来这段换算内联在 SpeedTestSequencer::Update 里，机器参数散在
// SetTorFfAxis 一条链上；抽出来后"转矩前馈"这个通道的算和学都在本文件。
//
// 输出单位是「0.1% 额定转矩」—— 百分比天然跨驱动器型号通用，
//   适配层只需一个 SHORT 截断就能写 60B2，不涉及指令单位换算。
///////////////////////////////////////////////////////////////////////////////
class CTorFfCalc {
public:
    /* 转矩前馈 [0.1% 额定转矩]：
         T_ff = J_total × α_eff；J_total = J_motor×(1+R)；α[rad/s²] = a[mm/s²]×2π/每转mm
         下发值 = T_ff/T_rated × 1000 × gain，按 lim（>0 时）限幅。
       同步段凸轮曲率=0 → a=0 → 返回 0，该项自动消失，不影响稳态精度。

       ---- 减速段 α 项打折（2026-12-05，与 60B1 的 Ka 项同一套公式）----
       摩擦不对称：加速要 Jα+F，减速只要 Jα−F。同一增益加速调平后减速必过补
       （实测过补量 ≈2×摩擦项，表现为减速段实际冲过头 + 停车后电机回退）。
       所以 α<0 时按减速强度连续打折（不硬切换，α≈0 处无抖动）：
           q     = clamp(−α / fDecelRefMmS2, 0, 1)
           k     = 1 − (1 − fDecelScale)·q
           α_eff = α·k
       fDecelScale=1.0 或 fDecelRefMmS2≤0 → 等价于老行为（一键退回）。

       参数非法（mmPerRev/Jmotor/Trated ≤ 0 或 gain==0）→ 返回 0：
         宁可不出力（效果差但安全），也不能按错的惯量往机械上加一份错误的力。
       R < 0 按 0 处理（SDO 还没读到惯量比时的兜底） */
    static double computePct01(double fAccMmS2, double fMmPerRev, double fJmotor,
                               double fInertiaRatio, double fTrated,
                               double fGain, double fLim,
                               double fDecelScale = 1.0,
                               double fDecelRefMmS2 = 0.0) {
        if ((fMmPerRev <= 0.0) || (fJmotor <= 0.0) || (fTrated <= 0.0) ||
            (fGain == 0.0)) {
            return 0.0;
        }
        double fAcc = fAccMmS2;
        // ★ 2026-12-08：判据从 "< 1.0" 改成 "≠ 1.0"，与 60B1 的 Ka 项同步放开 >1。
        //   原来写 <1.0 时填 1.2 会静默不生效，现场只会觉得"参数改了没用"。
        if ((fAcc < 0.0) && (fDecelScale != 1.0) && (fDecelRefMmS2 > 0.0)) {
            double q = (-fAcc) / fDecelRefMmS2;
            if (q > 1.0) { q = 1.0; }
            if (fDecelScale < 0.0) { fDecelScale = 0.0; }
            fAcc *= 1.0 - (1.0 - fDecelScale) * q;
        }
        double fR      = (fInertiaRatio > 0.0) ? fInertiaRatio : 0.0;
        double fJTotal = fJmotor * (1.0 + fR);
        double fAlpha  = fAcc * 6.283185307179586 / fMmPerRev;
        double fTor    = fJTotal * fAlpha / fTrated * 1000.0 * fGain;
        if (fLim > 0.0) {
            if (fTor >  fLim) { fTor =  fLim; }
            if (fTor < -fLim) { fTor = -fLim; }
        }
        return fTor;
    }
};

#endif /* TOR_FF_ADAPT_H__20261127 */
