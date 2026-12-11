#ifndef VEL_FF_ADAPT_H__20261126
#define VEL_FF_ADAPT_H__20261126

///////////////////////////////////////////////////////////////////////////////
// VelFfAdapt.h
// @brief  LMS 自动学「速度前馈增益 fVelFfGain」—— 换平台/换驱动器后不用再手扫增益。
//
// 原理（设计文档「前馈自适应方案设计.md」第二部分，已实测验证 R2=0.9997）：
//   同步段（匀速段）稳态误差满足一元一次方程：
//       FollowErr = (1 - a*g) * v / Kv
//   其中 g = 我们设的增益(已知)、v = 同步段速度(已知)、e = 实测误差，
//        a = 「前馈有效系数」= 驱动器实际兑现前馈的比例（唯一未知，慢变标量）。
//   所以每个凸轮周期拿同步段误差均值反解一次 a（LMS），输出 g = 1/a 即可。
//
// 为什么只学 fVelFfGain、不学 fTorFfGain：
//   速度前馈的判据是「同步段稳态滞后」—— 干净、周期平均后信噪比高；
//   转矩前馈的判据是「进同步的瞬态过冲」—— 噪声大、一改凸轮曲线判据就失效，
//   且撞 60B2 限幅后梯度方向会反。那个保持手动，正好当「拧回来」的旋钮。
//
// 耦合关系（低耦合是本类的设计目标）：
//   - 输入：每拍三个 mm 系监视量（误差/速度前馈/加速度）+ 圈数 + 是否在跑凸轮
//     —— 全部来自 FEED_MONITOR_T 与 CFeedSequencer::getDoneCycles()，本类不依赖
//     它们的具体实现，喂什么学什么（可离线用 CSV 回放任一历史数据验证）。
//   - 输出：一个增益值。谁把它写进 g_cfgFeed.fVelFfGain 由挂载层（WASR_TC）决定，
//     本类不碰全局、不碰 PDO、不碰 Status。
//
// 三条保命红线（设计文档第 7 节，不满足就会「学飞」）：
//   1) 限幅：增益夹在 [fGainMin, fGainMax]，theta 夹在对应倒数区间；
//   2) 泄漏：theta 每次更新乘 fLeak(0.999)，噪声下不无界漂移；
//   3) 冻结：最近 c_nGainHistN 圈增益的极差 < fFreezeDelta，连续 nFreezeCycles
//      次成立就停止更新（只查表执行），收敛后不再追噪声。
//      ★ 用极差而不是相邻步长：280m/min 下圈间误差抖动 ±2mm 就能让单圈步长
//        越过旧阈值 0.002，导致永远进不了 FROZEN（实测跑 50 圈仍卡 state=1）。
//      重新学习 = 由外部调 reset()（如开关重新置位）。
///////////////////////////////////////////////////////////////////////////////

/* LMS 学习参数（init 时可整体覆盖；构造时先填好一组实测过的默认值） */
typedef struct tagVELFF_ADAPT_CFG_T {
    int    nLearnAxis;          /* 用哪根轴的误差学（默认 0：轴0 同步段最长，信噪比最好） */
    double fKv;                 /* 位置环等效增益 [1/s]：把误差 mm 折算成欠供速度 mm/s
                                   机台实测 47.8 / 台架实测 52.4，取 47.8。
                                   ★ 影响的是 theta 的绝对值，增益收敛方向不受它影响，
                                     差 10% 只让收敛点多偏约 1%，不是敏感参数 */
    double fMu;                 /* LMS 学习步长（0.05~0.2，默认 0.1）
                                   0.1 时约 10~20 圈收敛（对拖 0.24s/圈 ≈ 3~5s） */
    double fLeak;               /* 泄漏系数（默认 0.999）：theta 每圈乘它，防噪声漂移 */
    double fGainMin;            /* 输出增益下限（默认 0.5） */
    double fGainMax;            /* 输出增益上限（默认 1.5） */
    double fMaxStepPerCycle;    /* 每圈增益最大步长（默认 0.05）：一圈野数据最多挪 5% */
    /* ---- 同步段检测（只在同步段学，加减速/停等段一律冻结不学） ---- */
    double fSyncVelMinMmS;      /* 速度下限 mm/s（默认 1000 ≈ 60m/min，排除停等段） */
    double fSyncAccMaxMmS2;     /* |加速度|上限 mm/s^2（默认 5000，排除加减速段；
                                   290m/min 加速段约 39000，裕量充足） */
    double fSyncSkipSec;        /* 进同步后跳过的时间 s（默认 0.030 = 30ms 镇定时间；
                                   过冲回落段误差还是瞬态的，不能当稳态样本。
                                   ★ 按时间不按拍数（2026-11-28）：1ms 任务周期下同步段
                                     只有 ~89 拍，按拍数跳 60 拍会把样本跳光 */
    double fMinSyncSec;         /* 一圈同步段最少有效时间 s（默认 0.015），
                                   不足则该圈不学；换算拍数随任务周期自动适应 */
    double fErrMaxMm;           /* 单拍误差上限 mm（默认 300，2026-12-05 由 50 上调）
                                   ---- 为什么从 50 改成 300 ----
                                   它只是"野点剔除"门槛（挡跳闸前兆/采集异常），本来
                                   不该和跳闸阈值同值。原来写 50 时踩了个死锁：
                                     g 偏小 → 同步段残差 e 就在 40~70mm
                                     → 大半样本被当野点丢掉，整圈零样本 → 不更新
                                     → g 永远卡在偏小值，误差永远下不来
                                   实测 280m/min、g=1.0 时同步段 e≈9mm、加减速段
                                   峰值 50~70mm，正好压在 50 这条线上。
                                   真实野点是几百 mm 量级（跳闸/丢帧），300 完全够挡；
                                   万一真有野点进来，fMaxStepPerCycle 还会把它夹成
                                   一圈最多 5% 的步长，翻不了船。 */
    /* ---- 收敛冻结（2026-12-05 改"极差窗口"判据）---- */
    int    nFreezeCycles;       /* 连续 N 次窗口判据成立即冻结（默认 3） */
    double fFreezeDelta;        /* 冻结阈值（默认 0.01）：最近 N 圈增益的**极差**
                                   ---- 为什么从"相邻步长"改成"极差" ----
                                   原来是"连续 3 圈 |Δg| < 0.002"，阈值 0.002 与
                                   280m/min 下同步段误差的**圈间抖动**同量级：
                                   圈间 e 抖 ±2mm 就足以让 |Δg| 越过 0.002
                                   （Δθ = μ·Kv·Δe·v/(v²+1) ≈ 0.1×47.8×2×4667/2.18e7
                                     ≈ 0.0021）→ 计数被反复清零 → 永远停在
                                   LEARNING(1)，转矩 LMS 的前置条件（state==2）永远
                                   不成立。实测：跑满 50 圈仍卡在 state=1、g 不动。
                                   改看"最近 5 圈的极差"：
                                     圈间随机抖动 → 极差小 → 能冻结；
                                     增益还在定向爬（每圈 +0.3%）→ 5 圈极差
                                       0.015 > 0.01 → 继续学，不会冻在半路。
                                   0.01 的含义：增益差 1% 对应残差差
                                   0.5%·v/Kv ≈ 0.09mm @280m/min，远小于测量噪声。 */
} VELFF_ADAPT_CFG_T;

/* 学习状态（回显用） */
typedef enum tagVELFF_ADAPT_STATE_E {
    VELFF_ADAPT_OFF = 0,        /* 未使能（手调模式） */
    VELFF_ADAPT_LEARNING = 1,   /* 学习中（每圈更新一次增益） */
    VELFF_ADAPT_FROZEN = 2      /* 已收敛冻结（停止更新，保持当前增益执行） */
} VELFF_ADAPT_STATE_E;

class CVelFfAdapt {
public:
    CVelFfAdapt();

    /* 覆盖学习参数；传 NULL = 保持构造时的默认值。
       只改参数、不动学习状态；要换学习起点请用 reset() */
    void init(const VELFF_ADAPT_CFG_T* pCfg);

    /* 重置学习状态并以 fGainSeed 为起点（theta = 1/fGainSeed，输出 = fGainSeed）。
       reset 即视为"开始一次新的学习"，会同时把使能打开（m_bEnable = true），
       状态 = LEARNING。典型调用时机：使能开关上升沿 */
    void reset(double fGainSeed);

    /* 使能开关：false 时 tick() 直接返回（输出保持 reset 时的值，状态 = OFF） */
    void setEnable(bool bEnable);

    /* 每拍喂数据（mm 系）。圈末检测：nDoneCycles 比上一拍多 1 即做一次 LMS 更新。
       bCamRun=false（停等/未使能/冻结）时不累积样本。
       nDoneCycles 变小（重新启动）时自动清本圈累计，不误触发一次假更新。
       fDtSec 用于把"跳过时间/最少时间"换算成拍数（不同任务周期自适应） */
    void tick(bool bCamRun, int nDoneCycles,
              double fErrMm, double fVelMmS, double fAccMmS2, double fDtSec);

    /* 当前输出增益（LEARNING/FROZEN 期间有效；OFF 时保持 reset 的种子值） */
    double getGain() const { return m_fGainOut; }

    /* 状态回显（0/1/2 见 VELFF_ADAPT_STATE_E） */
    int getState() const { return (int)m_eState; }

    /* 配置里的学习轴（挂载层拿它决定喂哪根轴的数据） */
    int getLearnAxis() const { return m_cfg.nLearnAxis; }

    /* 位置环等效增益（LMS 内部标定，只影响收敛速度）。
       ★ 2026-12-07 起转矩 LMS 残差扣除不再用它——残差扣除要的是真实物理
         位置环增益（FeedConfig.fKvPosLoop=248），这个 47.8 是 LMS 内部值，
         错 5 倍残差就错 5 倍。保留此接口仅为诊断。 */
    double getKv() const { return m_cfg.fKv; }

    /* 增益是否顶在上限（撞 fGainMax）。
       ★ 为什么要这个：撞上限时"冻结(state=2)"**不代表找到最优点**，而是
         "还能更好但被限幅"——步长被夹成 0，冻结判据照样满足。
         实测 1ms/280m/min 下 g 恰恰撞 1.5（真实需求约 1/a≈2.0），
         剩下的残差（4.71mm）是靠 LeadTimeMs≈1.0 补的。
         所以日志必须区分"真收敛"和"撞墙"，否则现场会以为 1.5 是最优值。 */
    bool isGainAtLimit() const {
        return (m_fGainOut >= m_cfg.fGainMax - 1.0e-9);
    }

    /* 增益上限本身（日志/回显用） */
    double getGainMaxCfg() const { return m_cfg.fGainMax; }

    /* 诊断回显（可选，调试时看收敛过程） */
    double getTheta() const { return m_fTheta; }            /* 当前估计 θ̂。
       ★ 不是有效系数 a：解不唯一（θ̂·g=1 是一条线），撞上限时 θ̂=1/fGainMax
         是假值（真实 a≈0.5 用 FeedConfig.fVelFfEffA）。仅诊断用。 */
    int    getCyclesLearned() const { return m_nCyclesLearned; } /* 已更新圈数 */
    double getLastResidMmS() const { return m_fLastResidMmS; }   /* 上圈 LMS 残差 mm/s */
    /* 最近 c_nGainHistN 圈的增益极差（诊断：现场判断"到底在学还是在抖"；
       一直 < fFreezeDelta 却进不了 FROZEN，就说明样本不足/整圈被剔） */
    double getGainSpread() const;

private:
    /* 冻结判据的窗口长度（圈）。5 圈足够滤掉单圈抖动，又不至于让收敛多等太久 */
    enum { c_nGainHistN = 5 };

    /* 一圈结束时的 LMS 更新（样本不足 nMinSamples/样本全被剔时不更新、不计圈） */
    void updateCycle(int nMinSamples);

    /* 清本圈同步段累计（不动学习参数与状态） */
    void clearCycleAccum();

    static double clampD(double v, double lo, double hi);

    VELFF_ADAPT_CFG_T   m_cfg;              /* 学习参数快照 */
    bool                m_bEnable;          /* 使能 */
    VELFF_ADAPT_STATE_E m_eState;           /* 学习状态 */
    int                 m_nPrevCycles;      /* 上一拍圈数（圈末检测；reset 后 = -1 表示待对齐） */
    /* ---- 本圈同步段累计 ---- */
    double              m_fSumErrMm;        /* 误差累计 mm */
    double              m_fSumVelMmS;       /* 速度累计 mm/s */
    int                 m_nSyncSamples;     /* 有效样本拍数 */
    int                 m_nSyncSeen;        /* 连续处于同步窗口的拍数（用于跳过镇定段） */
    /* ---- 学习状态量 ---- */
    double              m_fTheta;           /* 待估参数 a（前馈有效系数） */
    double              m_fGainOut;         /* 当前输出增益 = 1/theta（限幅后） */
    double              m_fLastResidMmS;    /* 上圈 LMS 残差 mm/s（诊断） */
    int                 m_nFreezeCnt;       /* 连续满足窗口判据的次数 */
    int                 m_nCyclesLearned;   /* 累计完成更新的圈数 */

    /* ---- 冻结判据窗口：最近 c_nGainHistN 圈的输出增益（环形缓冲） ----
       只用于判收敛，不参与学习；reset 时清空，避免上一轮的历史污染新一轮。 */
    double              m_afGainHist[c_nGainHistN];
    int                 m_nGainHistCnt;     /* 已填入的有效圈数（<= c_nGainHistN） */
    int                 m_nGainHistIdx;     /* 下一个写入位置 */
};

///////////////////////////////////////////////////////////////////////////////
// CVelFfCalc：速度前馈标称值计算（60B1 通道「算」的那一半，2026-12-01 抽取）
//
// 为什么和 CVelFfAdapt 同文件但分成两个类（用户明确要求的封装边界）：
//   计算 = 无状态纯函数（每拍每轴调一次）；
//   学习 = 有状态（每拍一次、圈末批更新）。
//   两者不互相持有、不共享成员：CVelFfAdapt 通过入参拿 velFF 值，
//   不需要知道它是怎么算的；换计算实现（比如 PLC 侧凸轮直接给轴速度）
//   不动 LMS，换学习律不动计算。
//
// ★ 加速度项（方案 B，Ka·a）当前机台未启用：fVelFfAccGainMs 默认 0，
//   该项一直为 0。保留在接口里是为后续调试留口子（理论起点 Ka≈10.8ms，
//   扫参 3~15，见 FeedConfig.h fVelFfAccGainMs 注释）。—— 2026-12-01 备注
//
// 单位约定（移植红线）：全部工况单位（mm/s、mm/s²），不含增益、不含
//   mmToUnit 换算 —— 增益是 LMS 管的，换算是适配层管的。
///////////////////////////////////////////////////////////////////////////////
class CVelFfCalc {
public:
    /* 标称速度前馈 [mm/s] = 速比×主轴速度 + Ka[ms]×1e-3×从轴加速度[mm/s²]
       凸轮两端速比为 0 → 起停自动无冲击。

       ---- 减速段 α 项打折（2026-12-05）----
       摩擦不对称：加速段要「惯量+摩擦」、减速段摩擦帮忙只需「惯量−摩擦」。
       同一增益给两个方向，加速调平了减速必过补（实测 Ka1.5/Tor1.16：
       加速 +0.18mm / 减速 −0.20mm，过补量 ≈ 2×摩擦项）。
       所以只对 α 项按"减速强度"连续打折，v 项不动（速度需求两个方向对称）：
           q     = clamp(−α / fAccRefMmS2, 0, 1)
           k     = 1 − (1 − fDecelScale)·q
           α_eff = α·k
       α≥0（加速/匀速）→ k=1；α≈0（同步段）→ k=1（完全不受影响，无切换抖动）；
       α ≤ −fAccRefMmS2（减速主体）→ k=fDecelScale。
       ★ fDecelScale=1.0 或 fAccRefMmS2≤0 → 完全等价于老行为（一键退回）。 */
    static double computeNominalMmS(double fRatio, double fMasterVelMmS,
                                    double fAccAxisMmS2, double fAccGainMs,
                                    double fDecelScale, double fAccRefMmS2) {
        double fAcc = fAccAxisMmS2;
        // ★ 2026-12-08：判据从 "< 1.0" 改成 "≠ 1.0"，放开 >1 的"减速段加强"档。
        //   原来写 <1.0 时，填 1.2 会静默不生效（既不加强也不打折），
        //   现场只会觉得"参数改了没用"，极难查。1.0 仍等价老行为。
        if ((fAcc < 0.0) && (fDecelScale != 1.0) && (fAccRefMmS2 > 0.0)) {
            double q = (-fAcc) / fAccRefMmS2;
            if (q > 1.0) { q = 1.0; }
            if (fDecelScale < 0.0) { fDecelScale = 0.0; }
            fAcc *= 1.0 - (1.0 - fDecelScale) * q;
        }
        return fRatio * fMasterVelMmS + fAccGainMs * 1.0e-3 * fAcc;
    }
};

#endif /* VEL_FF_ADAPT_H__20261126 */
