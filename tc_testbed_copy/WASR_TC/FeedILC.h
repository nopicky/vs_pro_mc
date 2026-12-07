#ifndef FEED_ILC_H__20261202
#define FEED_ILC_H__20261202

///////////////////////////////////////////////////////////////////////////////
// FeedILC.h
// @brief  ILC 迭代学习补偿 —— 把"超前+前馈+LMS"之后仍周期重复的位置残余
//         （加减速段形状、相位相关慢漂、机械偏心）逐圈学掉。
//
// 原理（设计文档「ILC迭代学习补偿设计.md」/「前馈自适应方案设计.md」第三部分）：
//   凸轮严格周期重复 → 误差有一部分每圈在同一相位重复 → 按相位建表：
//       u_{k+1}(φ) = Q[ u_k(φ) + L · e_k(φ) ]
//   上一圈在相位 φ 处差多少，这一圈就在同一相位提前补多少。
//   效果是"开机前几张纸不准、逐圈收敛、最后稳定无偏差"。
//
// 三个最容易搞错的口径（错了整个方案就歪）：
//   1) 表的相位周期 = 凸轮总长 m_fMaxCamLen（camX ∈ [0, 它)），不是主轴周长；
//   2) 误差信号必须用 IdealErr（理想-实际），不能用 FollowErr（指令-实际，
//      后者开超前后恒含超前量，会把"主动超前"当误差学反）；
//   3) 符号方向：idealErr=理想-实际，实际落后为正 → u += L·e（指令往前补），
//      写反会发散。
//
// 耦合关系（低耦合是本类的设计目标）：
//   - 输入：每拍 camX + 4 轴 idealErr + 是否在跑凸轮 + 圈数 + 学习许可，
//     全部来自挂载层的监视量，本类不依赖其具体实现（可离线用 CSV 回放验证）。
//   - 输出：一张相位修正表，经 getCorrectionMm() 被 FeedSequencer 的
//     compensationHook() 查询。本类不碰全局、不碰 PDO、不碰 Status。
//   - 单向依赖：FeedSequencer → CFeedILC（查询），CFeedILC 不认识它。
//
// 保命红线（不满足就会"学飞"）：
//   1) 限幅：单槽修正量夹在 ±fCorrMaxMm；
//   2) 泄漏：每圈更新后 u ← fLeak·u，噪声下不无界漂移；
//   3) 冻结：连续 nFreezeCycles 圈全表误差 RMS 变化 < fFreezeDeltaMm 停学；
//   4) 空槽不学：某槽本圈没被访问到，保持旧值，不用 0 覆盖；
//   5) 只在 CAM_RUN 学；6) 变速清表；7) LMS 未冻结不学（挂载层把门）。
///////////////////////////////////////////////////////////////////////////////

/* 编译期容量上限（嵌入式不用动态分配）：cfg 里的 nSlots/nAxisCount 不能超过它 */
#define FEED_ILC_MAX_SLOTS   256
#define FEED_ILC_MAX_AXIS    4

/* ILC 学习状态 */
#define FEED_ILC_OFF         0   /* 未使能 */
#define FEED_ILC_LEARNING    1   /* 学习中 */
#define FEED_ILC_FROZEN      2   /* 已收敛冻结（停学，只查表执行） */

/* ILC 学习参数（init 时可整体覆盖；构造时先填好一组默认值） */
typedef struct tagFEED_ILC_CFG_T {
    int    nSlots;            /* 相位槽数（默认 256，≤ FEED_ILC_MAX_SLOTS）。
                                 凸轮总长 1040mm / 256 ≈ 每槽 4.06mm。
                                 1ms×280m/min 一圈 ~223 拍：高速下部分槽空（不更新），
                                 低速下每槽多次访问取均值 */
    int    nAxisCount;        /* 轴数（默认 4，≤ FEED_ILC_MAX_AXIS）。每轴独立一张表 */
    double fLearnGain;        /* 学习增益 L（默认 0.5，范围 0.1~0.6）。
                                 位置环从"指令修正"到"误差"的增益≈1，收敛条件 L<1。
                                 2026-12-02 离线仿真（凸轮总长1040/280m/min/1ms/256槽）：
                                 L=0.3 地板0.24mm偏保守，L=0.5 九圈收敛到0.05mm、
                                 噪声±0.2下不发散，L=0.6更快但机台有位置环动态要留余量。
                                 故取 0.5；机台若振荡再降。 */
    double fCorrMaxMm;        /* 单槽修正限幅 mm（默认 15）：防一个野点把表学飞 */
    double fLeak;             /* 泄漏系数（默认 0.999）：每圈更新后 u←fLeak·u，
                                 让表有一点点往 0 回归的力，防噪声下无界漂移。
                                 ★ 2026-12-05：保持 0.999 不动 —— 泄漏会直接抬高
                                   稳态残余（(1−λ)/L 量级），λ=0.97 会把残余抬到
                                   几十 µm。"同步段 u 收不回来"那个问题改由下面的
                                   零误差门控解决（只对误差已经小的槽衰减，精准得多） */
    double fErrGateMm;        /* 零误差门控阈值 mm（默认 0.06，2026-12-05）：
                                 本槽误差均值 |e| < 它 → 该槽不学（u += L·e 会
                                 "保持不动"，正是跨段泄漏的成因），改为 u ← fGateDecay·u。
                                 实测病：加速段学到的 u 被"保持"进误差≈0 的同步段，
                                 表现为同步段凭空多出 +0.25mm 推前量、误差反而变大。 */
    double fGateDecay;        /* 门控衰减系数（默认 0.85）：误差已小的槽每圈把 u
                                 收掉 15%。10 圈能把 0.25mm 收到 0.05mm。
                                 太狠（0.5）会把表收成 0、失去补偿；0.8~0.9 合适 */
    int    nFreezeCycles;     /* 冻结所需连续圈数（默认 4，2026-12-05 由 3 改 4：
                                 阈值收紧后要再多看一圈，防"某圈恰好平"误冻） */
    double fFreezeDeltaMm;    /* 冻结阈值 mm（默认 0.05，2026-12-05 由 0.2 收紧）：
                                 连续 nFreezeCycles 圈全表误差 RMS 变化小于它 → 停学。
                                 0.2 太松：实测残余 0.55→0.4→0.35 相邻变化都 <0.2，
                                 4 圈就判收敛，u 停在半路（这是"ILC 学了没用"的
                                 第二个根因）。0.05 才能真正等到平。 */
    double fSpeedChangePct;   /* 变速清表阈值 %（默认 5）：本圈平均速度相对上圈
                                 变化超过它就清表重学（表是按相位的，速度变了
                                 误差形状变，旧表失效） */
    int    bUseQFilter;       /* Q 滤波开关（默认 1）：相邻槽 3 点滑动平均，
                                 抑制高频噪声被学进表 */
} FEED_ILC_CFG_T;

class CFeedILC {
public:
    CFeedILC();

    /* 初始化/重设周期（凸轮总长）。
       ★ periodMm 与当前周期相同 → 保留已学的表（重新 Enable 不丢学习成果）；
         不同 → 清表重学（换凸轮曲线了，旧表作废）。
       挂载层在 Enable 上升沿重建凸轮后，拿新的 getMaxCamLen() 调一次即可，
       两种情况自动分开处理。 */
    void init(const FEED_ILC_CFG_T* pCfg, double fPeriodMm);

    /* 总开关：false = 停学且 getCorrectionMm 返回 0（不动状态机） */
    void setEnable(bool bEnable);

    /* 每拍喂数据。
       camX        当前凸轮相位 mm [0, periodMm)
       afIdealErr  4 轴理想偏差 mm（理想-实际，正=实际落后）
       bCamRun     是否在凸轮运行段（停等/ARMED 不学）
       nDoneCycles 已完成圈数（圈末检测：比上一拍多 1 即触发一次批量更新）
       fDtSec      任务周期 s（算圈平均速度，用于变速清表）
       bAllowLearn 学习许可（挂载层把门：LMS 已冻结或关闭才允许学，
                   false 时只查表不更新——不追移动靶） */
    void tick(double camX, const double* afIdealErr, bool bCamRun,
              int nDoneCycles, double fDtSec, bool bAllowLearn);

    /* 每拍查询：当前相位、某轴的修正量 mm（给 compensationHook）。
       相邻槽线性插值（避免槽间跳变）。未使能/轴号非法返回 0。const。 */
    double getCorrectionMm(double camX, int nAxisIdx) const;

    /* 状态 / 回显 */
    int    getState() const { return m_eState; }
    double getTableMaxAbsMm() const;   /* 表里最大 |修正量|（看学到的量级） */
    double getLastRmsMm() const { return m_fPrevRmsMm; } /* 上圈误差 RMS */
    int    getCyclesLearned() const { return m_nCyclesLearned; }

    /* 清表 + 重新学习（开关重新置位、或外部强制重学时调） */
    void reset();

private:
    /* 一圈结束时的批量更新：算每槽误差均值 → 学习 → 限幅 → Q滤波 → 泄漏 → 冻结 */
    void updateCycle();
    /* 清本圈累加器（圈末/重启时） */
    void clearCycleAccum();
    /* 清整张表（换曲线/变速/reset 时） */
    void clearTable();
    /* camX → 槽号 [0, nSlots) */
    int  mapSlot(double camX) const;
    /* 整表 3 点滑动平均（Q 滤波） */
    void smoothTable();

    FEED_ILC_CFG_T m_cfg;
    double m_fPeriodMm;       /* 凸轮总长 mm（表的相位周期） */

    bool   m_bEnable;
    int    m_eState;          /* FEED_ILC_OFF/LEARNING/FROZEN */
    int    m_nPrevCycles;     /* 上一拍圈数（圈末检测；-1=未对齐） */

    /* 相位修正表 u[axis][slot] —— ILC 的核心产出，compensationHook 查它 */
    double m_u[FEED_ILC_MAX_AXIS][FEED_ILC_MAX_SLOTS];
    /* 本圈误差累加器 errAcc[axis][slot] 与每槽访问计数 cnt[slot]
       （camX 对所有轴是同一个凸轮相位，所以计数共用一维） */
    double m_errAcc[FEED_ILC_MAX_AXIS][FEED_ILC_MAX_SLOTS];
    int    m_cnt[FEED_ILC_MAX_SLOTS];

    int    m_nCycleTicks;         /* 本圈已记录拍数（算圈平均速度） */
    double m_fCycleTimeSec;       /* 本圈已记录时长 s（算圈平均速度，变速检测用） */
    double m_fPrevCycleVelMmS;    /* 上一圈平均速度（变速检测） */
    double m_fPrevRmsMm;          /* 上一圈全表误差 RMS（冻结判据） */
    int    m_nFreezeCnt;          /* 连续"变化够小"圈数 */
    int    m_nCyclesLearned;      /* 已学习圈数（回显） */
};

#endif /* FEED_ILC_H__20261202 */
