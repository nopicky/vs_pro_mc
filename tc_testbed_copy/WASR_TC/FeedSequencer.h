#ifndef FEED_SEQUENCER_H__20261117
#define FEED_SEQUENCER_H__20261117

#include "FeedConfig.h"
#include "CamProfile.h"
#include "FeedLeadComp.h"   /* 位置超前补偿模块（607A 通道） */
#include "VelFfAdapt.h"     /* CVelFfCalc：速度前馈标称值计算（60B1 通道） */
#include "PerfHist.h"       /* p99.9 直方图（2026-12-02：max 被抢占污染，改看 p99.9） */

class CFeedILC;             /* 前向声明：ILC 修正表（2026-12-02），cpp 里才 include */

/* 送纸工艺状态（复刻 FAE 状态机 Num 0~6，启动逻辑对齐 FAE 工程02） */
typedef enum tagFEED_STATE_E {
    FEED_IDLE = 0,      /* 等 Start（上位机变量） */
    FEED_ARMED,         /* 锁定启动相位：主轴下一整圈 + 相位补偿 */
    FEED_WAIT_PHASE,    /* 等主轴走到启动相位 */
    FEED_CAM_RUN,       /* 4 轴凸轮输出中 */
    FEED_STOPPING       /* 走完保持终值，延时后回 IDLE */
} FEED_STATE_E;

/* 监视量：供 Scope 录波与上位机显示 */
typedef struct tagFEED_MONITOR_T {
    int    nState;          /* 当前状态 FEED_STATE_E */
    double fMasterPhase;    /* 主轴相位 mm */
    double fMasterVelMmS;   /* 主轴实际速度 mm/s（相位差分，含限速钳位；扫频录波形用） */
    double fCamX;           /* 凸轮内部相位 mm（主轴相位 - 启动原点） */
    double afCmdPosMm[4];   /* 4 轴位置指令 mm（含超前补偿） */
    double afFollowErr[4];  /* 4 轴跟随偏差 mm（指令-实际，对齐 FAE 习惯扣除启动相位补偿） */
    double afIdealErr[4];   /* 4 轴相对凸轮理论曲线的偏差 mm（理想-实际，正=实际落后）
                               —— 评价超前补偿/前馈效果看这个，不是 afFollowErr */
    double afVelFfMm[4];    /* 4 轴速度前馈 mm/s（凸轮速比 × 主轴速度；非 CAM_RUN 恒 0）
                               —— 挂载层乘 mm→指令单位换算后写 60B1h */
    double afAccAxisMm[4];  /* 4 轴从轴加速度 mm/s²（凸轮曲率 × 主轴速度²；非 CAM_RUN 恒 0）
                               —— 纯运动学量，挂载层再乘电机惯量折算成转矩前馈写 60B2h。
                                  这一层不碰 J / T_rated：换电机不用懂这条链。
                                  （T_ff = J_total × a × 2π / 每转mm，见 SpeedTestSequencer） */
} FEED_MONITOR_T;

/* ---- 分段耗时统计（2026-11-30，为移植 Linux PLC 评估算力）----
   为什么用"注入 tick 函数"而不是直接调平台 API：
   CamProfile / FeedSequencer 一直被要求「纯算法、零硬件依赖、可原样移植」，
   这里一旦 include 平台头文件就废了。所以计时源由挂载层注入
   （TwinCAT 下是 OsQueryTickCount100Ns，Linux 下换成 clock_gettime 即可），
   本类只做减法和累加。传 NULL = 完全关闭，每拍只多一个判空分支。

   ★ 2026-12-01 槽位重排：只测「可移植算法」，PLC 原生已有的部分
     （相位解缠、凸轮求值、虚拟主轴）不再打点 —— 移植时那些不用我们的代码。 */
typedef unsigned long long (*PFN_FEED_PERF_TICK)();

#define FEED_PERF_FFCALC    0   /* 前馈计算 x4：CFeedLeadComp + CVelFfCalc                                   （不含凸轮求值 —— 那是 PLC 原生能力） */
#define FEED_PERF_SLOT_CNT  1

typedef struct tagFEED_PERF_T {
    unsigned long long nMin;    /* 最小值 [tick] */
    unsigned long long nMax;    /* 最大值 [tick]（会被 1 ms 抢占污染，只做参考） */
    unsigned long long nSum;    /* 累计值 [tick] */
    unsigned int       nCount;  /* 样本拍数 */
    unsigned int       nHist[PERF_HIST_N];  /* p99.9 用的对数直方图（PerfHist.h） */
} FEED_PERF_T;

/* 送纸工艺状态机：只依赖主轴相位输入（虚拟主轴 / 现场编码器均可）与 CCamFeeder，
   不碰 PDO —— 换主轴来源不动这一层 */
class CFeedSequencer {
public:
    CFeedSequencer();

    /* 按配置构建 4 个凸轮并做全参数校验，任一非法返回 false（禁止使能）
       配置做快照，运行期改 g_cfgFeed 不影响已 init 的实例 */
    bool init(const FEED_CONFIG_T* pCfg);

    /* 上位机启动信号（ADS/全局变量轮询写入） */
    void setStart(bool bStart);

    /* 在线调参：把可运行期修改的补偿参数刷进 m_cfg 快照（不必重新 init）
       每拍调用一次即可；传负值 = 该项保持不变。
       ★ 只收这三项，是因为序列器内部是从 m_cfg 快照读它们的：
           fLeadTimeMs       —— 位置超前（带 0.05ms/拍限速，防止指令阶跃）
           fLeadAccMs2       —— 位置二阶超前
           fVelFfAccGainMs   —— 速度前馈加速度项 Ka（方案 B）
         fVelFfGain / fMaxFollowErrMm 由挂载层直接读 g_cfgFeed，不进快照，不用刷。
       ★ 凸轮几何参数与 fStartPhaseComp 只能走 init，这里不碰。 */
    void setLiveTuning(double fLeadTimeMs, double fLeadAccMs2, double fVelFfAccGainMs,
                       double fDecelScale);

    /* 每周期（125us）：推进状态机，输出 4 轴位置指令 mm
       fMasterPhase：主轴相位 mm。**无界累加值或 [0,周长) 的编码器值都可以**，
                     内部按差分解缠成单调相位（跨圈/反向都不影响对齐与凸轮）
       afActPosMm：4 轴实际位置反馈（用于跟随偏差监视），传 0 = 不监视 */
    void tick(double fMasterPhase, double fDtSec, const double* afActPosMm,
              double afCmdPosMm[4]);

    void getMonitor(FEED_MONITOR_T* pOut) const;

    /* 本次启动已跑完的完整凸轮循环数（只增，IDLE 重新启动时清 0）
       为什么由这一层数：只有这里知道"一圈走完"（fCamX >= m_fMaxCamLen）。
       上层（SpeedTestSequencer）拿它跟 g_cfgFeed.nAutoStopCycles 比，
       达到就写回 Status.bFeedStart=0 —— 状态机在**下一个圈末**自然走 STOPPING，
       所以一定是整圈停，不会停在半路。 */
    int getDoneCycles() const { return m_nDoneCycles; }

    /* 自动停圈数（0 = 不限）。每拍刷一次即可，在线改立即生效。
       放在这里而不是 setLiveTuning 里：那两个是"补偿量"，这个是"流程控制"，
       混在一起以后加参数容易把语义搞乱。 */
    void setAutoStopCycles(int n) { m_cfg.nAutoStopCycles = n; }

    /* ---- 分段耗时统计（2026-11-30）----
       setPerfTick：注入计时源；传 NULL 关闭打点（零开销路径）
       getPerf    ：取某一段的 min/max/sum/count（tick 为单位，挂载层换算 us）
       resetPerf  ：清零全部统计（不需要重新 init，随时可重置重新采样） */
    void setPerfTick(PFN_FEED_PERF_TICK pfn) { m_pfnPerfTick = pfn; }
    void getPerf(int nSlot, FEED_PERF_T* pOut) const;
    void resetPerf(void);

    /* 算法旁路（2026-12-01，任务总时间 A/B 测量用）：
       true = 位置超前 / 速度前馈 / 加速度上报全部不计算、输出 0（纯凸轮）。
       对应 Status.bFeedAlgoDisable，由挂载层每拍刷进来。 */
    void setAlgoDisabled(bool bDisabled) { m_bAlgoDisabled = bDisabled; }

    /* ---- ILC 迭代学习补偿接入（2026-12-02）----
       getMaxCamLen：暴露凸轮总长（CAM_RUN 结束判据），给 ILC 当相位周期 init 用。
       setIlc      ：注入 ILC 表（compensationHook 每拍查它）。传 NULL = 不用 ILC。
       单向依赖：本类只经 getCorrectionMm() 查表，不认识 ILC 内部。 */
    double getMaxCamLen() const { return m_fMaxCamLen; }
    void   setIlc(const CFeedILC* pIlc) { m_pIlc = pIlc; }

private:
    /* 补偿钩子：v1 恒 0；后续 DOB/AI 补偿在此叠加到位置指令，不动状态机 */
    double compensationHook(int nAxisIdx) const;

    /* 累加一段耗时（nMin/nMax/nSum/nCount） */
    void perfAccum(int nSlot, unsigned long long nTick);

    CCamFeeder    m_aFeeder[4];     /* 4 轴凸轮 */
    FEED_CONFIG_T m_cfg;            /* 参数快照（init 时拷贝） */
    int           m_nAxisCount;     /* 启用轴数（init 快照，1~4） */
    double        m_fMaxCamLen;     /* 启用轴中最大凸轮总长 mm（CAM_RUN 结束判据） */
    const CFeedILC* m_pIlc;         /* ILC 修正表（注入，NULL=不用；2026-12-02） */
    double        m_fCamXCur;       /* 当前凸轮相位 mm（tick 里存，compensationHook 查 ILC 用） */
    double        m_afPosBase[4];   /* 各轴工艺位移基准 mm：每次循环结束累加（送纸辊单向连续，指令不跳变） */
    FEED_MONITOR_T m_mon;           /* 监视量 */
    FEED_STATE_E  m_eState;         /* 当前状态 */
    bool          m_bStart;         /* 启动信号 */
    double        m_fTriggerPhase;  /* 锁定的启动相位 mm（整圈对齐+补偿） */
    double        m_fCamOrigin;     /* 凸轮相位原点 mm（= m_fTriggerPhase） */
    int           m_nStopTicks;     /* 停止保持计数 */
    double        m_fPrevPhase;     /* 上一拍外部主轴相位 mm（差分求速度 + 回绕修正） */
    bool          m_bPrevValid;     /* 上一拍相位有效标志（init 后首拍不差分） */
    double        m_fPhaseUnwrapped;/* 解缠后的内部主轴相位 mm（单调累加，下游统一用它） */
    int           m_nDoneCycles;    /* 本次启动已完成的完整凸轮圈数（自动停用，见 getDoneCycles） */
    /* ---- 分段耗时统计（2026-11-30）---- */
    PFN_FEED_PERF_TICK m_pfnPerfTick;              /* 计时源（NULL = 不打点） */
    FEED_PERF_T        m_aPerf[FEED_PERF_SLOT_CNT]; /* 前馈计算段的累加器 */
    /* ---- 补偿模块（2026-12-01 抽取：可移植补偿包，零硬件依赖） ---- */
    CFeedLeadComp   m_leadComp;     /* 位置超前补偿（含在线调参斜坡状态） */
    bool            m_bAlgoDisabled;/* 算法旁路（任务总时间 A/B 测量用） */
};

#endif /* FEED_SEQUENCER_H__20261117 */
