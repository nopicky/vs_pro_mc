#include "TcPch.h"
#pragma hdrstop

#include "FeedSequencer.h"
#include "FeedILC.h"        /* CFeedILC：ILC 修正表（compensationHook 查它） */
#include <cmath>
#include <string.h>

/* 全局工艺参数实例（默认值）
   存取者：CFeedSequencer::init 读取快照；调试期经 ADS 在线修改后重新 init 生效
   注意：afSyncLen/afOvertravel 单位 mm；fStartPhaseComp 叠加在整圈对齐相位上 */
FEED_CONFIG_T g_cfgFeed = {
    1,                             /* nAxisCount：单轴 VD5L 先行 */
    195.349,                       /* fFeedRollerCircum */
    1188.78,                       /* fMasterCircum */
    90.0,                          /* fRollerPitch */
    195.349,                       /* fMmPerMotorRev */
    300.0,                         /* fAccelX：FAE 柔和版，威科达更短 */
    120.0,                         /* fAccelY：威科达参考 100 */
    300.0,                         /* fDecelX */
    120.0,                         /* fDecelY：威科达参考 25 */
    {430.0, 340.0, 250.0, 160.0},  /* afSyncLen：A1~A4 同步段长 */
    {10.0, 0.0, 0.0, 0.0},         /* afOvertravel：轴1 +10mm（科威达工艺） */
    0.0,                           /* fStartPhaseComp */
    400.0,                         /* fMaxLineSpeedMMin */
    true,                          /* bContinuous：默认连续循环（Start 撤销后当前循环走完即停） */
    false,                         /* bLoadSideEnable：默认不接负载伺服 */
    0.0,                           /* fLeadTimeMs：已改用驱动器 60B1h 前馈，指令超前归 0
                                      (要回到老方案: 这里填 20.3, fVelFfGain 填 0) */
    0.0,                           /* fLeadAccMs2：加速度前馈默认关（扫参起点 0.05~0.2） */
    1.0,                           /* fVelFfGain：速度前馈满量（0=关闭） */
    0.5,                           /* fVelFfEffA：1ms/280 实测有效系数（独立标定，不借 θ̂） */
    248.0,                         /* fKvPosLoop：1ms 实测位置环增益（残差扣除用，
                                      与速度 LMS 内部 fKv=47.8 是两个东西，别混） */
    0.0,                           /* fVelFfAccGainMs：加速度前馈项默认关（方案B，扫参 3~15） */
    50.0,                          /* fMaxFollowErrMm：一级阈值（虚轴跳闸/真轴报警），0=关闭。
                                      默认 50 ≈ 1/4 辊周长起步，稳态带前馈应在个位数，
                                      现场可按实测收紧到 5~20 */
    200.0,                         /* fMaxFollowErrStopMm：二级阈值（本轮走完停送），0=关闭。
                                      ★ 必须大于一级（2026-11-27 修正：初版默认写倒挂 200/50）。
                                      默认 200 = 一级 50 的 4 倍：偶发扰动到不了，
                                      真卡死/掉速会远超，正好把两种工况分开 */
    /* ---- 方案 C：转矩前馈 ---- */
    0.7,                           /* fTorFfGain：默认 0.7（2026-11-27 机台标定值，
                                      过冲刚好压平且不撞 1000 限幅）。
                                      换平台/换电机后先归 0 再用 bLiveTuning 在线重扫——
                                      一上电就带错的前馈会直接冲击机械 */
    {2.72, 2.73, 2.65, 2.74},      /* fInertiaRatio：4 台 VD5E 实测 2003-01 / 100
                                      (2026-11-24, 对拖机械连好、3E 不使能状态测)
                                      这里是兜底初值：使能后每拍被 SDO 读回值覆盖；
                                      Status.InertiaRatioN > 0 时手填强制覆盖（2026-11-26） */
    1.0,                           /* fDecelScale：减速段 α 项折扣（2026-12-08 默认改 1.0）
                                      1.0 = 不打折（对称，老行为）；
                                      摩擦不对称时（加速要 Jα+F、减速只要 Jα−F）
                                      同一增益加速调平了减速会过补 ≈2F，那时再降到 0.8。
                                      扫参 1.0 / 0.85 / 0.7，看减速段均值≈0 且停等回退最小 */
    0                              /* nAutoStopCycles：0 = 不限（靠 bFeedStart 手动停）
                                      与原来行为完全一致；>0 时跑够 N 整圈自动停 */
};

/* 走完凸轮后保持终值的周期数（125us×8000 ≈ 1s），之后回 IDLE 等下一次 Start */
static const int c_nStopHoldTicks = 8000;

CFeedSequencer::CFeedSequencer() {

    m_eState = FEED_IDLE;
    m_bStart = false;
    m_fTriggerPhase = 0.0;
    m_fCamOrigin = 0.0;
    m_nStopTicks = 0;
    m_nAxisCount = 0;
    m_fMaxCamLen = 0.0;
    m_fPrevPhase = 0.0;
    m_bPrevValid = false;
    m_fPhaseUnwrapped = 0.0;
    m_nDoneCycles = 0;      /* init 之前被 getDoneCycles 读到也必须是 0，不能是栈垃圾 */
    m_pIlc = 0;             /* ILC 表默认不注入（compensationHook 返回 0） */
    m_fCamXCur = 0.0;

    /* 耗时统计: 默认关闭（等挂载层注入 tick 源），累加器全清零 */
    m_pfnPerfTick = 0;
    resetPerf();
    /* 补偿模块: 构造即归零（init 时会按配置重设）；旁路默认关 */
    m_leadComp.init(0.0, 0.0);
    m_bAlgoDisabled = false;
    for (int i = 0; i < 4; i++) {
        m_afPosBase[i] = 0.0;
    }
    memset(&m_cfg, 0, sizeof(m_cfg));
    memset(&m_mon, 0, sizeof(m_mon));
}

bool CFeedSequencer::init(const FEED_CONFIG_T* pCfg) {

    if (pCfg == 0) {
        return false;
    }
    /* 参数校验：任一非法拒绝使能 */
    if (pCfg->fMasterCircum <= 0.0 || pCfg->fFeedRollerCircum <= 0.0) {
        return false;
    }
    if (pCfg->fMmPerMotorRev <= 0.0) {
        return false;
    }
    if (pCfg->nAxisCount < 1 || pCfg->nAxisCount > 4) {
        return false;
    }
    /* 只构建启用轴的凸轮，并记录最大凸轮总长（CAM_RUN 结束判据） */
    m_fMaxCamLen = 0.0;
    for (int i = 0; i < pCfg->nAxisCount; i++) {
        if (pCfg->afSyncLen[i] <= 0.0) {
            return false;
        }
        if (!m_aFeeder[i].build(pCfg->afSyncLen[i], pCfg->afOvertravel[i],
                                pCfg->fAccelX, pCfg->fAccelY,
                                pCfg->fDecelX, pCfg->fDecelY)) {
            return false;
        }
        if (m_aFeeder[i].getLength() > m_fMaxCamLen) {
            m_fMaxCamLen = m_aFeeder[i].getLength();
        }
    }
    m_nAxisCount = pCfg->nAxisCount;
    m_cfg = *pCfg;   /* 参数快照 */
    /* 超前补偿模块按配置重设（init 即新会话，直接设定不走斜坡）；
       旁路标志复位 —— init 后默认回到正常算法输出 */
    m_leadComp.init(pCfg->fLeadTimeMs, pCfg->fLeadAccMs2);
    m_bAlgoDisabled = false;
    /* 状态与位移基准复位：init 即新会话（挂载层会重新采样指令原点），
       否则重新使能后旧累计位移叠加到新原点，607A 指令瞬间跳变（飞车风险） */
    m_bStart = false;
    m_nStopTicks = 0;
    m_fTriggerPhase = 0.0;
    m_fCamOrigin = 0.0;
    m_fPrevPhase = 0.0;
    m_bPrevValid = false;
    m_fPhaseUnwrapped = 0.0;
    for (int i = 0; i < 4; i++) {
        m_afPosBase[i] = 0.0;
    }
    m_eState = FEED_IDLE;
    m_nDoneCycles = 0;
    return true;
}

void CFeedSequencer::setStart(bool bStart) {

    m_bStart = bStart;
}

/* 在线调参：刷补偿参数（不必重新 init / 重编译）
   传负值表示"这一项不动"：上位机只改一个旋钮时不用把其它项也背一遍。
   ★ 2026-12-01：LeadTime/LeadAcc 连人带斜坡状态迁入 CFeedLeadComp，
     本函数只剩转发；0.05ms/拍限速在模块内部（updateParams），语义不变。 */
void CFeedSequencer::setLiveTuning(double fLeadTimeMs, double fLeadAccMs2,
                                   double fVelFfAccGainMs, double fDecelScale) {

    m_leadComp.updateParams(fLeadTimeMs, fLeadAccMs2);
    if (fVelFfAccGainMs >= 0.0) {
        m_cfg.fVelFfAccGainMs = fVelFfAccGainMs;
    }
    /* 减速段 α 折扣（2026-12-05）：必须走快照刷新 —— 60B1 的 Ka 项在 tick 里用
       m_cfg.fDecelScale，直接改 g_cfgFeed 不会生效（TorFf 那一路是每拍现读
       g_cfgFeed，不走快照，两处口径不同是有意的：一处算速度、一处算转矩）。 */
    if (fDecelScale >= 0.0) {
        m_cfg.fDecelScale = fDecelScale;
    }
}

void CFeedSequencer::tick(double fMasterPhase, double fDtSec, const double* afActPosMm,
                          double afCmdPosMm[4]) {

    /* 耗时统计打点开关：pfn 为空时下面所有 if 都跳假，开销只有一个判空。
       ★ 2026-12-01 槽位重排：只测「可移植算法」（前馈计算段），
         相位解缠/凸轮求值/状态机是 PLC 原生能力，移植时不用我们的代码，
         不再打点。 */
    unsigned long long tPerf = 0;
    const bool bPerf = (m_pfnPerfTick != 0);

    /* ---- 主轴相位解缠: 外部相位 -> 内部单调累加相位 ----
       虚拟主轴是无界累加的, 现场主轴相位却来自滚筒编码器, 取值在 [0, 周长) 内循环。
       下游(整圈对齐 floor(相位/周长)、凸轮相位差、超前补偿)都要求单调相位,
       所以统一在这里解缠一次, 调用方给哪种都行:
         - 编码器值: 跨圈那一拍差分是 -周长, 补一个周长回来
         - 虚拟主轴: 差分恒为正, 解缠结果与原值一致 (差异仅为浮点累加误差)
       反向不支持(凸轮单向送纸): 负差分按 0 处理, 相位冻结,
       此时指令与实际会拉开, 由跟随偏差暴露成故障, 不会反向冲纸 */
    double fMasterVel = 0.0;
    if (!m_bPrevValid) {
        /* 首拍: 没有历史可比, 直接以输入值起算, 不产生虚假速度 */
        m_fPhaseUnwrapped = fMasterPhase;
        m_bPrevValid = true;
    } else {
        double fDelta = fMasterPhase - m_fPrevPhase;
        double fHalfCirc = 0.5 * m_cfg.fMasterCircum;
        if (fDelta < -fHalfCirc) {
            fDelta += m_cfg.fMasterCircum;   /* 正转跨圈: 相位回绕 */
        } else if (fDelta > fHalfCirc) {
            fDelta -= m_cfg.fMasterCircum;   /* 反转跨圈(下面按 0 处理) */
        }
        if (fDelta < 0.0) {
            fDelta = 0.0;
        }
        if (fDtSec > 1e-9) {
            fMasterVel = fDelta / fDtSec;
            /* 上限: 1.5 × 配置线速度上限。只挡坏样本(相位跳变/丢帧),
               正常加速有 50% 余量, 不会削掉真实速度 */
            double fVelMax = m_cfg.fMaxLineSpeedMMin * 1000.0 / 60.0 * 1.5;
            if (fVelMax > 0.0 && fMasterVel > fVelMax) {
                fMasterVel = fVelMax;
            }
        }
        m_fPhaseUnwrapped += fDelta;
    }
    m_fPrevPhase = fMasterPhase;

    /* 以下全部用解缠后的单调相位 */
    const double fPhase = m_fPhaseUnwrapped;
    double fCamX = fPhase - m_fCamOrigin;
    m_fCamXCur = fCamX;     /* 存当前相位，compensationHook 查 ILC 表用（2026-12-02） */

    switch (m_eState) {
        case FEED_IDLE: {
            if (m_bStart) {
                /* 新一次启动才清圈数。
                   连续模式下圈末是在 CAM_RUN 里直接回 ARMED，不进 IDLE，
                   所以不会把刚数好的圈数清掉（否则永远跑不到 nAutoStopCycles）。 */
                m_nDoneCycles = 0;
                m_eState = FEED_ARMED;
            }
        } break;

        case FEED_ARMED: {
            /* 整圈对齐：启动相位 = 主轴下一整圈 + 相位补偿（对齐 FAE 工程02） */
            double fCirc = m_cfg.fMasterCircum;
            double fTurns = floor(fPhase / fCirc) + 1.0;
            m_fTriggerPhase = fTurns * fCirc + m_cfg.fStartPhaseComp;
            m_fCamOrigin = m_fTriggerPhase;
            m_eState = FEED_WAIT_PHASE;
        } break;

        case FEED_WAIT_PHASE: {
            /* 等相位期间撤销 Start: 直接回待命 (连续模式间隙停车, 不再续送下一张) */
            if (!m_bStart) {
                m_eState = FEED_IDLE;
            } else if (fPhase >= m_fTriggerPhase) {
                m_eState = FEED_CAM_RUN;
            }
        } break;

        case FEED_CAM_RUN: {
            /* 以启用轴中最长凸轮走完为结束标志；各轴 evalPos 越界自动钳位 */
            if (fCamX >= m_fMaxCamLen) {
                /* 循环结束：各轴终值固化为位移基准（送纸辊单向连续旋转，指令不跳变） */
                for (int i = 0; i < m_nAxisCount; i++) {
                    m_afPosBase[i] += m_aFeeder[i].evalPos(m_aFeeder[i].getLength());
                }
                /* 记一圈完成。这里是全模块唯一知道"整整走完一个凸轮循环"的地方，
                   所以圈数只能在这里数（按时间估算会因加减速/速度变化而漂）。
                   判上限不在这里：撤启动位要写回 Status.bFeedStart，那是挂载层的事，
                   而且外部值每拍都会覆盖 m_bStart，必须由上层写回才停得住。 */
                m_nDoneCycles++;
                /* 到达自动停圈数：直接进 STOPPING，不再回 ARMED。
                   为什么不放在上层判：如果这里回 ARMED 再由上层撤启动位，
                   状态机会多绕一次 ARMED→WAIT_PHASE→IDLE（虽然不推进位置，
                   但 FeedCycleDone 已经跳到 N+1 会让现场误以为多跑了一圈）。
                   在这里判 = 第 N 圈走完当场停，圈数、采集长度都干净。
                   ★ 上层仍必须写回 Status.bFeedStart=0：外部值每拍覆盖 m_bStart，
                     只置内部标志的话，STOPPING 结束回 IDLE 后会被重新拉起来。 */
                bool bAutoStop =
                    (m_cfg.nAutoStopCycles > 0) && (m_nDoneCycles >= m_cfg.nAutoStopCycles);
                if (m_cfg.bContinuous && m_bStart && !bAutoStop) {
                    /* 连续模式：不停车，立即等主轴下一整圈自动续送（真实送纸节拍） */
                    m_eState = FEED_ARMED;
                } else {
                    m_eState = FEED_STOPPING;
                    m_nStopTicks = 0;
                }
            }
        } break;

        case FEED_STOPPING: {
            m_nStopTicks++;
            if (m_nStopTicks >= c_nStopHoldTicks) {
                /* 单次模式：位移基准已在 CAM_RUN 结束时累加，这里只回待命 */
                m_bStart = false;
                m_eState = FEED_IDLE;
            }
        } break;

        default: {
            m_eState = FEED_IDLE;   /* 非法状态防御 */
        } break;
    }

    /* 启用轴位置指令 = 位移基准 + 凸轮求值 + 超前补偿 + 补偿钩子（v1 恒 0）；未启用轴置 0
       注意：只有 CAM_RUN 才叠加凸轮求值。STOPPING/IDLE 必须按 camX=0 处理，
       因为凸轮终值已在 CAM_RUN 结束时累加进 m_afPosBase——若 STOPPING 仍叠加
       evalPos(越界钳位=终值)，指令会多算一个「整段位移」(+680mm)，回 IDLE 时
       再减去，形成「先正冲、后倒退」的两次大跳变（实测 ±450k 指令单位） */
    double fCamXEff = (m_eState == FEED_CAM_RUN) ? fCamX : 0.0;
    double afIdealMm[4]  = {0.0, 0.0, 0.0, 0.0};
    double afVelFf[4]    = {0.0, 0.0, 0.0, 0.0};
    double afAccMm[4]    = {0.0, 0.0, 0.0, 0.0};
    double afRatio[4]    = {0.0, 0.0, 0.0, 0.0};   /* 速比暂存（两段之间传递） */
    double afAccAxis[4]  = {0.0, 0.0, 0.0, 0.0};   /* 从轴加速度暂存（同上） */

    /* ---- 阶段 1: 凸轮求值（只算，不输出；PLC 原生能力，不打点）----
       ★ 2026-11-30 拆成两段是为了分别计时（PERF_MON），数学上与原来完全等价：
         原来一个循环里先求三次多项式再算前馈，现在求值归求值、前馈归前馈，
         中间只隔两个临时数组。 */
    for (int i = 0; i < 4; i++) {
        if (i < m_nAxisCount) {
            /* 速比一次求值, 位置前馈(指令超前)与速度前馈共用, 避免两处口径漂移 */
            afRatio[i] = m_aFeeder[i].evalVel(fCamXEff);
            /* 凸轮理论位置（不含超前）：工艺期望的实际位置 */
            afIdealMm[i] = m_afPosBase[i] + m_aFeeder[i].evalPos(fCamXEff);
            /* 从轴加速度 [mm/s²]：位置超前二阶项、速度前馈加速度项(方案B)、
               转矩前馈(方案C) 三者共用 —— 既然都在这条链上，就只求一次。
               evalAcc 是凸轮查表二阶导，开销小；无条件算比"按需判断"更好维护：
               以后再加一个用加速度的补偿，不会因为忘了改这个 if 而静默算出 0。 */
            afAccAxis[i] = m_aFeeder[i].evalAcc(fCamXEff) * fMasterVel * fMasterVel;
        }
    }

    /* ---- 阶段 2: 超前补偿 + 前馈输出（可移植算法段，打点只打这段）----
       公式唯一来源：CFeedLeadComp / CVelFfCalc（抽取后单一出处，改公式只改模块）。
       旁路（m_bAlgoDisabled）：整段不计算、输出 0 —— 任务总时间 A/B 测量
       测的"开/关差值"就是这段的真实成本（连缓存效应都含）。 */
    if (bPerf && !m_bAlgoDisabled) {
        tPerf = m_pfnPerfTick();
    }
    for (int i = 0; i < 4; i++) {
        if (i < m_nAxisCount) {
            if (m_bAlgoDisabled) {
                /* 算法旁路：纯凸轮输出（PLC 原生就有的部分） */
                afCmdPosMm[i] = afIdealMm[i] + compensationHook(i);
                afVelFf[i] = 0.0;
                afAccMm[i]  = 0.0;
            } else {
                /* 位置超前补偿（CFeedLeadComp，607A 通道） */
                double fLead = m_leadComp.compute(afRatio[i], fMasterVel, afAccAxis[i]);
                afCmdPosMm[i] = afIdealMm[i] + fLead + compensationHook(i);
                /* 速度前馈标称值（CVelFfCalc，60B1 通道；增益由挂载层乘，
                   增益本身是 LMS 的学习对象）。
                   非 CAM_RUN 强制 0 (残留的速度偏置会让电机自己跑) */
                afVelFf[i] = (m_eState == FEED_CAM_RUN)
                            ? CVelFfCalc::computeNominalMmS(afRatio[i], fMasterVel,
                                                            afAccAxis[i],
                                                            m_cfg.fVelFfAccGainMs,
                                                            m_cfg.fDecelScale,
                                                            FEED_DECEL_REF_MMS2)
                            : 0.0;
                /* 加速度只上报运动学值，不做电机折算 —— 停/非 RUN 一律 0，
                   否则挂载层会在起停段按凸轮起点曲率算出一份假转矩前馈 */
                afAccMm[i] = (m_eState == FEED_CAM_RUN) ? afAccAxis[i] : 0.0;
            }
        } else {
            afCmdPosMm[i] = 0.0;
        }
    }
    if (bPerf && !m_bAlgoDisabled) {
        perfAccum(FEED_PERF_FFCALC, m_pfnPerfTick() - tPerf);
    }

    /* 监视量登记 */
    m_mon.nState = (int)m_eState;
    m_mon.fMasterPhase = fPhase;   /* 解缠后的单调相位（Scope 上连续，不会每圈跳回 0） */
    m_mon.fMasterVelMmS = fMasterVel;   /* 主轴实际速度（扫频录波形用） */
    m_mon.fCamX = fCamX;
    for (int i = 0; i < 4; i++) {
        m_mon.afCmdPosMm[i] = afCmdPosMm[i];
        m_mon.afVelFfMm[i]  = afVelFf[i];
        m_mon.afAccAxisMm[i]= afAccMm[i];
        if (afActPosMm != 0 && i < m_nAxisCount) {
            /* 对齐 FAE 显示习惯：跟随偏差 = 指令 - 实际 - 启动相位补偿 */
            m_mon.afFollowErr[i] = afCmdPosMm[i] - afActPosMm[i] - m_cfg.fStartPhaseComp;
            /* 理想偏差 = 凸轮理论位置 - 实际（正 = 实际落后于曲线） */
            m_mon.afIdealErr[i] = afIdealMm[i] - afActPosMm[i];
        } else {
            m_mon.afFollowErr[i] = 0.0;
            m_mon.afIdealErr[i] = 0.0;
        }
    }
}

void CFeedSequencer::getMonitor(FEED_MONITOR_T* pOut) const {

    if (pOut != 0) {
        *pOut = m_mon;
    }
}

/* ---- 分段耗时统计（2026-11-30）---- */

void CFeedSequencer::getPerf(int nSlot, FEED_PERF_T* pOut) const {

    if ((pOut == 0) || (nSlot < 0) || (nSlot >= FEED_PERF_SLOT_CNT)) {
        return;
    }
    *pOut = m_aPerf[nSlot];
}

void CFeedSequencer::resetPerf(void) {

    for (int i = 0; i < FEED_PERF_SLOT_CNT; i++) {
        m_aPerf[i].nMin   = 0;
        m_aPerf[i].nMax   = 0;
        m_aPerf[i].nSum   = 0;
        m_aPerf[i].nCount = 0;
        PerfHistClear(m_aPerf[i].nHist);
    }
}

/* 累加一段耗时。第一个样本同时作为 min/max 初值，
   所以 reset 后不设 nMin = 全 1 也不会错 */
void CFeedSequencer::perfAccum(int nSlot, unsigned long long nTick) {

    FEED_PERF_T* p;

    if ((nSlot < 0) || (nSlot >= FEED_PERF_SLOT_CNT)) {
        return;
    }
    p = &m_aPerf[nSlot];
    if (p->nCount == 0) {
        p->nMin = nTick;
        p->nMax = nTick;
    } else {
        if (nTick < p->nMin) { p->nMin = nTick; }
        if (nTick > p->nMax) { p->nMax = nTick; }
    }
    p->nSum += nTick;
    p->nCount++;
    PerfHistAdd(p->nHist, nTick);
}

double CFeedSequencer::compensationHook(int nAxisIdx) const {

    /* ILC 迭代学习修正（2026-12-02）：查注入的相位表，叠加到位置指令。
       单向依赖——只经 getCorrectionMm() 查表，不认识 ILC 内部；
       未注入（NULL）或未使能时返回 0，行为与 v1 完全一致。 */
    return (m_pIlc != 0) ? m_pIlc->getCorrectionMm(m_fCamXCur, nAxisIdx) : 0.0;
}
