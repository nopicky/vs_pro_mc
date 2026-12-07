#ifndef FEED_CONFIG_H__20261117
#define FEED_CONFIG_H__20261117

/* 送纸工艺/机械参数：调参唯一入口，只改这里
   注意：编码器位数 / 齿轮比 / 电机每转工艺 mm 现在由站点表 (SiteConfig.h) 与
   电机规格表 (MotorSpec.h) 决定；挂载层每拍把轴数与 mm→指令单位换算写进
   nAxisCount / fMmPerMotorRev（下面的默认值只作兜底），换机台改站点表即可
   标注「仅记录」的字段算法不读，只用于工艺核对与图纸对照，别指望改了就生效 */
typedef struct tagFEED_CONFIG_T {
    int    nAxisCount;          /* 启用轴数 1~4：挂载层按站点表的驱动轴数覆盖 */
    double fFeedRollerCircum;   /* 仅记录：送纸辊周长 mm（实际换算走站点表 per-axis） */
    double fMasterCircum;       /* 主轴(印刷滚筒)周长 mm，默认 1188.78：整圈对齐与相位回绕修正用它 */
    double fRollerPitch;        /* 仅记录：轮间距 mm，默认 90（相邻轴同步段长度差，手工核对用） */
    double fMmPerMotorRev;      /* 兼容标量：轴0 的电机每转工艺 mm，只在 init 里做合法性校验；
                                   轴级换算以站点表 afMmPerMotorRev[] 为准 */
    double fAccelX;             /* 加速段主轴行程 mm，默认 300（FAE 自选柔和版；威科达更短，实测扫参） */
    double fAccelY;             /* 加速段从轴行程 mm，默认 120（威科达参考：加速距离 100） */
    double fDecelX;             /* 减速段主轴行程 mm，默认 300 */
    double fDecelY;             /* 减速段从轴行程 mm，默认 120（威科达参考：减速距离 25） */
    double afSyncLen[4];        /* 各轴同步段长 mm：{430, 340, 250, 160} = A1~A4 */
    double afOvertravel[4];     /* 各轴过送补偿 mm：{10,0,0,0}（科威达工艺：轴1 +10 使纸尾脱离） */
    double fStartPhaseComp;     /* 启动相位补偿 mm：整圈对齐基础上的手动微调，默认 0 */
    double fMaxLineSpeedMMin;   /* 线速度上限 m/min，默认 400：也用作主轴速度估计的异常样本上限（1.5×） */
    bool   bContinuous;         /* 运行模式：false=单次触发（默认，调试）；true=连续循环
                                   （凸轮走完立即等主轴下一整圈自动续送，Start 撤销后当前循环走完即停） */
    bool   bLoadSideEnable;     /* 负载侧(CST)使能开关：false=不接负载伺服（默认，首测/实际机台） */
    double fLeadTimeMs;         /* 位置超前(相位提前)补偿 ms：0=关闭
                                   位置环滞后 T 使实际 ≈ 指令延迟 T，把指令按「轴速度×T」前移即可抵消
                                   350m/min 实测最优 ≈20.3ms
                                   ★ 用驱动器速度前馈(fVelFfGain>0)时必须归 0，否则双重补偿 → 反向超调 */
    double fLeadAccMs2;         /* 二阶(加速度)前馈 ms²：0=关闭（推荐起步 0.05~0.2）
                                   一阶超前在加速段会过冲（实测同步段入口略超前），
                                   理论上应按「T·v - T²·a」补偿，此项即 -T²·a 的系数 */
    double fVelFfGain;          /* 驱动器速度前馈增益 0~1.2（60B1h，单位 指令单位/s）
                                   1.0 = 满量：把轴速度原样送进驱动器位置环之后的求和点，
                                         位置环只修残差 → 稳态滞后理论上归零，不需要 fLeadTimeMs
                                   0.0 = 关闭（此时靠 fLeadTimeMs 指令超前，老方案）
                                   调参：0.2 验方向 → 0.5/0.8/1.0 找 Axis*IdealErr 过零点
                                   ★ 与 fLeadTimeMs 二选一，不能同时满量 */

    /* ---- 速度前馈有效系数 a + 位置环增益 Kv（2026-12-07 独立标定，治 θ̂ 污染）----
       ★ 为什么独立出来：速度 LMS 的 θ̂ 学的是"使 θ̂·g=1 的值"（解不唯一，
         见《前馈自适应方案设计.md》§4.1），撞上限时 θ̂=1/fGainMax 是假值。
         转矩 LMS 的残差扣除 (1−a·g)·v/Kv 必须用**真实的 a 和 Kv**，不能借 θ̂，
         否则撞上限时少扣速度项 ≈4.7mm@1ms/280，被转矩 LMS 误归到 TF → TF 偏高。
       ★ a 的物理含义：60B1 给 g×v 的速度前馈，实际只兑现 a·g×v，
         剩下的 (1−a·g) 部分由位置环出。
       ★ 标定方法：g 固定一个已知值（如 1.5），测同步段残差 e，反解
         a = (1 − e·Kv/v) / g。1ms/280 实测拟合 a≈0.5、Kv≈248。
         换任务周期 / 换驱动器 / 换电机都要重标。 */
    double fVelFfEffA;          /* 速度前馈有效系数 a（0~1，默认 0.5）
                                   ★ 只用于转矩 LMS 残差扣除，不进 60B1 输出 */
    double fKvPosLoop;          /* 位置环等效增益 [1/s]（默认 248，1ms 实测）
                                   ★ 与速度 LMS 内部 fKv(47.8) 是两个东西：
                                     那个只影响 LMS 收敛速度（慢 5 倍但稳），
                                     这个是真实物理量、用于残差扣除，必须用实测值——
                                     错 5 倍残差就错 5 倍（47.8 会算出 24mm 而非 4.7mm）。 */
    double fVelFfAccGainMs;     /* 速度前馈的加速度项系数 ms（方案 B，0=关闭）
                                   前馈量 = 速比·v_master + Ka·a  [mm/s]
                                   纯速度前馈(Ka=0)在加速段只补速度不补加速度，误差累积到
                                   约 10mm 后由位置环出力去追 → 进同步段冲过头。
                                   加这一项提前把「加速需要的额外速度」给出去，位置环就不用
                                   攒误差，过冲自然消失。
                                   量纲: a[mm/s²] × Ka[ms] × 1e-3 = mm/s
                                   理论起点 Ka ≈ Kv×Δerr/a ≈ 524/48400×1000 ≈ 10.8ms
                                   扫参: 0 → 3 → 5 → 8 → 12 → 15，看过冲与稳态误差的平衡 */
    double fMaxFollowErrMm;     /* 跟随偏差阈值 mm（两级跳闸的一级，2026-11-26 语义调整）：
                                   虚拟主轴下 = 跳闸阈值（冻结主轴，老行为，防虚轴发散）；
                                   真实主轴下 = 报警阈值（FAE 要求偏差大也继续运行，
                                   只置 Status.FeedErrAlarm=1，不停送）。0 = 关闭。 */
    double fMaxFollowErrStopMm; /* 二级阈值 mm（默认 200，0=关闭）：
                                   跟随偏差超过它 → 报警 + 撤 bFeedStart，
                                   本轮自然走完不续送（不硬停拉断纸）。
                                   ★ 必须大于一级阈值（初版默认写倒挂过，200/50 → 已修正 50/200）。
                                   一级管"扰动不停机"，二级管"真故障不无限产废品"。 */

    /* ================= 方案 C：转矩前馈（60B2h Torque offset） ================= */
    double fTorFfGain;          /* 转矩前馈总增益 0~1.5（60B2h，单位 0.1% 额定转矩）
                                   0.0 = 关闭（默认）
                                   1.0 = 满量：T_ff = J_total × α 原样下发
                                   为什么需要它：纯速度前馈(60B1)只告诉驱动器「该跑多快」，
                                   但加速段真正缺的是「力」。位置环要攒到 ~10mm 误差才出力
                                   追得上，于是进同步段冲过头（实测 +415mm/s）。
                                   转矩前馈直接从转矩环补这份力，位置环不用攒误差。
                                   同步段曲率=0 → 该项自然为 0，不影响稳态精度。
                                   标定：0.3 验方向 → 0.7 / 1.0 看过冲是否压平
                                   ★ 与 MFC 大概率二选一（MFC 本质也是惯量前馈），开 MFC 时先归 0 */
    double fInertiaRatio[4];    /* 各轴负载惯量比 R = J_load / J_motor（0~10，无量纲）
                                   与驱动器 2003-01 显示值对应：显示 272 → 这里填 2.72
                                   J_total = J_motor(电机规格表) × (1 + R)
                                   实测 4 台：2.72 / 2.73 / 2.65 / 2.74（±2%，机械对称性良好）
                                   ★ 必须在对拖机械连好的状态下测（VD3E 可不使能，但要连着轴）
                                   ★ 换辊/改负载后重测；与初值差超过 15% 就重新标 J_total
                                   ★ Status.InertiaRatioN > 0 时本项被手填值覆盖；
                                     <=0 时用 SDO 2003:01 自动读回值（常开，2026-11-26） */

    /* ================= 减速段 α 项打折（2026-12-05） =================
       ★ 为什么需要：摩擦不对称。加速段要克服「惯量 + 摩擦」，减速段摩擦帮
         着减速，实测需求只相当于「惯量 − 摩擦」。同一增益加速调平了，减速
         必然过补（实测 Ka1.5/Tor1.16：加速 +0.18 / 减速 −0.20，过补量≈2F）。
         调增益只是在跷跷板上找平衡点，必须按方向分开给。

       ★ 公式（连续插值，不是符号硬切换 —— 硬切会在 α≈0 处抖）：
           q     = clamp(−α / FEED_DECEL_REF_MMS2, 0, 1)   // 减速强度 0~1
           k     = 1 − (1 − fDecelScale) · q               // 1 → fDecelScale
           α_eff = α · k
         加速/匀速（α≥0）→ q=0 → k=1，原样不动；
         同步段（α≈0）  → q=0 → k=1，完全不受影响；
         减速段（α≈−40000）→ q 饱和 1 → k=fDecelScale。
       输入用凸轮**解析加速度** afAccAxisMm（不是差分），无噪声、无需滤波/迟滞。

       ★ 只作用于 α 项（Ka 那一项和 60B2 转矩前馈），不作用于 v 项：
         v 项（速度前馈）在减速段同样是"速度×增益"，和加速段需求对称，不该打折。 */
    double fDecelScale;         /* 减速段 α 项系数（默认 0.80，范围 0.3~1.0）
                                   1.0 = 不打折（老行为，减速必过补）
                                   0.8 = 减速前馈给 8 折（当前机台建议起点）
                                   扫参：1.0 / 0.85 / 0.7，看「减速段偏差均值≈0」且
                                        「停等段回退最小」同时满足 */

    int    nAutoStopCycles;     /* 自动停圈数（0 = 不限，默认）
                                   跑够 N 个**完整凸轮循环**后自动撤 bFeedStart，停在圈末。
                                   为什么按圈而不是按时间（2026-11-25 现场需求）：
                                     1) 手动停常停在半圈，每次采集长度都不一样，后期对比麻烦；
                                     2) 按圈停保证整数圈，采集长度 = N × 周期，Scope 窗口可提前定死；
                                     3) 位置行程被限在 N × 一圈位移内，顺带避开 23bit 位置空间
                                        （约 68 圈会把 607Ah 顶到 int32 上限）。
                                   实现：圈数在 CFeedSequencer 里数（唯一知道"一圈走完"的地方），
                                   判上限与撤启动位在 SpeedTestSequencer 里做 —— 那一层才能写回
                                   Status.bFeedStart（内部 m_bStart 每拍会被外部值覆盖，必须写回）。
                                   ★ 在线改立即生效：每拍从 g_cfgFeed 现读，不进 m_cfg 快照。 */
} FEED_CONFIG_T;

/* 目标位置(607Ah)可表示的上下限 [指令单位]
   ---- 为什么要有这个常量 (2026-11-23 踩到的坑) ----
   607Ah 是 int32 (LONG), 上限 2147483647。绝对位置是累积值, VD5E 用 23bit 编码器
   (8388608/转)时轻轻松松就到 2e9 量级。原来 PosToLong 里写死钳位 ±2,000,000,000,
   一旦实际位置越过 2e9, 目标位置就被钉死在 2e9 —— 表现为:
     电机一步不动 / 转矩只有 1% / 驱动器不报错 / 程序侧跟随偏差持续发散。
   实机现象: 6064 = 2000050025 (刚好超 50025 counts = 1.165mm), 607A 恒为 2e9。
   ★ 根治: 在驱动器侧把绝对位置清零(回零/清多圈), 让 6064 回到 0 附近;
     这个常量只是把可用的行程余量放大, 不能无限撑下去。
   2.1e9 距 int32 上限留 ~47M counts (≈1100mm @42941 unit/mm), 给四舍五入/前馈留余量 */
#define FEED_POS_LIMIT_UNIT   2.1e9

/* ---- 位置自然回绕 (2026-12-02) ----
   为什么改：齿轮/凸轮都是位置模式，607Ah 只能从 0 涨到 2.1e9（48.9 m @42941 unit/mm），
   260 m/min 下 11.3 s 就用完 → 位置超限跳闸锁死。自动扫频 33 档 x 30 s 要 4.29 km，
   是 int32 空间的 86 倍，靠清零根本跑不完。

   怎么改：607Ah 与 6064h 都当 **模 2^32 回绕算术** 用 —— 两边各自从 +2^31 翻到
   -2^31，驱动器内部的「目标 − 实际」是 int32 减法，天然回绕，偏差保持连续。
   本模块侧要配合两件事（缺一不可）：
     ① PosToLong 不再钳位，按 2^32 取模映射到 int32（本文件 FeedPosWrapToLong）
     ② 模块自己用的 m_afActPosUnits 必须 unwrap 成单调 double（WASR_TC.cpp），
        否则一跨边界 actMm 瞬间跳 −10 万 mm，跳闸和 LMS 全废
   配套关掉的三处保护（回绕后它们只会误动作，见各处 #if 注释）：
     位置超限跳闸 / AbsPosZeroRun 自动触发 / 扫频驻留的剩余行程截断。
   真正的兜底仍然是跟随偏差跳闸 (fMaxFollowErrMm)：驱动器若不兼容回绕，
   偏差会瞬间爆到 4.29e9 量级，一级阈值立刻停 —— 但首次跨边界务必空载验证。

   ★ 置 0 = 退回老行为（钳位 ±2.1e9 + 位置超限跳闸 + 自动清零），现场可一键还原。
   ★ 换驱动器/换固件后要重新验证 60F4 在边界处是否连续（判据见报告）。 */
#define FEED_POS_WRAP_ENABLE   1

/* ---- 减速段 α 项打折的归一化参考加速度 [mm/s²]（2026-12-05）----
   含义：|α| 达到它就算"减速段主体"，α 项折到 fDecelScale 满折；
         α 从 0 到它之间线性过渡（所以同步段 α≈0 完全不受影响，无切换抖动）。
   为什么取 10000：与 TorFfAdapt 的加减速段门槛 fAccMinMmS2 一致 —— 两者
     用同一个"这是加减速段不是同步段"的物理判据，现场好解释。
   机台实测：加速段 α ≈ +39000、同步段 |α| < 2000、减速段 α ≈ −39000。 */
#define FEED_DECEL_REF_MMS2    10000.0

/* 目标位置 [指令单位] → int32。
   回绕模式：四舍五入后取低 32 位 = 模 2^32 回绕，按 int32 解读即 [-2^31, 2^31)。
   ★ 写法和 PLC 侧 CServo::setDevicePos 完全一致（(uint32_t)(int64_t)dPos），
     方便两边对照；不需要显式 fmod/取整再取模那套。
     先四舍五入再截断，避免在 2^31 边界因凑整差 1 个 unit 导致目标抖动。
   非回绕模式：老行为，钳位到 ±FEED_POS_LIMIT_UNIT。
   ★ WASR_TC.cpp 的 PosToLong 与 SpeedTestSequencer 共用这一实现点。 */
static inline long FeedPosWrapToLong(double pos)
{
    const long long q = (long long)((pos >= 0.0) ? (pos + 0.5) : (pos - 0.5));
#if (FEED_POS_WRAP_ENABLE != 0)
    /* 先截成 32 位无符号（模 2^32），再按 int32 解读（保留位模式）。
       中间那步 (int) 不能省：万一将来在 long=64bit 的平台(Linux x64)编译，
       直接 (long) 会得到 0~4.29e9 的正数，而不是 [-2^31, 2^31)。 */
    return (long)(int)(unsigned int)q;
#else
    {
        double p = (double)q;
        if (p >  FEED_POS_LIMIT_UNIT) { p =  FEED_POS_LIMIT_UNIT; }
        if (p < -FEED_POS_LIMIT_UNIT) { p = -FEED_POS_LIMIT_UNIT; }
        return (long)p;
    }
#endif
}

/* 跳闸信息不再借用 Status.SigAmp（2026-11-30：SigAmp 已改为主轴扰动幅值输入）：
   - 是否跳闸 / 级别 → Status.FeedErrAlarm (0/1/2)
   - 本次启动最大 |跟随偏差| [mm] → Status.FeedMaxFollowErr
   - 是否已停送 → Status.bFeedStart 自己掉 0
   原先用 999999 当"位置顶上限"标志的做法一并删除：位置超限同样是
   FeedErrAlarm=2 + bFeedStart 掉 0，靠 FeedMaxFollowErr 的量级（上千 mm）
   与普通偏差跳闸（几十 mm）区分。 */

/* 全局工艺参数实例
   取值范围：见各字段注释
   存取者：CFeedSequencer::init 读取并做快照；调试期可经 ADS 在线修改

   ---- 在线调参（2026-11-24）----
   调补偿参数不必再改代码重编译。Status 里开 bLiveTuning=1 后，下面这几项
   每拍从 Status 覆盖进来，立即生效（不需要重新 Enable）：
       fVelFfGain / fVelFfAccGainMs / fLeadAccMs2 / fMaxFollowErrMm / fLeadTimeMs
       fTorFfGain / fInertiaRatio[0..3]        ← 方案C（2026-11-24 加）
   bLiveTuning=0 时（默认）全部用本文件里的编译期初值，行为与原来完全一致。
   ★ fLeadTimeMs 在线改时做了每拍 0.05ms 的限速（见 CFeedSequencer::setLiveTuning），
     防止手滑输大值让位置指令阶跃（5833mm/s 下 1ms 就是 5.8mm 跳变）。
   ★ 凸轮参数（同步段长/超程/加减速段）和 fStartPhaseComp 不支持在线改：
     前者要重建凸轮对象，后者改的是相位原点，运动中改会直接错相位。 */
extern FEED_CONFIG_T g_cfgFeed;

#endif /* FEED_CONFIG_H__20261117 */
