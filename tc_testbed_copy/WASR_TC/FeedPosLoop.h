///////////////////////////////////////////////////////////////////////////////
// FeedPosLoop.h
// @brief  PLC 侧位置环（伺服跑 CSV 速度模式时用）
//
// ---------------------------------------------------------------------------
// 这个模块干什么
// ---------------------------------------------------------------------------
// 伺服工作在 CSP(8) 时，位置闭环在驱动器内部，我们只发 607Ah 目标位置。
// 切成 CSV(9) 之后，驱动器只闭速度环，位置闭环必须由我们自己算：
//
//     v_cmd = Kp × (参考位置 − 实际位置) + Kff × 参考速度
//
// 算出来的 v_cmd 就是 60FFh 目标速度，每拍写进 PDO。
//
// 算法照搬 6C 工程里的 MC_POSCONTROL（第 4 节 P 控制器 + 速度前馈 + 限幅），
// 只多了三样“可选”的东西，默认全关，不影响算法等价性：
//     · 速度指令斜率限制（防止阶跃冲击）
//     · 保位死区（零速附近防抖）
//     · 饱和标志（诊断用）
//
// ---------------------------------------------------------------------------
// 单位：全部用「指令单位」，整条链不做 mm 换算
// ---------------------------------------------------------------------------
//   refPosUnit / actPosUnit : 指令单位（double，必须是 unwrap 后的单调值）
//   refVelUnit              : 指令单位/s
//   velCmdUnit              : 指令单位/s  → 直接写 60FFh
//   Kp 的量纲是 1/s
//
// 为什么不换 mm：台架上位置、速度、前馈本来就是指令单位（607A/6064/60B1
// 全是），换一次 mm 就多一个比例因子、多一个出错的地方。这里一个换算都没有。
//
// 为什么必须 double：位置能到 2^31 量级，float 尾数只有 24 位，大位置下
// 1 个指令单位（0.023µm）会被直接吃掉，误差算成 0，环就“看不见”偏差了。
//
// ---------------------------------------------------------------------------
// 本文件不依赖任何工程类型（不 include WASR_TC.h / 不 include Windows.h），
// 可以单独拿出来做离线单元测试。
// ---------------------------------------------------------------------------
#pragma once

struct FeedPosLoop
{
    // ======================= 参数（全部可在线改，无编译期硬编码）=========
    double kp;              // 位置环比例增益 [1/s]。典型 10~100，越大越硬，太大会抖
    double kff;             // 速度前馈比例 [-]。1.0 = 前馈全给，0 = 不用前馈
    double ffSign;          // 前馈方向 [+1 / -1]。默认 +1；
                            //   如果 60FF 和 60B1 的方向相反，这里填 -1
    double ffFilterSec;     // 前馈一阶低通时间常数 [s]。0 = 不过滤
    double vMaxUnit;        // 速度指令限幅 [指令单位/s]。<= 0 = 不限幅
                            //   ★ 调用方（WASR_TC）会先把 Status 的 0 推导成
                            //     "工艺线速度上限×1.2"再传进来，正常不会为 0；
                            //     只有轴未挂载（换算系数为 0）时才真的不限。
    double vSlewUnitPerS2;  // 速度指令最大变化率 [指令单位/s²]。<= 0 = 不限
    double deadbandUnit;    // 保位死区 [指令单位]。|误差| 小于它时 P 项输出 0
                            //   <= 0 = 无死区。零速附近抖动大时给一点

    // ======================= 内部状态（跨拍保持）=========================
    double m_ffPrev;        // 前馈滤波状态 [指令单位/s]
    double m_velPrev;       // 上一拍速度指令 [指令单位/s]（斜率限制用）

    // ======================= 输出（诊断用）===============================
    double velCmdUnit;      // 本拍速度指令 [指令单位/s] → 写 60FFh
    double posErrUnit;      // 位置误差 = 参考 − 实际 [指令单位]，正 = 实际落后
    double pOutUnit;        // P 项分量 [指令单位/s]
    double ffOutUnit;       // 前馈分量 [指令单位/s]
    bool   velLimited;      // 本拍被速度限幅削过
    bool   slewLimited;     // 本拍被斜率限制削过
    bool   active;          // 本拍位置环是否在出力

    // -----------------------------------------------------------------------
    // 给一组能直接跑的默认值。
    // 注意：这不是“推荐值”，是“能转起来的最小配置”。现场按机台改。
    // -----------------------------------------------------------------------
    void SetDefaults()
    {
        kp             = 30.0;   // 1/s
        kff            = 1.0;
        ffSign         = 1.0;
        ffFilterSec    = 0.0;
        vMaxUnit       = 0.0;    // 0 = 不限幅（验证阶段建议给软限，见接入说明）
        vSlewUnitPerS2 = 0.0;    // 0 = 不限变化率
        deadbandUnit   = 0.0;    // 0 = 无死区
        Reset();
    }

    // -----------------------------------------------------------------------
    // 清状态。使能断开、切换模式、驱动器重新使能时都要调一次。
    // -----------------------------------------------------------------------
    void Reset()
    {
        m_ffPrev     = 0.0;
        m_velPrev    = 0.0;
        velCmdUnit   = 0.0;
        posErrUnit   = 0.0;
        pOutUnit     = 0.0;
        ffOutUnit    = 0.0;
        velLimited   = false;
        slewLimited  = false;
        active       = false;
    }

    // -----------------------------------------------------------------------
    // 跑一拍。
    //
    // @param dtSec       任务周期 [s]（台架 125µs 就填 0.000125）
    // @param enable      该轴是否已 Operation Enabled
    // @param refPosUnit  参考位置 [指令单位]，必须是 unwrap 后的单调值
    // @param actPosUnit  实际位置 [指令单位]，同上（6064 解缠后的）
    // @param refVelUnit  速度前馈 [指令单位/s]，直接给“凸轮速比×主轴速度”
    // -----------------------------------------------------------------------
    void Step(double dtSec, bool enable,
              double refPosUnit, double actPosUnit, double refVelUnit)
    {
        // ---- 未使能 / 周期非法：全部清零，滤波状态也清 ----
        // 为什么滤波状态也要清：重新使能时如果还留着上一次的前馈值，
        // 第一拍就会给一个非零速度指令，等于使能瞬间窜一下。
        if (!enable || dtSec <= 0.0) {
            Reset();
            return;
        }
        active = true;

        // ---- 1. 位置误差 ----
        // 两个入参都必须是 unwrap 后的 double。直接拿 int32 相减会在
        // 跨 2^31 边界时得到 ±4e9 的假误差，乘 Kp 后是天文数字 → 飞车。
        posErrUnit = refPosUnit - actPosUnit;

        // ---- 2. P 项（含保位死区）----
        double errForP = posErrUnit;
        if (deadbandUnit > 0.0) {
            if (errForP < deadbandUnit && errForP > -deadbandUnit) {
                errForP = 0.0;   // 零速附近不抖
            }
        }
        pOutUnit = kp * errForP;

        // ---- 3. 速度前馈（可滤波）----
        // 一阶低通：y[n] = y[n-1] + alpha × (x[n] − y[n-1])
        // alpha = dt / (Tf + dt)，Tf = 0 时退化为直通
        double ffIn = refVelUnit * ffSign;
        if (ffFilterSec > 0.0) {
            double alpha = dtSec / (ffFilterSec + dtSec);
            m_ffPrev += (ffIn - m_ffPrev) * alpha;
            ffOutUnit = kff * m_ffPrev;
        } else {
            m_ffPrev  = ffIn;
            ffOutUnit = kff * ffIn;
        }

        // ---- 4. 合成 ----
        double vCmd = pOutUnit + ffOutUnit;

        // ---- 5. 速度限幅（<= 0 表示不限，留给现场按机台能力自己定）----
        velLimited = false;
        if (vMaxUnit > 0.0) {
            if (vCmd > vMaxUnit) {
                vCmd = vMaxUnit;
                velLimited = true;
            } else if (vCmd < -vMaxUnit) {
                vCmd = -vMaxUnit;
                velLimited = true;
            }
        }

        // ---- 6. 斜率限制（可选）----
        // 从“上一拍实际发出去的值”往“本拍算出来的值”爬，限速 ramp。
        // 注意：给得太小会让位置环跟不上，误差反而变大，先别开。
        slewLimited = false;
        if (vSlewUnitPerS2 > 0.0) {
            const double maxStep = vSlewUnitPerS2 * dtSec;
            const double d = vCmd - m_velPrev;
            if (d > maxStep) {
                vCmd = m_velPrev + maxStep;
                slewLimited = true;
            } else if (d < -maxStep) {
                vCmd = m_velPrev - maxStep;
                slewLimited = true;
            }
        }

        m_velPrev  = vCmd;
        velCmdUnit = vCmd;
    }
};
