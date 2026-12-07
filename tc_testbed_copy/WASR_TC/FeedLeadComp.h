#ifndef FEED_LEAD_COMP_H__20261201
#define FEED_LEAD_COMP_H__20261201

///////////////////////////////////////////////////////////////////////////////
// FeedLeadComp.h
// @brief  位置超前补偿（607A 通道）—— 把位置指令按「轴速度×T」前移，
//         抵消位置环滞后。
//
// 地位：补偿包三个可移植模块之一（另两个是 CVelFfAdapt / CTorFfAdapt）。
//   本模块是**唯一没有 LMS 的一路**（超前时间 T 靠手调/标定，不自学习），
//   但也是唯一**带状态**的一路 —— 在线改 LeadTimeMs 要走斜坡限速，
//   那个斜坡状态是本模块自己的，所以独立成类。
//
// 为什么和速度前馈分成两个模块（虽然输入完全相同）：
//   1) 输出通道不同：本模块加在位置指令（607A）上，速度前馈写 60B1；
//   2) 调参语义是「二选一」（同时满量 = 双重补偿 → 反向超调，见 FeedConfig.h），
//      分开才能独立开关、独立验证；
//   3) 本模块有斜坡状态，速度前馈是无状态纯函数 —— 变化率不同。
//
// 单位约定（移植红线）：接口全部工况单位（mm / mm/s / mm/s² / ms），
//   指令单位换算（mmToUnit）在适配层做，**不进本模块**。
//   PLC 侧也是一样：用户单位计算，发送 PDO 前才转脉冲。

/* 防呆上限（2026-12-04，模块自带，移植时按平台改）：
   上线前没人夹过，手滑填 50ms 会让位置指令多给 v×50ms（280m/min 下 233mm），
   虽然 0.05ms/拍的斜坡会慢慢爬，但爬到位就是持续偏移，必须夹住目标值。 */
#ifndef FEED_LEAD_TIME_MAX_MS
#define FEED_LEAD_TIME_MAX_MS     50.0
#endif
#ifndef FEED_LEAD_ACC_MS2_MAX
#define FEED_LEAD_ACC_MS2_MAX     200.0
#endif
///////////////////////////////////////////////////////////////////////////////

class CFeedLeadComp {
public:
    CFeedLeadComp() {
        m_fLeadTimeMs = 0.0;
        m_fLeadAccMs2 = 0.0;
    }

    /* init 时一次性设定（不走斜坡）：FeedSequencer::init 用。
       直接赋值是安全的 —— init 时状态机还没跑，指令还没动。
       越界值夹到上限（编译期配置写错也不至于偏出几十毫米） */
    void init(double fLeadTimeMs, double fLeadAccMs2) {
        m_fLeadTimeMs = (fLeadTimeMs > 0.0) ? fLeadTimeMs : 0.0;
        m_fLeadAccMs2 = (fLeadAccMs2 > 0.0) ? fLeadAccMs2 : 0.0;
        if (m_fLeadTimeMs  > FEED_LEAD_TIME_MAX_MS)   { m_fLeadTimeMs  = FEED_LEAD_TIME_MAX_MS; }
        if (m_fLeadAccMs2  > FEED_LEAD_ACC_MS2_MAX)   { m_fLeadAccMs2  = FEED_LEAD_ACC_MS2_MAX; }
    }

    /* 在线调参入口：每拍调一次（调用方保证一拍一次，斜坡按"拍"走）。
       LeadTimeMs 按 0.05ms/拍斜坡逼近目标：位置指令每拍最多跳 v×0.05ms
       （5840mm/s 下约 0.29mm），手滑输大值也是爬过去，不会一步跳过去打死机械。
       目标值本身也夹到 [0, FEED_LEAD_TIME_MAX_MS] —— 否则"爬过去"只是慢一点，
       最终还是会偏出上限（2026-12-04 防呆）。
       fLeadAccMs2 不带斜坡（二阶小项，跳变幅度本身有限），同样夹上限。
       传负值 = 该项不动（上位机只改一个旋钮时不用把其它项也背一遍） */
    void updateParams(double fLeadTimeMs, double fLeadAccMs2) {
        if (fLeadTimeMs >= 0.0) {
            double fTarget = (fLeadTimeMs > FEED_LEAD_TIME_MAX_MS)
                             ? FEED_LEAD_TIME_MAX_MS : fLeadTimeMs;
            double fStep = fTarget - m_fLeadTimeMs;
            if (fStep >  0.05) { fStep =  0.05; }
            if (fStep < -0.05) { fStep = -0.05; }
            m_fLeadTimeMs += fStep;
        }
        if (fLeadAccMs2 >= 0.0) {
            m_fLeadAccMs2 = (fLeadAccMs2 > FEED_LEAD_ACC_MS2_MAX)
                            ? FEED_LEAD_ACC_MS2_MAX : fLeadAccMs2;
        }
    }

    /* 每轴每拍算一次：位置超前量 Δpos [mm]
         一阶项 = 速比 × 主轴速度 × T（等价相位提前，一阶泰勒）
         二阶项 = 从轴加速度 × k（实测加速段残余 +9.2mm 说明"轴跟不上速度变化"，
                  故 a>0 多给、a<0 少给，符号为加；同步段曲率=0 自动消失）
       凸轮两端速比为 0 → 起停无跳变；T=0 时恒返回 0（与不开补偿完全一致） */
    double compute(double fRatio, double fMasterVelMmS, double fAccAxisMmS2) const {
        double fLead = fRatio * fMasterVelMmS * (m_fLeadTimeMs * 0.001);
        if (m_fLeadAccMs2 > 0.0) {
            fLead += fAccAxisMmS2 * (m_fLeadAccMs2 * 1.0e-6);
        }
        return fLead;
    }

    /* 当前生效值（回显/调试用，斜坡中可以看到它在爬） */
    double getLeadTimeMs() const { return m_fLeadTimeMs; }
    double getLeadAccMs2() const { return m_fLeadAccMs2; }

private:
    double m_fLeadTimeMs;   /* 斜坡后的生效值 [ms] */
    double m_fLeadAccMs2;   /* 二阶(加速度)项系数 [ms²] */
};

#endif /* FEED_LEAD_COMP_H__20261201 */
