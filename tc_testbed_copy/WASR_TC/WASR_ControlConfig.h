///////////////////////////////////////////////////////////////////////////////
// WASR_ControlConfig.h
// @brief  模块级控制参数 (编译期固定)。
///////////////////////////////////////////////////////////////////////////////
#ifndef WASR_CONTROLCONFIG_H_
#define WASR_CONTROLCONFIG_H_

// 转矩限幅 [0.1% 额定转矩] (驱动侧 CST 输出与负载侧目标转矩共用)
// 1000 = 100% 额定; 3000 = 300% (对拖/扫频常用)
#define WASR_TC_TORLIM                3000

// 负载侧 (对拖 CST) 目标转矩限幅 [0.1% 额定转矩]
// 6071h 数据范围 -3000~3000, 100.0% = 1 倍电机额定转矩。
// 负载模拟默认收到 100%: 超过额定会持续过载发热, 对拖台架没必要。
#define WASR_TC_LOADTORLIM            1000

// 转矩前馈 (60B2h Torque offset) 限幅 [0.1% 额定转矩]
// 为什么单独设、且比 WASR_TC_TORLIM 紧:
//   60B2 是"按惯量算出来的力"，标定时如果 J 估大或增益拉满，很容易算出 >100%，
//   而它在 CSP 下是叠在速度环输出上的 —— 没有位置环那种"错了会自己收敛"的兜底。
//   1000 = 100% 额定：350m/min 加速段理论需要约 118%，这里夹到 100% 是刻意的
//   （宁可前馈给不足、让位置环补一点，也不要靠前馈把电机长期顶在过载区）。
#define WASR_TC_TORFF_LIM             1000

// ---------------- 在线调参防呆上限（2026-12-04）----------------
// 背景：bLiveTuning 手动填的参数原来完全不夹，且 60B1（速度前馈）/607A（超前）
//   两条输出通道也没有限幅。实测 g=2.0 是有效的，但手滑填 10 就会把 10 倍速度
//   前馈全量下发 —— 这是"防呆"问题，不是"算法"问题。
// ★ 这些值是**防呆边界**，不是物理边界：正常调参范围远在限内
//   （实测 g=1.5、Ka≤10、T=1.0），只有误填才会撞到。
// ★ 越界会被夹住并**回写 Status**，现场能看到输入值自己弹回来 —— 比只记日志直观。
#define FEED_PARAM_VELFF_GAIN_MAX     2.5    // 速度前馈增益（LMS 内部另有更紧的 [0.5,1.5]）
#define FEED_PARAM_VELFF_ACC_MS_MAX   30.0   // 速度前馈加速度项 Ka [ms]（注释扫参 3~15）
#define FEED_PARAM_TORFF_GAIN_MAX     1.5    // 转矩前馈增益（与 FeedConfig.h 注释 0~1.5 一致）
// 一阶/二阶超前（LeadTimeMs / LeadAccMs2）的上限不在这里：
//   它们由 CFeedLeadComp 模块自带防呆（见 FeedLeadComp.h 顶部
//   FEED_LEAD_TIME_MAX_MS / FEED_LEAD_ACC_MS2_MAX），因为那个模块要能单独移植。

// 60B1 输出限幅系数：|速度前馈| ≤ 系数 × 主轴满速对应的指令单位速度
//   为什么 1.5：凸轮同步段速比=1、加减速段<1，正常前馈不会超过主轴速度本身；
//   1.5 只留"Ka 加速度项叠加"的余量。超过这个数就不是前馈，是失控。
#define FEED_VELFF_OUT_LIM_RATIO      1.5

// ---------------- 驱动器监视 (CoE SDO 周期读) ----------------
// 1 = 周期读两台伺服的惯量比/刚性等级, 驱动侧那台的值写到 Status.Driver_*
// 只读 (SDO upload) 不磨损驱动器 EEPROM, 也不影响实验流程
#define IR_MON_ENABLE                 1
// 读取周期 [ms]: 每台两个对象, 100 ms = 40 次/s, 远低于 SDO 邮箱能力
#define IR_MON_PERIOD_MS              100

// Servo0 = 维控 VD5L: 0x2003:01 负载惯量比 (单位 0.01, 100..10000)
#define IR_MON_S0_INDEX               0x2003
#define IR_MON_S0_SUBINDEX            0x01
#define IR_MON_S0_VAL_MIN             100
#define IR_MON_S0_VAL_MAX             10000
// Servo0 = 维控 VD5L: 0x2003:02 负载刚性等级 (0..31)
#define IR_MON_S0_RIG_INDEX           0x2003
#define IR_MON_S0_RIG_SUBINDEX        0x02
#define IR_MON_S0_RIG_VAL_MIN         0
#define IR_MON_S0_RIG_VAL_MAX         31

// Servo1 = 汇川 SV680N / SV630N: 0x2008:10 负载惯量比 H08.15 (0.01, 0..12000)
#define IR_MON_S1_INDEX               0x2008
#define IR_MON_S1_SUBINDEX            0x10
#define IR_MON_S1_VAL_MIN             0
#define IR_MON_S1_VAL_MAX             12000
// Servo1 = 汇川 SV680N / SV630N: 0x2009:02 刚性等级 H09.01 (0..41)
#define IR_MON_S1_RIG_INDEX           0x2009
#define IR_MON_S1_RIG_SUBINDEX        0x02
#define IR_MON_S1_RIG_VAL_MIN         0
#define IR_MON_S1_RIG_VAL_MAX         41

// ---------------- 绝对位置自动清零 (维控 P10-06 / 0x200A:06 AbsEncRst) ----------------
// 为什么要有: 607Ah / 6064h 都是 int32, VD5E 的 23bit 编码器一圈 8388608 counts,
//   于是位置空间 = 2^31 / 8388608 = 正好 256 转 = 256 x 195.349 = 50009 mm 送纸。
//   30 m/min 连续送纸约 100 s 就用完, 越过之后 PosToLong 会把目标位置钳住,
//   表现为"电机一步不动 / 转矩 1% / 驱动器不报错"(2026-11-23 实机踩过)。
//   根治只能把驱动器的多圈计数清掉, 让 6064 回到 0 附近。
//
// 对象: P10-06 AbsEncRst, UINT16, 设定值 1 = 清多圈圈数 + 清当前位置 + 清编码器告警
//       (面板 / 上位机 / SDO 三种方式效果相同, 写完驱动器自动回 0, 且该值不存储,
//        所以不磨损 EEPROM, 可以按需反复清)
//
// ★ 只能在"未使能"时执行: 写 1 是"立即生效", 6064 瞬间从 2e9 跳到 0。
//   若驱动器还在 Operation Enabled, 607A 仍是旧的大位置, 它看到目标领先
//   2e9 counts(≈47km) 就会以最大加速度去追 —— 等于飞车。
//   未使能时送纸凸轮的冻结分支每拍把 posCmdOut 贴回 6064, 位置跳变被自动吸收,
//   使能后不存在残余偏差, 所以这个窗口是零冲击的。
#define ABS_ZERO_ENABLE               1

// 自动触发阈值 [指令单位]: 任一驱动轴 |6064| 超过它 → 挂"待清零"标志, 等停机窗口
// 1.6e9 ≈ 190 转 ≈ 37.1 m 送纸; 到跳闸线 2.1e9 还留 5e8 (≈11.6 m, 30m/min 下 23 s)
#define ABS_ZERO_POS_UNIT             1.6e9

// 安全条件需要连续满足的拍数 (Enable=0 且所有已挂载驱动轴都不在 OP)
// 125us 周期下 2000 拍 = 250 ms: 足够等 CiA402 从 0F 走到 06
// (Enable 刚清的那几十毫秒里 m_abOpDrive 仍为真, 不去抖就会清在使能态)
#define ABS_ZERO_SAFE_CYCLES          2000UL

// 写成功后再等多少拍才读 6064 验证 (125us x 2000 = 250 ms)
#define ABS_ZERO_SETTLE_CYCLES        2000UL

// 验证容差 [指令单位]: 清完 |6064| 应远小于它 (10000 counts ≈ 0.23 mm)
#define ABS_ZERO_VERIFY_TOL           10000L

// 失败后自动重试的冷却拍数 (125us x 240000 = 30 s), 防止位置仍超阈值时无限重发
#define ABS_ZERO_RETRY_COOL           240000UL

// P10-06 对象与命令值
#define ABS_ZERO_INDEX                0x200A
#define ABS_ZERO_SUBINDEX             0x06
#define ABS_ZERO_CMD_CLEAR            1

// 6064h 位置实际值 (验证清零是否真的生效)
#define ABS_ZERO_POS_INDEX            0x6064

// ---------------- 主轴编码器（2026-11-26 主轴编码器方案）----------------
// 方案全文见《主轴编码器方案大纲.md》。一句话：凸轮相位源从"虚拟积分主轴"
// 换成"读主轴 VD5E 的 6064"，凸轮算法一行不改（解缠内建）。
//
// 相位源切换：编译期宏（不动 tmc，台架/机台本来就是两个工程快照）。
//   台架仿真 -> MASTER_SRC_VIRTUAL（默认，行为与之前完全一致）
//   机台真实 -> MASTER_SRC_ENCODER（改这行重编译，Status.MasterSource 回显生效值）
#define MASTER_SRC_VIRTUAL          0
#define MASTER_SRC_ENCODER          1
#define MASTER_SRC                  MASTER_SRC_VIRTUAL

// 主轴槽位（profile 4 里 Servo9 = VD5E 主轴编码器）
#define MASTER_SLOT                 9

// 主轴编码器换算（FAE 2026-11-26 确认的机械参数）：
//   电机 22齿 → 胶轮 27齿（Ø92.88，周长291.79mm）→ 电机 1 转 = 237.75mm 线长
//   凸轮周期 1188.78mm = 电机整 5 转（严格整数比）
// 丢帧阈值：单拍增量 > 1 整转 = 坏样本（400m/min 下正常单拍 ~3 万 counts）
#define MASTER_ENC_COUNTS_PER_REV   8388608.0
#define MASTER_ENC_MM_PER_REV       237.75
#define MASTER_ENC_MAX_DELTA_CNT    8388608L

// 主轴"实体虚轴"CSV 起步斜坡（2026-11-28）：
// 使能瞬间速度指令若从 0 阶跃到满速（280m/min≈1177rpm），驱动器速度环满转矩
// 硬冲，机械"砰"一声大抖动。这里按固定加速度限速爬坡（T 型曲线，只限加速度
// 不限 jerk），2000mm/s² → 0→280m/min 约 2.3s；关主轴仍走自然停（已平缓）。
#define MASTER_RAMP_ACC_MMPS2       2000.0

// ---------------- 虚拟主轴正弦扰动 / 扫频（2026-11-30，频响 + DOB 实验）----------------
// 目的：给虚拟主轴叠一个正弦速度波动，测「主轴速度波动 → 从轴同步误差」的频响，
//       直接回答"多少 Hz 的机械波动会让套印跑偏"。
// ★ 语义别搞混：虚轴加正弦改的是**指令**，测的是从轴「跟踪带宽」；
//   真正的「抗扰」要在负载侧 CST 轴 60B2 上加转矩，两件事不能互相替代。
//
// 接口（借用 SigFreq / SigAmp —— 送纸凸轮实验里这两个原先是回读/闲置）：
//   SigFreq = 扰动频率 [Hz]
//             手动模式(SWEEP_ENABLE=0): 用户输入，0 = 关闭
//             自动扫频(SWEEP_ENABLE=1): 当前频点回读（写进去的值会被序列器覆盖）
//   SigAmp  = 扰动幅值 [**mm/s 绝对值**]，0 = 关闭
//   ★ 自动扫频下想"关掉扰动"，改 SigAmp=0，不是改 SigFreq。
//
// ★ 为什么幅值是绝对 mm/s 而不是百分比（2026-11-30 改，之前是 %）：
//   FAE 的对标数据是「100 m/min 用 30%（= 500 mm/s）、260 m/min 用 6%（= 260 mm/s）」，
//   两个速度档的**绝对量同量级**，百分比却差 5 倍 —— 说明可比的旋钮是绝对速度波动。
//   反推：260 档若按 30% 走就是 1300 mm/s，0.5 Hz 时相位摆 ±414 mm（35% 凸轮周期），
//   机械上不可能；100 档若按 6% 走只有 100 mm/s，高频段信噪比不够。
//   另一个好处：切实验类型时别处残留的 SigAmp（rpm / 指令单位）落在这里只是几个
//   mm/s，不会被当成 30% 直接甩出去。
//
// ⚠ 低频要注意：相位偏移峰值 = A/(2πf)。100 m/min + 500 mm/s 在 0.5 Hz 时
//   ±159 mm = 13% 凸轮周期（整圈对齐仍成立，但那条正弦会污染单圈 RMS，
//   评估要按整段平均或频域取该频点分量）。
#define FEED_DIST_AMP_MAX_MMS       1000.0  // 绝对上限 [mm/s]
#define FEED_DIST_AMP_MAX_PCT       50.0    // 相对上限 [% 线速度]，两者取小
                                            // ★ 必须 <100%：A ≥ 线速度会让主轴速度变负，
                                            //   相位回退 → 解缠按 0 冻结 → 偏差暴涨跳闸
#define FEED_DIST_FREQ_MAX_HZ       130.0   // 频率上限 [Hz]（表里超出的会被丢弃）

// 自动扫频：0 = 手动定频（SigFreq 是用户输入，运行中随便改，试任意频点用这个）
//           1 = 按 DistSweepTable.h 的表自动换档，SigFreq 变成「当前频点」回读
// ★ 2026-12-01 曾改 0：现场要的是"手动扫频 + 齿轮模式"（一个频点一个频点试）。
// ★ 2026-12-02 改回 1：位置自然回绕（FEED_POS_WRAP_ENABLE=1）之后 607A 不再
//   48.9m 撞顶，齿轮模式可以一口气把 33 档跑完（每档 30s，一轮约 16.5 min，
//   总行程 4.29km，607A 跨 2^31 边界约 86 次）。手动定频仍然可用 ——
//   把 bGearOnly 置 0 走凸轮，或临时把这个宏改回 0 重编译。
//   开着自动扫频时 SigFreq 每拍被表覆盖写回，手填的频率存不住，别误会"设了没反应"。
#define FEED_DIST_SWEEP_ENABLE      1

// 每档驻留 [s] —— 选 0 = 固定（与 FAE 一致，好对标）
//                      1 = 自适应 clamp(PERIODS / f, MIN, MAX)（低频长高频短，总时长省 5 倍）
#define FEED_DIST_DWELL_MODE        0
#define FEED_DIST_SWEEP_DWELL_S     30.0    // 固定模式：每个频点 30 s（改 60 就是翻倍）
#define FEED_DIST_DWELL_PERIODS     20.0    // 自适应模式：每档至少几个激励周期
#define FEED_DIST_DWELL_MIN_S       5.0     //   下限（也用于 0 Hz 基线档）
#define FEED_DIST_DWELL_MAX_S       30.0    //   上限

// 频点表最多几档（表在 DistSweepTable.h，表长自动推导，不用改这里）
#define FEED_DIST_SWEEP_MAX         48

// 扫完最后一档驻留时间后自动撤 bFeedStart（1 = 一次启动跑完一整轮扫频）。
// 走的是状态机"当前这张纸送完即停"，不会停在半路；下次再启动从第一档（0 Hz）重扫。
#define FEED_DIST_SWEEP_AUTOSTOP    1


// ---------------- 模块耗时统计（2026-11-30，为移植 Linux PLC 做算力评估）----------------
// 目的：量出实时路径上每个模块的**执行时间**（不是任务周期），判断 1ms 周期够不够。
// 计时源由挂载层注入 OsQueryTickCount100Ns（TwinCAT SDK，100ns/tick），
// FeedSequencer 本身不引任何平台 API —— 它要能原样搬到 Linux（那边换成
// clock_gettime(CLOCK_MONOTONIC) 即可，只替换这一个注入函数）。
//
// 分段（2026-12-01 重排，只测可移植算法）：
//   位置超前+速度前馈计算×4（FeedSequencer 内）/ 转矩前馈换算×4（SpeedTestSequencer 内）/
//   速度 LMS / 转矩 LMS / LMS 状态处理包装（WASR_TC 内）
// 不测：凸轮求值 / 相位解缠 / 虚拟主轴 / 状态机 / PDO 输出（PLC 原生已有）。
// 旁路 A/B：Status.bFeedAlgoDisable=1 时上述算法整段跳过 → 任务页 Cpu 时间
//   开/关差值 = 算法真实总成本（含缓存效应，是打点之外的第二条独立证据）。
// 输出：每 PERF_MON_LOG_MS 在 Trace 打一组（min/avg/max，单位 us）
// 关掉：置 0，宏块不注入 tick 函数 → 打点分支全假，开销 < 10ns/拍
#define PERF_MON_ENABLE             1

// 汇总输出间隔 [ms]（Trace 一行，别设太小否则刷屏）
#define PERF_MON_LOG_MS             5000

// 预热拍数：首拍有初始化/缓存冷/分支预测未热，计入会污染 min
// 125us 周期下 2000 拍 = 250ms
#define PERF_MON_WARMUP             2000UL

// ★ 测量前提（不满足则数据没意义）：
//   1) 关掉 LMS 学习（bAutoVelFfGain=0 / bTorFfGain=0）或等它冻结 ——
//      学习中每圈增益在变，统计的是"变化的工况"，min/avg/max 无法解释；
//   2) 用 AutoStopCycles 定整数圈，保证每次采集工况一致；
//   3) Scope/其它 ADS 高频轮询会抢 CPU，测的时候尽量关掉。

#endif // WASR_CONTROLCONFIG_H_
