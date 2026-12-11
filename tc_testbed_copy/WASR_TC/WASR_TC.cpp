///////////////////////////////////////////////////////////////////////////////
// WASR_TC.cpp
#include "TcPch.h"
#pragma hdrstop

#include "WASR_TC.h"
#include "WASR_TCVersion.h"
// 站点表 (槽位/电机/换算) 与电机规格表
#include "SiteConfig.h"
#include "MotorSpec.h"
// 转矩限幅
#include "WASR_ControlConfig.h"
#include "FeedConfig.h"        // FEED_POS_WRAP_ENABLE / FeedPosWrapToLong（位置自然回绕）
#include "FeedPosLoop.h"       // PLC 位置环（CSV 速度模式验证，纯算法、零工程依赖）
#include "TestScriptConfig.h"  // 实验激励参数（位置环参数已改到 Status，见本文件顶部说明）

// 任务周期 [ns] → 控制周期 [s], 下限 1us
static float DtSecFromCycleNS(ULONG cycleNS)
{
    float dt = (float)cycleNS * 1.0e-9f;
    if ((dt < 1.0e-6f) || (dt != dt)) {
        dt = 1.0e-6f;
    }
    return dt;
}

///////////////////////////////////////////////////////////////////////////////
// 台架 PLC 位置环（CSV 速度模式）—— 算法见 FeedPosLoop.h，参数在 Status 里
//
// 为什么用文件级 static 而不是 CWASR_TC 的成员：
//   加数据成员会改 TMC 布局（这次确实改了 Status，但那是加在已有结构里，
//   不需要新增模块级指针）—— 位置环实例本身放 static，不动模块对象布局。
//
// 开关走 Status.PosLoopEnable（运行时，XAE 可改），不再是编译期宏：
//   数据区下载后全 0 → 默认关闭 → 行为与原 CSP 路径完全一致。
//   参数（Kp/Kff/限幅/死区）每拍从 Status 读，改完下一拍生效，不用重编译。
///////////////////////////////////////////////////////////////////////////////
static FeedPosLoop g_posLoop[SITE_AXIS_MAX];
static bool        g_posLoopInit = false;

// ---- 参考基准：直接用序列器给的 feedActPos0，本文件不再叠偏置 ------------
// 2026-12-08 修：原来这里维护了一个 g_posLoopRefBias（= actUnit − refRaw），
//   想吸收"使能瞬间两套基准的差"。但它和序列器重复了 —— 序列器在未使能时
//   每拍就把 feedActPos0 贴到实际位置（SpeedTestSequencer.cpp:1136），
//   refRaw 本来就等于 actUnit，误差天然为 0。
// 后果（4 轴 VD5E 实测）：使能第一拍序列器还没刷新 feedActPos0（=0），
//   bias 被算成"实际位置绝对值"8887944 unit（207mm）；之后 feedActPos0 跟随
//   实际位置，误差恒等于这个 bias → 一使能就 207mm 假误差，Kp=100 直接给出
//   8.9e8 unit/s 的假速度指令，并顶穿二级跳闸（FeedErrAlarm=2）。
// 结论：bias 删掉，refUnit = refRaw 即可。序列器的冻结/解除冻结逻辑已自洽。

// 只做结构初值；参数每拍从 Status 读（XAE 在线改，不用重编译）
static void EnsurePosLoopInit()
{
	if (g_posLoopInit) {
		return;
	}
	for (int i = 0; i < SITE_AXIS_MAX; i++) {
		g_posLoop[i].SetDefaults();
	}
	g_posLoopInit = true;
}

// 把 Status 里的在线参数刷进位置环实例
//   注意 ffSign 用 <0 判断：填 0（数据区默认值）按 +1 处理，不会因为忘填而反向
static void ApplyPosLoopParams(FeedPosLoop& lp, const WASR_TCStatus& st)
{
	lp.kp           = (double)st.PosLoopKp;
	lp.kff          = (double)st.PosLoopKff;
	lp.ffSign       = (st.PosLoopFfSign < 0.0f) ? -1.0 : 1.0;
	lp.vMaxUnit     = (double)st.PosLoopVmaxUnit;
	lp.deadbandUnit = (double)st.PosLoopDeadbandUnit;
}

// 在线调参防呆（2026-12-04）：把 Status 里的手填值夹进 [fLo, fHi]，
// 并**回写字段** —— 越界时现场能看到输入值自己弹回来，比只记日志直观。
// 为什么需要：这几个值直接进 g_cfgFeed，而 60B1 原来没有输出限幅，
//   手滑填个大值就是全量下发（飞车）。上限见 WASR_ControlConfig.h。
static double ClampParamToField(float* pField, double fLo, double fHi)
{
    double fVal = (double)(*pField);
    if (fVal < fLo) { fVal = fLo; }
    if (fVal > fHi) { fVal = fHi; }
    *pField = (float)fVal;
    return fVal;
}

#if PERF_MON_ENABLE
// 分段耗时统计的计时源（2026-11-30）
// 为什么不用 QueryPerformanceCounter：那是 windows.h 的 API，而 TwinCAT RT 模块
//   用的是 NT 风格基础类型（TcDef.h 把 BOOL 定义成 unsigned int），一旦 include
//   windows.h 就会与之冲突（C2371 类型重定义），还会把 KSPIN_LOCK 那套搞乱。
// 用什么：TwinCAT 自己的 OsQueryTickCount100Ns()（见 SDK 的 OsBase.h，已经通过
//   TcPch.h 引入），直接返回 100ns 单位的 64 位计数 —— 不用查频率、不用换算，
//   单调递增，8kHz 下连续调用开销远小于 1us。
//   ★ 分辨率 100ns：velff/torff 这种亚微秒的段会读到 0.0 或 0.1，属正常；
//     真正要看的是 camcalc / feedseq 总计。
// 为什么做成函数指针注入：CFeedSequencer 要保持"纯算法、零硬件依赖、可移植"，
//   它自己不能碰 TwinCAT 头文件。Linux 侧换成 clock_gettime 替换这一个函数即可。
static unsigned long long PerfTickNow()
{
	return (unsigned long long)OsQueryTickCount100Ns();
}

// 一段时间的 min/avg/max 从累加器换算成 us
static void PerfToUs(ULONG64 nMin, ULONG64 nMax, ULONG64 nSum, ULONG nCount,
                     double dUsPerTick, double* pMin, double* pAvg, double* pMax)
{
	if (nCount == 0) {
		*pMin = 0.0;
		*pAvg = 0.0;
		*pMax = 0.0;
		return;
	}
	*pMin = (double)nMin * dUsPerTick;
	*pMax = (double)nMax * dUsPerTick;
	*pAvg = ((double)nSum / (double)nCount) * dUsPerTick;
}
#endif

// 目标位置 [指令单位] 四舍五入到 LONG
// @param pos 目标位置 (double, 绝对位置可能是 2^31 量级) [指令单位]
// @return 目标位置 [指令单位]
// ★ 2026-12-02 改为「自然回绕」：不再钳位，按 2^32 取模映射到 int32。
//   原因见 FeedConfig.h 的 FEED_POS_WRAP_ENABLE 注释（齿轮/凸轮位置模式跑满 48.9 m
//   就死，自动扫频 33 档要 4.29 km）。实现单点在 FeedPosWrapToLong()。
//   老行为（钳 ±FEED_POS_LIMIT_UNIT）由 FEED_POS_WRAP_ENABLE=0 还原。
static LONG PosToLong(double pos)
{
    return (LONG)FeedPosWrapToLong(pos);
}

// 驱动侧 CiA402 模式号: CSV(9) / CST(10) / CSP(8)
// @param driveMode SpeedTestSequencer::DriveMode
// @return 6060h 模式号
static SHORT DriveModeCode(uint8_t driveMode)
{
    if (driveMode == SpeedTestSequencer::DRIVE_CST) {
        return 10;
    }
    if (driveMode == SpeedTestSequencer::DRIVE_CSP) {
        return 8;
    }
    return 9;
}

// 电机规格 → 伺服 Params (XAE/PLC 可在数据区覆盖)
// @param pServo 该槽位伺服
// @param ucMotor MOTOR_xxx 编号 (MotorSpec.h)
static void FillServoParams(ServoIO* pServo, unsigned char ucMotor)
{
	if (pServo == NULL) {
		return;
	}
	const MOTOR_SPEC_T* pSpec = MotorSpecGet(ucMotor);
	pServo->Params.EncCntPerRev = pSpec->ulEncCntPerRev;
	pServo->Params.GearNum      = pSpec->ulGearNum;
	pServo->Params.GearDen      = pSpec->ulGearDen;
	pServo->Params.InertiaBase  = pSpec->fInertiaBase;
	pServo->Params.RatedTorque  = pSpec->fRatedTorque;
}

// 驱动器监视口径表 (下标 = SLOT_MON_xxx)
//   0 = 维控 (VD5L / VD3E): 0x2003:01 惯量比 / 0x2003:02 刚性等级
//   1 = 汇川 (SV680N/SV630N): 0x2008:10 惯量比 / 0x2009:02 刚性等级
#if IR_MON_ENABLE
typedef struct _DRV_MON_PROF_T
{
	USHORT usRatioIdx;
	UCHAR  ucRatioSub;
	ULONG  ulRatioMin;
	ULONG  ulRatioMax;
	USHORT usRigIdx;
	UCHAR  ucRigSub;
	ULONG  ulRigMin;
	ULONG  ulRigMax;
} DRV_MON_PROF_T;

static const DRV_MON_PROF_T c_aDrvMonProf[2] =
{
	{
		(USHORT)IR_MON_S0_INDEX, (UCHAR)IR_MON_S0_SUBINDEX,
		(ULONG)IR_MON_S0_VAL_MIN, (ULONG)IR_MON_S0_VAL_MAX,
		(USHORT)IR_MON_S0_RIG_INDEX, (UCHAR)IR_MON_S0_RIG_SUBINDEX,
		(ULONG)IR_MON_S0_RIG_VAL_MIN, (ULONG)IR_MON_S0_RIG_VAL_MAX
	},
	{
		(USHORT)IR_MON_S1_INDEX, (UCHAR)IR_MON_S1_SUBINDEX,
		(ULONG)IR_MON_S1_VAL_MIN, (ULONG)IR_MON_S1_VAL_MAX,
		(USHORT)IR_MON_S1_RIG_INDEX, (UCHAR)IR_MON_S1_RIG_SUBINDEX,
		(ULONG)IR_MON_S1_RIG_VAL_MIN, (ULONG)IR_MON_S1_RIG_VAL_MAX
	}
};
#endif

// 下发电子齿轮比 6091:01h (Motor_revolutions) / 6091:02h (Shaft_revolutions)
// 必须与该伺服 Params 一致, 否则 [rpm] 换算与高速时的 60FFh/606Ch 都会出错
// @param s 该伺服
static void ApplyGearRatioOutputs(ServoIO* s)
{
	if (s == NULL) {
		return;
	}
	// 0 非法
	ULONG gearNum = s->Params.GearNum;
	ULONG gearDen = s->Params.GearDen;
	if (gearNum == 0) gearNum = 1;
	if (gearDen == 0) gearDen = 1;
	s->Outputs->Motor_revolutions = gearNum;
	s->Outputs->Shaft_revolutions = gearDen;
}

///////////////////////////////////////////////////////////////////////////////
// CWASR_TC
///////////////////////////////////////////////////////////////////////////////

///////////////////////////////////////////////////////////////////////////////
// Collection of interfaces implemented by module CWASR_TC
BEGIN_INTERFACE_MAP(CWASR_TC)
	INTERFACE_ENTRY_ITCOMOBJECT()
	INTERFACE_ENTRY(IID_ITcADI, ITcADI)
	INTERFACE_ENTRY(IID_ITcWatchSource, ITcWatchSource)
///<AutoGeneratedContent id="InterfaceMap">
	INTERFACE_ENTRY(IID_ITcCyclic, ITcCyclic)
///</AutoGeneratedContent>
END_INTERFACE_MAP()

IMPLEMENT_IPERSIST_LIB(CWASR_TC, VID_WASR_TC, CID_WASR_TCCWASR_TC)
IMPLEMENT_ITCOMOBJECT(CWASR_TC)
IMPLEMENT_ITCOMOBJECT_SETSTATE_LOCKOP2(CWASR_TC)
IMPLEMENT_ITCADI(CWASR_TC)
IMPLEMENT_ITCWATCHSOURCE(CWASR_TC)


///////////////////////////////////////////////////////////////////////////////
// Set parameters of CWASR_TC
BEGIN_SETOBJPARA_MAP(CWASR_TC)
	SETOBJPARA_DATAAREA_MAP()
///<AutoGeneratedContent id="SetObjectParameterMap">
	SETOBJPARA_VALUE(PID_TcTraceLevel, m_TraceLevelMax)
	SETOBJPARA_ITFPTR(PID_Ctx_TaskOid, m_spCyclicCaller)
///</AutoGeneratedContent>
END_SETOBJPARA_MAP()

///////////////////////////////////////////////////////////////////////////////
// Get parameters of CWASR_TC
BEGIN_GETOBJPARA_MAP(CWASR_TC)
	GETOBJPARA_DATAAREA_MAP()
///<AutoGeneratedContent id="GetObjectParameterMap">
	GETOBJPARA_VALUE(PID_TcTraceLevel, m_TraceLevelMax)
	GETOBJPARA_ITFPTR(PID_Ctx_TaskOid, m_spCyclicCaller)
///</AutoGeneratedContent>
END_GETOBJPARA_MAP()

///////////////////////////////////////////////////////////////////////////////
// Get watch entries of CWASR_TC
BEGIN_OBJPARAWATCH_MAP(CWASR_TC)
	OBJPARAWATCH_DATAAREA_MAP()
///<AutoGeneratedContent id="ObjectParameterWatchMap">
///</AutoGeneratedContent>
END_OBJPARAWATCH_MAP()

///////////////////////////////////////////////////////////////////////////////
// Get data area members of CWASR_TC
BEGIN_OBJDATAAREA_MAP(CWASR_TC)
///<AutoGeneratedContent id="ObjectDataAreaMap">
	OBJDATAAREA_VALUE(ADI_WASR_TCInputs, m_Inputs)
	OBJDATAAREA_VALUE(ADI_WASR_TCOutputs, m_Outputs)
	OBJDATAAREA_VALUE(ADI_WASR_TCServos, m_Servos)
	OBJDATAAREA_VALUE(ADI_WASR_TCStatus, m_Status)
///</AutoGeneratedContent>
END_OBJDATAAREA_MAP()


///////////////////////////////////////////////////////////////////////////////
CWASR_TC::CWASR_TC()
	: m_Trace(m_TraceLevelMax, m_spSrv)
	, m_counter(0)
{
///<AutoGeneratedContent id="MemberInitialization">
	m_TraceLevelMax = tlAlways;
	memset(&m_Inputs, 0, sizeof(m_Inputs));
	memset(&m_Outputs, 0, sizeof(m_Outputs));
	memset(&m_Servos, 0, sizeof(m_Servos));
	memset(&m_Status, 0, sizeof(m_Status));
///</AutoGeneratedContent>

	// ServoIO 的 Inputs/Outputs 指针绑定到模块数据区 (12 个槽位全绑)
	m_Servos.Servo0.Inputs  = &m_Inputs.Servo0;
	m_Servos.Servo0.Outputs = &m_Outputs.Servo0;
	m_Servos.Servo1.Inputs  = &m_Inputs.Servo1;
	m_Servos.Servo1.Outputs = &m_Outputs.Servo1;
	m_Servos.Servo2.Inputs  = &m_Inputs.Servo2;
	m_Servos.Servo2.Outputs = &m_Outputs.Servo2;
	m_Servos.Servo3.Inputs  = &m_Inputs.Servo3;
	m_Servos.Servo3.Outputs = &m_Outputs.Servo3;
	m_Servos.Servo4.Inputs  = &m_Inputs.Servo4;
	m_Servos.Servo4.Outputs = &m_Outputs.Servo4;
	m_Servos.Servo5.Inputs  = &m_Inputs.Servo5;
	m_Servos.Servo5.Outputs = &m_Outputs.Servo5;
	m_Servos.Servo6.Inputs  = &m_Inputs.Servo6;
	m_Servos.Servo6.Outputs = &m_Outputs.Servo6;
	m_Servos.Servo7.Inputs  = &m_Inputs.Servo7;
	m_Servos.Servo7.Outputs = &m_Outputs.Servo7;
	m_Servos.Servo8.Inputs  = &m_Inputs.Servo8;
	m_Servos.Servo8.Outputs = &m_Outputs.Servo8;
	m_Servos.Servo9.Inputs  = &m_Inputs.Servo9;
	m_Servos.Servo9.Outputs = &m_Outputs.Servo9;
	m_Servos.Servo10.Inputs  = &m_Inputs.Servo10;
	m_Servos.Servo10.Outputs = &m_Outputs.Servo10;
	m_Servos.Servo11.Inputs  = &m_Inputs.Servo11;
	m_Servos.Servo11.Outputs = &m_Outputs.Servo11;

	m_apServo[0] = &m_Servos.Servo0;
	m_apServo[1] = &m_Servos.Servo1;
	m_apServo[2] = &m_Servos.Servo2;
	m_apServo[3] = &m_Servos.Servo3;
	m_apServo[4] = &m_Servos.Servo4;
	m_apServo[5] = &m_Servos.Servo5;
	m_apServo[6] = &m_Servos.Servo6;
	m_apServo[7] = &m_Servos.Servo7;
	m_apServo[8] = &m_Servos.Servo8;
	m_apServo[9] = &m_Servos.Servo9;
	m_apServo[10] = &m_Servos.Servo10;
	m_apServo[11] = &m_Servos.Servo11;

	// 默认 17 位编码器 + 齿轮比 1:1, InitControl 按实际 Params 重算
	m_speedScale = 4.577637e-4f;
	for (int i = 0; i < SITE_SLOT_MAX; i++) {
		m_speedScaleServo[i] = 4.577637e-4f;
		m_aucRole[i]         = SLOT_ROLE_NONE;
		m_aucMotor[i]        = MOTOR_WE130M_17B;
		m_aucMon[i]          = SLOT_MON_WECON;
		m_aulSlaveAddr[i]    = 1001UL + (ULONG)i;
		m_aucCia402Step[i]   = 0;
		// 驱动器监视: 都还没有在飞请求 / 读回值
		m_drvMonRatioReq[i]  = 0;
		m_drvMonRigReq[i]    = 0;
		m_drvMonRatio[i]     = 0;
		m_drvMonRig[i]       = 0;
		m_drvMonRatioGot[i]  = FALSE;
		m_drvMonRigGot[i]    = FALSE;
	}
	for (int i = 0; i < SITE_AXIS_MAX; i++) {
		m_apDrive[i]         = NULL;
		m_apLoad[i]          = NULL;
		m_afActPosUnits[i]   = 0.0;
		m_u32ActPosPrev[i]   = 0;      // 位置 unwrap 基准（首拍由第一次采样建立）
		m_dActPosAccum[i]    = 0.0;
		m_abOpDrive[i]       = false;
		m_abOpLoad[i]        = false;
	}
	m_nDriveAxisCount = 0;
	m_nLoadAxisCount  = 0;
	m_nAppliedProfile = -1;

	// 默认 125us, 首周期按任务周期重算
	m_dtSec = 0.000125f;
	m_prevEnable = 0;
	m_bPrevOpDrive = false;

	// LMS 自动学速度前馈增益: 使能边沿检测初值 (构造即"未使能")
	m_bFeedVelAdaptWasOn = false;
	m_nFeedVelAdaptPrevState = 0;

	// 主轴编码器: 未绑定（只有 profile 4 才会在 ApplySiteProfile 里绑上）
	m_pMasterServo = NULL;
	m_fMasterVelCmdUnit = 0.0;
	// 转矩 LMS: 使能边沿检测初值
	m_bFeedTorAdaptWasOn = false;
	m_nFeedTorAdaptPrevState = 0;
	m_nFeedTorSatDropPrev = 0;
	// ILC 迭代学习: 状态边沿检测初值 + 把相位表注入凸轮序列器
	// （单向依赖: FeedSequencer 只经 getCorrectionMm 查表, 不认识 ILC 内部）
	m_nFeedIlcPrevState = 0;
	m_testSeq.feedSeq.setIlc(&m_feedIlc);

	// CoE SDO 工具: 只挂日志, 不建 ADS 端口 (第一次真正读写时才建)
	m_coeSdo.SetTrace(&m_Trace);

	// 驱动器监视: 计时清零
	m_drvMonTick = 0;

	// 绝对位置清零: 状态机回 IDLE, 无待办, 无在飞请求
	m_zeroState     = 0;
	m_zeroPending   = 0;
	m_zeroSafeCnt   = 0;
	m_zeroTimer     = 0;
	m_zeroRetryWait = 0;
	m_zeroAxisOk    = 0;
	m_zeroCount     = 0;
	for (int i = 0; i < SITE_AXIS_MAX; i++) {
		m_zeroWriteReq[i] = 0;
		m_zeroReadReq[i]  = 0;
	}

	// 模块级默认值: 站点形态 + 实验类型
	// (2026-11-27 机台档默认值: profile 4 = 4驱动轴+主轴编码器; 台架切别的再改)
	m_Status.SiteProfile    = SITE_PROFILE_VD5E_ONLY;
	ApplySiteProfile(m_Status.SiteProfile);
	m_Status.ExperimentType = ExperimentType_FeedCamTest;
	// 驱动侧默认 CSV(9)
	m_Status.Driver_Modes_of_operation = 9;
	// 机台档默认（2026-11-27）：
	//   AutoStopCycles=50 → 跑 50 整圈自动停（兼周期性清零窗口，配合 LMS 收敛圈数）
	//   bAutoVelFfGain=1  → LMS 上电即学（种子: VelFfGain=0 → 用当前生效增益起步）
	m_Status.AutoStopCycles  = 50;
	m_Status.bAutoVelFfGain  = 1;
	// 减速段 α 项折扣（2026-12-08 默认 1.0 = 不打折）：给非零初值，避免
	// bLiveTuning=1 时数据区初值 0 把减速段补偿悄悄关掉（0 = 完全不补，
	// 现场会误判成"没效果"）。要按摩擦不对称打折时再往下调（0.85/0.7）。
	m_Status.DecelScale      = 1.0f;
	// 前馈增益回显对齐编译初值（2026-12-09）：
	//   bLiveTuning=0 时 Status 不刷 g_cfgFeed，实际用的是 FeedSequencer.cpp 里的
	//   编译初值（VelFfGain=1.0 / TorFfGain=0.7）。如果 Status 初值留 0，
	//   现场看到 TorFfGain=0 会以为"转矩前馈是关的"，而实际在跑 0.7 —— 这种
	//   "显示值和生效值不一致"最容易让人把正常现象当故障查。
	//   这里只对齐回显，不改行为：bLiveTuning=0 时依然不覆盖 g_cfgFeed。
	m_Status.VelFfGain       = 1.0f;
	m_Status.TorFfGain       = 0.7f;
	// bLiveTuning 上升沿检测初值
	m_prevLiveTuning = 0;
	// Sig* 初值在第一次 CycleUpdate 按 ExperimentType 写入
	m_lastExperimentType = -1;
	m_Status.SigFreq     = 0.0f;
	m_Status.SigAmp      = 0.0f;
	m_Status.SigOffset   = 0.0f; 0.0f;
}

///////////////////////////////////////////////////////////////////////////////
CWASR_TC::~CWASR_TC()
{
}


///////////////////////////////////////////////////////////////////////////////
// State Transitions
///////////////////////////////////////////////////////////////////////////////
IMPLEMENT_ITCOMOBJECT_SETOBJSTATE_IP_PI(CWASR_TC)

///////////////////////////////////////////////////////////////////////////////
// PREOP → SAFEOP
HRESULT CWASR_TC::SetObjStatePS(PTComInitDataHdr pInitData)
{
	// 数据区: Inputs(0) / Outputs(1) / Servos(2) / Status(3)
	m_Trace.Log(tlVerbose, FENTERA_STR());
	HRESULT hr = S_OK;
	IMPLEMENT_ITCOMOBJECT_EVALUATE_INITDATA(pInitData);

	// CoE SDO 工具: 这里只把 TCom 服务器指针交给它, 不建 ADS 端口。
	// 端口在第一次真正的 SDO 读写之后由 CycleUpdate 的 Poll() 懒建。
	m_coeSdo.SetServer(m_spSrv);

	// 驱动器监视: 重新开始计时 (上一个 OP 周期的在飞请求已在 SP 里清掉)
	m_drvMonTick = 0;
	for (int i = 0; i < SITE_SLOT_MAX; i++) {
		m_drvMonRatioReq[i] = 0;
		m_drvMonRigReq[i]   = 0;
		m_drvMonRatioGot[i] = FALSE;
		m_drvMonRigGot[i]   = FALSE;
	}
	// 绝对位置清零: 重新进 OP 时把状态机与在飞请求全部丢掉
	// (SP 里 CoeSdo::Shutdown 已经把请求表清了, 这里的请求号全是失效的)
	m_zeroState     = 0;
	m_zeroPending   = 0;
	m_zeroSafeCnt   = 0;
	m_zeroTimer     = 0;
	m_zeroRetryWait = 0;
	m_zeroAxisOk    = 0;
	for (int i = 0; i < SITE_AXIS_MAX; i++) {
		m_zeroWriteReq[i] = 0;
		m_zeroReadReq[i]  = 0;
	}
	// 命令位/回显清干净: 避免上一轮残留的 1 在重进 OP 后立刻触发一次清零,
	// 也避免界面上还挂着上一轮的"成功/失败"(m_zeroCount 是累计值, 保留)
	m_Status.Driver_SpdLoop_Kp = 0;
	m_Status.Driver_SpdLoop_Ti = 0;

#if PERF_MON_ENABLE
	// 分段耗时统计: 每次进 OP 重新开始采样（预热期样本在预热结束时丢弃）
	PerfInit();
#endif
	// 重新进入 OP 时按当前 ExperimentType 再写一次 Sig* 初值
	m_lastExperimentType = -1;

	// 先按 125us 初始化, 首周期再按实际任务周期重算
	InitControl(m_dtSec);
	m_counter = 0;
	for (int i = 0; i < SITE_SLOT_MAX; i++) {
		m_aucCia402Step[i] = 0;
	}
	m_prevEnable = 0;

	m_Trace.Log(tlVerbose, FLEAVEA_STRV("hr=0x%08x", hr));
	return hr;
}

///////////////////////////////////////////////////////////////////////////////
// 应用站点形态: 12 个槽位的角色/电机/换算一次性重设
// 只能在 Enable = 0 且所有轴回 IDLE 时调用 (换算临界改变会飞车)
// @param ucProfile SITE_PROFILE_xxx
///////////////////////////////////////////////////////////////////////////////
void CWASR_TC::ApplySiteProfile(unsigned char ucProfile)
{
	// 越界取值归一: 界面填错不是"静默回退", 回写实际生效值让现场一眼看出不一致
	// (否则 Status.SiteProfile 停在 7, 行为却是形态 0, 排查时最容易走弯路)
	if (ucProfile >= SITE_PROFILE_COUNT) {
		m_Trace.Log(tlAlways, "WASR_TC: SiteProfile %d out of range, fallback to %d",
		            (int)ucProfile, SITE_PROFILE_LOCAL_1AX);
		ucProfile = SITE_PROFILE_LOCAL_1AX;
		m_Status.SiteProfile = ucProfile;
	}
	const SITE_PROFILE_T* pProfile = SiteProfileGet(ucProfile);

	// Status 里 12 个角色字段的地址 (回写供现场核对)
	unsigned char* apRole[SITE_SLOT_MAX] = {
		&m_Status.AxisRole0, &m_Status.AxisRole1, &m_Status.AxisRole2, &m_Status.AxisRole3,
		&m_Status.AxisRole4, &m_Status.AxisRole5, &m_Status.AxisRole6, &m_Status.AxisRole7,
		&m_Status.AxisRole8, &m_Status.AxisRole9, &m_Status.AxisRole10, &m_Status.AxisRole11
	};

	int nDrive = 0;
	int nLoad  = 0;
	int nFirstDriveSlot = -1;
	for (int i = 0; i < SITE_AXIS_MAX; i++) {
		m_apDrive[i] = NULL;
		m_apLoad[i]  = NULL;
	}
	// 主轴编码器: 先清空, 站点表里有 MASTER 槽位才重新绑定
	m_pMasterServo = NULL;

	for (int i = 0; i < SITE_SLOT_MAX; i++) {
		ServoIO* pServo = m_apServo[i];
		const SITE_SLOT_T* pSlot = &pProfile->aSlot[i];

		// 站点表快照
		m_aucRole[i]      = pSlot->ucRole;
		m_aucMotor[i]     = pSlot->ucMotor;
		m_aucMon[i]       = pSlot->ucMon;
		m_aulSlaveAddr[i] = pSlot->ulSlaveAddr;
		*apRole[i]        = pSlot->ucRole;

		if (pSlot->ucRole == SLOT_ROLE_NONE) {
			// 不接设备: 输出清零, 状态机完全不碰它
			// (未链接的槽位输入恒为 0 -> 6041 = 0, 硬跑状态机会每拍重试使能)
			memset(pServo->Outputs, 0, sizeof(ServoOutputs));
			m_aucCia402Step[i] = 0;
			pServo->Status.SpdCmd          = 0.0f;
			pServo->Status.SpdFb_ServoSend = 0.0f;
			pServo->Status.SpdFb_PcCalc    = 0.0f;
			pServo->Status.TorCmd_PcSend   = 0.0f;
			pServo->Status.TorCmd_ServoRecv= 0.0f;
			pServo->Status.TorFb           = 0.0f;
			continue;
		}

		if (pSlot->ucRole == SLOT_ROLE_MASTER) {
			// 主轴编码器 (2026-11-26): 输出清零(只读输入), 不跑 CiA402,
			// 不进驱动/负载数组, 只绑指针给相位换算用。
			// 相位读的是 6064 原始 counts（MasterEnc 自己换算），
			// 不需要驱动器侧的速度/惯量参数，所以 FillServoParams 也跳过。
			memset(pServo->Outputs, 0, sizeof(ServoOutputs));
			m_aucCia402Step[i] = 0;
			m_pMasterServo = pServo;
			continue;
		}

		// 接了的槽位: 按电机规格填 Params (XAE 数据区仍可覆盖)
		FillServoParams(pServo, pSlot->ucMotor);

		if (pSlot->ucRole == SLOT_ROLE_DRIVE) {
			if (nDrive < SITE_AXIS_MAX) {
				m_apDrive[nDrive++] = pServo;
			}
			if (nFirstDriveSlot < 0) {
				nFirstDriveSlot = i;
			}
		} else {
			if (nLoad < SITE_AXIS_MAX) {
				m_apLoad[nLoad++] = pServo;
			}
		}
	}

	// 兜底: 站点表一个驱动轴都没配 (配错了) -> 退回槽位 0, 否则后面全是空指针
	if (nDrive == 0) {
		m_apDrive[0]  = m_apServo[0];
		m_aucRole[0]  = SLOT_ROLE_DRIVE;
		nDrive        = 1;
		nFirstDriveSlot = 0;
		*apRole[0]    = SLOT_ROLE_DRIVE;
	}

	m_nDriveAxisCount = (uint8_t)nDrive;
	m_nLoadAxisCount  = (uint8_t)nLoad;
	m_Status.AxisCount = m_nDriveAxisCount;

	// 主轴编码器换算参数（2026-11-26）：周期行程跟随工艺配置
	// （fMasterCircum 是凸轮周期的唯一来源，不在这里抄第二份）。
	// 切了真实主轴却没配主轴槽位 = 配置错误，大声报警并回退虚拟主轴。
	{
		MASTER_ENC_CFG_T encCfg;
		encCfg.fCountsPerRev   = MASTER_ENC_COUNTS_PER_REV;
		encCfg.fMmPerRev       = MASTER_ENC_MM_PER_REV;
		encCfg.fCycleLenMm     = g_cfgFeed.fMasterCircum;
		encCfg.fMaxDeltaCounts = MASTER_ENC_MAX_DELTA_CNT;
		m_masterEnc.init(&encCfg);
		if ((MASTER_SRC == MASTER_SRC_ENCODER) && (m_pMasterServo == NULL)) {
			m_Trace.Log(tlAlways,
				"WASR_TC: MASTER_SRC=ENCODER but no master slot in profile %d, "
				"fallback to VIRTUAL master", (int)ucProfile);
		}
	}
	// 兼容旧界面: Driver_Servo_number = 驱动轴0 的槽位号 (只显示, 实际由站点表决定)
	m_Status.Driver_Servo_number = (unsigned char)nFirstDriveSlot;
	m_nAppliedProfile = (int)ucProfile;

	// 送纸工艺参数跟随站点表: 轴数由站点表决定, 每转工艺 mm 取轴0
	// (其余轴的换算由挂载层按各自的电机/减速比单独算, 不走这个标量)
	g_cfgFeed.nAxisCount     = (int)m_nDriveAxisCount;
	g_cfgFeed.fMmPerMotorRev = pProfile->afMmPerMotorRev[0];

	m_Trace.Log(tlAlways, "WASR_TC: site profile %d (%s): %d drive axis, %d load axis",
	            (int)ucProfile, pProfile->pcName, (int)m_nDriveAxisCount, (int)m_nLoadAxisCount);

	InitControl(m_dtSec);
}

///////////////////////////////////////////////////////////////////////////////
// 槽位号 (0..7), 找不到返回 0
// @param apServo 槽位指针表
// @param pServo  目标伺服
// @return 槽位号
///////////////////////////////////////////////////////////////////////////////
static int SlotOfServo(ServoIO* const apServo[SITE_SLOT_MAX], const ServoIO* pServo)
{
	for (int i = 0; i < SITE_SLOT_MAX; i++) {
		if (apServo[i] == pServo) {
			return i;
		}
	}
	return 0;
}

///////////////////////////////////////////////////////////////////////////////
// 初始化控制层 (速度换算 / 实验序列器)
// @param dtSec 控制周期 [s]
///////////////////////////////////////////////////////////////////////////////
void CWASR_TC::InitControl(float dtSec)
{
	m_dtSec = dtSec;

	// 每槽位的 [rpm] ← (指令单位/s) 换算系数
	//   电机轴每转指令单位数 = 编码器每转计数 × 齿轮比分母 / 分子
	for (int i = 0; i < SITE_SLOT_MAX; i++) {
		ServoIO* pServo = m_apServo[i];
		ULONG encCnt = pServo->Params.EncCntPerRev;
		if (encCnt == 0) {
			encCnt = 131072;
		}
		ULONG gearNum = pServo->Params.GearNum;
		ULONG gearDen = pServo->Params.GearDen;
		if (gearNum == 0) gearNum = 1;
		if (gearDen == 0) gearDen = 1;
		float unitsPerRev = (float)encCnt * (float)gearDen / (float)gearNum;
		if (unitsPerRev < 1.0f) unitsPerRev = 1.0f;
		m_speedScaleServo[i] = 60.0f / unitsPerRev;
		// 位置差分测速: wrap modulus = 每转指令单位数,
		// gain = (指令单位/拍) → rpm = 60 / (每转指令单位数 × dtSec)
		m_encFilter[i].Init(0, (LONG)unitsPerRev, m_speedScaleServo[i] / m_dtSec);
	}

	// 驱动轴0 的换算系数 (CSV 速度指令 / 606Ch 反馈 / 惯量折算)
	ServoIO* pDrive0 = m_apDrive[0];
	int nSlot0 = (pDrive0 != NULL) ? SlotOfServo(m_apServo, pDrive0) : 0;
	if (pDrive0 == NULL) {
		pDrive0 = m_apServo[0];
		nSlot0  = 0;
	}
	m_speedScale = m_speedScaleServo[nSlot0];

	// 实验序列器: 总惯量 = 转子惯量 × (1 + 惯量比/100), 供转矩扫频速度环折算
	// (先 Init: 它会把 feedMmToUnit 清 0, 所以下面再写换算, 顺序不能反)
	float iner = pDrive0->Params.InertiaBase;
	if (iner <= 0.0f) {
		iner = 1.0e-5f;
	}
	float ratio = (float)m_Status.Driver_Inertia_ratio;
	float totalIner = iner * (1.0f + ratio / 100.0f);
	m_testSeq.Init(m_dtSec, totalIner, pDrive0->Params.RatedTorque, (float)WASR_TC_TORLIM);

	// 各驱动轴 mm→指令单位 = 每转指令单位数 / 电机每转工艺 mm
	// 轴电机不同时各自不同 (以前用一个标量, 4 轴混机型会算错且不报错)
	// 这是 feedMmToUnit 的唯一写入点: 换机型/换辊只改站点表, 换算跟着走
	const SITE_PROFILE_T* pProfile = SiteProfileGet((unsigned char)m_nAppliedProfile);
	double afMmToUnit[SITE_AXIS_MAX] = {0.0, 0.0, 0.0, 0.0};
	for (int a = 0; a < SITE_AXIS_MAX; a++) {
		ServoIO* pServo = m_apDrive[a];
		if (pServo == NULL) {
			m_testSeq.feedMmToUnit[a] = 0.0;   // 未接的轴: 0 = 该轴不下发位置
			m_testSeq.feedFfDir[a]    = 1.0;   // 前馈方向归正（该轴不输出，仅保持干净）
			// 转矩前馈基准也清掉：换形态后这个轴可能原本挂着电机，
			// 留着旧惯量会让 feedTorFf 算出一个没人用的非零值（不致命，但会误导波形）
			m_testSeq.SetTorFfAxis(a, 0.0, 0.0, 0.0, (double)WASR_TC_TORFF_LIM);
			continue;
		}
		int nSlot = SlotOfServo(m_apServo, pServo);
		double fUnitsPerRev = 60.0 / (double)m_speedScaleServo[nSlot];
		double fMmPerRev = pProfile->afMmPerMotorRev[a];
		double fMmToUnit = (fMmPerRev > 0.0) ? (fUnitsPerRev / fMmPerRev) : 0.0;
		m_testSeq.feedMmToUnit[a] = fMmToUnit;
		afMmToUnit[a]             = fMmToUnit;
		// 前馈方向（2026-12-07 机械反转轴）：只乘 60B1/60B2，不动位置通道。
		// 非法值（非 ±1）按正转兜底，宁可不翻也不能乱翻。
		{
			double fDir = pProfile->afFfDir[a];
			m_testSeq.feedFfDir[a] = (fDir < 0.0) ? -1.0 : 1.0;
		}

		// ---- 方案 C：转矩前馈基准（只给电机自身参数，R 由 Update 每拍现取）----
		// 这里只做"机械属性 → 序列器"的搬运，公式在 SpeedTestSequencer::Update 里，
		// 保持单一实现点：改转矩前馈算法不用来这里找第二处。
		m_testSeq.SetTorFfAxis(a, fMmPerRev,
		                       (double)pServo->Params.InertiaBase,
		                       (double)pServo->Params.RatedTorque,
		                       (double)WASR_TC_TORFF_LIM);

		if (fMmToUnit <= 0.0) {
			// 站点表 afMmPerMotorRev 填了 0/负值: 该轴不会动, 得报出来
			m_Trace.Log(tlAlways, "WASR_TC: axis %d mmPerRev=%g invalid, mm->unit disabled",
			            a, fMmPerRev);
		}
	}
	// 换算量回读上 ADS: 轴号 -> AxisN MmToUnit / AxisN Slot, 现场核对用
	double* apMmToUnit[SITE_AXIS_MAX] = {
		&m_Status.Axis0MmToUnit, &m_Status.Axis1MmToUnit,
		&m_Status.Axis2MmToUnit, &m_Status.Axis3MmToUnit
	};
	unsigned char* apSlot[SITE_AXIS_MAX] = {
		&m_Status.Axis0Slot, &m_Status.Axis1Slot,
		&m_Status.Axis2Slot, &m_Status.Axis3Slot
	};
	for (int a = 0; a < SITE_AXIS_MAX; a++) {
		*apMmToUnit[a] = afMmToUnit[a];
		*apSlot[a] = (m_apDrive[a] != NULL)
		             ? (unsigned char)SlotOfServo(m_apServo, m_apDrive[a]) : 0;
	}
}

///////////////////////////////////////////////////////////////////////////////
// 驱动器监视: 每 IR_MON_PERIOD_MS 读一次各槽位伺服的惯量比与刚性等级
//
// 对象 (原始值, 口径由站点表 SLOT_MON_xxx 决定):
//   维控 VD5L / VD3E  0x2003:01 惯量比 (0.01, 100..10000) / 0x2003:02 刚性 (0..31)
//   汇川 SV680N/SV630N 0x2008:10 惯量比 (0.01, 0..12000)  / 0x2009:02 刚性 (0..41)
// 只读不写: SDO upload 不磨损 EEPROM。角色 NONE 的槽位不读 (没设备只会超时)。
// 驱动轴0 的值由 CycleUpdate 镜像到 Status.Driver_*。
// 每槽位每个对象最多一个在飞请求 (超时没回来也不叠加)。
///////////////////////////////////////////////////////////////////////////////
void CWASR_TC::DriverMonitorRun()
{
#if IR_MON_ENABLE
	float periodF;
	ULONG period;
	int   i;

	// 监视周期 [ms] → 控制周期数 (四舍五入, 至少 1 拍)
	periodF = ((float)IR_MON_PERIOD_MS * 0.001f) / m_dtSec;
	period = (periodF >= 1.0f) ? (ULONG)(periodF + 0.5f) : 1UL;

	m_drvMonTick++;
	if (m_drvMonTick < period) {
		return;
	}
	m_drvMonTick = 0;

	for (i = 0; i < SITE_SLOT_MAX; i++) {
		// 没接设备的槽位不读 (只会白白超时, 还占请求表)
		if (m_aucRole[i] == SLOT_ROLE_NONE) {
			continue;
		}
		// 该槽位的监视口径 (维控 / 汇川)
		const DRV_MON_PROF_T* pProf = &c_aDrvMonProf[(m_aucMon[i] == SLOT_MON_INOVANCE) ? 1 : 0];
		USHORT iIdx = pProf->usRatioIdx;
		UCHAR  iSub = pProf->ucRatioSub;
		ULONG  iMin = pProf->ulRatioMin;
		ULONG  iMax = pProf->ulRatioMax;
		USHORT rIdx = pProf->usRigIdx;
		UCHAR  rSub = pProf->ucRigSub;
		ULONG  rMin = pProf->ulRigMin;
		ULONG  rMax = pProf->ulRigMax;

		// 1) 收惯量比结果 (没完成就等, 不叠加新请求)
		if (m_drvMonRatioReq[i] != 0) {
			CoeSdoResult r;
			if (m_coeSdo.GetResult(m_drvMonRatioReq[i], &r)) {
				m_drvMonRatioReq[i] = 0;
				if (r.Status == COE_SDO_OK) {
					if (r.Value >= iMin && r.Value <= iMax) {
						// 原始值 = 惯量比 [%] (单位 0.01)
						m_drvMonRatio[i] = (USHORT)r.Value;
						if (!m_drvMonRatioGot[i]) {
							m_drvMonRatioGot[i] = TRUE;
							m_Trace.Log(tlAlways,
								"WASR_TC: driver monitor Servo%d inertia ratio = %.2f%% (0x%04X:%02X)",
								i, (double)m_drvMonRatio[i], (unsigned)iIdx, (unsigned)iSub);
						}
					} else {
						m_Trace.Log(tlVerbose,
							"WASR_TC: driver monitor Servo%d inertia raw %u out of %u..%u, keep old",
							i, (unsigned)r.Value, (unsigned)iMin, (unsigned)iMax);
					}
				}
			}
		}

		// 2) 收刚性等级结果
		if (m_drvMonRigReq[i] != 0) {
			CoeSdoResult r;
			if (m_coeSdo.GetResult(m_drvMonRigReq[i], &r)) {
				m_drvMonRigReq[i] = 0;
				if (r.Status == COE_SDO_OK) {
					if (r.Value >= rMin && r.Value <= rMax) {
						m_drvMonRig[i] = (USHORT)r.Value;
						if (!m_drvMonRigGot[i]) {
							m_drvMonRigGot[i] = TRUE;
							m_Trace.Log(tlAlways,
								"WASR_TC: driver monitor Servo%d rigidity level = %u (0x%04X:%02X)",
								i, (unsigned)m_drvMonRig[i], (unsigned)rIdx, (unsigned)rSub);
						}
					} else {
						m_Trace.Log(tlVerbose,
							"WASR_TC: driver monitor Servo%d rigidity raw %u out of %u..%u, keep old",
							i, (unsigned)r.Value, (unsigned)rMin, (unsigned)rMax);
					}
				}
			}
		}

		// 3) 没有在飞请求就发下一次读 (地址来自站点表, 与本槽位对应)
		//    清零进行中不再叠加新请求: SDO 请求槽一共 8 个, 清零每轴占一条 (最多 4 条),
		//    监视每轮也是最多 8 条, 同时发会把表挤满 (AllocSlotLocked 会回收 DONE 槽)。
		//    已在飞的结果照常收 (上面 1) / 2) 不受影响), 只是暂停发新的。
		if (m_zeroState == 0) {
			if (m_drvMonRatioReq[i] == 0) {
				m_drvMonRatioReq[i] = m_coeSdo.ReadAddr(m_aulSlaveAddr[i], iIdx, iSub, 2);
			}
			if (m_drvMonRigReq[i] == 0) {
				m_drvMonRigReq[i] = m_coeSdo.ReadAddr(m_aulSlaveAddr[i], rIdx, rSub, 2);
			}
		}
	}
#endif
}

///////////////////////////////////////////////////////////////////////////////
// 绝对位置自动清零 (维控 VD5E P10-06 AbsEncRst, 0x200A:06)
//
// 为什么要有 (2026-11-23/24 实机踩坑的根治手段):
//   607Ah / 6064h 都是 int32, 23bit 编码器一圈 8388608 counts, 位置空间 =
//   2^31 / 8388608 = 正好 256 转 = 50009 mm 送纸。30 m/min 连续跑约 100 s 用完,
//   越界后 PosToLong 会把目标位置钳住 → 电机一步不动 / 转矩只有 1% / 驱动器不报错。
//   抬上限只是拖延 (最多多跑 1.1 m), 根治只能把驱动器的多圈计数清掉。
//
// 为什么必须"未使能"才做:
//   写 1 是"立即生效", 6064 瞬间从 2e9 跳到 0。若驱动器还在 Operation Enabled,
//   607A 仍是旧的大位置, 它看到目标领先 2e9 counts(≈47 km) 就会以最大加速度去追,
//   等同飞车。未使能时 607A 根本不执行; 而且送纸凸轮的冻结分支每拍把 posCmdOut
//   贴回 6064 (SpeedTestSequencer 里那段), 位置跳变被自动吸收, 使能后无残余偏差。
//
// 触发:
//   自动 = 任一驱动轴 |6064| >= ABS_ZERO_POS_UNIT → 挂 pending, 等停机窗口执行
//          (运行中只记标志不动作, 那时驱动器使能着)
//   手动 = ADS 把 Status.Driver_SpdLoop_Kp 写 1 (取走后清 0, 不受冷却限制)
// 回显:
//   Status.Driver_SpdLoop_Ti = 0 空闲 / 1 执行中 / 2 成功 / 3 失败 / 4 已判定待停机
//
// ⚠ P10-06 不存储、写完自动回 0 → 不磨损 EEPROM, 可以反复清;
//   但清零会抹掉编码器多圈计数, 装到机台上必须重新做机械原点回归。
///////////////////////////////////////////////////////////////////////////////
void CWASR_TC::AbsPosZeroRun()
{
#if ABS_ZERO_ENABLE
	int  a;
	bool bSafe;

	// 失败冷却计时 (只有自动触发受它限制)
	if (m_zeroRetryWait > 0) {
		m_zeroRetryWait--;
	}

	// ---- 手动命令: Kp 写 1 请求一次 ----
	// 取走后清 0, 现场看 Ti 就知道结果; 手动命令不受冷却限制 (调试要用)
	if (m_Status.Driver_SpdLoop_Kp == 1) {
		m_zeroPending   = 1;
		m_zeroRetryWait = 0;
		m_Status.Driver_SpdLoop_Kp = 0;
		m_Trace.Log(tlAlways, "WASR_TC: abs pos zero requested by user");
	}

	// ---- 安全条件: Enable=0 且所有已挂载驱动轴都不在 Operation Enabled ----
	// 必须连续满足 ABS_ZERO_SAFE_CYCLES 拍: Enable 刚清的那几十毫秒里
	// CiA402 还要从 0F 走到 06, m_abOpDrive 仍为真, 不去抖就会清在使能态。
	bSafe = (m_Status.Enable == 0);
	if (bSafe) {
		for (a = 0; a < SITE_AXIS_MAX; a++) {
			if (m_apDrive[a] != NULL && m_abOpDrive[a]) {
				bSafe = false;
				break;
			}
		}
	}
	if (!bSafe) {
		m_zeroSafeCnt = 0;
	} else if (m_zeroSafeCnt < ABS_ZERO_SAFE_CYCLES) {
		m_zeroSafeCnt++;
	}

	// ---- 自动触发: 位置接近 int32 上限就挂 pending, 等停机窗口 ----
	// 注意这里只记标志, 不清零: 此刻驱动器多半还使能着, 清了就是飞车。
	// ★ 2026-12-02 位置自然回绕下必须关掉：m_afActPosUnits 是 unwrap 后的单调值，
	//   跑一轮扫频就到 2e11 级，远超阈值 → 每拍挂 pending → 停机窗口一到就自动清零，
	//   "不清零一直跑"直接失效。回绕模式下位置不再需要清（607A 合法翻负）。
	//   手动清零（下面 Kp 写 1）保留，换驱动器/换固件后还要用它。
#if (FEED_POS_WRAP_ENABLE == 0)
	if ((m_zeroState == 0) && (m_zeroPending == 0) && (m_zeroRetryWait == 0)) {
		for (a = 0; a < SITE_AXIS_MAX; a++) {
			double v;
			if (m_apDrive[a] == NULL) {
				continue;
			}
			// 不引 math.h: 位置只可能正负两种, 直接翻符号
			v = m_afActPosUnits[a];
			if (v < 0.0) {
				v = -v;
			}
			if (v >= ABS_ZERO_POS_UNIT) {
				m_zeroPending = 1;
				m_Trace.Log(tlAlways,
					"WASR_TC: axis %d abs pos %.0f near int32 limit -> zero pending (wait Enable=0)",
					a, m_afActPosUnits[a]);
				break;
			}
		}
	}
#endif

	switch (m_zeroState) {

	// ---------------------------------------------------------------- IDLE
	case 0:
		if (m_zeroPending == 0) {
			break;
		}
		if (m_zeroSafeCnt < ABS_ZERO_SAFE_CYCLES) {
			m_Status.Driver_SpdLoop_Ti = 4;      // 已判定要清, 还在等停机
			break;
		}
		{
			int nSent = 0;
			m_zeroAxisOk = 0;
			for (a = 0; a < SITE_AXIS_MAX; a++) {
				m_zeroWriteReq[a] = 0;
				m_zeroReadReq[a]  = 0;
				if (m_apDrive[a] == NULL) {
					continue;
				}
				// 地址走站点表, 与 DriverMonitorRun 同一套 (profile 3 = 1001~1004)
				m_zeroWriteReq[a] = m_coeSdo.WriteAddr(
					m_aulSlaveAddr[SlotOfServo(m_apServo, m_apDrive[a])],
					ABS_ZERO_INDEX, ABS_ZERO_SUBINDEX, ABS_ZERO_CMD_CLEAR, 2);
				if (m_zeroWriteReq[a] != 0) {
					nSent++;
				}
			}
			if (nSent == 0) {
				// 一条都没发出去 (请求表满 / 地址非法): 保持 pending, 下一拍再试
				m_Status.Driver_SpdLoop_Ti = 1;
				break;
			}
			m_zeroTimer = 0;
			m_zeroState = 1;
			m_Status.Driver_SpdLoop_Ti = 1;
			m_Trace.Log(tlAlways,
				"WASR_TC: abs pos zero start, %d/%d axis write sent (P10-06=1)",
				nSent, (int)m_nDriveAxisCount);
		}
		break;

	// ---------------------------------------------------------------- SEND
	case 1:
		{
			bool bAllDone = true;
			bool bAnyFail = false;
			for (a = 0; a < SITE_AXIS_MAX; a++) {
				CoeSdoResult r;
				if (m_zeroWriteReq[a] == 0) {
					continue;
				}
				if (!m_coeSdo.GetResult(m_zeroWriteReq[a], &r)) {
					bAllDone = false;             // 还在等 (CoeSdo 内部 3 s 超时兜底)
					continue;
				}
				m_zeroWriteReq[a] = 0;
				if (r.Status == COE_SDO_OK) {
					m_zeroAxisOk |= (uint8_t)(1u << a);
				} else {
					bAnyFail = true;
					m_Trace.Log(tlAlways,
						"WASR_TC: abs pos zero axis %d write FAILED, status=%d ads=0x%08X",
						a, (int)r.Status, (unsigned)r.AdsResult);
				}
			}
			if (!bAllDone) {
				break;
			}
			if (bAnyFail) {
				m_zeroState = 6;
				break;
			}
			m_zeroTimer = 0;
			m_zeroState = 2;
		}
		break;

	// ---------------------------------------------------------------- SETTLE
	// 写完不立刻读: 驱动器内部改编码器计数有延迟, 读早了会误判失败
	case 2:
		if (m_zeroTimer < ABS_ZERO_SETTLE_CYCLES) {
			m_zeroTimer++;
			break;
		}
		{
			int nSent = 0;
			for (a = 0; a < SITE_AXIS_MAX; a++) {
				m_zeroReadReq[a] = 0;
				if ((m_zeroAxisOk & (uint8_t)(1u << a)) == 0) {
					continue;
				}
				m_zeroReadReq[a] = m_coeSdo.ReadAddr(
					m_aulSlaveAddr[SlotOfServo(m_apServo, m_apDrive[a])],
					ABS_ZERO_POS_INDEX, 0x00, 4);
				if (m_zeroReadReq[a] != 0) {
					nSent++;
				}
			}
			if (nSent > 0) {
				m_zeroTimer = 0;
				m_zeroState = 3;
			}
			// nSent == 0: 留在 SETTLE, 下一拍再试
		}
		break;

	// ---------------------------------------------------------------- VERIFY
	// "写成功"不等于"清成功", 必须读 6064 确认真的回到 0 附近
	case 3:
		{
			bool bAllDone = true;
			bool bBad     = false;
			for (a = 0; a < SITE_AXIS_MAX; a++) {
				CoeSdoResult r;
				if (m_zeroReadReq[a] == 0) {
					continue;
				}
				if (!m_coeSdo.GetResult(m_zeroReadReq[a], &r)) {
					bAllDone = false;
					continue;
				}
				m_zeroReadReq[a] = 0;
				if (r.Status != COE_SDO_OK) {
					bBad = true;
					m_Trace.Log(tlAlways,
						"WASR_TC: abs pos zero axis %d verify read FAILED, status=%d",
						a, (int)r.Status);
				} else {
					// 6064 是 int32: 按 long 解释位模式 (回绕成负值也认得出来)
					long v = (long)r.Value;
					if ((v > ABS_ZERO_VERIFY_TOL) || (v < -ABS_ZERO_VERIFY_TOL)) {
						bBad = true;
						m_Trace.Log(tlAlways,
							"WASR_TC: abs pos zero axis %d verify FAILED, 6064 = %ld (tol %ld)",
							a, v, (long)ABS_ZERO_VERIFY_TOL);
					}
				}
			}
			if (!bAllDone) {
				break;
			}
			m_zeroState = bBad ? 6 : 5;
		}
		break;

	// ---------------------------------------------------------------- DONE
	case 5:
		m_zeroCount++;
		m_Status.Driver_SpdLoop_Ti = 2;
		m_zeroPending = 0;
		m_zeroSafeCnt = 0;
		m_zeroState   = 0;
		// 6064 被清到 0 了，unwrap 的累计值和基准必须同步归零，
		// 否则下一拍算出差值 -accum（2e11 量级）→ actMm 瞬间 -400 万 mm。
		// 归零后下一拍 dFw/dRw 都是 0，平滑接上。
		for (a = 0; a < SITE_AXIS_MAX; a++) {
			m_u32ActPosPrev[a] = 0;
			m_dActPosAccum[a]  = 0.0;
			m_afActPosUnits[a] = 0.0;
		}
		m_Trace.Log(tlAlways,
			"WASR_TC: abs pos zero OK (total %u), unwrap baselines reset. NOTE: mechanical homing may be required on machine.",
			(unsigned)m_zeroCount);
		break;

	// ---------------------------------------------------------------- FAIL
	default:
		m_Status.Driver_SpdLoop_Ti = 3;
		m_zeroPending   = 0;
		m_zeroSafeCnt   = 0;
		m_zeroState     = 0;
		m_zeroRetryWait = ABS_ZERO_RETRY_COOL;    // 冷却期内不再自动重试
		m_Trace.Log(tlAlways, "WASR_TC: abs pos zero FAILED, auto retry on cool-down");
		break;
	}
#endif
}

#if PERF_MON_ENABLE
///////////////////////////////////////////////////////////////////////////////
// 分段耗时统计: 初始化 / 累加 / 汇总输出（2026-11-30 加，2026-12-01 重排）
// 说明见 WASR_TC.h 里 PerfInit 的注释与 WASR_ControlConfig.h 的 PERF_MON_* 宏。
//
// 测量范围（2026-12-01 起）：只测「可移植算法」——
//   FeedSequencer 内：位置超前 + 速度前馈计算（FEED_PERF_FFCALC）
//   SpeedTestSequencer 内：转矩前馈换算（m_perfTorFfCalc）
//   本层：两个 LMS 的 tick + 它们的状态处理包装（LMSWRAP）
// 不测：凸轮求值 / 相位解缠 / 虚拟主轴 / 状态机 / PDO 输出 ——
//   那些 PLC 原生就有，移植时不用我们的代码，测了反而误导算力评估。
///////////////////////////////////////////////////////////////////////////////
void CWASR_TC::PerfInit()
{
	int i;

	// 100ns 计数：每秒 1e7 个 tick，dUsPerTick = 1e6/1e7 = 0.1 us
	m_dPerfFreq = 1.0e7;

	for (i = 0; i < PERF_SLOT_OWN_CNT; i++) {
		m_aPerfOwn[i].nMin   = 0;
		m_aPerfOwn[i].nMax   = 0;
		m_aPerfOwn[i].nSum   = 0;
		m_aPerfOwn[i].nCount = 0;
		PerfHistClear(m_aPerfOwn[i].nHist);
	}
	m_nPerfWarmup = PERF_MON_WARMUP;
	m_nPerfLogAt  = 0;      // 首次 PerfLog 只登记时刻, 不打日志

	// 注入计时源给纯算法层与机器侧序列器, 并清掉它们的累计
	m_testSeq.feedSeq.setPerfTick(PerfTickNow);
	m_testSeq.feedSeq.resetPerf();
	m_testSeq.setPerfTick(PerfTickNow);
	m_testSeq.resetPerfTorFfCalc();

	m_Trace.Log(tlAlways,
		"PERF: enabled, OsQueryTickCount100Ns (100ns/tick), warmup=%u cycles, log every %u ms",
		(unsigned)PERF_MON_WARMUP, (unsigned)PERF_MON_LOG_MS);
}

void CWASR_TC::PerfAccum(int nSlot, ULONG64 nTick)
{
	PERF_ACC_OWN_T* p;

	if ((nSlot < 0) || (nSlot >= PERF_SLOT_OWN_CNT)) {
		return;
	}
	p = &m_aPerfOwn[nSlot];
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

void CWASR_TC::PerfLog(void)
{
	ULONGLONG tNow;
	ULONG64 tNext;
	double  dUsPerTick;
	double  dFfMin,  dFfAvg,  dFfMax;    // 位置超前+速度前馈计算（FeedSequencer 内）
	double  dTcMin,  dTcAvg,  dTcMax;    // 转矩前馈换算（SpeedTestSequencer 内）
	double  dVelMin, dVelAvg, dVelMax;   // 速度 LMS tick
	double  dTorMin, dTorAvg, dTorMax;   // 转矩 LMS tick
	double  dWrMin,  dWrAvg,  dWrMax;    // LMS 包装层总时长（含两次 tick）
	double  dAwMin,  dAwAvg,  dAwMax;    // 包装本体 = 包装层 − 两次 tick
	double  dFfP,  dTcP,  dVelP,  dTorP,  dWrP,  dAwP;   // p99.9（不受 1ms 抢占污染）
	FEED_PERF_T fs;
	FEED_PERF_T ft;
	ULONG   nBase;

	tNow  = (ULONG64)OsQueryTickCount100Ns();
	tNext = tNow + (ULONG64)((double)PERF_MON_LOG_MS * 0.001 * m_dPerfFreq);

	if (m_nPerfLogAt == 0) {
		m_nPerfLogAt = tNext;
		return;
	}
	if (tNow < m_nPerfLogAt) {
		return;
	}
	m_nPerfLogAt = tNext;

	dUsPerTick = (m_dPerfFreq > 0.0) ? (1.0e6 / m_dPerfFreq) : 0.0;

	m_testSeq.feedSeq.getPerf(FEED_PERF_FFCALC, &fs);
	m_testSeq.getPerfTorFfCalc(&ft);
	nBase = fs.nCount;

	PerfToUs(fs.nMin, fs.nMax, fs.nSum, fs.nCount,
	         dUsPerTick, &dFfMin, &dFfAvg, &dFfMax);
	PerfToUs(ft.nMin, ft.nMax, ft.nSum, ft.nCount,
	         dUsPerTick, &dTcMin, &dTcAvg, &dTcMax);
	PerfToUs(m_aPerfOwn[PERF_SLOT_VELLMS].nMin, m_aPerfOwn[PERF_SLOT_VELLMS].nMax,
	         m_aPerfOwn[PERF_SLOT_VELLMS].nSum, m_aPerfOwn[PERF_SLOT_VELLMS].nCount,
	         dUsPerTick, &dVelMin, &dVelAvg, &dVelMax);
	PerfToUs(m_aPerfOwn[PERF_SLOT_TORLMS].nMin, m_aPerfOwn[PERF_SLOT_TORLMS].nMax,
	         m_aPerfOwn[PERF_SLOT_TORLMS].nSum, m_aPerfOwn[PERF_SLOT_TORLMS].nCount,
	         dUsPerTick, &dTorMin, &dTorAvg, &dTorMax);
	PerfToUs(m_aPerfOwn[PERF_SLOT_LMSWRAP].nMin, m_aPerfOwn[PERF_SLOT_LMSWRAP].nMax,
	         m_aPerfOwn[PERF_SLOT_LMSWRAP].nSum, m_aPerfOwn[PERF_SLOT_LMSWRAP].nCount,
	         dUsPerTick, &dWrMin, &dWrAvg, &dWrMax);

	// 包装本体（状态处理：使能/种子/收敛判断/回显）= 包装层总时长 − 两次 tick。
	// 注意 LMS 的 tick 只在 bAdaptOn && bDataOk 时累积，包装层每拍都累积，
	// 两者样本数不一致时（LMS 关着）包装本体 ≈ 包装层全部 —— 不做减法，直接用。
	if ((m_aPerfOwn[PERF_SLOT_LMSWRAP].nCount > 0) &&
	    (m_aPerfOwn[PERF_SLOT_VELLMS].nCount == m_aPerfOwn[PERF_SLOT_LMSWRAP].nCount) &&
	    (m_aPerfOwn[PERF_SLOT_TORLMS].nCount == m_aPerfOwn[PERF_SLOT_LMSWRAP].nCount)) {
		dAwMin = dWrMin - dVelMin - dTorMin;
		dAwAvg = dWrAvg - dVelAvg - dTorAvg;
		dAwMax = dWrMax - dVelMax - dTorMax;
	} else {
		dAwMin = dWrMin;
		dAwAvg = dWrAvg;
		dAwMax = dWrMax;
	}
	if (dAwMin < 0.0) { dAwMin = 0.0; }
	if (dAwAvg < 0.0) { dAwAvg = 0.0; }
	if (dAwMax < 0.0) { dAwMax = 0.0; }

	// ---- p99.9（2026-12-02）----
	// 为什么不用 max：125 µs 周期下实测 avg 0.10 µs、max 1039 µs，相差 4 个数量级，
	//   那是宿主抢占（1 ms 级 DPC/定时器）打进来的假值，不是算法本体。p99.9 只丢
	//   0.1% 的样本，几次抢占掀不动它，可以直接当验收指标写进报告。
	// 精度：对数桶 12.5% 分辨率，且取桶下边界（偏保守），判断量级足够。
	dFfP  = (double)PerfHistPct(fs.nHist, fs.nCount, 99.9) * dUsPerTick;
	dTcP  = (double)PerfHistPct(ft.nHist, ft.nCount, 99.9) * dUsPerTick;
	dVelP = (double)PerfHistPct(m_aPerfOwn[PERF_SLOT_VELLMS].nHist,
	                            m_aPerfOwn[PERF_SLOT_VELLMS].nCount, 99.9) * dUsPerTick;
	dTorP = (double)PerfHistPct(m_aPerfOwn[PERF_SLOT_TORLMS].nHist,
	                            m_aPerfOwn[PERF_SLOT_TORLMS].nCount, 99.9) * dUsPerTick;
	dWrP  = (double)PerfHistPct(m_aPerfOwn[PERF_SLOT_LMSWRAP].nHist,
	                            m_aPerfOwn[PERF_SLOT_LMSWRAP].nCount, 99.9) * dUsPerTick;
	// 包装本体没有独立直方图（= 包装层 − 两次 tick），p99.9 只能按 avg 之差近似
	dAwP  = dWrP - dVelP - dTorP;
	if (dAwP < 0.0) { dAwP = 0.0; }

	m_Trace.Log(tlAlways, "PERF us  min/avg/p99.9/max  (n=%u)  可移植算法分段",
		(unsigned)nBase);
	m_Trace.Log(tlAlways, "  ffcalc   %7.2f /%7.2f /%7.2f /%8.2f  位置超前+速度前馈计算 x4",
		dFfMin, dFfAvg, dFfP, dFfMax);
	m_Trace.Log(tlAlways, "  torffcalc%7.2f /%7.2f /%7.2f /%8.2f  转矩前馈换算 x4",
		dTcMin, dTcAvg, dTcP, dTcMax);
	m_Trace.Log(tlAlways, "  vellms   %7.2f /%7.2f /%7.2f /%8.2f  速度 LMS",
		dVelMin, dVelAvg, dVelP, dVelMax);
	m_Trace.Log(tlAlways, "  torlms   %7.2f /%7.2f /%7.2f /%8.2f  转矩 LMS",
		dTorMin, dTorAvg, dTorP, dTorMax);
	m_Trace.Log(tlAlways, "  lmswrap  %7.2f /%7.2f /%7.2f /%8.2f  LMS 状态处理包装(本体)",
		dAwMin, dAwAvg, dAwP, dAwMax);
	// 合计的 p99.9 按「各段 p99.9 相加」给（与 max 同口径）：是上界，不是同拍实测
	m_Trace.Log(tlAlways, "  sum      %7.2f /%7.2f /%7.2f /%8.2f  可移植算法合计",
		dFfMin + dTcMin + dVelMin + dTorMin + dAwMin,
		dFfAvg + dTcAvg + dVelAvg + dTorAvg + dAwAvg,
		dFfP + dTcP + dVelP + dTorP + dAwP,
		dFfMax + dTcMax + dVelMax + dTorMax + dAwMax);
	m_Trace.Log(tlAlways, "  budget   %7.2f us per cycle  (max 含 1ms 级宿主抢占, 验收看 p99.9)",
		(double)m_dtSec * 1.0e6);
}
#endif

///////////////////////////////////////////////////////////////////////////////
// 按实验类型写入 SigFreq / SigAmp / SigOffset 初值
// 只在程序启动与用户切换 ExperimentType 时调用; 之后用户可随意调整
// @param type 当前实验类型
///////////////////////////////////////////////////////////////////////////////
void CWASR_TC::ApplyExperimentDefaults(ExperimentType_T type)
{
	// 频率 [Hz]
	float freq = 0.0f;
	// 幅值 (单位随实验)
	float amp = 0.0f;
	// 偏置 (单位随实验)
	float off = 0.0f;

	switch (type) {
	case ExperimentType_StepResponse:
		// 阶跃: 中心速度 ± 幅值 [rpm]
		amp = STEP_TEST_AMP_SPD;
		off = STEP_TEST_BASE_SPD;
		break;

	case ExperimentType_WaveResponse:
		// 定频波形: 基础速度 + 幅值 [rpm], 频率 [Hz]
		freq = WAVE_TEST_FREQ;
		amp  = WAVE_TEST_AMPLITUDE;
		off  = WAVE_TEST_BASE_SPD;
		break;

	case ExperimentType_VelocitySweep:
		// 速度扫频: 频率是回读, 幅值 [rpm] / 基础速度 [rpm]
		amp = SWEEP_TEST_AMPLITUDE;
		off = SWEEP_TEST_BASE_SPD;
		break;

	case ExperimentType_TorqueSweep:
		// 转矩扫频: 频率是回读, 幅值 [0.1% 额定] / 基础速度 [rpm]
		amp = TOR_SWEEP_TEST_AMPLITUDE;
		off = TOR_SWEEP_TEST_BASE_SPD;
		break;

	case ExperimentType_LoadDisturbScan:
		// 负载扫描: 频率/幅度都是回读, 偏置是负载侧基准转矩 [0.1% 额定]
		break;

	case ExperimentType_PosLoopWave:
		// 位置环波形: 原点/幅值 [指令单位], 频率 [Hz]
		freq = POSWAVE_TEST_FREQ;
		amp  = POSWAVE_TEST_AMPLITUDE;
		off  = (float)POSWAVE_TEST_ORIGIN;
		break;

	case ExperimentType_VelocityClosedLoopPRBS:
		// 速度闭环 PRBS: 频率是分析带半宽 [Hz] (带 = 0~2×), 幅值/基础速度 [rpm]
		freq = PRBS_TEST_FREQ;
		amp  = PRBS_TEST_AMPLITUDE;
		off  = PRBS_TEST_BASE_SPD;
		break;

	case ExperimentType_FeedCamTest:
		// 送纸凸轮: SigOffset = 主轴线速度 [m/min], 启停用 Status.bFeedStart (1=送, 0=停)。
		// SigFreq / SigAmp = 虚拟主轴正弦扰动 频率 [Hz] / 幅值 [mm/s 绝对值];
		//   默认 0 = 不加扰动; 只对虚拟主轴有效。
		//   频点表见 DistSweepTable.h（换频率只改那个文件）。
		// ★ 默认不做扫频扰动（2026-12-08 用户要求）：SigAmp = 0 = 纯跑凸轮。
		//   要加正弦扰动时按 FAE 的两个锚点填：
		//     100 m/min + SigAmp = 500 mm/s   (= 30%)
		//     260 m/min + SigAmp = 260 mm/s   (= 6%)
		freq = 0.0f;
		amp  = 0.0f;
		off  = 100.0f;
		break;

	case ExperimentType_Manual:
	default:
		// 不启动实验, 三个量不用
		break;
	}

	m_Status.SigFreq   = freq;
	m_Status.SigAmp    = amp;
	m_Status.SigOffset = off;
}

///////////////////////////////////////////////////////////////////////////////
// SAFEOP → OP
HRESULT CWASR_TC::SetObjStateSO()
{
	m_Trace.Log(tlVerbose, FENTERA_STR());
	HRESULT hr = S_OK;

	hr = FAILED(hr) ? hr : AddModuleToCaller();

	if ( FAILED(hr) )
	{
		RemoveModuleFromCaller();
	}

	m_Trace.Log(tlVerbose, FLEAVEA_STRV("hr=0x%08x", hr));
	return hr;
}

///////////////////////////////////////////////////////////////////////////////
// OP → SAFEOP
HRESULT CWASR_TC::SetObjStateOS()
{
	m_Trace.Log(tlVerbose, FENTERA_STR());

	HRESULT hr = S_OK;

	RemoveModuleFromCaller();

	m_Trace.Log(tlVerbose, FLEAVEA_STRV("hr=0x%08x", hr));
	return hr;
}

///////////////////////////////////////////////////////////////////////////////
// SAFEOP → PREOP
HRESULT CWASR_TC::SetObjStateSP()
{
	HRESULT hr = S_OK;
	m_Trace.Log(tlVerbose, FENTERA_STR());

	// 关闭 CoE SDO 工具的 ADS 端口 (只有真正用过 SDO 时才建过端口)
	m_coeSdo.Shutdown();

	m_Trace.Log(tlVerbose, FLEAVEA_STRV("hr=0x%08x", hr));
	return hr;
}

///<AutoGeneratedContent id="ImplementationOf_ITcCyclic">
HRESULT CWASR_TC::CycleUpdate(ITcTask* ipTask, ITcUnknown* ipCaller, ULONG_PTR context)
{
	m_counter++;

#if PERF_MON_ENABLE
	// 耗时统计预热: 首拍有初始化/缓存冷/分支预测未热, 这些样本会把 min 打低、
	// max 打高, 不具代表性。预热期内照常累加, 预热结束那一拍统一丢掉重来。
	if (m_nPerfWarmup > 0) {
		m_nPerfWarmup--;
		if (m_nPerfWarmup == 0) {
			m_testSeq.feedSeq.resetPerf();
			for (int i = 0; i < PERF_SLOT_OWN_CNT; i++) {
				m_aPerfOwn[i].nMin   = 0;
				m_aPerfOwn[i].nMax   = 0;
				m_aPerfOwn[i].nSum   = 0;
				m_aPerfOwn[i].nCount = 0;
			}
			m_nPerfLogAt = 0;      // 让 PerfLog 重新登记起始时刻
			m_Trace.Log(tlAlways, "PERF: warmup done, sampling started");
		}
	}
#endif

	// CoE SDO 工具: 处理上一拍 ADS 请求的确认 / 超时 / 派发排队请求。
	// 没有提交过读写时这里什么都不做, 也不会建 ADS 端口。
	m_coeSdo.Poll(ipTask);

	// ---- 站点形态切换: 只能在 Enable = 0 且序列器空闲时改 ----
	// 角色/电机/换算一变就整套重设; 运行中改 = 飞车, 所以拒绝并回写实际值
	if ((int)m_Status.SiteProfile != m_nAppliedProfile) {
		if (m_Status.Enable == 0 && m_testSeq.mode == SpeedTestSequencer::IDLE) {
			ApplySiteProfile(m_Status.SiteProfile);
		} else {
			// 拒绝: 把界面上的值改回实际生效的形态 (改不了, 一眼能看出)
			m_Status.SiteProfile = (unsigned char)m_nAppliedProfile;
		}
	}

	// 驱动轴0 与它所在槽位 (站点表保证非空, 这里双保险)
	ServoIO* pDrive0 = m_apDrive[0];
	if (pDrive0 == NULL) {
		pDrive0      = m_apServo[0];
		m_apDrive[0] = pDrive0;
	}
	int nSlot0 = SlotOfServo(m_apServo, pDrive0);

	// 驱动轴0 的惯量比/刚性等级镜像到 Status
	// (必须在下面的 InitControl 之前, 否则换形态后会先用旧值算一次总惯量)
	m_Status.Driver_Inertia_ratio  = m_drvMonRatio[nSlot0];
	m_Status.Driver_Rigidity_level = m_drvMonRig[nSlot0];

	// 首周期: 按实际任务周期初始化 (任务周期运行中不会变, 只查一次)
	if (m_counter == 1) {
		ULONG cycleNS = 0;
		if (SUCCEEDED(ipTask->GetCycleTime(&cycleNS))) {
			float dt = DtSecFromCycleNS(cycleNS);
			if (fabsf(dt - m_dtSec) > 1.0e-9f) {
				InitControl(dt);
			}
		}
	}

	// 各驱动轴实际位置快照 [指令单位] (6064h, 送纸凸轮指令原点/跟随监视)
	// ★ 2026-12-02 位置自然回绕：6064 是 int32，跨 2^31 会翻负。这里 unwrap，
	//   得到单调递增的真实位置。写法与 PLC 侧 CServo::CalcPosOutU32 一致 ——
	//   算正/反两个步长，取较短的那条作为本拍位移。
	//   dFw + dRw 恒等于 2^32，必有一个 ≤ 2^31，所以"取短"永远等于真实方向，
	//   不需要判阈值。单步最多 2.3 万 unit（0.54mm @260m/min），离 2^31 差 5 个数量级。
	//   不做这一步的话，跨边界瞬间 actMm 跳 -10 万 mm：
	//     · 二级阈值 200mm 立刻误跳闸
	//     · 齿轮 feedCmdMm-actMm 全废，录的偏差不能看
	//     · LMS 学到的是跳变而不是工况
	for (int a = 0; a < SITE_AXIS_MAX; a++) {
		if (m_apDrive[a] == NULL) {
			m_afActPosUnits[a] = 0.0;
			m_u32ActPosPrev[a] = 0;
			m_dActPosAccum[a]  = 0.0;
			continue;
		}
		{
			const unsigned int u   = (unsigned int)m_apDrive[a]->Inputs->Position_actual_value;
			const unsigned int dFw = u - m_u32ActPosPrev[a];   // 正向步长（uint32 回绕）
			const unsigned int dRw = m_u32ActPosPrev[a] - u;   // 反向步长
			if (dFw <= dRw) {
				m_dActPosAccum[a] += (double)dFw;
			} else {
				m_dActPosAccum[a] -= (double)dRw;
			}
			m_u32ActPosPrev[a] = u;
			m_afActPosUnits[a] = m_dActPosAccum[a];   // 单调值，永不回头
		}
	}

	// 绝对位置清零 (P10-06): 放在监视之前, 让它先占 SDO 请求槽 ——
	// 本轮一旦进清零流程, 下面的 DriverMonitorRun 会自动停发新请求 (见那里 gate)
	AbsPosZeroRun();

	// 驱动器监视: 周期读各槽位的惯量比/刚性等级 (SDO)
	DriverMonitorRun();

	// ExperimentType 变化 (含启动第一拍): 按该实验的初始宏写 Sig* 初值
	if ((int)m_Status.ExperimentType != m_lastExperimentType) {
		m_lastExperimentType = (int)m_Status.ExperimentType;
		ApplyExperimentDefaults(m_Status.ExperimentType);
	}

	// Enable 上升沿且序列器空闲: 用当前测得的惯量比重新初始化控制层
	// (实验起点才取一次, 运行中不重算, 不会打断正在跑的实验)
	if (m_Status.Enable != 0 && m_prevEnable == 0 &&
	    m_testSeq.mode == SpeedTestSequencer::IDLE) {
		InitControl(m_dtSec);
		// ILC: 重建凸轮后用新的凸轮总长 init（周期相同 → 保留已学的表；
		//   换曲线/周期变了 → 内部自动清表重学）。非送纸凸轮实验时 getMaxCamLen=0，
		//   ILC 的 getCorrectionMm 返回 0，安全不工作。
		m_feedIlc.init(NULL, m_testSeq.feedSeq.getMaxCamLen());
	}

	// 输入: 速度指令 (Manual 时是上位机给的) / 转矩反馈 (驱动轴0)
	float spdCmd = pDrive0->Status.SpdCmd;
	float torFb  = (float)pDrive0->Inputs->Torque_actual_value;

	// 伺服 606Ch 速度反馈 [rpm] (驱动轴0)
	float spdFbServo = (float)pDrive0->Inputs->Velocity_actual_value * m_speedScale;

	// PC 侧速度 [rpm]: 位置实际值 (6064h) 去抖差分, 每槽位一份
	for (int i = 0; i < SITE_SLOT_MAX; i++) {
		m_apServo[i]->Status.SpdFb_PcCalc =
			m_encFilter[i].Update(m_apServo[i]->Inputs->Position_actual_value);
	}

	// 已挂载的驱动轴是否全部 Operation Enabled (这里读的是上一拍 CiA402 的结果,
	// 因为 CiA402_Update 在本函数之后才跑; 差一拍 = 125us, 对冻结判定无影响)
	// 送纸凸轮用它决定"能不能推进指令": 只要有一台没使能就整体冻结,
	// 否则那一台的 607A 会跑到很远, 一使能就以最大加速度去追 (实测差 4 米)
	uint8_t drvAllReady = 1;
	for (int a = 0; a < SITE_AXIS_MAX; a++) {
		if (m_apDrive[a] != NULL && !m_abOpDrive[a]) {
			drvAllReady = 0;
			break;
		}
	}

	// 负载侧使能开关: 每拍从 Status 同步到 g_cfgFeed。
	// 以前硬编码在 g_cfgFeed 初值里, 开/关对拖负载要改代码重编译;
	// 挂到 Status 后可运行中开关 (仍在 Enable=0 时改更稳妥)。
	g_cfgFeed.bLoadSideEnable = (m_Status.bLoadSideEnable != 0);

	// ---- bLiveTuning 上升沿：LMS 自动让位给手动（2026-11-27）----
	// 语义：用户开手动调参 = "我要自己动手了"。LMS 继续接管的话，手动改
	//   VelFfGain/TorFfGain 会被 LMS 的回写每拍吞掉（改成什么都被顶回来）。
	// 让位无跳变：LMS 学习期间每拍都在回写，切换瞬间两边数值恒等。
	//   中止学习成本低：想再学，重新置开关就从当前值继续。
	// 只在上升沿做一次：之后用户想 LMS 和手调并存（开着 bLiveTuning 重开 LMS）不拦。
	if ((m_Status.bLiveTuning != 0) && (m_prevLiveTuning == 0)) {
		if (m_Status.bAutoVelFfGain != 0) {
			m_Status.bAutoVelFfGain = 0;
			m_Trace.Log(tlAlways,
				"FEED_LMS: live tuning on, vel-FF LMS released (gain=%g)",
				g_cfgFeed.fVelFfGain);
		}
		if (m_Status.bAutoTorFfGain != 0) {
			m_Status.bAutoTorFfGain = 0;
			m_Trace.Log(tlAlways,
				"FEED_LMS: live tuning on, tor-FF LMS released (gain=%g)",
				g_cfgFeed.fTorFfGain);
		}
	}
	m_prevLiveTuning = m_Status.bLiveTuning;

	// ---- 在线调参: Status -> g_cfgFeed (2026-11-24) ----
	// 目的: 调补偿参数不必再改代码重编译, 写 ADS 变量下一拍就生效。
	// bLiveTuning=0 (默认) 时整段跳过, 保持 FeedSequencer.cpp 里的编译期初值。
	//   为什么用总开关而不是"直接覆盖": 下载后数据区初值全是 0, 若默认可覆盖,
	//   忘记写 VelFfGain 就把前馈悄悄关成 0 了, 现场极难查。
	// 序列器侧的 LeadTimeMs/LeadAccMs2/MaxFollowErrMm 由 SpeedTestSequencer::Update
	// 每拍从 g_cfgFeed 刷进快照 (FeedSequencer 用的是 init 时的拷贝, 不读全局)。
	if (m_Status.bLiveTuning != 0) {
		// LMS 真正接管（bAutoVelFfGain=1 且在送纸凸轮实验）时 fVelFfGain 归学习器写
		// （见下方 LMS 块），这里让路；Status.VelFfGain 只作学习种子（reset 时读一次）。
		// ★ 让路条件必须和 LMS 块的 bAdaptOn 完全一致（含实验类型判断）——
		//   否则"开着 bAutoVelFfGain 但不在凸轮实验"时，LMS 没接管、手调也被吞，
		//   改 VelFfGain 静默无效，现场查不出来（2026-11-26 审查发现）。
		const bool bLmsOwnsGain = (m_Status.bAutoVelFfGain != 0) &&
		                          (m_Status.ExperimentType == ExperimentType_FeedCamTest);
		if (!bLmsOwnsGain) {
			// 防呆夹紧（2026-12-04）：越界值回写 Status，现场能看到输入弹回
			g_cfgFeed.fVelFfGain = ClampParamToField(&m_Status.VelFfGain,
				0.0, FEED_PARAM_VELFF_GAIN_MAX);
		}
		g_cfgFeed.fVelFfAccGainMs = ClampParamToField(&m_Status.VelFfAccGainMs,
			0.0, FEED_PARAM_VELFF_ACC_MS_MAX);
		// 超前两项的上限由 CFeedLeadComp 自己在 updateParams/init 里夹
		//（模块自带防呆，见 FeedLeadComp.h），这里只把 Status 也夹一次保证回显一致
		g_cfgFeed.fLeadAccMs2     = ClampParamToField(&m_Status.LeadAccMs2,
			0.0, FEED_LEAD_ACC_MS2_MAX);
		g_cfgFeed.fMaxFollowErrMm = (double)m_Status.MaxFollowErrMm;
		g_cfgFeed.fLeadTimeMs     = ClampParamToField(&m_Status.LeadTimeMs,
			0.0, FEED_LEAD_TIME_MAX_MS);
		// ---- 方案 C：转矩前馈 ----
		// 转矩 LMS 真正接管时让路（让路条件与 LMS 块的 bAdaptOn 含实验类型判断一致，
		// 与速度 LMS 同一约定）；Status.TorFfGain 此时只作学习种子。
		const bool bTorLmsOwnsGain = (m_Status.bAutoTorFfGain != 0) &&
		                             (m_Status.ExperimentType == ExperimentType_FeedCamTest);
		if (!bTorLmsOwnsGain) {
			g_cfgFeed.fTorFfGain = ClampParamToField(&m_Status.TorFfGain,
				0.0, FEED_PARAM_TORFF_GAIN_MAX);
		}
		// 减速段 α 项折扣（2026-12-05）：只作用 Ka 项与 60B2，v 项不打折。
		// 下限取 0.05 而不是 0：0 等于"减速段完全不补"，物理上不合理（会欠补冲不够），
		// 现场真要关就直接填 1.0（等价老行为），别用 0 制造歧义。
		// 上限 1.0 → 1.5（2026-12-08）：>1 是"减速段加强"档。
		//   来由：CSV 位置环实测加速段 +1.05mm / 减速段 −1.50mm，减速段明显更差
		//   （摩擦帮着减速 + 制动能力不足），Ka 按几何加速度算不到这块，只能整体放大。
		//   注意两处消费点已同步放开判据（VelFfAdapt / TorFfAdapt 原来写 <1.0，
		//   填 >1 会静默不生效），见各自注释。
		g_cfgFeed.fDecelScale = ClampParamToField(&m_Status.DecelScale, 0.05f, 1.5f);
		// 惯量比不在这里处理了（2026-11-26 起）：下方"SDO 自动读回 + 手填覆盖"块
		// 统一负责，不再要求 bLiveTuning；手填 InertiaRatioN > 0 时无条件覆盖。
	}

	// ---- 一级跳闸阈值：Status.MaxFollowErrMm > 0 时**无条件**覆盖（2026-11-30）----
	// 为什么不挂 bLiveTuning：那条总闸会同时把 VelFfGain / LeadTimeMs / LeadAccMs2
	//   从数据区覆盖进来。只想改一个阈值，结果前馈和超前补偿被数据区的 0 悄悄关掉，
	//   现场根本查不出来（扫频前就踩到这个坑）。
	// 语义与 bLiveTuning 路径保持一致：
	//   > 0 → 用这个值；= 0 → 保持编译期初值（**不是**"关闭"）。
	//   想关掉一级保护（虚拟主轴下不冻结主轴，只留二级 200mm 兜底），
	//   就把这里写大（比如 500），让它永远到不了，而不是写 0。
	if (m_Status.MaxFollowErrMm > 0.0f) {
		g_cfgFeed.fMaxFollowErrMm = (double)m_Status.MaxFollowErrMm;
	}

	// ---- 二级跳闸阈值：Status.MaxFollowErrStopMm > 0 时**无条件**覆盖（2026-12-08）----
	// 原来固定在 FeedConfig.h（200），现场改不了：调大 Kp 时误差稍大就停机，
	//   看不到"是发散还是稳态误差"，只能靠猜。
	// 语义（2026-12-08 调整成"零配置"）：
	//   > 0 → 用填的值（仍夹到一级之上，填反了回写 Status）
	//   = 0 → **自动** = max(200, 一级 × 2)。一级调大时二级自动跟上，
	//         不会出现"一级填了 300、二级还卡在 200 照样跳"的困惑。
	// ★ 二级必须 > 一级，否则一级还没报警二级先停了。
	// ★ 它只是保护阈值，不改控制行为。误差真涨到阈值说明系统已经跑偏，
	//   调大只会让停机来得晚、飞车行程更长 —— 必须配合 PosLoopVmaxUnit 一起看。
	if (m_Status.MaxFollowErrStopMm > 0.0f) {
		double fStopMm = (double)m_Status.MaxFollowErrStopMm;
		if (fStopMm < g_cfgFeed.fMaxFollowErrMm) {
			fStopMm = g_cfgFeed.fMaxFollowErrMm;
			m_Status.MaxFollowErrStopMm = (float)fStopMm;
		}
		g_cfgFeed.fMaxFollowErrStopMm = fStopMm;
	} else {
		// 零配置默认：跟着一级走，且不低于历史默认 200
		const double fAuto = g_cfgFeed.fMaxFollowErrMm * 2.0;
		g_cfgFeed.fMaxFollowErrStopMm = (fAuto > 200.0) ? fAuto : 200.0;
	}

	// ---- 自动停圈数（2026-11-25，**不挂在 bLiveTuning 下**）----
	// 为什么不需要总开关：0 就是"不限"= 原来连续跑的行为，这本身就是安全默认；
	//   而 bLiveTuning 管的那几项 0 是"把前馈关掉"的危险值，必须显式开。
	// 想恢复不限：写回 0 即可，下一拍立刻生效。
	g_cfgFeed.nAutoStopCycles = (int)m_Status.AutoStopCycles;

	// ---- 惯量比：SDO 自动读回（常开）+ 手填覆盖（2026-11-26 简化）----
	// 老的 bAutoInertia 开关废弃（字段保留不删，布局不变）：自动读是常态，
	//   不需要先开一个开关才生效；95% 的现场就应该是"使能后自动读回来"。
	// m_drvMonRatio[slot] 由 DriverMonitorRun 每 IR_MON_PERIOD_MS 读一次（单位 0.01，
	//   已在 100..10000 范围校验过），这里只做"槽位 -> 轴号"的映射与单位换算。
	// 为什么读 2003:01 而不是 201E:14(实时惯量比)：
	//   2003:01 是驱动器自己调增益/前馈用的那一份，稳定且同源；201E:14 是在线估算，
	//   随工况波动，每拍拿它算转矩前馈等于往转矩环注噪声。
	// 优先级（每拍重算，覆盖式）：
	//   1) 手填 InertiaRatioN > 0 → 强制覆盖（标定新负载时注入用；
	//      <=0 视为"没填"——数据区下载后初值就是 0，0 倍惯量在真实机构上不成立）；
	//   2) 否则用 SDO 自动读到的值；
	//   3) SDO 没读到（超时/站点表 ulSlaveAddr 与实际 EtherCAT Addr 不符）
	//      → 保持 g_cfgFeed.fInertiaRatio[] 当前值（编译初值兜底）。
	//   转矩前馈有 feedTorFfLim 限幅，惯量给错只是前馈力不准，无安全风险。
	//   ★ 现场核对：AutoInertiaAppliedN 应等于驱动器面板 2003-01 的显示值 / 100，
	//     对不上先查从站地址表，别以为自动读上了。
	{
		const float afManualRatio[SITE_AXIS_MAX] = {
			m_Status.InertiaRatio0, m_Status.InertiaRatio1,
			m_Status.InertiaRatio2, m_Status.InertiaRatio3
		};
		for (int a = 0; a < SITE_AXIS_MAX; a++) {
			if (m_apDrive[a] == NULL) {
				continue;
			}
			int nSlot = SlotOfServo(m_apServo, m_apDrive[a]);
			if ((nSlot >= 0) && (nSlot < SITE_SLOT_MAX) &&
			    m_drvMonRatioGot[nSlot] && (m_drvMonRatio[nSlot] >= 100)) {
				g_cfgFeed.fInertiaRatio[a] = (double)m_drvMonRatio[nSlot] / 100.0;
			}
			if (afManualRatio[a] > 0.0f) {
				g_cfgFeed.fInertiaRatio[a] = (double)afManualRatio[a];
			}
		}
	}

	// 实际生效的惯量比回显（只读）：与 InertiaRatioN(填的) 分开，
	// 现场一眼能看出"自动读到的"和"我填的"差多少、有没有退回手填值
	m_Status.AutoInertiaApplied0 = (float)g_cfgFeed.fInertiaRatio[0];
	m_Status.AutoInertiaApplied1 = (float)g_cfgFeed.fInertiaRatio[1];
	m_Status.AutoInertiaApplied2 = (float)g_cfgFeed.fInertiaRatio[2];
	m_Status.AutoInertiaApplied3 = (float)g_cfgFeed.fInertiaRatio[3];

	// ---- 主轴相位源（2026-11-26 主轴编码器方案）----
	// 编译期二选一（WASR_ControlConfig.h MASTER_SRC）：
	//   VIRTUAL(默认)：虚拟积分主轴（台架仿真，行为与之前完全一致）
	//   ENCODER     ：主轴槽位 6064 → MasterEnc 周期相位（机台真实主轴）
	// 没配主轴槽位却切了真实主轴：回退虚拟主轴（ApplySiteProfile 已报警），
	//   宁可降级运行，也不能拿恒 0 的相位当主轴。
#if (MASTER_SRC == MASTER_SRC_ENCODER)
	if (m_pMasterServo != NULL) {
		const long nMasterPos = m_pMasterServo->Inputs->Position_actual_value;
		m_testSeq.feedExtMasterPhase = m_masterEnc.tick(nMasterPos, (double)m_dtSec);
		m_testSeq.feedUseExtMaster   = true;
	} else {
		m_testSeq.feedUseExtMaster = false;
	}
#else
	m_testSeq.feedUseExtMaster = false;
#endif
	// 回显（只读）：**实际生效**来源（回退虚拟时显示 0，不显示编译值）+
	// 主轴相位/速度/6064 原值（虚拟模式下 MasterEnc 不参与，恒 0，
	// 那时看 FeedMasterPhase 即可）
	m_Status.MasterSource  = m_testSeq.feedUseExtMaster ?
		(unsigned char)1 : (unsigned char)0;

	// 电子齿轮请求开关（2026-12-01）：每拍刷给序列器，序列器在"未送纸"时锁存生效
	m_testSeq.feedGearOnly = (m_Status.bGearOnly != 0);
	m_Status.MasterPos6064 = (m_pMasterServo != NULL) ?
		m_pMasterServo->Inputs->Position_actual_value : 0;
	m_Status.MasterPhaseMm = (float)m_masterEnc.getPhaseMm();
	m_Status.MasterVelMmS  = (float)m_masterEnc.getVelMmS();

	// ---- 算法旁路开关（2026-12-01，任务总时间 A/B 测量用）----
	// 1 = 位置超前/速度前馈/转矩前馈/LMS 全部旁路（纯凸轮，PLC 原生就有的部分），
	// 0 = 正常（默认）。下传给序列器（计算整段跳过），本层两个 LMS 的
	// bAdaptOn/bTorOn 也用它让路（见下方 LMS 块）。
	const bool bAlgoDis = (m_Status.bFeedAlgoDisable != 0);
	m_testSeq.feedAlgoDisable = bAlgoDis;

	// 送纸凸轮换算 (feedMmToUnit[]) 只由 InitControl 写: 构造/换形态/首拍/
	// Enable 上升沿各一次。这里不再每拍重算一遍 —— 同一公式写两处,
	// 改一处忘另一处就会算错, 且算错了没有任何报错
	m_testSeq.Update(m_Status.ExperimentType,
	                 &m_Status.Enable, &spdCmd, spdFbServo,
	                 drvAllReady,
	                 &m_Status.SigFreq, &m_Status.SigAmp, &m_Status.SigOffset,
	                 &m_Status.bFeedStart, m_afActPosUnits);
#if PERF_MON_ENABLE
	// 定时汇总（内部判间隔，未到点只读一次计时源，开销 ~20ns）
	PerfLog();
#endif
	// 主轴正弦扰动回显（2026-11-30）：只在"实际生效值"变化时打一行。
	// 为什么需要：SigAmp/SigFreq 现在是**输入**，界面上写 5% 但如果被上限夹住、
	//   或线速度档变了（幅值按 % 折算），实际注入的是另一个值 —— 不开 Scope
	//   也能确认"扰动到底加没加上、加了多大"。停送/清零也会打一行 off。
	{
		static double  s_dDistLogAmp = -1.0;
		static double  s_dDistLogHz  = -1.0;
		static uint8_t s_uDistLogIgn = 0xFF;
		static uint8_t s_uDistLogPt  = 0xFF;
		static uint8_t s_uDistLogN   = 0xFE;
		double  dDAmp = m_testSeq.feedDistAmpMmS;
		double  dDHz  = m_testSeq.feedDistHz;
		uint8_t uIgn  = m_testSeq.feedDistIgnored;
		uint8_t uPt   = m_testSeq.feedDistSweepIdx;
		uint8_t uN    = m_testSeq.feedDistSweepN;

		// 扫频档位提示（只打一次/档）：现场按 Trace 时间戳切录波数据，不用去数秒。
		// 首档顺便把整轮预算打出来（N × 驻留），方便安排采集窗口。
		// 只在送纸中提示：停送时序列器会把档位复位到第 1 档，
		// 不判 bFeedStart 的话收尾那一拍会再打一遍 "point 1/N"，看着像又启动了。
		if ((uN != 0) && (uIgn == 0) && (m_Status.bFeedStart != 0) &&
		    ((uPt != s_uDistLogPt) || (uN != s_uDistLogN))) {
			s_uDistLogPt = uPt;
			s_uDistLogN  = uN;
			m_Trace.Log(tlAlways,
				"FEED_DIST_SWEEP: point %u/%u  freq=%.2f Hz  dwell=%.1f s",
				(unsigned)(uPt + 1), (unsigned)uN,
				(double)m_Status.SigFreq, m_testSeq.feedDistDwellS);
			// 首档提醒一次：LMS 在学的话，各档的前馈增益会一档一档漂移，
			// 幅值响应就不可比了（每次测量的"控制器"不是同一个）。
			// 扫频测频响请把这两个都置 0，让每一档用同一套参数。
			if ((uPt == 0) &&
			    ((m_Status.bAutoVelFfGain != 0) || (m_Status.bAutoTorFfGain != 0))) {
				m_Trace.Log(tlAlways,
					"FEED_DIST_SWEEP: WARNING - LMS 正在学 (VelFf=%u TorFf=%u), "
					"各档前馈增益会漂移, 频响不可比; 扫频前请置 0",
					(unsigned)m_Status.bAutoVelFfGain,
					(unsigned)m_Status.bAutoTorFfGain);
			}
		}

		// 主轴源不支持（真实编码器主轴）时明确喊一声：扰动被忽略了。
		// 这种"看起来配了、实际没生效"的静默失败最费现场时间。
		if (uIgn != s_uDistLogIgn) {
			s_uDistLogIgn = uIgn;
			if (uIgn != 0) {
				m_Trace.Log(tlAlways,
					"FEED_DIST: IGNORED - 当前主轴源为真实编码器 (MASTER_SRC_ENCODER), "
					"正弦扰动只能加在虚拟主轴上; 要扫频请按 MASTER_SRC_VIRTUAL 编译");
			}
		}
		if ((dDAmp != s_dDistLogAmp) || (dDHz != s_dDistLogHz)) {
			s_dDistLogAmp = dDAmp;
			s_dDistLogHz  = dDHz;
			if (dDAmp != 0.0) {
				double dLine = (double)m_Status.SigOffset;      // 当前线速度 [m/min]
				double dPct  = (dLine > 0.0)
				             ? (dDAmp * 60.0 / (dLine * 1000.0) * 100.0) : 0.0;
				m_Trace.Log(tlAlways,
					"FEED_DIST: amp=%.1f mm/s (%.2f%% @ %.0f m/min), freq=%.2f Hz",
					dDAmp, dPct, dLine, dDHz);
			} else {
				m_Trace.Log(tlAlways, "FEED_DIST: off");
			}
		}
	}
	// 送纸凸轮监视量上 ADS (Scope 直接录): 主轴相位 [mm] +
	// 跟随偏差双单位 (指令单位=同事对接口径, mm=工艺口径)
	// 另有「相对凸轮理论曲线的偏差」(理想-实际)：评价超前补偿效果看这个，
	// 跟随偏差(指令-实际)在开超前后恒等于超前量，不能用于评价
	{
		FEED_MONITOR_T mon;
		// 电子齿轮模式下监视量来自齿轮分支（速比 1 跟主轴，无凸轮曲线）
		if (m_testSeq.feedGearMode) {
			mon = m_testSeq.feedGearMon;
		} else {
			m_testSeq.feedSeq.getMonitor(&mon);
		}
		// 主轴实际速度（相位差分，凸轮/齿轮通用）：扫频录波形用
		m_Status.FeedMasterVelMmS = (float)mon.fMasterVelMmS;
		m_Status.FeedMasterPhase = mon.fMasterPhase;
		// 轴号 -> 槽位号: 名字里带 Axis 却查不到是哪台驱动器, 靠这张表对上号
		// (现在对拖是 Servo1~4, 所以轴0 = 槽位1; 上位机/同事看变量时先看这里)
		unsigned char* apSlot[SITE_AXIS_MAX] = {
			&m_Status.Axis0Slot, &m_Status.Axis1Slot,
			&m_Status.Axis2Slot, &m_Status.Axis3Slot
		};
		// 与 AxisRole0..7 同一种写法: 字段地址成表, 循环下发
		double* apFollowErr[SITE_AXIS_MAX] = {
			&m_Status.Axis0FollowErr, &m_Status.Axis1FollowErr,
			&m_Status.Axis2FollowErr, &m_Status.Axis3FollowErr
		};
		double* apFollowErrMm[SITE_AXIS_MAX] = {
			&m_Status.Axis0FollowErrMm, &m_Status.Axis1FollowErrMm,
			&m_Status.Axis2FollowErrMm, &m_Status.Axis3FollowErrMm
		};
		double* apIdealErr[SITE_AXIS_MAX] = {
			&m_Status.Axis0IdealErr, &m_Status.Axis1IdealErr,
			&m_Status.Axis2IdealErr, &m_Status.Axis3IdealErr
		};
		// IdealErr 的 mm 口径（2026-12-01）：老通道乘了换算是 counts，
		// 评价超前/前馈效果用这个 mm 的（与 FollowErrMm 同单位可直接对比）
		// 注意字段是 float（REAL），指针表用 float*（编译器不认 float*→double*）
		float* apIdealErrMm[SITE_AXIS_MAX] = {
			&m_Status.Axis0IdealErrMm, &m_Status.Axis1IdealErrMm,
			&m_Status.Axis2IdealErrMm, &m_Status.Axis3IdealErrMm
		};
		for (int i = 0; i < SITE_AXIS_MAX; i++) {
			// 每轴各自的换算 (轴电机不同则不同; 未接的轴为 0 -> 监视量也 0)
			double fMmToUnit = m_testSeq.feedMmToUnit[i];
			*apSlot[i]        = (m_apDrive[i] != NULL) ? (unsigned char)SlotOfServo(m_apServo, m_apDrive[i]) : 0;
			*apFollowErrMm[i] = mon.afFollowErr[i];
			*apFollowErr[i]   = mon.afFollowErr[i] * fMmToUnit;
			*apIdealErr[i]    = mon.afIdealErr[i] * fMmToUnit;
			*apIdealErrMm[i]  = (float)mon.afIdealErr[i];
		}
	// 自动停圈数回显（只读）：本次启动已完成几个完整凸轮循环。
	// 现场核对采集长度用：AutoStopCycles=10，这里跳到 10 就说明该停了。
	// 重新启动（IDLE 里 bFeedStart 0→1）时内部清 0，所以是"本次启动"的计数。
	m_Status.FeedCycleDone = (unsigned short)m_testSeq.feedSeq.getDoneCycles();

	// 两级跳闸回显（2026-11-26）：报警等级 + 本次启动最大跟随偏差。
	// 序列器侧每拍算好，这里只做搬运（不借用 SigAmp）。
	m_Status.FeedErrAlarm     = m_testSeq.feedErrAlarm;
	m_Status.FeedMaxFollowErr = m_testSeq.feedMaxFollowErrMm;

	// ---- LMS 自动学 fVelFfGain（VelFfAdapt.h，2026-11-26）----
	// 使能链: bAutoVelFfGain(本功能) && 送纸凸轮实验 —— 不要求 bLiveTuning。
	//   为什么不再要总闸（2026-11-26 现场踩坑修正）："总闸"是给手动调参防误触
	//   设计的（数据区全 0 会悄悄关掉前馈）；而 bAutoVelFfGain 本身就是显式开关，
	//   默认 0 = 完全按原行为，再叠加一层 bLiveTuning 只会让人开了没反应、
	//   VelFfAdaptState 恒 0 还查不出原因。
	//   使能上升沿: 以 Status.VelFfGain(>0 时) 为种子 reset 一次学习，
	//     乱填的大值（5/100）由 reset 内部限幅夹到 [0.5, 1.5] 兜底；
	//     VelFfGain <= 0 时用当前生效增益做种子（编译初值或上次学成值）。
	//   学习期间: g_cfgFeed.fVelFfGain 归本模块写（bLiveTuning 块已让路），
	//     每完成一个凸轮周期用该圈同步段误差均值做一次 LMS 更新。
	//   关闭后: 学到的值留在 g_cfgFeed.fVelFfGain 里继续生效
	//     （与在线调参的"保持最后值"语义一致）；
	//     想回手调：改 Status.VelFfGain 下一拍生效，或重新下载回编译初值。
	//   重新学习: 把 bAutoVelFfGain 置 0 再置 1（reset 会重新取种子）。
#if PERF_MON_ENABLE
	// LMS 状态处理包装层计时（含两次 tick；包装本体 = 本项 − 两个 tick，打印时倒推）
	unsigned long long tPerfLmsWrap = PerfTickNow();
#endif
	{
		const bool bAdaptOn = (m_Status.bAutoVelFfGain != 0) &&
		                      (m_Status.ExperimentType == ExperimentType_FeedCamTest) &&
		                      !bAlgoDis;
		// 开关同步给学习器（关闭时状态归 OFF；reset 时会被重新打开）
		m_feedVelAdapt.setEnable(bAdaptOn);
		if (bAdaptOn && !m_bFeedVelAdaptWasOn) {
			const double fSeed = (m_Status.VelFfGain > 0.0f) ?
				(double)m_Status.VelFfGain : g_cfgFeed.fVelFfGain;
			m_feedVelAdapt.reset(fSeed);
			m_Trace.Log(tlAlways,
				"FEED_LMS: enabled, seed gain=%g (learning axis %d)",
				m_feedVelAdapt.getGain(), m_feedVelAdapt.getLearnAxis());
		}
		m_bFeedVelAdaptWasOn = bAdaptOn;

		if (bAdaptOn) {
			const int nAx = m_feedVelAdapt.getLearnAxis();
			// 轴没挂 / mm 换算没建好时 mon 里误差恒 0，会把 theta 学成"假满量"。
			// 这种情况宁可整圈不学，也不能拿假数据更新。
			const bool bDataOk = (nAx >= 0) && (nAx < SITE_AXIS_MAX) &&
			                     (m_apDrive[nAx] != NULL) &&
			                     (m_testSeq.feedMmToUnit[nAx] > 0.0);
			if (bDataOk) {
#if PERF_MON_ENABLE
				unsigned long long tPerfVel = PerfTickNow();
#endif
				m_feedVelAdapt.tick((mon.nState == FEED_CAM_RUN) && !m_testSeq.feedGearMode,
				                    m_testSeq.feedSeq.getDoneCycles(),
				                    mon.afIdealErr[nAx],
				                    mon.afVelFfMm[nAx],
				                    mon.afAccAxisMm[nAx],
				                    (double)m_dtSec);
#if PERF_MON_ENABLE
				PerfAccum(PERF_SLOT_VELLMS, PerfTickNow() - tPerfVel);
#endif
			}
			g_cfgFeed.fVelFfGain = m_feedVelAdapt.getGain();
			// 每拍把 LMS 当前增益回写 VelFfGain（2026-11-26）：
			//   收敛后/中途关 LMS，切回手调（bLiveTuning=1）时手调块拿到的就是
			//   学成值，不会退回旧种子；学习过程中 FAE 也能直接在熟悉的字段看进度。
			//   代价：LMS 开着时 VelFfGain 是"半只读"，要换种子必须先关
			//   bAutoVelFfGain、改完再开（重新学习 = 从新种子起步）。
			m_Status.VelFfGain = (float)m_feedVelAdapt.getGain();
			// 收敛瞬间记一条日志（学习中->冻结只发生一次）
			// ★ 要区分两种"冻结"（2026-12-04 用户实测确认）：
			//   真收敛 = 增益停在区间内部；
			//   撞上限 = 步长被 fGainMax 夹成 0，冻结判据照样满足 —— 它不是最优点，
			//     是"还想往上但被限幅"。1ms/280 下 g 就撞 1.5，剩余残差靠 LeadTimeMs 补。
			const uint8_t nSt = (uint8_t)m_feedVelAdapt.getState();
			if (nSt == 2 && m_nFeedVelAdaptPrevState == 1) {
				if (m_feedVelAdapt.isGainAtLimit()) {
					m_Trace.Log(tlAlways,
						"FEED_LMS: FROZEN AT LIMIT gain=%g (max=%g) - 不是收敛值, 剩余残差用 LeadTimeMs 补",
						m_feedVelAdapt.getGain(), m_feedVelAdapt.getGainMaxCfg());
				} else {
					m_Trace.Log(tlAlways,
						"FEED_LMS: converged, gain=%g (theta=%g, %d cycles)",
						m_feedVelAdapt.getGain(), m_feedVelAdapt.getTheta(),
						m_feedVelAdapt.getCyclesLearned());
				}
			}
			m_nFeedVelAdaptPrevState = nSt;
		} else {
			m_nFeedVelAdaptPrevState = 0;
		}
		// 回显: 关着时也显示"当前生效增益"，现场能直接对照手调值与学成值
		m_Status.AutoVelFfGain = (float)(bAdaptOn ?
			m_feedVelAdapt.getGain() : g_cfgFeed.fVelFfGain);
		m_Status.VelFfAdaptState = bAdaptOn ?
			(unsigned char)m_feedVelAdapt.getState() : (unsigned char)0;
	}

	// ---- LMS 自动学 fTorFfGain（TorFfAdapt.h，2026-11-27，方案 A）----
	// 与速度 LMS 同款封装/使能/回写约定，两条差异：
	//   1) 前置条件：速度 LMS 已收敛冻结（VelFfAdaptState=2）或速度增益手动
	//      定好（bAutoVelFfGain=0）——速度增益还在学的时候残差扣除是脏的，
	//      转矩 LMS 等它收敛（bTorOn 不置位，TorFfAdaptState 保持 0）。
	//      ★ 2026-12-07：残差扣除已改用独立标定参数 fVelFfEffA/fKvPosLoop，
	//        不再依赖速度 LMS 的 θ̂，所以手动档也不需要"速度 LMS 学过一轮"
	//        （此前为防 θ̂=1.0 假值加的 getCyclesLearned()>0 保护已随 θ̂ 一起移除）。
	//   2) 特有红线 4：本圈 60B2 顶过限幅（|feedTorFf| ≥ 98% 限幅）整圈不学。
	// 种子取 Status.TorFfGain（>0 时），学习期间每拍回写 TorFfGain。
	{
		const bool bVelSettled = (m_feedVelAdapt.getState() == 2) ||
		                         (m_Status.bAutoVelFfGain == 0);
		const bool bTorOn = (m_Status.bAutoTorFfGain != 0) &&
		                    (m_Status.ExperimentType == ExperimentType_FeedCamTest) &&
		                    bVelSettled && !bAlgoDis;
		m_feedTorAdapt.setEnable(bTorOn);
		if (bTorOn && !m_bFeedTorAdaptWasOn) {
			const double fSeed = (m_Status.TorFfGain > 0.0f) ?
				(double)m_Status.TorFfGain : g_cfgFeed.fTorFfGain;
			m_feedTorAdapt.reset(fSeed);
			m_nFeedTorSatDropPrev = 0;   // 降档计数也清零（reset 里 m_nSatDropCycles 已清 0，对齐）
			m_Trace.Log(tlAlways,
				"FEED_LMS: tor-FF enabled, seed gain=%g (learning axis %d)",
				m_feedTorAdapt.getGain(), m_feedTorAdapt.getLearnAxis());
		}
		m_bFeedTorAdaptWasOn = bTorOn;

		if (bTorOn) {
			const int nAx = m_feedTorAdapt.getLearnAxis();
			const bool bDataOk = (nAx >= 0) && (nAx < SITE_AXIS_MAX) &&
			                     (m_apDrive[nAx] != NULL) &&
			                     (m_testSeq.feedMmToUnit[nAx] > 0.0);
			if (bDataOk) {
				// 残差扣除的速度项：(1−a·g)·v/Kv。
				// ★ 2026-12-07 根治 θ̂ 污染：a 和 Kv 改用独立标定参数
				//   (FeedConfig.fVelFfEffA / fKvPosLoop，1ms 实测 0.5 / 248)，
				//   不再借速度 LMS 的 θ̂/getKv——θ̂ 学的是"使 θ̂·g=1 的值"
				//   （解不唯一），撞上限时 θ̂=1/GainMax 是假值，会少扣速度项
				//   ≈4.7mm；getKv()=47.8 是 LMS 内部标定，比真实 248 小 5 倍，
				//   会算出 24mm 而非 4.7mm。改用标定参数后，残差扣除与
				//   速度 LMS 是否收敛、是否撞上限彻底解耦。
				const double fVelPart =
					(1.0 - g_cfgFeed.fVelFfEffA * g_cfgFeed.fVelFfGain) *
					mon.afVelFfMm[nAx] / g_cfgFeed.fKvPosLoop;
				// 特有红线 4 的判据：60B2 输出顶到限幅的 98%
				const bool bSat = (m_testSeq.feedTorFfLim > 0.0) &&
					(fabs(m_testSeq.feedTorFf[nAx]) >= 0.98 * m_testSeq.feedTorFfLim);
#if PERF_MON_ENABLE
				unsigned long long tPerfTor = PerfTickNow();
#endif
				m_feedTorAdapt.tick((mon.nState == FEED_CAM_RUN) && !m_testSeq.feedGearMode,
				                    m_testSeq.feedSeq.getDoneCycles(),
				                    mon.afIdealErr[nAx], fVelPart,
				                    mon.afAccAxisMm[nAx], bSat,
				                    (double)m_dtSec);
#if PERF_MON_ENABLE
				PerfAccum(PERF_SLOT_TORLMS, PerfTickNow() - tPerfTor);
#endif
			}
			g_cfgFeed.fTorFfGain = m_feedTorAdapt.getGain();
			m_Status.TorFfGain   = (float)m_feedTorAdapt.getGain();
			// 饱和降档提示（2026-12-07）：60B2 顶限幅时 TF 被自动往回拉，
			// 现场看到 TF 自己往下掉就是这个，不是 bug。每圈最多打一条。
			if (m_feedTorAdapt.getSatDropCycles() != m_nFeedTorSatDropPrev) {
				m_nFeedTorSatDropPrev = m_feedTorAdapt.getSatDropCycles();
				m_Trace.Log(tlAlways,
					"FEED_LMS: tor-FF 60B2 saturated, drop TF to %.3f (seed too big? #%d)",
					m_feedTorAdapt.getGain(), m_nFeedTorSatDropPrev);
			}
			// 收敛瞬间记一条日志
			const uint8_t nStT = (uint8_t)m_feedTorAdapt.getState();
			if (nStT == 2 && m_nFeedTorAdaptPrevState == 1) {
				m_Trace.Log(tlAlways,
					"FEED_LMS: tor-FF converged, gain=%g (theta=%g, %d cycles)",
					m_feedTorAdapt.getGain(), m_feedTorAdapt.getTheta(),
					m_feedTorAdapt.getCyclesLearned());
			}
			m_nFeedTorAdaptPrevState = nStT;
		} else {
			m_nFeedTorAdaptPrevState = 0;
		}
		m_Status.AutoTorFfGain = (float)(bTorOn ?
			m_feedTorAdapt.getGain() : g_cfgFeed.fTorFfGain);
		m_Status.TorFfAdaptState = bTorOn ?
			(unsigned char)m_feedTorAdapt.getState() : (unsigned char)0;
	}
#if PERF_MON_ENABLE
	PerfAccum(PERF_SLOT_LMSWRAP, PerfTickNow() - tPerfLmsWrap);
#endif
}

	// ---- ILC 迭代学习补偿（2026-12-02，吃超前+LMS+前馈之后的周期残余）----
	// 学习前提（挂载层把门）：速度/转矩 LMS 都已收敛冻结或手动关闭 —— 否则残余是
	//   移动靶，ILC 永远学不准。齿轮模式不学（没有凸轮周期，且相位口径不同）。
	{
		const bool bVelSettled = (m_feedVelAdapt.getState() == 2) ||
		                         (m_Status.bAutoVelFfGain == 0);
		const bool bTorSettled = (m_feedTorAdapt.getState() == 2) ||
		                         (m_Status.bAutoTorFfGain == 0);
		const bool bIlcLearn = bVelSettled && bTorSettled;

		m_feedIlc.setEnable(m_Status.bFeedIlcEnable != 0);
		if (!m_testSeq.feedGearMode) {
			FEED_MONITOR_T monIlc;
			m_testSeq.feedSeq.getMonitor(&monIlc);
			m_feedIlc.tick(monIlc.fCamX, monIlc.afIdealErr,
			               (monIlc.nState == FEED_CAM_RUN),
			               m_testSeq.feedSeq.getDoneCycles(),
			               (double)m_dtSec, bIlcLearn);
		}
		// 收敛瞬间记一条日志（学习中->已收敛只发生一次）
		const uint8_t nStIlc = (uint8_t)m_feedIlc.getState();
		if (nStIlc == 2 && m_nFeedIlcPrevState == 1) {
			m_Trace.Log(tlAlways,
				"FEED_ILC: converged, maxCorr=%.2f mm (%d cycles)",
				m_feedIlc.getTableMaxAbsMm(), m_feedIlc.getCyclesLearned());
		}
		m_nFeedIlcPrevState = nStIlc;
		// 回显
		m_Status.FeedIlcState     = (unsigned char)m_feedIlc.getState();
		m_Status.FeedIlcMaxCorrMm = (float)m_feedIlc.getTableMaxAbsMm();
		m_Status.FeedIlcCycles    = (unsigned short)m_feedIlc.getCyclesLearned();
	}

	// 驱动侧运行模式 (输出): 8 = CSP, 9 = CSV, 10 = CST
	// 位置环模式下实际是 CSV，回显要跟着改，否则 Trace 上看不出模式已切
	m_Status.Driver_Modes_of_operation = (char)((m_Status.PosLoopEnable > 0.0f)
		? DriveModeCode((uint8_t)SpeedTestSequencer::DRIVE_CSV)
		: DriveModeCode(m_testSeq.driveMode));

	// CiA402 状态机 (12 个槽位逐个推进)
	CiA402_Update();

	// 刚使能: 复位上位机速度环
	if (m_abOpDrive[0] && !m_bPrevOpDrive) {
		m_testSeq.ResetSpdLoop();
	}

	// 逐驱动轴输出 + 齿轮比
	for (int a = 0; a < SITE_AXIS_MAX; a++) {
		ServoIO* pServo = m_apDrive[a];
		if (pServo == NULL) {
			continue;
		}
		DriveOutput_Run(pServo, a, spdCmd, m_abOpDrive[a]);
		ApplyGearRatioOutputs(pServo);
	}

	// ---- 主轴速度输出（2026-11-27 "实体虚轴"模式 / 2026-11-28 加 T 型斜坡）----
	// bMasterDrive=1 且 Enable 且送纸凸轮实验：CSV 目标速度 = SigOffset[m/min]
	//   折算 60FFh 指令单位/s（与 DriveOutput_Run 的 CSV 分支同口径），
	//   限幅到线速度上限对应值（防误写大值飞车）。
	// 斜坡（2026-11-28）：使能起步若阶跃给满速（280m/min≈1177rpm），速度环
	//   满转矩硬冲、机械大抖动。这里按 MASTER_RAMP_ACC_MMPS2 限速爬坡
	//   （T 型曲线，只限加速度不限 jerk）；
	//   非驱动态斜坡值跟踪实测速度——随时从实测值起步，重开不"先刹车再加速"。
	if (m_pMasterServo != NULL) {
		const double fScale = (1000.0 / 60.0) *
			(MASTER_ENC_COUNTS_PER_REV / MASTER_ENC_MM_PER_REV);
		const bool bDriveActive = (m_Status.bMasterDrive != 0) &&
			(m_Status.Enable != 0) &&
			(m_Status.ExperimentType == ExperimentType_FeedCamTest);
		// 实测主轴速度（指令单位/s）：斜坡的种子与跟踪基准
		const double fActVelUnit = m_masterEnc.getVelMmS() *
			(MASTER_ENC_COUNTS_PER_REV / MASTER_ENC_MM_PER_REV);
		LONG nOutVel = 0;
		if (!bDriveActive) {
			m_fMasterVelCmdUnit = fActVelUnit;   // 跟踪实测，下次平滑起步
		} else {
			double fTarget = (double)m_Status.SigOffset * fScale;
			const double fVelMax = g_cfgFeed.fMaxLineSpeedMMin * fScale;
			if (fTarget >  fVelMax) { fTarget =  fVelMax; }
			if (fTarget < -fVelMax) { fTarget = -fVelMax; }
			const double fStep = MASTER_RAMP_ACC_MMPS2 *
				(MASTER_ENC_COUNTS_PER_REV / MASTER_ENC_MM_PER_REV) *
				(double)m_dtSec;
			const double fDelta = fTarget - m_fMasterVelCmdUnit;
			if (fDelta >  fStep) { m_fMasterVelCmdUnit += fStep; }
			else if (fDelta < -fStep) { m_fMasterVelCmdUnit -= fStep; }
			else { m_fMasterVelCmdUnit = fTarget; }
			nOutVel = (LONG)m_fMasterVelCmdUnit;
		}
		m_pMasterServo->Outputs->Target_velocity = nOutVel;
		m_pMasterServo->Outputs->Target_torque   = 0;
		m_pMasterServo->Outputs->Velocity_offset = 0;
		m_pMasterServo->Outputs->Torque_offset   = 0;
		// 齿轮比照常下发（主轴跳过了 FillServoParams，这里 0→1 兜底，
		// 防止 6091 被清成 0/0 让驱动器报参数错）
		ApplyGearRatioOutputs(m_pMasterServo);
	}

	// 状态监视 (驱动轴0): 指令 / 两种速度反馈 / 伺服收到的转矩 / 转矩反馈
	pDrive0->Status.SpdFb_ServoSend  = spdFbServo;
	pDrive0->Status.TorCmd_ServoRecv = (float)pDrive0->Inputs->Torque_demand;
	pDrive0->Status.TorFb            = torFb;
	m_bPrevOpDrive = m_abOpDrive[0];

	// 负载轴 (CST) 目标转矩:
	//   送纸凸轮(FEED_CAM_TEST) 对拖 -> 各轴独立取 Status.LoadTorquePct0..3 [0.1%额定]
	//   其它实验(负载扫描/手动)     -> 用序列器 loadTorInj
	//   限幅 ±WASR_TC_LOADTORLIM (负载专用, 默认 100% 额定; 6071h 数据范围 ±3000)
	{
		const float* apLoadTorPct[SITE_AXIS_MAX] = {
			&m_Status.LoadTorquePct0, &m_Status.LoadTorquePct1,
			&m_Status.LoadTorquePct2, &m_Status.LoadTorquePct3
		};
		bool  bFeedCam = (m_Status.ExperimentType == ExperimentType_FeedCamTest);
		float torLim   = (float)WASR_TC_LOADTORLIM;

		for (int a = 0; a < SITE_AXIS_MAX; a++) {
			ServoIO* pServo = m_apLoad[a];
			if (pServo == NULL) {
				continue;
			}
			float torLoad = bFeedCam ? *apLoadTorPct[a] : m_testSeq.loadTorInj;
			if (torLoad >  torLim) torLoad =  torLim;
			if (torLoad < -torLim) torLoad = -torLim;

			SHORT torOut = m_abOpLoad[a] ? (SHORT)torLoad : 0;
			pServo->Outputs->Target_velocity = 0;
			pServo->Outputs->Target_torque   = torOut;
			// 负载轴走 CST，不用 60B1/60B2 前馈通道；这里明确清零，
			// 防止同一槽位在别的形态下当过驱动轴、留下残差（残留 = 负载轴自己出力）
			pServo->Outputs->Velocity_offset = 0;
			pServo->Outputs->Torque_offset   = 0;
			// 计算机发出的转矩指令 (实际写进 6071h 的 SHORT)
			pServo->Status.TorCmd_PcSend     = (float)torOut;
			// 伺服收到的转矩指令 (6077h) / 转矩反馈 / 速度指令 (CST 恒 0)
			pServo->Status.TorCmd_ServoRecv  = (float)pServo->Inputs->Torque_demand;
			pServo->Status.TorFb             = (float)pServo->Inputs->Torque_actual_value;
			pServo->Status.SpdCmd            = 0.0f;
			pServo->Status.SpdFb_ServoSend   =
				(float)pServo->Inputs->Velocity_actual_value *
				m_speedScaleServo[SlotOfServo(m_apServo, pServo)];
			ApplyGearRatioOutputs(pServo);
		}
	}

	return S_OK;
}
///</AutoGeneratedContent>

///////////////////////////////////////////////////////////////////////////////
// 驱动轴输出: CSV 写速度指令 (60FFh), CST 写转矩指令 (6071h),
//              CSP 写目标位置 (607Ah)
// @param pServo    该轴伺服
// @param nAxis     驱动轴序号 (0..3), 决定取 posCmdOut[nAxis]
// @param fSpdCmd   速度指令 [rpm]
// @param bOpEnabled 该轴是否已 Operation Enabled (CSV/CST 未使能时输出 0)
///////////////////////////////////////////////////////////////////////////////
void CWASR_TC::DriveOutput_Run(ServoIO* pServo, int nAxis, float fSpdCmd, bool bOpEnabled)
{
	if (pServo == NULL) {
		return;
	}
	int nSlot = SlotOfServo(m_apServo, pServo);

	// 运行时开关（XAE 里改 Status.PosLoopEnable，下一拍生效，不用重编译）
	// ★ 0↔1 切换仍要求 Enable=0：它变的是 6060h 模式，运行中切 = 指令跳变
	const bool bPosLoop = (m_Status.PosLoopEnable > 0.0f);
	const int effMode = bPosLoop
		? (int)SpeedTestSequencer::DRIVE_CSV
		: (int)m_testSeq.driveMode;
	// 本拍实际下发的速度指令 [指令单位/s]（只有 CSV 分支会赋值，其余保持 0）
	double velUnit = 0.0;

	if (effMode == (int)SpeedTestSequencer::DRIVE_CSP) {
		// CSP: 只写目标位置, 速度/转矩清 0
		// 目标位置一直就是序列器给的值, 不管驱动器是否已使能:
		// 未使能时 607Ah 不动作, 但波形上不会出现"先跟实际位置、使能后再跳到原点"
		// 的指令突变 (使能过程约 10 ms, 之前会把 6064h 写进 607Ah 造成假跳变)
		double fPos = m_testSeq.posCmdOut[0];
		if ((nAxis >= 0) && (nAxis < SITE_AXIS_MAX)) {
			fPos = m_testSeq.posCmdOut[nAxis];
		}
		pServo->Outputs->Target_position = PosToLong(fPos);
		pServo->Outputs->Target_velocity = 0;
		pServo->Outputs->Target_torque   = 0;
		// 60B1h 速度前馈 [指令单位/s]: 与 607Ah 同拍下发。
		// 驱动器在「位置环之后、速度环之前」把它加进速度指令 (IEC 61800-7-201 图 74),
		// 所以位置环只修残差, 稳态滞后不需要再靠指令超前补偿。
		// 序列器只在 CAM_RUN 期间给非零值, 其余状态每拍清零 —— 残留 = 电机自己转。
		pServo->Outputs->Velocity_offset =
			PosToLong(((nAxis >= 0) && (nAxis < SITE_AXIS_MAX)) ? m_testSeq.feedVelFf[nAxis] : 0.0);
		// 60B2h 转矩前馈 [0.1% 额定]: 同样与 607Ah 同拍下发。
		// 序列器按「总惯量 × 凸轮加速度」算好 —— 加速段给正、减速段给负、同步段为 0，
		// 所以它只修加减速过渡，不参与稳态精度。非本文实验/非 CAM_RUN 时序列器已是 0。
		// 外面再夹一次 SHORT 范围：序列器已按 fTorFfGain 缩放过，这里只防溢出。
		double fTorFf = ((nAxis >= 0) && (nAxis < SITE_AXIS_MAX)) ? m_testSeq.feedTorFf[nAxis] : 0.0;
		if (fTorFf >  32767.0) { fTorFf =  32767.0; }
		if (fTorFf < -32768.0) { fTorFf = -32768.0; }
		pServo->Outputs->Torque_offset = (SHORT)fTorFf;
		pServo->Status.TorCmd_PcSend     = 0.0f;
	} else if (effMode == (int)SpeedTestSequencer::DRIVE_CST) {
		// CST: 速度指令清 0, 转矩来自上位机速度环 (转矩扫频是单轴实验, 只轴0给)
		float torCmd = (bOpEnabled && (nAxis == 0)) ? m_testSeq.torCmdOut : 0.0f;
		if (torCmd >  (float)WASR_TC_TORLIM) torCmd =  (float)WASR_TC_TORLIM;
		if (torCmd < -(float)WASR_TC_TORLIM) torCmd = -(float)WASR_TC_TORLIM;
		// 实际写进 6071h 的值 (SHORT)
		SHORT torOut = (SHORT)torCmd;
		pServo->Outputs->Target_velocity = 0;
		pServo->Outputs->Target_torque   = torOut;
		pServo->Outputs->Velocity_offset = 0;   // 前馈只在 CSP 用, 换模式必须清掉
		pServo->Outputs->Torque_offset   = 0;   // 同上: 60B2 残留会一直往转矩环加偏置
		pServo->Status.TorCmd_PcSend     = (float)torOut;
	} else {
		// CSV: 伺服自带速度环。位置环打开时速度指令由 FeedPosLoop 算，
		//      关闭时保持原逻辑（只有轴0 跟速度曲线，其余轴给 0）
		if (bPosLoop && (nAxis >= 0) && (nAxis < SITE_AXIS_MAX)) {
			EnsurePosLoopInit();
			FeedPosLoop& lp = g_posLoop[nAxis];

			// 每拍从 Status 刷参数：XAE 里改完下一拍就生效，不用重编译
			ApplyPosLoopParams(lp, m_Status);

			// Vmax 零配置推导（2026-12-08）：PosLoopVmaxUnit = 0 时自动按
			//   "工艺线速度上限 × 1.2" 折算成指令单位/s。
			//   为什么必须自动：这个数是"指令单位/s"，23bit（42941/mm）和 17bit
			//   （671/mm）差 64 倍，现场抄错一个量级，要么把正常指令削成零
			//   （表现为"电机不动"），要么等于没保护（表现为"冲出去才停"）。
			//   乘 1.2：同步段从轴速度 ≈ 主轴速度，留 20% 给加速段和误差修正；
			//   再多就失去"防飞车"的意义。填 > 0 时仍用填的值。
			if ((lp.vMaxUnit <= 0.0) && (m_testSeq.feedMmToUnit[nAxis] > 0.0)) {
				lp.vMaxUnit = (double)g_cfgFeed.fMaxLineSpeedMMin
				            * 1.2 * 1000.0 / 60.0 * m_testSeq.feedMmToUnit[nAxis];
			}

			// 参考位置（未对齐前的原始值）：与 CSP 下发的 607Ah 同源
			//   = 原点 + 凸轮位移(mm) × 换算
			//   不用 posCmdOut：它在非 CSP 分支不一定每拍刷新
			const double refRaw = m_testSeq.feedActPos0[nAxis]
			                    + m_testSeq.feedCmdMm[nAxis] * m_testSeq.feedMmToUnit[nAxis];
			// 实际位置：必须是 unwrap 后的单调 double（不能用 6064 原始 int32，
			//   跨 2^31 相减会得到 ±4e9 的假误差 → 飞车）
			const double actUnit = m_afActPosUnits[nAxis];

			// 参考位置直接用 refRaw：序列器未使能时每拍把 feedActPos0 贴到实际位置，
			// 所以 refRaw 已等于 actUnit，这里不再叠任何偏置（见文件头 2026-12-08 说明）
			const double refUnit = refRaw;
			// 速度前馈：指令单位/s，已含增益和机械方向（feedFfDir）
			const double ffUnit  = m_testSeq.feedVelFf[nAxis];

			// 未使能时 Step 内部会清零并复位状态，所以这里不用再判 bOpEnabled
			lp.Step(m_dtSec, bOpEnabled, refUnit, actUnit, ffUnit);
			velUnit = lp.velCmdUnit;

			// 回写诊断（只读字段）：调参时看 P 分量和前馈分量，能分清"P 给多了"
			// 还是"前馈不够"，不用猜
			m_Status.PosLoopVelCmdUnit = (float)lp.velCmdUnit;
			m_Status.PosLoopPosErrUnit = (float)lp.posErrUnit;
			m_Status.PosLoopPOutUnit   = (float)lp.pOutUnit;
			m_Status.PosLoopFfOutUnit  = (float)lp.ffOutUnit;
		} else {
			velUnit = (nAxis == 0) ? (double)(fSpdCmd / m_speedScaleServo[nSlot]) : 0.0;
		}

		pServo->Outputs->Target_velocity = (LONG)velUnit;
		pServo->Outputs->Target_torque   = 0;
		pServo->Outputs->Velocity_offset = 0;   // 前馈已并入 60FF，60B1 必须清 0（否则双份）

		// ---- 60B2 转矩前馈（2026-12-08 在 CSV 下接回）----
		// 为什么 CSP 那套能直接沿用：CiA402 里 60B2 的位置是"速度环输出之后、
		//   转矩环之前"，这个插入点由协议规定，跟 6060h 选 CSP 还是 CSV 无关。
		//   所以 SpeedTestSequencer 里按 J_total×α 算好的 feedTorFf 可以原样下发，
		//   不需要为 CSV 另写一套算法。
		// 开关：只看 g_cfgFeed.fTorFfGain（0 = 关闭），与 CSP 分支完全一致。
		//   ★ 2026-12-08 修正：原来这里额外要求 bLiveTuning != 0，造成
		//     "XAE 里把 TorFfGain 填 1，波形却一条平线" —— 因为 bLiveTuning=0 时
		//     Status 根本没刷进 g_cfgFeed，而且这个条件直接把输出掐成 0。
		//     两个地方管同一件事，只要漏一个就静默失效，现场完全看不出来。
		//   bLiveTuning 的职责只有一个：把 Status 刷进 g_cfgFeed（见上面那段）。
		//   刷完 g_cfgFeed.fTorFfGain 就是唯一真相，这里再判一次纯属多余。
		//   → 现在：bLiveTuning=1 用 Status.TorFfGain；=0 用编译初值 0.7（和 CSP 一致）。
		//     要关就把 TorFfGain 填 0（需 bLiveTuning=1），或改 FeedSequencer.cpp 初值。
		// ★ 与 Ka 项（VelFfAccGainMs）补的是同一个 J·α：两个都开大 = 双重补偿。
		//   调 Ka 时把 TorFfGain 降下来，反之亦然。判据是加减速段的误差峰值
		//   是否同时变小；如果加速段变好、减速段变差，就是补过头了。
		// ★ 序列器内部已按 feedTorFfLim（= WASR_TC_TORFF_LIM 1000 = 100% 额定）
		//   夹过一次，这里再夹一次只为防 (SHORT) 溢出（溢出是回绕，会变反号）。
		{
			double fTorFf = 0.0;
			if ((g_cfgFeed.fTorFfGain > 0.0) &&
			    (nAxis >= 0) && (nAxis < SITE_AXIS_MAX)) {
				fTorFf = m_testSeq.feedTorFf[nAxis];
			}
			if (fTorFf >  32767.0) { fTorFf =  32767.0; }
			if (fTorFf < -32768.0) { fTorFf = -32768.0; }
			pServo->Outputs->Torque_offset = (SHORT)fTorFf;
		}
		pServo->Status.TorCmd_PcSend = 0.0f;
	}

	// 速度指令回读 (Manual 时上位机写入, 其余实验由序列器给)
	// 位置环模式下 4 轴都有输出，全部换算回 rpm 显示 —— 否则 Trace 会误以为没输出
	if (bPosLoop) {
		pServo->Status.SpdCmd = (float)(velUnit * (double)m_speedScaleServo[nSlot]);
	} else {
		pServo->Status.SpdCmd = (nAxis == 0) ? fSpdCmd : 0.0f;
	}
}

///////////////////////////////////////////////////////////////////////////////
// 单侧 CiA402 状态机: 0x06 → 0x07 → 0x0F
// @param s      该侧伺服
// @param enable 模块级 Enable
// @param rising Enable 上升沿 (用于故障复位)
// @param step   该侧步号 (0..3)
// @param mode   9 = CSV, 10 = CST
// @return true = 已 Operation Enabled
///////////////////////////////////////////////////////////////////////////////
static bool CiA402_Step(ServoIO* s, bool enable, bool rising, uint8_t& step, SHORT mode)
{
	if (s == NULL) {
		return false;
	}
	USHORT sw = s->Inputs->Status_word;
	uint8_t swReady = (sw & 0x0001) ? 1 : 0;
	uint8_t swSwOn  = (sw & 0x0002) ? 1 : 0;
	uint8_t swOpEn  = (sw & 0x0004) ? 1 : 0;
	uint8_t swFault = (sw & 0x0008) ? 1 : 0;

	// 目标模式每拍写入
	s->Outputs->Modes_of_operation = (char)mode;

	// 上升沿且有故障: 发故障复位 (0x0080), 不启动
	if (rising && swFault) {
		s->Outputs->Controlword = 0x0080;
		step = 0;
		return false;
	}

	// Enable = 0: 禁用
	if (!enable) {
		s->Outputs->Controlword = 0x0000;
		step = 0;
		return false;
	}

	// 故障: 立即停止, 不自动复位
	if (swFault) {
		s->Outputs->Controlword = 0x0000;
		step = 0;
		return false;
	}

	// 状态切换: 0x06 -> 0x07 -> 0x0F
	if (step == 0) {
		s->Outputs->Controlword = 0x0006;
		if (swReady) step = 1;
	} else if (step == 1) {
		s->Outputs->Controlword = 0x0007;
		if (swReady && swSwOn) step = 2;
	} else if (step == 2) {
		s->Outputs->Controlword = 0x000F;
		if (swReady && swSwOn && swOpEn) step = 3;
	}

	return (step == 3);
}

///////////////////////////////////////////////////////////////////////////////
// 各槽位 CiA402 推进 (同一 Enable 同时启动/停止, 每槽位独立步号)
//   驱动轴: 转矩扫频 (含停机斜坡) → CST(10), 位置环波形/送纸凸轮 → CSP(8),
//           其余 → CSV(9); 轴1..3 固定 CSP (只跑凸轮)
//   负载轴: 恒 CST(10), 只有 g_cfgFeed.bLoadSideEnable 打开才使能
//   角色 NONE 的槽位: Controlword 强制 0, 不参与状态机
///////////////////////////////////////////////////////////////////////////////
void CWASR_TC::CiA402_Update()
{
	// Enable 上升沿 (所有槽位共用)
	bool rising = (m_prevEnable == 0 && m_Status.Enable != 0);
	m_prevEnable = m_Status.Enable;

	// PLC 位置环模式：强制 CSV（必须与 DriveOutput_Run 里的 effMode 一致，
	// 否则 6060h=8 而输出走 60FF，驱动器会忽略速度指令）
	const bool bPosLoop = (m_Status.PosLoopEnable > 0.0f);
	SHORT modeDrive = bPosLoop
		? DriveModeCode((uint8_t)SpeedTestSequencer::DRIVE_CSV)
		: DriveModeCode(m_testSeq.driveMode);

	// 本实验用到的驱动轴数: 送纸凸轮按站点表 (1..4), 其余实验只用轴0
	int nActiveAxes = 1;
	if (m_testSeq.mode == SpeedTestSequencer::FEED_CAM_TEST) {
		nActiveAxes = (int)m_nDriveAxisCount;
		if (nActiveAxes < 1) {
			nActiveAxes = 1;
		}
	}

	// 驱动轴
	for (int a = 0; a < SITE_AXIS_MAX; a++) {
		ServoIO* pServo = m_apDrive[a];
		if (pServo == NULL) {
			m_abOpDrive[a] = false;
			continue;
		}
		int nSlot = SlotOfServo(m_apServo, pServo);
		bool bEnable = (m_Status.Enable != 0) && (a < nActiveAxes);
		// 轴0 跟实验模式, 轴1..3 只跑凸轮 = 固定 CSP
		// 位置环模式下 4 根轴都要 CSV（否则轴1..3 的位置环输出没人接）
		SHORT mode = bPosLoop
			? modeDrive
			: ((a == 0) ? modeDrive : DriveModeCode(SpeedTestSequencer::DRIVE_CSP));
		m_abOpDrive[a] = CiA402_Step(pServo, bEnable, rising, m_aucCia402Step[nSlot], mode);
	}

	// 负载轴 (恒 CST; 开关关闭时禁用, 但 Controlword 会清 0 不留残留)
	{
		bool bLoadEnable = (m_Status.Enable != 0) && g_cfgFeed.bLoadSideEnable;
		for (int a = 0; a < SITE_AXIS_MAX; a++) {
			ServoIO* pServo = m_apLoad[a];
			if (pServo == NULL) {
				m_abOpLoad[a] = false;
				continue;
			}
			int nSlot = SlotOfServo(m_apServo, pServo);
			m_abOpLoad[a] = CiA402_Step(pServo, bLoadEnable, rising, m_aucCia402Step[nSlot], 10);
		}
	}

	// 主轴槽位（2026-11-27 "实体虚轴"）：
	//   bMasterDrive=1（测试模式）：当虚轴驱动——CSV(9) 按 SigOffset 线速度转，
	//     6064 照旧被 MasterEnc 读作凸轮相位源，从轴跟的是实际位置不是指令。
	//   bMasterDrive=0（生产模式）：只读不使能（下面清理循环保证输出恒 0）。
	if (m_pMasterServo != NULL) {
		bool bMasterEn = (m_Status.Enable != 0) && (m_Status.bMasterDrive != 0) &&
		                 (m_Status.ExperimentType == ExperimentType_FeedCamTest);
		int nSlotMaster = SlotOfServo(m_apServo, m_pMasterServo);
		CiA402_Step(m_pMasterServo, bMasterEn, rising, m_aucCia402Step[nSlotMaster], 9);
	}

	// 没接设备/主轴只读模式槽位: 输出必须保持 0
	// (未链接槽位输入恒 0, 不能留上次的 Controlword;
	//  主轴驱动模式时归上面的 CiA402_Step 管, 这里不抢)
	for (int i = 0; i < SITE_SLOT_MAX; i++) {
		if (m_aucRole[i] == SLOT_ROLE_NONE ||
		    (m_aucRole[i] == SLOT_ROLE_MASTER && m_Status.bMasterDrive == 0)) {
			m_apServo[i]->Outputs->Controlword = 0;
			m_aucCia402Step[i] = 0;
		}
	}
}

///////////////////////////////////////////////////////////////////////////////
HRESULT CWASR_TC::AddModuleToCaller()
{
	m_Trace.Log(tlVerbose, FENTERA_STR());

	HRESULT hr = S_OK;
	if ( m_spCyclicCaller.HasOID() )
	{
		if ( SUCCEEDED_DBG(hr = m_spSrv->TcQuerySmartObjectInterface(m_spCyclicCaller)) )
		{
			if ( FAILED(hr = m_spCyclicCaller->AddModule(m_spCyclicCaller, THIS_CAST(ITcCyclic))) )
			{
				m_spCyclicCaller = NULL;
			}
		}
	}
	else
	{
		hr = ADS_E_INVALIDOBJID;
		SUCCEEDED_DBGT(hr, "Invalid OID specified for caller task");
	}

	m_Trace.Log(tlVerbose, FLEAVEA_STRV("hr=0x%08x", hr));
	return hr;
}

///////////////////////////////////////////////////////////////////////////////
VOID CWASR_TC::RemoveModuleFromCaller()
{
	m_Trace.Log(tlVerbose, FENTERA_STR());

	if ( m_spCyclicCaller )
	{
		m_spCyclicCaller->RemoveModule(m_spCyclicCaller);
	}
	m_spCyclicCaller	= NULL;

	m_Trace.Log(tlVerbose, FLEAVEA_STR());
}
