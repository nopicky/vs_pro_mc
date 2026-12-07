///////////////////////////////////////////////////////////////////////////////
// PerfHist.h
// @brief  分段耗时统计用的「对数分桶直方图」，用于算 p99.9
//
// 为什么要它（2026-12-02）：
//   原来的 min/avg/max 里，max 每次都被 ~1 ms 的宿主抢占污染（125 µs 周期下
//   实测 avg 0.10 µs、max 1039 µs，差 4 个数量级），现场看一次要解释一次，
//   没法当验收指标。p99.9 只关心 99.9% 的样本落在哪，几次抢占不会把它抬走。
//
// 为什么不用排序/滑动窗口：
//   RT 里不能分配内存、不能排序。这里用固定 257 桶的对数直方图：
//     bucket 0      = 0 tick（这一拍没跨过计时边界）
//     bucket 1..7   = 1..7 tick（线性，最常用区间精确到 1 tick）
//     bucket 8..255 = 8 tick 以上，按 2 的幂分指数，每指数再分 8 个子桶
//                     → 分辨率 = 该值的 1/8（12.5%），足够判断量级
//   内存 = 257 × 4B ≈ 1 KB / 每段，累加只多一次除法无关的移位，RT 安全。
//
// 精度说明：
//   p99.9 报的是「所在桶的下边界」，即偏保守（不会报大）。
//   真实值若在 1000 tick，桶宽 128，报出来落在 992~1024 之间，量级判断够用。
///////////////////////////////////////////////////////////////////////////////
#ifndef PERF_HIST_H__20261202
#define PERF_HIST_H__20261202

/* 桶数：0 + 1..7 线性 7 个 + 指数 3..33 各 8 个子桶 = 8 + 248 = 256，留 1 个余量 */
#define PERF_HIST_N   257

/* 一段耗时 [tick] → 桶号 */
static inline unsigned int PerfHistIndex(unsigned long long nTick)
{
    unsigned int e;
    unsigned int sub;
    unsigned long long v;

    if (nTick == 0ULL) {
        return 0u;
    }
    if (nTick < 8ULL) {
        return (unsigned int)nTick;         /* 1..7 线性 */
    }

    /* e = floor(log2(nTick))；nTick >= 8，循环次数 <= 56，RT 里可接受 */
    e = 0u;
    v = nTick;
    while (v >>= 1) {
        e++;
    }
    sub = (unsigned int)((nTick >> (e - 3u)) & 0x7ULL);
    return (e - 3u) * 8u + 8u + sub;        /* e=3 → 8..15 */
}

/* 桶号 → 该桶下边界 [tick]（p99.9 报这个值，偏保守） */
static inline unsigned long long PerfHistValue(unsigned int nIdx)
{
    unsigned int e;
    unsigned int sub;

    if (nIdx == 0u) {
        return 0ULL;
    }
    if (nIdx < 8u) {
        return (unsigned long long)nIdx;
    }
    e   = (nIdx - 8u) / 8u + 3u;
    sub = (nIdx - 8u) % 8u;
    return ((unsigned long long)(8u + sub)) << (e - 3u);
}

/* 累加一个样本（计数饱和，不会回绕成 0） */
static inline void PerfHistAdd(unsigned int* pHist, unsigned long long nTick)
{
    unsigned int nIdx;

    if (pHist == 0) {
        return;
    }
    nIdx = PerfHistIndex(nTick);
    if (nIdx >= PERF_HIST_N) {
        nIdx = PERF_HIST_N - 1u;
    }
    if (pHist[nIdx] != 0xFFFFFFFFu) {
        pHist[nIdx]++;
    }
}

/* 清零 */
static inline void PerfHistClear(unsigned int* pHist)
{
    int i;

    if (pHist == 0) {
        return;
    }
    for (i = 0; i < PERF_HIST_N; i++) {
        pHist[i] = 0u;
    }
}

/* 取百分位 [tick]
   @param pHist  直方图
   @param nCount 总样本数（与直方图累计应一致；0 直接返回 0）
   @param fPct   99.9 / 99.0 / 50.0 ...
   @return 该百分位对应的下边界 [tick] */
static inline unsigned long long PerfHistPct(const unsigned int* pHist,
                                             unsigned int nCount,
                                             double fPct)
{
    unsigned long long nRank;
    unsigned long long nAcc;
    int i;

    if ((pHist == 0) || (nCount == 0u)) {
        return 0ULL;
    }
    if (fPct <= 0.0) {
        return 0ULL;
    }
    if (fPct > 100.0) {
        fPct = 100.0;
    }
    /* 向上取整，避免 nCount*fPct 截断后落到前一个桶 */
    nRank = (unsigned long long)(((double)nCount) * fPct * 0.01 + 0.999999);

    nAcc = 0ULL;
    for (i = 0; i < PERF_HIST_N; i++) {
        nAcc += (unsigned long long)pHist[i];
        if (nAcc >= nRank) {
            return PerfHistValue((unsigned int)i);
        }
    }
    return PerfHistValue((unsigned int)(PERF_HIST_N - 1));
}

#endif /* PERF_HIST_H__20261202 */
