/*
 * Copyright (c) Huawei Technologies Co., Ltd. 2026-2026. All rights reserved.
 * AIV+URMA PoC is licensed under Mulan PSL v2.
 * You can use this software according to the terms and conditions of the Mulan PSL v2.
 * You may obtain a copy of Mulan PSL v2 at:
 *          http://license.coscl.org.cn/MulanPSL2
 * THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY KIND,
 * EITHER EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO NON-INFRINGEMENT,
 * MERCHANTABILITY OR FIT FOR A PARTICULAR PURPOSE.
 * See the Mulan PSL v2 for more details.
 *
 * AIV 多通道校验内核（A5 / dav-3510，fatbin 设备侧编译单元；br_develop_910：classic 路径）。
 *   blockDim == 通道数：每个 AIV 核绑定一条独立通道（host 侧 channelTbl 按下标一一对应），
 *   搬运基址经 GM bufTbl 下发（[0]=对端起点常量锚，[1+2*core]=本地，[2+2*core]=对端），
 *   按核均分 perCore = size/channels——各核 slice 互不重叠（host 入参强校验整除）。
 *   提交路径（classic，CANN 9.1.0 无批量接口）：Nbi<false> 攒 WQE + 一次 Commit + Drain。
 *   全量清零（--verify-data，isRead 且 salt != 0 时启用）：Init 后、WQE 构建前，
 *     内核内 MTE3 以 32KB 分块 DataCopy(UB->GM) 清零本核 slice，fence 保证清零完成
 *     后才提交 WQE——替代 host aclrtMemset（其跨引擎次序未被 fence），清零周期写 word[8]。
 *   数据一致性校验（--verify-data，isRead 且 salt != 0 时启用）：Drain 后对本地 slice
 *     均匀采 16 点 GM 轮询读回，期望值 (wordIdx*K)^salt（与 host FillPattern 同式，
 *     K=POC_PATTERN_K），全部命中才算数据到达。三臂读回定位可见性机制：arm0 裸
 *     volatile 标量读；arm1 失配时行对齐 dci 后重读；arm2 失配时官方 PollCq 同款
 *     MTE2 DataCopy 32B 块 + SyncAction 双 fence + UB 读——任一臂命中即通过。
 *     等待周期回写 word[7]，超时（~500ms）报 0x9xx，失败取证 word[9]=arm0 值/
 *     word[10]=arm2 值/word[11]=救援臂掩码/word[12]=localBase——用于判别
 *     Drain/CQE 完成语义与 AIV 读路径的一致性域。
 *   E1 轮转判别模式（--verify-rotate，isRead bit1）：跳过内核内清零（排除 MTE3 脏行
 *     混淆——单独检验"CQE 完成时数据是否已可读"）；host 逐轮把 bufTbl 的 [2+2c] 远程项
 *     改写为轮转窗口（核 c 读远程 slice (c+round)%n），期望 wordIdx = (remoteBase+off-
 *     bufTbl[0])/8——上一轮陈旧数据必失配，freshness 不依赖清零。判读：drain 后 verify
 *     瞬时通过→CQE 语义成立（经典模式长等待=清零自伤）；仍需数据时间→CQE 恒早于数据。
 *   阶段耗时统计（AscendC::GetSystemCycle）：每核状态槽 word[1..9] = total/init/append/
 *   commit/drain 周期数、wqe 数、verify 等待、zero 清零与失败取证（布局见 poc_common.h
 *   尾注），host 侧按 total cycles 对 wall time 自动标定频率后折算各阶段 us 打印。
 * 单文件单 kernel（工具链约束），公共辅助在 poc_kernel_common.h。
 */

#include "poc_kernel_common.h"

// 参数拍平为标量（同 poc_hcomm_write.cpp：bisheng 会把 by-value 结构体参数降级为指针传递）；
// hostArgs = 7 个 uint64 + 8B overflow 尾槽 = 64B，与 fatbin __CCE_KernelArgSize NOTE 口径对齐
extern "C" __global__ __aicore__ void poc_hcomm_mc(uint64_t channelTbl, uint64_t bufTbl, uint64_t ioBytes,
                                                    uint64_t chunkSize, uint64_t isRead, uint64_t statusAddr,
                                                    uint64_t salt)
{
    const uint32_t core = GetBlockIdx();
    const uint64_t channel = *reinterpret_cast<__gm__ const uint64_t *>(channelTbl + core * sizeof(uint64_t));
    // bufTbl 布局：[0]=对端 buffer 起点（常量锚，E1 轮转不触碰——期望值公式基准），
    // [1+2*core]=本地基址，[2+2*core]=对端基址（E1 轮转模式下 host 逐轮改写为
    // slice (core+round)%n 的窗口——本核直接用表中值作 WQE 源，无需内核侧取模）
    const uint64_t remoteStart = *reinterpret_cast<__gm__ const uint64_t *>(bufTbl);
    const uint64_t localBase =
        *reinterpret_cast<__gm__ const uint64_t *>(bufTbl + (1 + core * 2) * sizeof(uint64_t));
    const uint64_t remoteBase =
        *reinterpret_cast<__gm__ const uint64_t *>(bufTbl + (2 + core * 2) * sizeof(uint64_t));
    // isRead 携带模式位：bit0=方向（1=read），bit1=E1 轮转模式（跳过内核清零——判别
    // "CQE 完成时数据是否已可读"，排除 MTE3 脏行混淆）
    const bool rotateMode = (isRead & 2ULL) != 0;
    PocMcKernelArgs args {};
    args.channel = channel;
    args.localBase = localBase;
    args.remoteBase = remoteBase;
    args.size = ioBytes;
    args.chunkSize = chunkSize;
    args.isRead = isRead & 1ULL;
    args.statusAddr = statusAddr + static_cast<uint64_t>(core) * 128;  // 每核独立 128B 状态槽（16 words）
    args.salt = salt;

    PocStatusWriter st;
    PocStatusInit(st, args.statusAddr);
    PocStatusSet(st, 0, POC_STAGE_ENTERED);

    int64_t cInit = 0;
    int64_t cAppend = 0;
    int64_t cCommit = 0;
    int64_t cDrain = 0;
    uint64_t nWqe = 0;
    const int64_t tStart = AscendC::GetSystemCycle();

    TBuf<TPosition::VECOUT> wsBuf;
    st.pipe.InitBuffer(wsBuf, POC_HCOMM_WS_SIZE);
    LocalTensor<uint8_t> ws = wsBuf.Get<uint8_t>();
    TBuf<TPosition::VECOUT> zeroBuf;        // verify 模式全量清零 staging（32KB 零镜像）
    LocalTensor<uint64_t> zeroUb;
    // 所有 TPipe InitBuffer 先于 hcomm.Init（先于任何使用，AscendC 惯例）
    st.pipe.InitBuffer(zeroBuf, POC_MC_ZERO_BLOCK);
    zeroUb = zeroBuf.Get<uint64_t>();

    // workspace 清零（对齐官方 asc-comm UT test_hcomm_urma_950.cpp 的 InitHcomm）：
    // hcomm 的 512B workspace 内含 CQE staging（cqeItem_ = wqeItem_[32]，偏移 128B），
    // Drain/PollCq 的 owner 位首次判定先于任何 GM 读——残留 UB 若为"已写"极性，完成
    // 判定整段跳过：用陈旧/垃圾 CQE 逐个 curTail++ 假完成，并把 sqCi 假写成 sqPi 使
    // 引擎跳过全部 WQE（零搬运 + 瞬时 Drain 伪影；跨轮残留同理——上一轮真 CQE 留在
    // workspace 里，下一轮必假完成）。清零后 owner 恒为"未写"极性，PollCq 走真轮询。
    __ubuf__ uint8_t *wsPtr = reinterpret_cast<__ubuf__ uint8_t *>(ws.GetPhyAddr());
    for (uint32_t i = 0; i < POC_HCOMM_WS_SIZE; i++) {
        wsPtr[i] = 0;
    }

    Hcomm<COMM_PROTOCOL_UBC_CTP> hcomm;
    int32_t ret = hcomm.Init(ws, POC_HCOMM_WS_SIZE);
    if (ret != 0) {
        PocStatusSet(st, 0, POC_STATUS_FAIL_BASE + 0x100 + ret);
        PocKernelEpilogue();
        return;
    }
    cInit = AscendC::GetSystemCycle() - tStart;  // 含 Init 阶段的 buffer 准备
    PocStatusSet(st, 0, POC_STAGE_INIT_OK);

    // ── 全量清零（--verify-data 经典模式，rotateMode 跳过）：内核内 MTE3 清零本地 slice ──
    // E1 轮转模式跳过清零正是判别实验要点：无 MTE3 脏行干扰下单独检验 CQE 完成语义——
    // drain 后 verify 瞬时通过=CQE 语义成立（经典模式的长等待=清零自伤）；仍需数据时间=CQE 恒早。
    // 动机：host memset 走 SDMA 引擎，其完成与 URMA 写/AIV 读之间的次序未被 fence；
    // 内核内 DataCopy(UB->GM) 与后续 WQE 数据落盘同流有序：清零完成（MTE3_S fence）后
    // 才进 append/commit，URMA 数据必在零之后到达——次序闭环，新鲜性不再依赖跨引擎
    // API 假设。分块 32KB；host 侧已校验 perCore 为 32 的倍数（DataCopy 最小粒度 32B）。
    // 清零周期写 word[8]。
    int64_t cZero = 0;
    if (args.isRead != 0 && args.salt != 0 && !rotateMode) {
        const int64_t tZero0 = AscendC::GetSystemCycle();
        const uint32_t zeroWords = POC_MC_ZERO_BLOCK / sizeof(uint64_t);
        for (uint32_t i = 0; i < zeroWords; i++) {
            zeroUb(i) = 0;
        }
        GlobalTensor<uint64_t> zeroGm;
        // 标量写 UB -> MTE3 读 UB 硬同步（事件 ID 与 PocStatusFlush 复用 0/1，前序配对均已完成）
        SetFlag<HardEvent::S_MTE3>(0);
        WaitFlag<HardEvent::S_MTE3>(0);
        uint64_t zOff = 0;
        while (zOff < args.size) {
            const uint64_t zLen = (args.size - zOff < POC_MC_ZERO_BLOCK) ? (args.size - zOff) : POC_MC_ZERO_BLOCK;
            zeroGm.SetGlobalBuffer(reinterpret_cast<__gm__ uint64_t *>(args.localBase + zOff),
                                   zLen / sizeof(uint64_t));
            DataCopy(zeroGm, zeroUb, zLen / sizeof(uint64_t));
            zOff += zLen;
        }
        // MTE3 读 UB 完成 -> 后续阶段硬同步：清零已执行完毕，才允许构建/提交 WQE
        SetFlag<HardEvent::MTE3_S>(1);
        WaitFlag<HardEvent::MTE3_S>(1);
        // 数据 cache 失效：MTE3 清零把 slice 的 L2 行打成脏零，而 URMA 引擎写 GM 不失效
        // AIV 的 L2——陈旧脏零行会遮蔽数据（verify volatile 读出 0）。此刻所有脏行内容
        // =零，clean 回写无害（GM 本来就是零）；失效后 URMA 数据落 GM 不再被遮蔽，
        // verify 读 L2 miss 从 GM 取真数据。时机唯一安全点：只能在 zero 之后——若在
        // verify 前对脏零行 clean，回写的零会覆盖已落盘的 URMA 数据。
        // dci() 实测无效（整 cache 指令够不到这些 L2 行，保留作 L1 域保险）；有效的
        // L2 逐行操作是官方 RoCE CacheWriteThrough 内部的 DataCacheCleanAndInvalid
        // （asc-comm hcomm_utils.h:140 同款）：对 16 个 verify 采样点逐行 clean+invalid，
        // 采样点公式与 verify 循环逐字一致（含 lastOff 钳位）
#if defined(__DAV_C310__)
        dci();
#endif
        {
            GlobalTensor<uint64_t> flushGm;
            flushGm.SetGlobalBuffer(reinterpret_cast<__gm__ uint64_t *>(args.localBase),
                                    args.size / sizeof(uint64_t));
            const uint64_t lastOff = (args.size >= 8) ? (args.size - 8) : 0;
            for (uint32_t k = 0; k < POC_MC_VERIFY_SAMPLES; k++) {
                uint64_t off = (((k + 1) * args.size) / (POC_MC_VERIFY_SAMPLES + 1)) & ~7ULL;
                if (off > lastOff) {
                    off = lastOff;
                }
                // 官方 CacheWriteThrough 恒在行对齐地址上调用（hcomm_utils.h:135 先对齐
                // 到行边界再按行步进）；此前 8B 对齐调用可能打偏（对齐差异是 H2 候选之一）
                DataCacheCleanAndInvalid<uint64_t, CacheLine::SINGLE_CACHE_LINE, DcciDst::CACHELINE_OUT>(
                    flushGm[(off & ~63ULL) >> 3]);
            }
        }
        cZero = AscendC::GetSystemCycle() - tZero0;
    }

    const uint64_t chunk = (args.chunkSize != 0) ? args.chunkSize : POC_DEFAULT_CHUNK;
    int32_t failCode = 0;

    // ── classic 路径：攒 WQE -> Commit -> Drain ──
    {
        const int64_t tAppend0 = AscendC::GetSystemCycle();
        uint64_t offset = 0;
        while (offset < args.size) {
            const uint64_t cur = (args.size - offset < chunk) ? (args.size - offset) : chunk;
            GM_ADDR dst = args.isRead ? reinterpret_cast<GM_ADDR>(args.localBase + offset)
                                       : reinterpret_cast<GM_ADDR>(args.remoteBase + offset);
            GM_ADDR src = args.isRead ? reinterpret_cast<GM_ADDR>(args.remoteBase + offset)
                                      : reinterpret_cast<GM_ADDR>(args.localBase + offset);
            if (args.isRead) {
                ret = hcomm.template ReadNbi<false>(args.channel, dst, src, cur);
            } else {
                ret = hcomm.template WriteNbi<false>(args.channel, dst, src, cur);
            }
            if (ret != 0) {
                failCode = 0x200 + static_cast<int32_t>(offset & 0xFFFF) + (ret << 16);
                break;
            }
            offset += cur;
            nWqe++;
        }
        cAppend = AscendC::GetSystemCycle() - tAppend0;
        if (failCode == 0) {
            PocStatusSet(st, 0, POC_STAGE_QUEUE_OK);
            const int64_t tCommit0 = AscendC::GetSystemCycle();
            ret = hcomm.Commit(args.channel);
            cCommit = AscendC::GetSystemCycle() - tCommit0;
            if (ret != 0) {
                failCode = 0x300 + ret;
            }
        }
        if (failCode == 0) {
            PocStatusSet(st, 0, POC_STAGE_COMMIT_OK);
            const int64_t tDrain0 = AscendC::GetSystemCycle();
            ret = hcomm.Drain(args.channel);
            cDrain = AscendC::GetSystemCycle() - tDrain0;
            if (ret != 0) {
                failCode = 0x400 + ret;
            }
        }
    }

    // ── verify 读回校验（--verify-data）：Drain 后轮询本地 slice 采样点直至数据到达 ──
    // 采样点在核 slice 内均匀分布（8B 对齐）；期望 wordIdx = (remoteBase+off-
    // remoteStart)/8——经典模式（remoteBase=remoteStart+core*size）即 (core*size+off)/8，
    // E1 轮转模式（远程项已轮转）即源 slice 的全局序号；期望值 = (wordIdx*K)^salt
    // （与 host FillPattern 完全同式）。
    // volatile GM 读防止编译器把轮询读外提成单次读。
    // 三臂读回（Layer 2 可见性定位实验，一次运行出全部答案）：
    //   arm0 裸 volatile 标量读（基线；官方代码从不这样读引擎写的 GM）；
    //   arm1 失配时对采样点行对齐 dcci（clean+invalid）后重读——测"首读把陈旧零
    //        fetch 进 L2 后永远命中"（CQE 先于数据落盘场景，失效强制重取 GM）；
    //   arm2 失配时官方 PollCq 同款路径：MTE2 DataCopy 32B 块 GM->UB + SyncAction
    //        双 fence + UB 读（hcomm_aiv_urma.h:342-344）——测"标量读与引擎写
    //        不同一致性域"。任一臂命中即视为数据到达。
    // 取证：word[9]=arm0 失配值，word[10]=arm2 失配值，word[11]=救援臂掩码
    // （bit0=arm1 救活、bit1=arm2 救活，host 逐轮打印），word[12]=本核 localBase
    // （地址分叉排查）。MTE2 staging 复用 zeroUb 前 32B（zero 阶段已完成；官方
    // cqeItem_ 同为 VECOUT 位收 MTE2 写）。
    int64_t cVerify = 0;
    uint64_t gotBad = 0;  // verify 失败取证：首个不匹配采样点 arm0 实际值（成功时保持 0）
    uint64_t gotM = 0;    // verify 失败取证：同采样点 arm2（MTE2）读到的值
    uint32_t varm = 0;    // verify 救援臂掩码：bit0=arm1（dci 后重读）救活，bit1=arm2（MTE2）救活
    if (args.isRead != 0 && args.salt != 0 && failCode == 0) {
        const uint64_t lastOff = (args.size >= 8) ? (args.size - 8) : 0;
        GlobalTensor<uint64_t> probeGm;  // arm2 源：采样点所在 32B 块
        GlobalTensor<uint64_t> flushGm;  // arm1 行对齐 dcci 操作张量
        flushGm.SetGlobalBuffer(reinterpret_cast<__gm__ uint64_t *>(args.localBase),
                                args.size / sizeof(uint64_t));
        // arm2 UB staging 标量读指针（与 workspace 清零同款 GetPhyAddr 模式；LocalTensor
        // 的 operator[] 返回视图而非值，不能直接读标量）
        const __ubuf__ uint64_t *probeUb =
            reinterpret_cast<const __ubuf__ uint64_t *>(zeroUb.GetPhyAddr());
        const int64_t tVerify0 = AscendC::GetSystemCycle();
        uint32_t kBad = POC_MC_VERIFY_SAMPLES;
        while (true) {
            kBad = POC_MC_VERIFY_SAMPLES;
            for (uint32_t k = 0; k < POC_MC_VERIFY_SAMPLES; k++) {
                uint64_t off = (((k + 1) * args.size) / (POC_MC_VERIFY_SAMPLES + 1)) & ~7ULL;
                if (off > lastOff) {
                    off = lastOff;
                }
                const uint64_t wordIdx = (args.remoteBase + off - remoteStart) >> 3;
                const uint64_t expect = (wordIdx * POC_PATTERN_K) ^ args.salt;
                // arm0：裸 volatile 标量读
                const volatile __gm__ uint64_t *slot =
                    reinterpret_cast<volatile __gm__ uint64_t *>(args.localBase + off);
                if (*slot == expect) {
                    continue;
                }
                // arm1：行对齐 dcci + 重读（此刻行必为 clean——zero 期已失效过、MTE3 不再
                // 触碰——clean 无回写，不会破坏已落盘数据；安全时机论证见 zero 段注释）
                DataCacheCleanAndInvalid<uint64_t, CacheLine::SINGLE_CACHE_LINE, DcciDst::CACHELINE_OUT>(
                    flushGm[(off & ~63ULL) >> 3]);
                if (*slot == expect) {
                    varm |= 0x1U;
                    continue;
                }
                // arm2：官方 PollCq 同款 MTE2 DataCopy 32B 块 + 双 fence + UB 读
                probeGm.SetGlobalBuffer(
                    reinterpret_cast<__gm__ uint64_t *>(args.localBase + (off & ~31ULL)), 4);
                SyncAction<HardEvent::S_MTE2>();
                DataCopy(zeroUb, probeGm, 4);
                SyncAction<HardEvent::MTE2_S>();
                const uint64_t got2 = probeUb[(off & 31ULL) >> 3];
                if (got2 == expect) {
                    varm |= 0x2U;
                    continue;
                }
                kBad = k;
                gotBad = *slot;
                gotM = got2;
                break;
            }
            if (kBad == POC_MC_VERIFY_SAMPLES) {
                break;  // 全部采样点命中（任一臂）：数据已对内核可见
            }
            if (AscendC::GetSystemCycle() - tVerify0 > POC_MC_VERIFY_TIMEOUT_CYC) {
                break;  // 超时：数据未按期到达
            }
        }
        cVerify = AscendC::GetSystemCycle() - tVerify0;
        if (kBad != POC_MC_VERIFY_SAMPLES) {
            failCode = 0x900 + static_cast<int32_t>(kBad);  // 0x9xx = verify 读回校验失败
        }
    }

    // 阶段统计回写：word[1]=total, [2]=init, [3]=append, [4]=commit, [5]=drain,
    // [6]=wqe 数, [7]=verify 等待, [8]=zero 内核内清零周期, [9]=verify 失败取证值
    // （arm0）, [10]=verify 失败取证值（arm2 MTE2）, [11]=verify 救援臂掩码（bit0=arm1
    // 行对齐 dci、bit1=arm2 MTE2）, [12]=本核 localBase
    const int64_t tEnd = AscendC::GetSystemCycle();
    PocStatusSet(st, 1, static_cast<uint64_t>(tEnd - tStart));
    PocStatusSet(st, 2, static_cast<uint64_t>(cInit));
    PocStatusSet(st, 3, static_cast<uint64_t>(cAppend));
    PocStatusSet(st, 4, static_cast<uint64_t>(cCommit));
    PocStatusSet(st, 5, static_cast<uint64_t>(cDrain));
    PocStatusSet(st, 6, nWqe);
    PocStatusSet(st, 7, static_cast<uint64_t>(cVerify));
    PocStatusSet(st, 8, static_cast<uint64_t>(cZero));
    PocStatusSet(st, 9, gotBad);
    PocStatusSet(st, 10, gotM);
    PocStatusSet(st, 11, static_cast<uint64_t>(varm));
    PocStatusSet(st, 12, args.localBase);
    PocStatusSet(st, 0, (failCode == 0) ? POC_STATUS_OK : (POC_STATUS_FAIL_BASE + failCode));
    PocKernelEpilogue();  // c310 平台收尾约定，所有核无条件执行
}
// host 侧启动：poc_main.cpp aclrtBinaryGetFunction("poc_hcomm_mc")
// + aclrtLaunchKernelWithHostArgs(AIV, blockDim=通道数)
