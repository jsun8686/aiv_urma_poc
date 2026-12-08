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
 * AIV 多通道批量接口摸底 kernel（A5 / dav-3510，fatbin 设备侧编译单元）。
 *   blockDim == 通道数：每个 AIV 核绑定一条独立通道（host 侧 channelTbl 按下标一一对应），
 *   搬运基址经 GM bufTbl 交错下发（[2*core]=本地，[2*core+1]=对端）：复制模式全表同值，
 *   --verify-data 模式各核独立切分（每核 size/channels，互不重叠），内核对两者无感知差异。
 *   两种提交模式（由 commitWqe 选择）：
 *     commitWqe == 0：classic 路径，Nbi<false> 攒 WQE + 一次 Commit + Drain；
 *     commitWqe >  0：batch 路径，MakeBatchHandle + Nbi(batchHandle) 追加，
 *                    每 commitWqe 个 WQE 一次 BatchCommit，收尾 Drain(batchHandle)。
 *   全量清零（--verify-data，isRead 且 salt != 0 时启用）：Init 后、WQE 构建前，
 *     内核内 MTE3 以 32KB 分块 DataCopy(UB->GM) 清零本核 slice，fence 保证清零完成
 *     后才提交 WQE——替代 host aclrtMemset（其跨引擎次序未被 fence），清零周期写 word[8]。
 *   数据一致性校验（--verify-data，isRead 且 salt != 0 时启用）：Drain 后对本地 slice
 *     均匀采 16 点 GM 轮询读回（volatile 防编译器外提），期望值 (wordIdx*K)^salt，
 *     全部命中才算数据到达；等待周期回写状态槽 word[7]，超时（~500ms）报 0x9xx，
 *     失败时首个不匹配点实际值写 word[9]——用于判别 Drain/CQE 完成语义是否覆盖
 *     "数据已写入本地目的地址"。
 *   阶段耗时统计（AscendC::GetSystemCycle，与生产 HCCL AIV 代码同款接口）：
 *     每核状态槽 word[1..9] = total/init/append/commit/drain 周期数、wqe 数、
 *     verify 等待、zero 清零与失败取证（布局见 poc_common.h 尾注），
 *     host 侧按 total cycles 对 wall time 自动标定频率后折算各阶段 us 打印。
 * 单文件单 kernel（工具链约束），公共辅助在 poc_kernel_common.h。
 */

#include "poc_kernel_common.h"

// 参数拍平为标量（同 poc_hcomm_write.cpp：bisheng 会把 by-value 结构体参数降级为指针传递）
extern "C" __global__ __aicore__ void poc_hcomm_mc(uint64_t channelTbl, uint64_t bufTbl, uint64_t ioBytes,
                                                    uint64_t chunkSize, uint64_t commitWqe,
                                                    uint64_t isRead, uint64_t statusAddr, uint64_t salt)
{
    const uint32_t core = GetBlockIdx();
    const uint64_t channel = *reinterpret_cast<__gm__ const uint64_t *>(channelTbl + core * sizeof(uint64_t));
    // bufTbl 交错布局：[2*core]=本地基址，[2*core+1]=对端基址
    const uint64_t localBase = *reinterpret_cast<__gm__ const uint64_t *>(bufTbl + core * 2 * sizeof(uint64_t));
    const uint64_t remoteBase =
        *reinterpret_cast<__gm__ const uint64_t *>(bufTbl + (core * 2 + 1) * sizeof(uint64_t));
    PocMcKernelArgs args {};
    args.channel = channel;
    args.localBase = localBase;
    args.remoteBase = remoteBase;
    args.size = ioBytes;
    args.chunkSize = chunkSize;
    args.commitWqe = commitWqe;
    args.isRead = isRead;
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
    TBuf<TPosition::VECOUT> batchBuf;       // batch 路径的 WQE staging buffer（仅 batch 模式 InitBuffer）
    LocalTensor<uint8_t> batchBase;         // 对应视图，MakeBatchHandle 使用
    TBuf<TPosition::VECOUT> zeroBuf;        // verify 模式全量清零 staging（仅 verify 模式 InitBuffer）
    LocalTensor<uint64_t> zeroUb;           // 32KB 零镜像，分块 DataCopy 到本地 slice

    Hcomm<COMM_PROTOCOL_UBC_CTP> hcomm;
    int32_t ret = hcomm.Init(ws, POC_HCOMM_WS_SIZE);
    if (ret != 0) {
        PocStatusSet(st, 0, POC_STATUS_FAIL_BASE + 0x100 + ret);
        PocKernelEpilogue();
        return;
    }
    if (args.commitWqe != 0) {
        st.pipe.InitBuffer(batchBuf, POC_MC_BATCH_BUF_SIZE);
        batchBase = batchBuf.Get<uint8_t>();
    }
    cInit = AscendC::GetSystemCycle() - tStart;  // 含 Init/MakeBatchHandle 阶段的 buffer 准备
    PocStatusSet(st, 0, POC_STAGE_INIT_OK);

    // ── 全量清零（--verify-data）：内核内 MTE3 清零本地 slice，替代 host aclrtMemset ──
    // 动机：host memset 走 SDMA 引擎，其完成与 URMA 写/AIV 读之间的次序未被 fence
    // （多轮 verify 0x900 失败的头号嫌疑）；内核内 DataCopy(UB->GM) 与后续 WQE 数据落盘
    // 同流有序：清零完成（MTE3_S fence）后才进 append/commit，URMA 数据必在零之后到达
    // ——次序闭环，新鲜性不再依赖跨引擎 API 假设。清零周期写 word[8]。
    // 分块 32KB；host 侧已校验 perCore 为 32 的倍数（DataCopy 最小粒度 32B）。
    int64_t cZero = 0;
    if (args.isRead != 0 && args.salt != 0) {
        const int64_t tZero0 = AscendC::GetSystemCycle();
        st.pipe.InitBuffer(zeroBuf, POC_MC_ZERO_BLOCK);
        zeroUb = zeroBuf.Get<uint64_t>();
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
        cZero = AscendC::GetSystemCycle() - tZero0;
    }

    const uint64_t chunk = (args.chunkSize != 0) ? args.chunkSize : POC_DEFAULT_CHUNK;
    int32_t failCode = 0;

    if (args.commitWqe == 0) {
        // ── classic 路径：攒 WQE -> Commit -> Drain ──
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
    } else {
        // ── batch 路径：MakeBatchHandle -> 追加 Nbi -> 周期 BatchCommit -> Drain(handle) ──
        auto bh = hcomm.MakeBatchHandle(args.channel, batchBase, POC_MC_BATCH_BUF_SIZE);
        PocStatusSet(st, 0, POC_STAGE_BATCH_OK);

        const int64_t tAppend0 = AscendC::GetSystemCycle();
        uint64_t offset = 0;
        uint32_t pending = 0;
        while (offset < args.size && failCode == 0) {
            const uint64_t cur = (args.size - offset < chunk) ? (args.size - offset) : chunk;
            GM_ADDR dst = args.isRead ? reinterpret_cast<GM_ADDR>(args.localBase + offset)
                                       : reinterpret_cast<GM_ADDR>(args.remoteBase + offset);
            GM_ADDR src = args.isRead ? reinterpret_cast<GM_ADDR>(args.remoteBase + offset)
                                       : reinterpret_cast<GM_ADDR>(args.localBase + offset);
            // 批量接口 len 为 uint32_t，host 侧已约束 chunk <= UINT32_MAX
            if (args.isRead) {
                ret = hcomm.ReadNbi(bh, dst, src, static_cast<uint32_t>(cur));
            } else {
                ret = hcomm.WriteNbi(bh, dst, src, static_cast<uint32_t>(cur));
            }
            if (ret != 0) {
                failCode = 0x600 + static_cast<int32_t>(offset & 0xFFFF) + (ret << 16);
                break;
            }
            offset += cur;
            pending++;
            nWqe++;
            if (pending == args.commitWqe) {
                const int64_t tCommit0 = AscendC::GetSystemCycle();
                ret = hcomm.BatchCommit(bh);
                cCommit += AscendC::GetSystemCycle() - tCommit0;
                if (ret != 0) {
                    failCode = 0x700 + static_cast<int32_t>(pending);
                    break;
                }
                pending = 0;
            }
        }
        if (failCode == 0 && pending != 0) {
            const int64_t tCommit0 = AscendC::GetSystemCycle();
            ret = hcomm.BatchCommit(bh);
            cCommit += AscendC::GetSystemCycle() - tCommit0;
            if (ret != 0) {
                failCode = 0x700 + static_cast<int32_t>(pending);
            }
        }
        cAppend = AscendC::GetSystemCycle() - tAppend0 - cCommit;  // 循环总耗时扣除 commit 累计
        if (failCode == 0) {
            PocStatusSet(st, 0, POC_STAGE_COMMIT_OK);
            const int64_t tDrain0 = AscendC::GetSystemCycle();
            ret = hcomm.Drain(bh);
            cDrain = AscendC::GetSystemCycle() - tDrain0;
            if (ret != 0) {
                failCode = 0x800 + ret;
            }
        }
    }

    // ── verify 读回校验（--verify-data）：Drain 后轮询本地 slice 采样点直至数据到达 ──
    // 采样点在核 slice 内均匀分布（8B 对齐）；甲方案连续切分布局下，缓冲区相对字序号
    // = (core*size + off)/8，期望值 = (wordIdx*K)^salt（与 host FillPattern 完全同式）。
    // volatile GM 读防止编译器把轮询读外提成单次读。
    int64_t cVerify = 0;
    uint64_t gotBad = 0;  // verify 失败取证：首个不匹配采样点的实际值（成功时保持 0）
    if (args.isRead != 0 && args.salt != 0 && failCode == 0) {
        const uint64_t lastOff = (args.size >= 8) ? (args.size - 8) : 0;
        const int64_t tVerify0 = AscendC::GetSystemCycle();
        uint32_t kBad = POC_MC_VERIFY_SAMPLES;
        while (true) {
            kBad = POC_MC_VERIFY_SAMPLES;
            for (uint32_t k = 0; k < POC_MC_VERIFY_SAMPLES; k++) {
                uint64_t off = (((k + 1) * args.size) / (POC_MC_VERIFY_SAMPLES + 1)) & ~7ULL;
                if (off > lastOff) {
                    off = lastOff;
                }
                const volatile __gm__ uint64_t *slot =
                    reinterpret_cast<volatile __gm__ uint64_t *>(args.localBase + off);
                const uint64_t got = *slot;
                const uint64_t wordIdx = (static_cast<uint64_t>(core) * args.size + off) >> 3;
                const uint64_t expect = (wordIdx * POC_PATTERN_K) ^ args.salt;
                if (got != expect) {
                    kBad = k;
                    gotBad = got;
                    break;
                }
            }
            if (kBad == POC_MC_VERIFY_SAMPLES) {
                break;  // 全部采样点命中：数据已对内核可见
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
    PocStatusSet(st, 0, (failCode == 0) ? POC_STATUS_OK : (POC_STATUS_FAIL_BASE + failCode));
    PocKernelEpilogue();  // c310 平台收尾约定，所有核无条件执行
}
// host 侧启动：poc_main.cpp aclrtBinaryGetFunction("poc_hcomm_mc")
// + aclrtLaunchKernelWithHostArgs(AIV, blockDim=通道数)
