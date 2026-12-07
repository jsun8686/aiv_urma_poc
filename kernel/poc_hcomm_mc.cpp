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
 *   各核并行以对端 GM <-> 本地 GM 搬运 ioBytes 字节，逐核独立状态槽回写。
 *   两种提交模式（由 commitWqe 选择）：
 *     commitWqe == 0：classic 路径，Nbi<false> 攒 WQE + 一次 Commit + Drain；
 *     commitWqe >  0：batch 路径，MakeBatchHandle + Nbi(batchHandle) 追加，
 *                    每 commitWqe 个 WQE 一次 BatchCommit，收尾 Drain(batchHandle)。
 *   阶段耗时统计（AscendC::GetSystemCycle，与生产 HCCL AIV 代码同款接口）：
 *     每核状态槽 word[1..6] = total/init/append/commit/drain 周期数与 WQE 数，
 *     host 侧按 total cycles 对 wall time 自动标定频率后折算各阶段 us 打印。
 * 单文件单 kernel（工具链约束），公共辅助在 poc_kernel_common.h。
 */

#include "poc_kernel_common.h"

// 参数拍平为标量（同 poc_hcomm_write.cpp：bisheng 会把 by-value 结构体参数降级为指针传递）
extern "C" __global__ __aicore__ void poc_hcomm_mc(uint64_t channelTbl, uint64_t localAddr,
                                                   uint64_t remoteAddr, uint64_t ioBytes,
                                                   uint64_t chunkSize, uint64_t commitWqe,
                                                   uint64_t isRead, uint64_t statusAddr)
{
    const uint32_t core = GetBlockIdx();
    const uint64_t channel = *reinterpret_cast<__gm__ const uint64_t *>(channelTbl + core * sizeof(uint64_t));
    PocMcKernelArgs args {};
    args.channel = channel;
    args.localAddr = localAddr;
    args.remoteAddr = remoteAddr;
    args.size = ioBytes;
    args.chunkSize = chunkSize;
    args.commitWqe = commitWqe;
    args.isRead = isRead;
    args.statusAddr = statusAddr + static_cast<uint64_t>(core) * 64;  // 每核独立 64B 状态槽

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

    const uint64_t chunk = (args.chunkSize != 0) ? args.chunkSize : POC_DEFAULT_CHUNK;
    int32_t failCode = 0;

    if (args.commitWqe == 0) {
        // ── classic 路径：攒 WQE -> Commit -> Drain ──
        const int64_t tAppend0 = AscendC::GetSystemCycle();
        uint64_t offset = 0;
        while (offset < args.size) {
            const uint64_t cur = (args.size - offset < chunk) ? (args.size - offset) : chunk;
            GM_ADDR dst = args.isRead ? reinterpret_cast<GM_ADDR>(args.localAddr + offset)
                                      : reinterpret_cast<GM_ADDR>(args.remoteAddr + offset);
            GM_ADDR src = args.isRead ? reinterpret_cast<GM_ADDR>(args.remoteAddr + offset)
                                      : reinterpret_cast<GM_ADDR>(args.localAddr + offset);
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
            GM_ADDR dst = args.isRead ? reinterpret_cast<GM_ADDR>(args.localAddr + offset)
                                      : reinterpret_cast<GM_ADDR>(args.remoteAddr + offset);
            GM_ADDR src = args.isRead ? reinterpret_cast<GM_ADDR>(args.remoteAddr + offset)
                                      : reinterpret_cast<GM_ADDR>(args.localAddr + offset);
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

    // 阶段统计回写：word[1]=total, [2]=init, [3]=append, [4]=commit, [5]=drain, [6]=wqe 数
    const int64_t tEnd = AscendC::GetSystemCycle();
    PocStatusSet(st, 1, static_cast<uint64_t>(tEnd - tStart));
    PocStatusSet(st, 2, static_cast<uint64_t>(cInit));
    PocStatusSet(st, 3, static_cast<uint64_t>(cAppend));
    PocStatusSet(st, 4, static_cast<uint64_t>(cCommit));
    PocStatusSet(st, 5, static_cast<uint64_t>(cDrain));
    PocStatusSet(st, 6, nWqe);
    PocStatusSet(st, 0, (failCode == 0) ? POC_STATUS_OK : (POC_STATUS_FAIL_BASE + failCode));
    PocKernelEpilogue();  // c310 平台收尾约定，所有核无条件执行
}
// host 侧启动：poc_main.cpp aclrtBinaryGetFunction("poc_hcomm_mc")
// + aclrtLaunchKernelWithHostArgs(AIV, blockDim=通道数)
