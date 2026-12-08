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
 * PoC 内核公共部分（write/read 两个 kernel 文件共用）。
 * 本工程走 ASC 语言路径（find_package(ASC) + LANGUAGE ASC，bisheng 一次编译）：
 *   - kernel 函数用 __vector__ 修饰，类型标识/注册/镜像内嵌由编译器自动生成
 *   - 无需手写 .ascend.meta 段与 EXPORT_AIV_META_INFO（那是 tikcpp ascendc_library 路径的做法）
 * 注意：每个编译单元只定义一个 kernel 函数（工具链约束），公共辅助提取到本头文件。
 */

#ifndef POC_KERNEL_COMMON_H
#define POC_KERNEL_COMMON_H

#include "kernel_operator.h"
#include "adv_api/hcomm/hcomm.h"
#include "poc_common.h"

using namespace AscendC;

constexpr uint32_t POC_HCOMM_WS_SIZE = 512;  // HCOMM_URMA_TMP_BUF_SIZE，32 字节对齐由 TBuf 保证

// 状态页写回：AIV 核内裸指针标量 GM store 对 host 不可见（950 平台约束），状态统一经
// UB 镜像 + DataCopy（MTE3）写回 GM——与官方算子的标准写回路径一致。DataCopy 最小粒度
// 32B，故状态页 128B（16 x u64：word[0]=状态 [1..9]=total/init/append/commit/drain/wqe/
// verify/zero/取证，布局见 poc_common.h 尾注）整页镜像在 UB，每次更新整页刷出，
// 标量写 UB 与 MTE3 之间以 SetFlag/WaitFlag 硬同步。
struct PocStatusWriter {
    TPipe pipe;                     // 与传输 workspace 共用一个 TPipe（AscendC 惯例单 pipe）
    TBuf<TPosition::VECOUT> buf;    // 128B 状态页镜像
    LocalTensor<uint64_t> ub;
    uint64_t gmAddr = 0;
};

static inline __aicore__ void PocStatusInit(PocStatusWriter &w, uint64_t statusAddr)
{
    w.gmAddr = statusAddr;
    if (statusAddr == 0) {
        return;
    }
    w.pipe.InitBuffer(w.buf, 128);
    w.ub = w.buf.Get<uint64_t>();
    for (uint32_t i = 0; i < 16; i++) {
        w.ub(i) = 0;
    }
}

// 标量写 UB 与 MTE3 读 UB 之间、以及 MTE3 读 UB 与下一次标量改写之间的硬同步
static inline __aicore__ void PocStatusFlush(PocStatusWriter &w)
{
    if (w.gmAddr == 0) {
        return;
    }
    constexpr TEventID evtSMte3 = 0;
    constexpr TEventID evtMte3S = 1;
    SetFlag<HardEvent::S_MTE3>(evtSMte3);
    WaitFlag<HardEvent::S_MTE3>(evtSMte3);
    GlobalTensor<uint64_t> gm;
    gm.SetGlobalBuffer(reinterpret_cast<__gm__ uint64_t *>(w.gmAddr), 16);
    DataCopy(gm, w.ub, 16);  // UB -> GM 整页 128B
    SetFlag<HardEvent::MTE3_S>(evtMte3S);
    WaitFlag<HardEvent::MTE3_S>(evtMte3S);
}

static inline __aicore__ void PocStatusSet(PocStatusWriter &w, uint32_t idx, uint64_t value)
{
    if (w.gmAddr == 0) {
        return;
    }
    w.ub(idx) = value;
    PocStatusFlush(w);
}

// c310 收尾 flush：950 平台 kernel 收尾约定（auto-gen/ascc stub 生成器对每个 kernel
// 恒追加 pipe_barrier/dsb/dci 同序列）。本工程为 fatbin 纯设备编译、不经过 stub 生成器，
// 手动补齐以对齐平台约定。
static inline __aicore__ void PocKernelEpilogue()
{
#if defined(__DAV_C310__)
    pipe_barrier(PIPE_ALL);
    dsb(mem_dsb_t::DSB_ALL);
    dci();
#endif
}

// 传输公共实现：Init(512B UB workspace) -> 分块 Nbi(commit=false) -> Commit -> Drain
// 错误码分段：0x1xx=Init 失败、0x2xx=分块 Nbi 失败（内嵌偏移与返回码）、0x3xx=Commit、0x4xx=Drain
static inline __aicore__ int32_t PocTransferImpl(const PocKernelArgs *args, bool isRead,
                                                 PocStatusWriter &w)
{
    // 官方 01 示例：hcomm workspace 用 VECOUT 位置；与状态页共用 w.pipe
    TBuf<TPosition::VECOUT> wsBuf;
    w.pipe.InitBuffer(wsBuf, POC_HCOMM_WS_SIZE);
    LocalTensor<uint8_t> ws = wsBuf.Get<uint8_t>();

    // workspace 清零（对齐官方 asc-comm UT 的 InitHcomm；机制详见 poc_hcomm_mc.cpp 同款
    // 注释）：hcomm 的 CQE staging 残留会让 Drain/PollCq 的 owner 首检在"已写"极性上
    // 跳过真轮询，假完成回写 sqCi 导致引擎跳过 WQE——跨轮/跨进程 UB 残留均可触发
    __ubuf__ uint8_t *wsPtr = reinterpret_cast<__ubuf__ uint8_t *>(ws.GetPhyAddr());
    for (uint32_t i = 0; i < POC_HCOMM_WS_SIZE; i++) {
        wsPtr[i] = 0;
    }

    Hcomm<COMM_PROTOCOL_UBC_CTP> hcomm;
    int32_t ret = hcomm.Init(ws, POC_HCOMM_WS_SIZE);
    if (ret != 0) {
        return 0x100 + ret;  // Init 失败
    }
    PocStatusSet(w, 0, POC_STAGE_INIT_OK);

    const uint64_t chunk = (args->chunkSize != 0) ? args->chunkSize : POC_DEFAULT_CHUNK;
    uint64_t offset = 0;
    while (offset < args->size) {
        const uint64_t cur = (args->size - offset < chunk) ? (args->size - offset) : chunk;
        // 注意：GM_ADDR 是宏，const 不能加在 GM_ADDR 前（会展开成底层 const，与 WriteNbi/ReadNbi 形参冲突）
        GM_ADDR dst = isRead ? reinterpret_cast<GM_ADDR>(args->localAddr + offset)
                             : reinterpret_cast<GM_ADDR>(args->remoteAddr + offset);
        GM_ADDR src = isRead ? reinterpret_cast<GM_ADDR>(args->remoteAddr + offset)
                             : reinterpret_cast<GM_ADDR>(args->localAddr + offset);
        // write/read 均使用 commit=false 先攒 WQE，循环结束后统一 Commit，验证批量提交路径
        if (isRead) {
            ret = hcomm.template ReadNbi<false>(args->channel, dst, src, cur);
        } else {
            ret = hcomm.template WriteNbi<false>(args->channel, dst, src, cur);
        }
        if (ret != 0) {
            return 0x200 + static_cast<int32_t>(offset & 0xFFFF) + (ret << 16);  // 分块失败，编码偏移与返回码
        }
        offset += cur;
    }

    PocStatusSet(w, 0, POC_STAGE_QUEUE_OK);

    // 发布循环中攒下的 WQE
    ret = hcomm.Commit(args->channel);
    if (ret != 0) {
        return 0x300 + ret;  // Commit 失败
    }
    PocStatusSet(w, 0, POC_STAGE_COMMIT_OK);
    ret = hcomm.Drain(args->channel);
    if (ret != 0) {
        return 0x400 + ret;  // Drain 失败（超时/通道异常）
    }
    return 0;
}

#endif  // POC_KERNEL_COMMON_H
