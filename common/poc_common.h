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
 */

#ifndef AIV_URMA_POC_COMMON_H
#define AIV_URMA_POC_COMMON_H

#include <cstdint>

// Host 与 AIV 内核共用的下传参数（布局两端一致，勿随意改字段顺序）
struct PocKernelArgs {
    uint64_t channel;     // HcommChannelCreate 返回的 ChannelHandle
    uint64_t localAddr;   // 本端 GM buffer 地址
    uint64_t remoteAddr;  // 对端 GM buffer 地址（HcommMemImport 得到的 remoteMem.addr）
    uint64_t size;        // 本次搬运总字节数
    uint64_t chunkSize;   // 每次 WriteNbi/ReadNbi 的分块字节数
    uint64_t statusAddr;  // GM 状态回写地址：0=pending, 1=ok, 0x1000+ret=fail
};

constexpr uint64_t POC_STATUS_PENDING = 0;
constexpr uint64_t POC_STATUS_OK = 1;
constexpr uint64_t POC_STATUS_FAIL_BASE = 0x1000;

// 诊断阶段标记（kernel 内逐阶段回写，均为非 0 值，与 memset 初值/PENDING 可区分）：
// 若 host 读到 0 说明 kernel 一行都没执行（或 statusAddr 失效）；
// 读到某个阶段标记说明 kernel 停在该阶段与下一阶段之间。
constexpr uint64_t POC_STAGE_ENTERED = 0xE1;    // 已进入 kernel（block0）
constexpr uint64_t POC_STAGE_INIT_OK = 0xE2;    // Hcomm Init 成功
constexpr uint64_t POC_STAGE_QUEUE_OK = 0xE3;   // 分块 WriteNbi/ReadNbi 全部入队
constexpr uint64_t POC_STAGE_COMMIT_OK = 0xE4;  // Commit 成功（Drain 前）
constexpr uint64_t POC_STAGE_BATCH_OK = 0xE5;   // batch 路径 MakeBatchHandle 成功（仅 poc_hcomm_mc）

// poc_hcomm_mc（多通道批量摸底 kernel）下传参数；commitWqe==0 走 classic 路径，>0 走 batch 路径
struct PocMcKernelArgs {
    uint64_t channel;     // 本核绑定的 ChannelHandle（host 经 GM channelTbl 按下标下发）
    uint64_t localBase;   // 本核搬运基址-本地（host 经 GM bufTbl[2*core] 下发，各核独立）
    uint64_t remoteBase;  // 本核搬运基址-对端（GM bufTbl[2*core+1]；read=远端源，write=远端目的）
    uint64_t size;        // 单核搬运总字节数（各核相同；verify-data 模式为 size/channels）
    uint64_t chunkSize;   // 每次 Nbi 的分块字节数（batch 路径受 uint32_t len 约束）
    uint64_t commitWqe;   // batch 路径每多少次追加做一次 BatchCommit；0 = classic 路径
    uint64_t isRead;      // 1=对端->本地（ReadNbi），0=本地->对端（WriteNbi）
    uint64_t statusAddr;  // 本核状态槽基址（host 分配 blockDim*64B，每核 64B 槽）
    uint64_t salt;        // 数据校验盐：0=关闭校验；非 0 时 Drain 后对本地 slice 采样轮询校验
};

constexpr uint32_t POC_MC_BATCH_BUF_SIZE = 2048;   // 批量 WQE 准备缓冲：32 WQEBB，与 hcomm 批量路径对齐
constexpr uint32_t POC_MC_BATCH_WQEBB_MAX = POC_MC_BATCH_BUF_SIZE / 64;  // 单批最大 WQE 数（每 WQEBB 64B）

// --verify-data（数据一致性校验）模式共用常量
constexpr uint64_t POC_PATTERN_K = 0x9E3779B97F4A7C15ULL;  // FillPattern 乘子（host/内核共用）
constexpr uint32_t POC_MC_VERIFY_SAMPLES = 16;             // 每核 slice 的读回采样点数
constexpr uint64_t POC_MC_VERIFY_TIMEOUT_CYC = 500000000ULL;  // 采样轮询超时（计数器 ~1GHz，约 500ms）
constexpr uint32_t POC_MC_ZERO_BLOCK = 32 * 1024;  // 内核内全量清零：单次 DataCopy(UB->GM) 分块 32KB

// 状态槽（每核一页 128B = 16 x u64，host 按 blockDim*128B 分配）：
//   word[0]=状态/阶段标记  [1]=total [2]=init [3]=append [4]=commit [5]=drain [6]=wqe 数
//   [7]=verify 等待周期    [8]=zero(内核内清零) 周期  [9]=verify 失败取证（首个不匹配点实际值）
//   [10..15] 预留

// 默认参数
constexpr uint64_t POC_DEFAULT_BUF_SIZE = 1ULL << 20;  // 1MB
constexpr uint64_t POC_DEFAULT_CHUNK = 64ULL << 10;    // 64KB
constexpr uint16_t POC_DEFAULT_OOB_PORT = 26000;       // PoC 自己的 TCP 带外通道
constexpr uint16_t POC_DEFAULT_HCOMM_PORT = 60001;     // AivUrmaChannel OOB socket（对齐 hcomm 默认值）

// TCP 带外交换的消息（固定小包，足够 PoC 使用）
constexpr uint32_t POC_MSG_MAGIC = 0x506F6350;  // "PoCP"
constexpr uint32_t POC_MAX_MEM_DESC = 4096;

#endif  // AIV_URMA_POC_COMMON_H
