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
 * AIV+URMA 直驱 PoC（阶段 0）：
 *   Host 纯 HCOMM 控制面（Endpoint/MemReg/Export/Import + COMM_ENGINE_AIV 通道）
 *   + AIV 内核 AscendC::Hcomm<UBC_CTP> WriteNbi/ReadNbi/Commit/Drain 数据面。
 *   两机各跑一个角色：--role server（数据接收方）/ --role client（数据发起方）。
 */

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <unistd.h>
#include <vector>

#include "hcomm/hcomm_res.h"
#include "poc_api.h"
#include "poc_common.h"
#include "poc_eid.h"
#include "poc_tcp.h"

// 方案 B：kernel 由 ascendc_fatbin_library 编成独立算子二进制（fatbin .o），host 显式
// aclrtCreateBinary -> aclrtBinaryLoad -> aclrtBinaryGetFunction(原名) ->
// aclrtLaunchKernelWithHostArgs(ACL_RT_ENGINE_TYPE_AIV)，不再使用 <<<>>> 内嵌启动链。

namespace {

uint64_t PocNowUs()
{
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(now).count());
}

struct PocOptions {
    std::string role = "client";            // server | client
    std::string peerIp;                     // client 必填
    uint16_t oobPort = POC_DEFAULT_OOB_PORT;
    int32_t device = 0;
    uint64_t size = POC_DEFAULT_BUF_SIZE;
    uint64_t chunk = POC_DEFAULT_CHUNK;
    uint16_t hcommPort = POC_DEFAULT_HCOMM_PORT;
    std::string eidHex;
    std::string rootinfo = "/etc/hccl_rootinfo.json";
    std::string verify = "write";           // write | read
    uint32_t statusTimeoutSec = 120;
    std::string kernelImage;                // fatbin 路径，默认 <exe 同目录>/poc_hcomm_kernel.o
    uint32_t channels = 1;                  // 通道数 = AIV 核数（blockDim），每核独立通道
    uint32_t repeats = 1;                   // 实验统计：同一内核的下发轮数（稳态值=wall/N）
    uint32_t warmup = 0;                    // 实验统计：计时段前丢弃的热身下发轮数
    bool verifyData = false;                // 数据一致性校验模式：按核均分 + 每轮内核内清零 + 读回校验
    bool roundSync = false;                 // 逐轮 [launch->sync->D2H->phase 打印]（独立于校验：salt 仍为 0）
    bool verifyRotate = false;              // E1 判别实验（蕴含 verify-data）：跳过内核清零 + 逐轮轮转远程窗口
};

void Usage(const char *bin)
{
    printf("usage: %s --role server|client [options]\n"
           "  --peer-ip IP        client: peer server IP (required for client)\n"
           "  --oob-port N        PoC TCP out-of-band port (default %u)\n"
           "  --device N          aclrtSetDevice id (default 0)\n"
           "  --size BYTES        transfer size (default %llu)\n"
           "  --chunk BYTES       per-WriteNbi chunk (default %llu)\n"
           "  --hcomm-port N      hcomm channel OOB socket port (default %u)\n"
           "  --eid 32HEX         override local EID (skip rootinfo)\n"
           "  --rootinfo PATH     rootinfo path (default /etc/hccl_rootinfo.json)\n"
           "  --verify write|read write: client->server write path; read: client pull from server\n"
           "  --status-timeout S  channel ready wait timeout seconds (default %u)\n"
           "  --kernel-image PATH fatbin kernel image (default <exe_dir>/poc_hcomm_kernel.o)\n"
           "  --channels N        channel count = AIV blockDim (default 1, each core one channel);\n"
           "                      buffer is split per-core (size must divide by channels, slices\n"
           "                      never overlap)\n"
           "  --warmup N          discarded warm-up rounds before timing (default 0)\n"
           "  --repeats N         timed rounds (default 1): back-to-back with single sync, or\n"
           "                      per-round [zero->launch->sync] when --verify-data is on\n"
           "  --verify-data       data consistency check (read only): in-kernel zero each round,\n"
           "                      kernel read-back verify after Drain; layout is per-core sliced\n"
           "                      either way (size must divide by channels)\n"
           "  --verify-rotate     E1 experiment (implies --verify-data): NO in-kernel zero (no MTE3\n"
           "                      dirty lines) + remote source window rotates per round (core c\n"
           "                      reads slice (c+round)%channels) so freshness comes from rotation\n"
           "                      instead of zeroing; discriminates 'CQE precedes data' vs\n"
           "                      'zero-stage L2 masking'\n"
           "  --round-sync        per-round [launch->sync->status] without verify-data: full\n"
           "                      per-round phase lines on the healthy salt=0 path (steady\n"
           "                      becomes per-round latency incl. ~10-40us host sync; use\n"
           "                      without this flag for pipelined back-to-back throughput)\n",
           bin, POC_DEFAULT_OOB_PORT, (unsigned long long)POC_DEFAULT_BUF_SIZE,
           (unsigned long long)POC_DEFAULT_CHUNK, POC_DEFAULT_HCOMM_PORT, 120U);
}

int ParseArgs(int argc, char **argv, PocOptions &opt)
{
    for (int i = 1; i < argc; i++) {
        const std::string k = argv[i];
        auto next = [&](const char *name) -> const char * {
            if (i + 1 >= argc) {
                printf("[POC][ERROR] missing value for %s\n", name);
                exit(1);
            }
            return argv[++i];
        };
        if (k == "--role") {
            opt.role = next("--role");
        } else if (k == "--peer-ip") {
            opt.peerIp = next("--peer-ip");
        } else if (k == "--oob-port") {
            opt.oobPort = static_cast<uint16_t>(atoi(next("--oob-port")));
        } else if (k == "--device") {
            opt.device = atoi(next("--device"));
        } else if (k == "--size") {
            opt.size = strtoull(next("--size"), nullptr, 0);
        } else if (k == "--chunk") {
            opt.chunk = strtoull(next("--chunk"), nullptr, 0);
        } else if (k == "--hcomm-port") {
            opt.hcommPort = static_cast<uint16_t>(atoi(next("--hcomm-port")));
        } else if (k == "--eid") {
            opt.eidHex = next("--eid");
        } else if (k == "--rootinfo") {
            opt.rootinfo = next("--rootinfo");
        } else if (k == "--verify") {
            opt.verify = next("--verify");
        } else if (k == "--status-timeout") {
            opt.statusTimeoutSec = static_cast<uint32_t>(atoi(next("--status-timeout")));
        } else if (k == "--kernel-image") {
            opt.kernelImage = next("--kernel-image");
        } else if (k == "--channels") {
            opt.channels = static_cast<uint32_t>(atoi(next("--channels")));
        } else if (k == "--warmup") {
            opt.warmup = static_cast<uint32_t>(atoi(next("--warmup")));
        } else if (k == "--repeats") {
            opt.repeats = static_cast<uint32_t>(atoi(next("--repeats")));
        } else if (k == "--verify-data") {
            opt.verifyData = true;
        } else if (k == "--verify-rotate") {
            opt.verifyRotate = true;
        } else if (k == "--round-sync") {
            opt.roundSync = true;
        } else if (k == "--help" || k == "-h") {
            Usage(argv[0]);
            exit(0);
        } else {
            printf("[POC][ERROR] unknown arg: %s\n", k.c_str());
            Usage(argv[0]);
            return -1;
        }
    }
    if (opt.role != "server" && opt.role != "client") {
        printf("[POC][ERROR] --role must be server or client\n");
        return -1;
    }
    if (opt.role == "client" && opt.peerIp.empty()) {
        printf("[POC][ERROR] client requires --peer-ip\n");
        return -1;
    }
    if (opt.verify != "write" && opt.verify != "read") {
        printf("[POC][ERROR] --verify must be write or read\n");
        return -1;
    }
    if (opt.size < sizeof(uint64_t) || opt.chunk == 0) {
        printf("[POC][ERROR] --size must be >= 8 and --chunk must be > 0\n");
        return -1;
    }
    // ── 统一交叉校验（集中一处，对所有模式生效） ──
    if (opt.channels == 0 || opt.channels > 256) {
        printf("[POC][ERROR] --channels must be in 1..256\n");
        return -1;
    }
    if (opt.repeats == 0 || opt.repeats > 100000) {
        printf("[POC][ERROR] --repeats must be in 1..100000\n");
        return -1;
    }
    if (opt.warmup > 10000) {
        printf("[POC][ERROR] --warmup must be in 0..10000\n");
        return -1;
    }
    // 布局恒为按核均分（perCore = size/channels）：不整除/切片过小一律入参报错（含非校验模式）
    if (opt.size % opt.channels != 0) {
        printf("[POC][ERROR] --size must be divisible by --channels (per-core slicing)\n");
        return -1;
    }
    if (opt.size / opt.channels < 8) {
        printf("[POC][ERROR] per-core slice must be >= 8 bytes (--size / --channels)\n");
        return -1;
    }
    if (opt.verifyRotate) {
        // E1 继承 verify-data 全套（salt/roundSync/分片校验/末轮全量比对），仅"内核清零"换"窗口轮转"
        opt.verifyData = true;
        if (opt.channels < 2) {
            printf("[POC][ERROR] --verify-rotate requires --channels >= 2 (single channel cannot rotate)\n");
            return -1;
        }
    }
    if (opt.verifyData && opt.verify != "read") {
        printf("[POC][ERROR] --verify-data only supports --verify read (client pulls from server)\n");
        return -1;
    }
    if (opt.verifyData) {
        // 内核全量清零走 MTE3 DataCopy（最小粒度 32B）：perCore 需为 32 的倍数且 >= 32
        const uint64_t perCore = opt.size / opt.channels;
        if (perCore < 32) {
            printf("[POC][ERROR] --verify-data requires per-core slice >= 32 bytes (size/channels)\n");
            return -1;
        }
        if (perCore % 32 != 0) {
            printf("[POC][ERROR] --verify-data requires per-core slice (size/channels) to be a multiple of 32\n");
            return -1;
        }
    }
    return 0;
}

// ─────────────────── OOB 交换消息 ───────────────────
struct PocExchangeMsg {
    uint32_t magic;          // POC_MSG_MAGIC
    EndpointDesc endpoint;   // 本端 EndpointDesc（含 EID）
    uint32_t memDescLen;
    uint16_t hcommPort;      // 本端 hcomm OOB 端口（server 为监听端口）
    uint16_t reserved;
};

int ExchangePeerInfo(int fd, bool isServer, const EndpointDesc &localDesc, uint32_t memDescLen,
                     const void *memDesc, uint16_t localHcommPort, EndpointDesc &peerDesc,
                     std::vector<uint8_t> &peerMemDesc, uint16_t &peerHcommPort)
{
    PocExchangeMsg out {};
    out.magic = POC_MSG_MAGIC;
    out.endpoint = localDesc;
    out.memDescLen = memDescLen;
    out.hcommPort = localHcommPort;

    std::vector<uint8_t> sendBuf(sizeof(out) + memDescLen);
    memcpy(sendBuf.data(), &out, sizeof(out));
    memcpy(sendBuf.data() + sizeof(out), memDesc, memDescLen);

    if (PocTcp::SendAll(fd, sendBuf.data(), sendBuf.size()) != 0) {
        printf("[POC][ERROR] oob send peer info failed\n");
        return -1;
    }

    PocExchangeMsg in {};
    if (PocTcp::RecvAll(fd, &in, sizeof(in)) != 0) {
        printf("[POC][ERROR] oob recv peer header failed\n");
        return -1;
    }
    if (in.magic != POC_MSG_MAGIC || in.memDescLen == 0 || in.memDescLen > POC_MAX_MEM_DESC) {
        printf("[POC][ERROR] invalid peer header, magic=0x%x descLen=%u\n", in.magic, in.memDescLen);
        return -1;
    }
    peerMemDesc.resize(in.memDescLen);
    if (PocTcp::RecvAll(fd, peerMemDesc.data(), peerMemDesc.size()) != 0) {
        printf("[POC][ERROR] oob recv peer memDesc failed\n");
        return -1;
    }
    peerDesc = in.endpoint;
    peerHcommPort = in.hcommPort;
    (void)isServer;
    return 0;
}

void FillPattern(std::vector<uint64_t> &host, uint64_t words, uint64_t salt)
{
    host.assign(words, 0);
    for (uint64_t i = 0; i < words; i++) {
        host[i] = (i * POC_PATTERN_K) ^ salt;
    }
}

int CheckBuffer(PocDynApi &api, void *devBuf, uint64_t size, uint64_t salt, size_t &firstBadIdx)
{
    std::vector<uint64_t> host(size / sizeof(uint64_t) + 1, 0);
    const int32_t ret = api.aclrtMemcpy(host.data(), host.size() * sizeof(uint64_t), devBuf, size, 2 /*D2H*/);
    if (ret != 0) {
        printf("[POC][ERROR] D2H memcpy failed, ret=%d\n", ret);
        return -1;
    }
    const size_t words = size / sizeof(uint64_t);
    for (size_t i = 0; i < words; i++) {
        const uint64_t expect = (static_cast<uint64_t>(i) * POC_PATTERN_K) ^ salt;
        if (host[i] != expect) {
            firstBadIdx = i;
            printf("[POC][DEBUG] first mismatch at word %zu: actual=0x%016llx expected=0x%016llx\n", i,
                   (unsigned long long)host[i], (unsigned long long)expect);
            return 1;
        }
    }
    return 0;
}

// E1 轮转模式末轮全量校验：本地核 c 的 slice 内 word w ↔ 远程源 slice (c+rot)%channels
// 的全局 word（sliceIdx*sliceWords + w）——pattern 与 server FillPattern 同式
int CheckBufferRotated(PocDynApi &api, void *devBuf, uint64_t size, uint32_t channels, uint64_t rot, uint64_t salt,
                       size_t &firstBadIdx)
{
    std::vector<uint64_t> host(size / sizeof(uint64_t) + 1, 0);
    const int32_t ret = api.aclrtMemcpy(host.data(), host.size() * sizeof(uint64_t), devBuf, size, 2 /*D2H*/);
    if (ret != 0) {
        printf("[POC][ERROR] D2H memcpy failed, ret=%d\n", ret);
        return -1;
    }
    const uint64_t sliceWords = size / channels / sizeof(uint64_t);
    for (uint32_t c = 0; c < channels; c++) {
        const uint64_t sliceIdx = (static_cast<uint64_t>(c) + rot) % channels;
        for (uint64_t w = 0; w < sliceWords; w++) {
            const uint64_t remoteWordIdx = sliceIdx * sliceWords + w;
            const uint64_t expect = (remoteWordIdx * POC_PATTERN_K) ^ salt;
            const uint64_t i = static_cast<uint64_t>(c) * sliceWords + w;
            if (host[i] != expect) {
                firstBadIdx = static_cast<size_t>(i);
                printf("[POC][DEBUG] rotated mismatch at word %llu (core %u local w %llu): "
                       "actual=0x%016llx expected=0x%016llx\n",
                       (unsigned long long)i, c, (unsigned long long)w,
                       (unsigned long long)host[i], (unsigned long long)expect);
                return 1;
            }
        }
    }
    return 0;
}

// verify 失败取证（read 模式）：D2H 全量 buffer，按段统计非零字数——段全零 = GM 无数据
// （引擎未执行/WQE 被跳过）；段有 pattern = GM 有数据而 AIV 读不到（L2 遮蔽）
void PocVerifyForensics(PocDynApi &api, const PocOptions &opt, void *devBuf)
{
    std::vector<uint64_t> host(opt.size / sizeof(uint64_t) + 1, 0);
    if (api.aclrtMemcpy(host.data(), host.size() * sizeof(uint64_t), devBuf, opt.size, 2 /*D2H*/) != 0) {
        printf("[POC][WARN] verify-fail forensics D2H failed\n");
        return;
    }
    const size_t words = opt.size / sizeof(uint64_t);
    const uint32_t segNum = (words < 16) ? static_cast<uint32_t>(words) : 16;
    const size_t segWords = words / segNum;
    printf("[POC] verify-fail forensics (host D2H, %u segments, nonzero/total words per segment):\n", segNum);
    for (uint32_t s = 0; s < segNum; s++) {
        const size_t begin = s * segWords;
        const size_t end = (s + 1 == segNum) ? words : begin + segWords;
        size_t nz = 0;
        for (size_t i = begin; i < end; i++) {
            if (host[i] != 0) {
                nz++;
            }
        }
        printf("[POC]   seg %2u [word %zu..%zu): %zu/%zu\n", s, begin, end, nz, end - begin);
    }
    for (size_t i = 0; i < words; i++) {
        if (host[i] != 0) {
            printf("[POC]   first nonzero word %zu: 0x%016llx\n", i, (unsigned long long)host[i]);
            return;
        }
    }
    printf("[POC]   buffer is all zero (no data reached GM at all)\n");
}

// read 模式的完成握手：client 完成 ReadNbi/Drain/校验后通知 server，server 才能释放内存与通道
int NotifyReadResult(int fd, bool success)
{
    const char sig = success ? 'D' : 'F';
    if (PocTcp::SendAll(fd, &sig, 1) != 0) {
        printf("[POC][ERROR] notify server read result (%c) failed\n", sig);
        return -1;
    }
    return 0;
}

// fatbin 默认路径：<可执行文件同目录>/poc_hcomm_kernel.o（build.sh 已拷贝到位）
std::string DefaultKernelImagePath()
{
    char exePath[4096] = {0};
    const ssize_t n = readlink("/proc/self/exe", exePath, sizeof(exePath) - 1);
    if (n <= 0) {
        return "poc_hcomm_kernel.o";
    }
    exePath[n] = '\0';
    std::string dir(exePath);
    const auto pos = dir.find_last_of('/');
    if (pos != std::string::npos) {
        dir.resize(pos);
    }
    return dir + "/poc_hcomm_kernel.o";
}

// fatbin 显式加载：优先 aclrtBinaryLoadFromFile + LAZY_LOAD（对齐 HCCL 950 AIV 生产路径
// hccl_aiv_utils.cc），符号缺失或加载失败时回退 CreateBinary + BinaryLoad 内存路径。
// binBuf 以出参带回并随 main 作用域存活，避免运行时在 load 之后再次访问二进制数据时悬空。
int LoadPocKernel(PocDynApi &api, const std::string &imagePath, const char *funcName,
                  std::vector<char> &binBuf, void *&binHandle, void *&func)
{
    std::ifstream file(imagePath, std::ios::binary | std::ios::ate);
    if (!file.good()) {
        printf("[POC][ERROR] open kernel image failed: %s\n", imagePath.c_str());
        return -1;
    }
    const auto size = file.tellg();
    file.seekg(0, std::ios::beg);
    binBuf.resize(static_cast<size_t>(size));
    if (!file.read(binBuf.data(), size)) {
        printf("[POC][ERROR] read kernel image failed: %s\n", imagePath.c_str());
        return -1;
    }
    printf("[POC] kernel image: %s (%zu bytes)\n", imagePath.c_str(), binBuf.size());

    int32_t ret = -1;
    if (api.aclrtBinaryLoadFromFile != nullptr) {
        PocBinaryLoadOption loadOpt {};
        loadOpt.type = POC_BINARY_LOAD_OPT_LAZY_LOAD;
        loadOpt.value.isLazyLoad = 1;
        PocBinaryLoadOptions loadOpts {&loadOpt, 1};
        ret = api.aclrtBinaryLoadFromFile(imagePath.c_str(), &loadOpts, &binHandle);
        if (ret == 0 && binHandle != nullptr) {
            printf("[POC] kernel binary loaded via aclrtBinaryLoadFromFile(LAZY_LOAD)\n");
        } else {
            printf("[POC][WARN] aclrtBinaryLoadFromFile ret=%d binHandle=%p, fallback to CreateBinary+BinaryLoad\n",
                   ret, binHandle);
            binHandle = nullptr;
        }
    }
    if (binHandle == nullptr) {
        void *binDesc = api.aclrtCreateBinary(binBuf.data(), binBuf.size());
        if (binDesc == nullptr) {
            printf("[POC][ERROR] aclrtCreateBinary failed\n");
            return -1;
        }
        ret = api.aclrtBinaryLoad(binDesc, &binHandle);
        (void)api.aclrtDestroyBinary(binDesc);
        if (ret != 0 || binHandle == nullptr) {
            printf("[POC][ERROR] aclrtBinaryLoad ret=%d binHandle=%p\n", ret, binHandle);
            return -1;
        }
        printf("[POC] kernel binary loaded via aclrtCreateBinary+aclrtBinaryLoad\n");
    }
    ret = api.aclrtBinaryGetFunction(binHandle, funcName, &func);
    if (ret != 0 || func == nullptr) {
        // 若见到 107000：先用 readelf -sW 确认 fatbin 中是否存在同名的 GLOBAL FUNC 符号
        printf("[POC][ERROR] aclrtBinaryGetFunction(%s) ret=%d\n", funcName, ret);
        return -1;
    }
    printf("[POC] kernel function ready: %s\n", funcName);
    return 0;
}

// kernel 状态/阶段标记解码（与 common/poc_common.h 保持一致）
std::string DecodeKernelStatus(uint64_t st)
{
    char buf[128];
    switch (st) {
        case POC_STATUS_PENDING:
            return "kernel 未执行（或 statusAddr 对 kernel 不可见/为 0）";
        case POC_STATUS_OK:
            return "OK";
        case POC_STAGE_ENTERED:
            return "已进 kernel 入口，停在 Hcomm Init 之前/之中";
        case POC_STAGE_INIT_OK:
            return "Init 成功，停在分块 Nbi 循环中";
        case POC_STAGE_QUEUE_OK:
            return "Nbi 全部入队，停在 Commit 之前/之中";
        case POC_STAGE_COMMIT_OK:
            return "Commit 成功，停在 Drain（超时/通道异常未完成）";
        default:
            break;
    }
    if (st >= POC_STATUS_FAIL_BASE) {
        const uint64_t code = st - POC_STATUS_FAIL_BASE;
        const char *stage = (code >= 0x900) ? "verify 读回校验（数据未按期到达/不匹配）"
                          : (code >= 0x400) ? "Drain" : (code >= 0x300) ? "Commit"
                          : (code >= 0x200) ? "Nbi 分块" : (code >= 0x100) ? "Init" : "?";
        snprintf(buf, sizeof(buf), "%s 失败（内嵌码 %#llx）", stage, (unsigned long long)code);
        return buf;
    }
    snprintf(buf, sizeof(buf), "未知状态 %#llx", (unsigned long long)st);
    return buf;
}

// AIV 引擎下发：attr 取值复刻 CANN 开源 acl_rt.h（SCHEM_MODE=1 / ENGINE_TYPE=3 / AIV=1 /
// TIMEOUT_US=8），三 attr 组合对齐 HCCL 950 AIV 生产下发（hicann/hcomm
// hccl_aiv_utils.cc::ExecuteKernelLaunchInner）；TIMEOUT_US 兜底防永久 hang
int LaunchPocKernel(PocDynApi &api, void *func, uint32_t blockDim, void *stream, void *hostArgs, size_t argsSize)
{
    constexpr uint32_t POC_KERNEL_TIMEOUT_US = 60U * 1000U * 1000U;  // 60s
    PocLaunchKernelAttr attrs[3] {};
    attrs[0].id = POC_LAUNCH_ATTR_SCHEM_MODE;
    attrs[0].value.schemMode = 1;
    attrs[1].id = POC_LAUNCH_ATTR_TIMEOUT_US;
    attrs[1].value.timeoutUs.timeoutLow = POC_KERNEL_TIMEOUT_US;
    attrs[1].value.timeoutUs.timeoutHigh = 0;
    attrs[2].id = POC_LAUNCH_ATTR_ENGINE_TYPE;
    attrs[2].value.engineType = POC_ENGINE_TYPE_AIV;
    PocLaunchKernelCfg cfg {attrs, 3};
    return api.aclrtLaunchKernelWithHostArgs(func, blockDim, stream, &cfg, hostArgs, argsSize, nullptr, 0);
}

// ─────────────────── client 数据面：装配 / 轮循环 / 统计（统一模型） ───────────────────
// 统一模型：两端各申请一整段 --size buffer（1 次 malloc + 1 次 MemReg），**按核均分**
// perCore = size/channels——各核 slice 互不重叠（--size 需整除 --channels，入参即检查）；
// --verify-data 只开关"检查"（逐轮内核内清零 + 内核读回 + host 全量），不改变布局。
// agg = size × repeats（唯一数据流量：每字节每轮恰好读一次）。

// 一次下发的静态装配（mc 与老单通道内核路径共用；channelTbl/bufTbl 的释放在 main 清理段）
struct PocLaunchPlan {
    const char *funcName = nullptr;  // poc_hcomm_mc / poc_hcomm_read / poc_hcomm_write
    uint64_t kargs[8] = {0};         // 拍平参数（mc=8 槽 / 老内核=7 槽）+ overflow 尾槽
    size_t argsSize = 0;
    uint32_t blockDim = 1;           // mc = channels；老内核路径恒为 1
    void *channelTblBuf = nullptr;   // mc：GM 通道句柄表（非空才需释放）
    void *bufTblBuf = nullptr;       // mc：GM 搬运基址表（非空才需释放）
    std::vector<uint64_t> bufTblHost;  // mc：bufTbl 的 host 镜像（E1 轮转逐轮改写远程项后 H2D）
    uint64_t remoteBase = 0;           // E1：对端 buffer 起点（轮转改写的基准）
    uint64_t perCore = 0;              // E1：每核 slice 字节数
};

// 轮循环产出统计
struct PocRunStats {
    uint64_t wallUs = 0;                // 计时段总墙钟
    double steadyUs = 0.0;              // 稳态单轮（连发=wall/repeats；逐轮=avg）
    double steadyMinUs = 0.0;           // 逐轮 min/max；连发模式无逐轮数据时与 avg 相同
    double steadyMaxUs = 0.0;
    uint64_t aggBytes = 0;              // = size × repeats：每字节每轮恰好读一次
    std::vector<double> iterVerifyCyc;  // 校验模式：逐轮 verify 等待周期（核间最大）
    std::vector<uint64_t> statusSlots;  // 最后一轮状态槽（blockDim*16），phase 表数据源
};

// mc 路径装配：channelTbl + bufTbl（恒按核分片，各核 slice 互不重叠）+ kargs
int SetupMcLaunch(PocDynApi &api, const PocOptions &opt, void *devBuf, void *statusBuf, void *overflowBuf,
                  const CommMem &remoteMem, const std::vector<ChannelHandle> &channels, PocLaunchPlan &plan)
{
    plan.funcName = "poc_hcomm_mc";
    // 通道句柄表：GM buffer 填 blockDim 个句柄，kernel 按 GetBlockIdx() 取本核通道
    int32_t ret = api.aclrtMalloc(&plan.channelTblBuf, opt.channels * sizeof(ChannelHandle), 0);
    if (ret != 0 || plan.channelTblBuf == nullptr) {
        printf("[POC][ERROR] aclrtMalloc channelTbl ret=%d\n", ret);
        return -1;
    }
    ret = api.aclrtMemcpy(plan.channelTblBuf, opt.channels * sizeof(ChannelHandle), channels.data(),
                          opt.channels * sizeof(ChannelHandle), 1 /*H2D*/);
    if (ret != 0) {
        printf("[POC][ERROR] channelTbl H2D ret=%d\n", ret);
        return -1;
    }
    // 搬运基址表：[0]=对端 buffer 起点（常量锚，轮转不触碰），[1+2*core]=本地, [2+2*core]=对端，
    // 恒为按核分片（每核 perCore 互不重叠）；E1 轮转模式由 RunRounds 逐轮改写 [2+2c] 远程项
    const uint64_t tblWords = opt.channels * 2 + 1;
    ret = api.aclrtMalloc(&plan.bufTblBuf, tblWords * sizeof(uint64_t), 0);
    if (ret != 0 || plan.bufTblBuf == nullptr) {
        printf("[POC][ERROR] aclrtMalloc bufTbl ret=%d\n", ret);
        return -1;
    }
    const uint64_t perCore = opt.size / opt.channels;
    plan.bufTblHost.assign(tblWords, 0);
    plan.remoteBase = reinterpret_cast<uint64_t>(remoteMem.addr);
    plan.perCore = perCore;
    plan.bufTblHost[0] = plan.remoteBase;
    for (uint32_t c = 0; c < opt.channels; c++) {
        plan.bufTblHost[1 + c * 2] = reinterpret_cast<uint64_t>(devBuf) + c * perCore;
        plan.bufTblHost[2 + c * 2] = plan.remoteBase + c * perCore;
    }
    ret = api.aclrtMemcpy(plan.bufTblBuf, tblWords * sizeof(uint64_t), plan.bufTblHost.data(),
                          tblWords * sizeof(uint64_t), 1 /*H2D*/);
    if (ret != 0) {
        printf("[POC][ERROR] bufTbl H2D ret=%d\n", ret);
        return -1;
    }
    // 参数拍平 7 个 uint64（channelTbl/bufTbl/ioBytes/chunk/isRead/status/salt，与 kernel
    // 签名一致）+ 8B overflow 尾槽 = 64B，与 fatbin __CCE_KernelArgSize NOTE 口径对齐。
    // isRead 携带模式位：bit0=方向，bit1=E1 轮转（内核据此跳过清零、期望值走远程源全局序号）
    plan.blockDim = opt.channels;
    plan.argsSize = sizeof(uint64_t) * 8;
    plan.kargs[0] = reinterpret_cast<uint64_t>(plan.channelTblBuf);
    plan.kargs[1] = reinterpret_cast<uint64_t>(plan.bufTblBuf);
    plan.kargs[2] = perCore;
    plan.kargs[3] = opt.chunk;
    plan.kargs[4] = (opt.verify == "read") ? 1 : 0;
    if (opt.verifyRotate) {
        plan.kargs[4] |= 2;  // bit1：E1 轮转模式
    }
    plan.kargs[5] = reinterpret_cast<uint64_t>(statusBuf);
    plan.kargs[6] = opt.verifyData ? 0xA5A5A5A5A5A5A5A5ULL : 0;  // server 盐；0=关闭内核读回校验
    plan.kargs[7] = reinterpret_cast<uint64_t>(overflowBuf);
    printf("[POC] launch args(mc): chTbl=%#llx bufTbl=%#llx perCore=%llu chunk=%llu isRead=%llu "
           "status=%#llx salt=%#llx verify=%u rotate=%u blocks=%u\n",
           (unsigned long long)plan.kargs[0], (unsigned long long)plan.kargs[1], (unsigned long long)perCore,
           (unsigned long long)plan.kargs[3], (unsigned long long)plan.kargs[4],
           (unsigned long long)plan.kargs[5], (unsigned long long)plan.kargs[6],
           opt.verifyData ? 1u : 0u, opt.verifyRotate ? 1u : 0u, plan.blockDim);
    return 0;
}

// 老单通道内核路径装配（channels==1 && 非校验；布局恒等：1 片 = 整块）
void SetupLegacyLaunch(const PocOptions &opt, void *devBuf, void *statusBuf, void *overflowBuf, ChannelHandle channel,
                       const CommMem &remoteMem, PocLaunchPlan &plan)
{
    plan.funcName = (opt.verify == "write") ? "poc_hcomm_write" : "poc_hcomm_read";
    // 参数拍平为 6 个 uint64（与 kernel 签名一致）+ 8B overflow 尾槽 = 56B
    plan.argsSize = sizeof(uint64_t) * 7;
    plan.kargs[0] = channel;
    plan.kargs[1] = reinterpret_cast<uint64_t>(devBuf);
    plan.kargs[2] = reinterpret_cast<uint64_t>(remoteMem.addr);
    plan.kargs[3] = opt.size;
    plan.kargs[4] = opt.chunk;
    plan.kargs[5] = reinterpret_cast<uint64_t>(statusBuf);
    plan.kargs[6] = reinterpret_cast<uint64_t>(overflowBuf);
    printf("[POC] launch args: channel=%#llx local=%#llx remote=%#llx size=%llu chunk=%llu status=%#llx\n",
           (unsigned long long)plan.kargs[0], (unsigned long long)plan.kargs[1],
           (unsigned long long)plan.kargs[2], (unsigned long long)plan.kargs[3],
           (unsigned long long)plan.kargs[4], (unsigned long long)plan.kargs[5]);
}

// 统一轮循环：warmup 段丢弃 + timed 段计时。
//   逐轮模式（roundSync = --verify-data 或 --round-sync）：逐轮 [下发 -> sync -> D2H 状态
//     -> 逐核检查]。校验模式清零在内核内完成（MTE3 全量清零本核 slice，fence 后才提交
//     WQE——替代 host aclrtMemset，其跨引擎次序未被 fence），新鲜性由内核保证：buffer
//     含正确数据必为本轮写入；--round-sync 单独启用时 salt=0（无清零/校验，走健康路径），
//     仅取逐轮相位可见性与逐轮延迟口径（steady 含 ~10-40us host sync 往返）；
//   逐轮关：warmup 段末一次 sync 丢弃，计时段连发（段首 t0、段末一次 sync）。
// 失败时已打印错误并（read 模式）已通知 server；返回 -1 由调用方退出清理。
// plan 取非 const 引用：kargs 需以 void* 交给 aclrtLaunchKernelWithHostArgs
int RunRounds(PocDynApi &api, const PocOptions &opt, void *func, void *devBuf, void *statusBuf, void *stream,
              int oobFd, PocLaunchPlan &plan, PocRunStats &stats)
{
    (void)devBuf;  // 清零已移入内核（verify 模式），host 不再触碰数据 buffer
    stats.statusSlots.assign(plan.blockDim * 16, 0);
    const uint32_t totalRounds = opt.warmup + opt.repeats;
    // 逐轮 [下发 -> sync -> D2H 状态 -> 逐核检查]：校验模式需要（清零必须落在每轮
    // launch 前、逐轮相位才可见）；--round-sync 独立启用同语义但不开 salt/清零/校验
    const bool roundSync = opt.verifyData || opt.roundSync;
    bool failed = false;
    uint64_t tSeg0 = 0;  // 连发模式计时段首
    std::vector<double> iterWallUs;
    auto failNotify = [&]() {
        if (opt.verify == "read") {
            (void)NotifyReadResult(oobFd, false);
        }
    };
    // 流同步与状态检查拆开：计时的 t1 取 sync 返回时刻，D2H 状态读取不计入 wall
    auto streamSync = [&](const char *stage, uint32_t round) -> bool {
        const int32_t r = api.aclrtSynchronizeStream(stream);
        if (r != 0) {
            printf("[POC][ERROR] SynchronizeStream ret=%d (%s round %u/%u)\n", r, stage, round + 1, totalRounds);
            return false;
        }
        return true;
    };
    // D2H 状态槽 + 逐核检查（含 verify 0x9xx 解码定位轮/核）
    auto checkStatus = [&](const char *stage, uint32_t round) -> bool {
        const int32_t m = api.aclrtMemcpy(stats.statusSlots.data(), stats.statusSlots.size() * sizeof(uint64_t),
                                          statusBuf, stats.statusSlots.size() * sizeof(uint64_t), 2 /*D2H*/);
        if (m != 0) {
            printf("[POC][ERROR] read kernel status ret=%d (%s round %u/%u)\n", m, stage, round + 1, totalRounds);
            return false;
        }
        // 逐轮 phase 打印（原始周期，不除标定频率；含失败轮——先打后检；默认输出，无开关）。
        // 语义：roundSync（--verify-data 或 --round-sync）= 严格逐轮；连发 = 仅最近一次
        // launch 的内核（各轮共享状态槽，async 连发下只有末次落盘可读）。
        double avg[5] = {0.0, 0.0, 0.0, 0.0, 0.0};  // total/zero/append/commit/drain 核均值
        double vMax = 0.0;                          // verify 核间最大
        uint64_t varmAll = 0;                       // verify 救援臂掩码（核间 OR；bit0=arm1 dci，bit1=arm2 MTE2）
        for (uint32_t c = 0; c < plan.blockDim; c++) {
            const uint64_t *w = &stats.statusSlots[c * 16];
            avg[0] += static_cast<double>(w[1]);
            avg[1] += static_cast<double>(w[8]);
            avg[2] += static_cast<double>(w[3]);
            avg[3] += static_cast<double>(w[4]);
            avg[4] += static_cast<double>(w[5]);
            if (w[7] > vMax) {
                vMax = static_cast<double>(w[7]);
            }
            varmAll |= w[11];
        }
        const double n = static_cast<double>(plan.blockDim);
        printf("[POC] round %u/%u (%s): total=%.0f zero=%.0f append=%.0f commit=%.0f drain=%.0f "
               "verify=%.0f wqe=%llu varm=0x%llx cyc (avg over %u cores)\n",
               round + 1, totalRounds, stage, avg[0] / n, avg[1] / n, avg[2] / n, avg[3] / n, avg[4] / n, vMax,
               (unsigned long long)stats.statusSlots[6], (unsigned long long)varmAll, plan.blockDim);
        for (uint32_t c = 0; c < plan.blockDim; c++) {
            const uint64_t st0 = stats.statusSlots[c * 16];
            if (st0 != POC_STATUS_OK) {
                printf("[POC][ERROR] %s round %u core %u status not OK: 0x%llx (%s)\n", stage, round + 1, c,
                       (unsigned long long)st0, DecodeKernelStatus(st0).c_str());
                if (st0 >= POC_STATUS_FAIL_BASE && (st0 - POC_STATUS_FAIL_BASE) >= 0x900) {
                    // verify 失败取证：内核带回首个不匹配采样点各臂实际值与救援掩码
                    // （全 0=数据没来/被清零；旧 pattern=陈旧；其他=数据损坏；
                    //   arm2 有值而 arm0 无=MTE2 路径可见、标量路径不可见）
                    printf("[POC][ERROR]   verify forensics core %u: arm0=0x%llx mte2=0x%llx varm=0x%llx localBase=0x%llx\n",
                           c, (unsigned long long)stats.statusSlots[c * 16 + 9],
                           (unsigned long long)stats.statusSlots[c * 16 + 10],
                           (unsigned long long)stats.statusSlots[c * 16 + 11],
                           (unsigned long long)stats.statusSlots[c * 16 + 12]);
                }
                return false;
            }
        }
        return true;
    };

    for (uint32_t r = 0; r < totalRounds && !failed; r++) {
        const bool timed = (r >= opt.warmup);
        const uint64_t t0 = (timed && roundSync) ? PocNowUs() : 0;
        if (timed && !roundSync && r == opt.warmup) {
            tSeg0 = PocNowUs();  // 连发计时段首（首个计时轮 launch 前）
        }
        if (opt.verifyRotate) {
            // E1：逐轮轮转远程源窗口（核 c 读远程 slice (c+r+1)%n；r+1==n 时回到经典映射，
            // 与上一轮 (c+n-1)%n 仍互异——freshness 成立）。只改写 [2+2c] 远程项，
            // [0] 对端起点锚与 [1+2c] 本地项不动
            const uint64_t rot = static_cast<uint64_t>(r + 1);
            for (uint32_t c = 0; c < plan.blockDim; c++) {
                plan.bufTblHost[2 + c * 2] =
                    plan.remoteBase + ((static_cast<uint64_t>(c) + rot) % plan.blockDim) * plan.perCore;
            }
            const size_t tblBytes = plan.bufTblHost.size() * sizeof(uint64_t);
            if (api.aclrtMemcpy(plan.bufTblBuf, tblBytes, plan.bufTblHost.data(), tblBytes, 1 /*H2D*/) != 0) {
                printf("[POC][ERROR] bufTbl rotate H2D failed (round %u/%u)\n", r + 1, totalRounds);
                failed = true;
                break;
            }
        }
        const int32_t lr = LaunchPocKernel(api, func, plan.blockDim, stream, plan.kargs, plan.argsSize);
        if (lr != 0) {
            printf("[POC][ERROR] aclrtLaunchKernelWithHostArgs(%s) ret=%d (round %u/%u)\n", plan.funcName, lr,
                   r + 1, totalRounds);
            failed = true;
            break;
        }
        if (roundSync) {
            const char *stage = timed ? "timed" : "warmup";
            if (!streamSync(stage, r)) {
                failed = true;
                break;
            }
            const uint64_t t1 = timed ? PocNowUs() : 0;  // sync 返回时刻（D2H 不计入）
            if (!checkStatus(stage, r)) {
                failed = true;
                break;
            }
            if (!timed && r + 1 == opt.warmup) {
                printf("[POC] warmup %u round(s) done (discarded)\n", opt.warmup);
            }
            if (timed) {
                double vMax = 0.0;  // 该轮 verify 等待（核间最大）
                for (uint32_t c = 0; c < plan.blockDim; c++) {
                    const double v = static_cast<double>(stats.statusSlots[c * 16 + 7]);
                    if (v > vMax) {
                        vMax = v;
                    }
                }
                iterWallUs.push_back(static_cast<double>(t1 - t0));
                stats.iterVerifyCyc.push_back(vMax);
                printf("[POC] iter %u/%u: wall=%llu us, verify-wait(max over cores)=%llu cyc\n",
                       r + 1 - opt.warmup, opt.repeats, (unsigned long long)(t1 - t0), (unsigned long long)vMax);
            }
        } else if (r + 1 == opt.warmup) {
            // 连发模式 warmup 段末：一次 sync 丢弃 + 状态检查
            if (!streamSync("warmup", r) || !checkStatus("warmup", r)) {
                failed = true;
                break;
            }
            printf("[POC] warmup %u round(s) done (discarded)\n", opt.warmup);
        }
    }
    if (failed) {
        failNotify();
        return -1;
    }
    if (!roundSync) {
        // 连发模式计时段末：一次 sync（t1 取 sync 返回时刻，D2H 不计入）+ 状态检查
        if (!streamSync("timed", totalRounds - 1)) {
            failNotify();
            return -1;
        }
        stats.wallUs = PocNowUs() - tSeg0;
        if (!checkStatus("timed", totalRounds - 1)) {
            failNotify();
            return -1;
        }
        stats.steadyUs = static_cast<double>(stats.wallUs) / opt.repeats;  // repeats >= 1，解析处已保证
        stats.steadyMinUs = stats.steadyMaxUs = stats.steadyUs;
    } else {
        double sumW = 0.0;
        for (double w : iterWallUs) {
            sumW += w;
        }
        stats.wallUs = static_cast<uint64_t>(sumW);
        stats.steadyUs = iterWallUs.empty() ? 0.0 : (sumW / iterWallUs.size());
        stats.steadyMinUs = stats.steadyMaxUs = stats.steadyUs;
        if (!iterWallUs.empty()) {
            stats.steadyMinUs = stats.steadyMaxUs = iterWallUs[0];
            for (double w : iterWallUs) {
                if (w < stats.steadyMinUs) {
                    stats.steadyMinUs = w;
                }
                if (w > stats.steadyMaxUs) {
                    stats.steadyMaxUs = w;
                }
            }
        }
    }
    stats.aggBytes = opt.size * static_cast<uint64_t>(opt.repeats);  // 唯一数据流量：每字节每轮恰好一次
    return 0;
}

// 统计打印：kernel-done + phase 表（含 verify 列，mc 路径）+ verify 汇总与判读提示
void PrintRunStats(const PocOptions &opt, const PocLaunchPlan &plan, const PocRunStats &stats, bool useMc)
{
    const uint32_t blockDim = plan.blockDim;
    // 走到这里各核状态必为 OK（RunRounds 对非 OK 状态已硬失败退出）
    printf("[POC] kernel done in %llu us (repeats=%u, steady avg=%.1f/min=%.1f/max=%.1f us/iter), agg=%llu bytes, "
           "bw=%.1f GB/s, cores=%u all OK\n",
           (unsigned long long)stats.wallUs, opt.repeats, stats.steadyUs, stats.steadyMinUs, stats.steadyMaxUs,
           (unsigned long long)stats.aggBytes,
           (stats.wallUs > 0) ? (static_cast<double>(stats.aggBytes) / stats.wallUs / 1000.0) : 0.0, blockDim);
    if (!useMc) {
        return;  // 老两内核只回写 word[0]，无 phase 统计
    }
    // 阶段耗时统计：kernel 每核回写 word[1..9]=total/init/append/commit/drain 周期数、
    // wqe 数、verify 等待、zero 清零与取证（均为最后一轮的计数），标定分母用稳态单次耗时
    uint64_t totCyc = 0;
    for (uint32_t c = 0; c < blockDim; c++) {
        totCyc += stats.statusSlots[c * 16 + 1];
    }
    // 连发摊薄 host 开销后，该标定收敛于 GetSystemCycle 计数器真实频率
    // （实测拟合 ~1 GHz 固定计数器），不再把固定开销误读成降频
    const double impliedMhz = (stats.wallUs > 0 && totCyc > 0)
        ? static_cast<double>(totCyc) / static_cast<double>(blockDim) / stats.steadyUs
        : 1.0;  // 无有效计数时退化为 1.0 防除零，数值仅作占位
    const double mhz = impliedMhz > 0.0 ? impliedMhz : 1.0;
    printf("[POC] phase timing (implied core clock %.0f MHz; cells are cycles/us):\n", impliedMhz);
    printf("[POC] %4s %14s %14s %14s %14s %14s %14s %14s %9s %11s\n", "core", "total", "init", "zero(cq)",
           "append(sqe)", "commit", "drain(cq)", "verify(cq)", "wqe", "append ns/wqe");
    double sum[7] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};  // total/init/zero/append/commit/drain/verify
    for (uint32_t c = 0; c < blockDim; c++) {
        const uint64_t *w = &stats.statusSlots[c * 16];
        const double appNs = (w[6] > 0)
            ? static_cast<double>(w[3]) / mhz * 1000.0 / static_cast<double>(w[6]) : 0.0;
        printf("[POC] %4u %7llu/%6.1f %7llu/%6.1f %7llu/%6.1f %7llu/%6.1f %7llu/%6.1f %7llu/%6.1f %7llu/%6.1f "
               "%9llu %11.1f\n",
               c, (unsigned long long)w[1], w[1] / mhz, (unsigned long long)w[2], w[2] / mhz,
               (unsigned long long)w[8], w[8] / mhz, (unsigned long long)w[3], w[3] / mhz,
               (unsigned long long)w[4], w[4] / mhz, (unsigned long long)w[5], w[5] / mhz,
               (unsigned long long)w[7], w[7] / mhz, (unsigned long long)w[6], appNs);
        sum[0] += static_cast<double>(w[1]);
        sum[1] += static_cast<double>(w[2]);
        sum[2] += static_cast<double>(w[8]);
        sum[3] += static_cast<double>(w[3]);
        sum[4] += static_cast<double>(w[4]);
        sum[5] += static_cast<double>(w[5]);
        sum[6] += static_cast<double>(w[7]);
    }
    printf("[POC] %4s %7.0f/%6.1f %7.0f/%6.1f %7.0f/%6.1f %7.0f/%6.1f %7.0f/%6.1f %7.0f/%6.1f %7.0f/%6.1f\n", "avg",
           sum[0] / blockDim, sum[0] / blockDim / mhz, sum[1] / blockDim, sum[1] / blockDim / mhz,
           sum[2] / blockDim, sum[2] / blockDim / mhz, sum[3] / blockDim, sum[3] / blockDim / mhz,
           sum[4] / blockDim, sum[4] / blockDim / mhz, sum[5] / blockDim, sum[5] / blockDim / mhz,
           sum[6] / blockDim, sum[6] / blockDim / mhz);
    if (opt.verifyData) {
        // 内核内全量清零成本与净带宽：wall 含 zero，剔除后为纯数据口径
        double zeroCycSum = 0.0;
        for (uint32_t c = 0; c < blockDim; c++) {
            zeroCycSum += static_cast<double>(stats.statusSlots[c * 16 + 8]);
        }
        const double zeroUsPerIter = zeroCycSum / blockDim / mhz;
        const double zeroTotalUs = zeroUsPerIter * opt.repeats;
        printf("[POC] zero(in-kernel): avg=%.1f us/iter; bw(excl. zero)=%.1f GB/s\n", zeroUsPerIter,
               (stats.wallUs > zeroTotalUs)
                   ? (static_cast<double>(stats.aggBytes) / (stats.wallUs - zeroTotalUs) / 1000.0)
                   : 0.0);
    }
    if (opt.verifyData && !stats.iterVerifyCyc.empty()) {
        double vSum = 0.0;
        double vMax = 0.0;
        for (double v : stats.iterVerifyCyc) {
            vSum += v;
            if (v > vMax) {
                vMax = v;
            }
        }
        printf("[POC] verify-wait: avg=%.1f us, max=%.1f us (每轮取核间最大，@implied clock；\n"
               "       判读：≈0=Drain 时数据已落；大=CQE 完成不含数据落盘，真带宽≈size/(drain+verify))\n",
               vSum / stats.iterVerifyCyc.size() / mhz, vMax / mhz);
    }
}

}  // namespace

int main(int argc, char **argv)
{
    PocOptions opt;
    if (ParseArgs(argc, argv, opt) != 0) {
        return 1;
    }
    const bool isServer = (opt.role == "server");
    const uint64_t salt = isServer ? 0xA5A5A5A5A5A5A5A5ULL : 0x5A5A5A5A5A5A5A5AULL;
    printf("[POC] role=%s verify=%s size=%llu chunk=%llu device=%d channels=%u warmup=%u repeats=%u verifyData=%u\n",
           opt.role.c_str(), opt.verify.c_str(), (unsigned long long)opt.size, (unsigned long long)opt.chunk,
           opt.device, opt.channels, opt.warmup, opt.repeats, opt.verifyData ? 1u : 0u);

    PocDynApi api;
    const char *ascendHomeEnv = std::getenv("ASCEND_HOME_PATH");
    const std::string ascendHome = (ascendHomeEnv != nullptr && ascendHomeEnv[0] != '\0')
                                       ? std::string(ascendHomeEnv)
                                       : std::string("/usr/local/Ascend/ascend-toolkit/latest");
    if (api.Load(ascendHome) != 0) {
        return 1;
    }

    int exitCode = 1;
    bool aclInited = false;
    bool deviceSet = false;
    void *stream = nullptr;
    void *binHandle = nullptr;        // fatbin 句柄（仅 client 侧加载）
    std::vector<char> kernelBin;      // fatbin 文件内容，随 main 作用域存活
    void *devBuf = nullptr;
    void *statusBuf = nullptr;
    void *overflowBuf = nullptr;      // kernel 参数块 overflow 尾槽（8B 设备 buffer）
    EndpointHandle endpoint = nullptr;
    HcommMemHandle memHandle = nullptr;
    void *memDesc = nullptr;
    uint32_t memDescLen = 0;
    bool memImported = false;
    std::vector<uint8_t> peerMemDesc;
    std::vector<ChannelHandle> channelsArr;  // opt.channels 条 AIV 通道（section 9 创建；清理段统一销毁）
    PocLaunchPlan plan;                      // 一次下发的静态装配（channelTbl/bufTbl 归其所有）
    int oobFd = -1;

    do {
        // ── 1. ACL 基础初始化 ──
        int32_t ret = api.aclInit(nullptr);
        if (ret != 0) {
            printf("[POC][ERROR] aclInit ret=%d\n", ret);
            break;
        }
        aclInited = true;
        ret = api.aclrtSetDevice(opt.device);
        if (ret != 0) {
            printf("[POC][ERROR] aclrtSetDevice(%d) ret=%d\n", opt.device, ret);
            break;
        }
        deviceSet = true;

        // ── 2. 本地设备信息 ──
        int32_t userId = -1;
        ret = api.aclrtGetDevice(&userId);
        if (ret != 0 || userId < 0) {
            printf("[POC][ERROR] aclrtGetDevice ret=%d\n", ret);
            break;
        }
        // 对齐 MemFabric urma_topo_manager.cpp SetDeviceIdentity：符号缺失/调用失败时 fallback 用 logicId
        int32_t phyId = userId;
        if (api.aclrtGetPhyDevIdByLogicDevId != nullptr) {
            ret = api.aclrtGetPhyDevIdByLogicDevId(userId, &phyId);
            if (ret != 0) {
                printf("[POC][WARN] aclrtGetPhyDevIdByLogicDevId ret=%d, fallback phyId=logicId=%d\n", ret, userId);
                phyId = userId;
            }
        } else {
            printf("[POC][WARN] aclrtGetPhyDevIdByLogicDevId unavailable, fallback phyId=logicId=%d\n", userId);
        }
        int64_t v = 0;
        if (api.rtGetDeviceInfo(static_cast<uint32_t>(userId), 0, POC_INFO_TYPE_SDID, &v) != 0) {
            printf("[POC][ERROR] rtGetDeviceInfo(SDID) failed\n");
            break;
        }
        const uint32_t sdid = static_cast<uint32_t>(v);
        if (api.rtGetDeviceInfo(static_cast<uint32_t>(userId), 0, POC_INFO_TYPE_SERVER_ID, &v) != 0) {
            printf("[POC][ERROR] rtGetDeviceInfo(SERVER_ID) failed\n");
            break;
        }
        const uint32_t serverId = static_cast<uint32_t>(v);
        if (api.rtGetDeviceInfo(static_cast<uint32_t>(userId), 0, POC_INFO_TYPE_SUPER_POD_ID, &v) != 0) {
            printf("[POC][ERROR] rtGetDeviceInfo(SUPER_POD_ID) failed\n");
            break;
        }
        const uint32_t superPodId = static_cast<uint32_t>(v);
        int64_t mainboardId = 0;
        (void)api.rtGetDeviceInfo(static_cast<uint32_t>(userId), 0, POC_INFO_TYPE_MAINBOARD_ID, &mainboardId);
        printf("[POC] userId=%d phyId=%d sdid=%u serverId=%u superPodId=%u mainboardId=%lld\n", userId, phyId, sdid,
               serverId, superPodId, static_cast<long long>(mainboardId));

        // ── 3. EID ──
        std::array<uint8_t, POC_EID_LEN> eid {};
        if (PocGetEid(opt.eidHex, opt.rootinfo, static_cast<uint32_t>(phyId), eid) != 0) {
            break;
        }
        printf("[POC] local EID: %s\n", PocEidToString(eid).c_str());

        // ── 4. Endpoint（UBC_CTP + EID + DEVICE 位置） ──
        EndpointDesc localDesc;
        if (EndpointDescInit(&localDesc, 1) != 0) {
            printf("[POC][ERROR] EndpointDescInit failed\n");
            break;
        }
        localDesc.protocol = COMM_PROTOCOL_UBC_CTP;
        localDesc.commAddr.type = COMM_ADDR_TYPE_EID;
        memcpy(localDesc.commAddr.eid, eid.data(), POC_EID_LEN);
        localDesc.loc.locType = ENDPOINT_LOC_TYPE_DEVICE;
        localDesc.loc.device.devPhyId = static_cast<uint32_t>(phyId);
        localDesc.loc.device.superDevId = sdid;
        localDesc.loc.device.serverIdx = serverId;
        localDesc.loc.device.superPodIdx = superPodId;

        ret = api.HcommEndpointCreate(&localDesc, &endpoint);
        if (ret != 0 || endpoint == nullptr) {
            printf("[POC][ERROR] HcommEndpointCreate ret=%d\n", ret);
            break;
        }
        printf("[POC] HcommEndpointCreate ok, handle=%p\n", endpoint);

        // ── 5. 数据 buffer + 状态 buffer ──
        ret = api.aclrtMalloc(&devBuf, opt.size, 0 /*HUGE_FIRST*/);
        if (ret != 0 || devBuf == nullptr) {
            printf("[POC][ERROR] aclrtMalloc(%llu) ret=%d\n", (unsigned long long)opt.size, ret);
            break;
        }
        // 状态槽：每核一页 128B（16 words，布局见 poc_common.h）；mc 路径 blockDim=channels，
        // 老内核路径只用第 0 页——恒按 channels 页分配
        const uint64_t statusBytes = static_cast<uint64_t>(opt.channels) * 128;
        ret = api.aclrtMalloc(&statusBuf, statusBytes, 0);
        if (ret != 0 || statusBuf == nullptr) {
            printf("[POC][ERROR] aclrtMalloc status ret=%d\n", ret);
            break;
        }
        (void)api.aclrtMemset(statusBuf, statusBytes, 0, statusBytes);
        // kernel 参数块 overflow 尾槽（8B 设备 buffer）：工具链为 kernel 恒追加尾参，
        // hostArgs 长度须覆盖
        ret = api.aclrtMalloc(&overflowBuf, 8, 0);
        if (ret != 0 || overflowBuf == nullptr) {
            printf("[POC][ERROR] aclrtMalloc overflow ret=%d\n", ret);
            break;
        }
        (void)api.aclrtMemset(overflowBuf, 8, 0, 8);
        ret = api.aclrtCreateStream(&stream);
        if (ret != 0 || stream == nullptr) {
            printf("[POC][ERROR] aclrtCreateStream ret=%d\n", ret);
            break;
        }

        // 预填 pattern：write 模式 client 作为数据源；read 模式 server 作为数据源
        const bool localIsDataSource = (opt.verify == "write") ? !isServer : isServer;
        if (localIsDataSource) {
            std::vector<uint64_t> host;
            FillPattern(host, opt.size / sizeof(uint64_t), salt);
            ret = api.aclrtMemcpy(devBuf, opt.size, host.data(), host.size() * sizeof(uint64_t), 1 /*H2D*/);
            if (ret != 0) {
                printf("[POC][ERROR] H2D pattern ret=%d\n", ret);
                break;
            }
        } else {
            (void)api.aclrtMemset(devBuf, opt.size, 0, opt.size);
        }

        // ── 6. 内存注册/导出 ──
        CommMem commMem {};
        commMem.type = COMM_MEM_TYPE_DEVICE;
        commMem.addr = devBuf;
        commMem.size = opt.size;
        ret = api.HcommMemReg(endpoint, "poc_buf", &commMem, &memHandle);
        if (ret != 0 || memHandle == nullptr) {
            printf("[POC][ERROR] HcommMemReg ret=%d\n", ret);
            break;
        }
        ret = api.HcommMemExport(endpoint, memHandle, &memDesc, &memDescLen);
        if (ret != 0 || memDesc == nullptr || memDescLen == 0 || memDescLen > POC_MAX_MEM_DESC) {
            printf("[POC][ERROR] HcommMemExport ret=%d descLen=%u\n", ret, memDescLen);
            break;
        }
        printf("[POC] MemReg+Export ok, descLen=%u, devBuf=%p\n", memDescLen, devBuf);

        // ── 7. TCP 带外交换 ──
        std::string tcpErr;
        if (isServer) {
            oobFd = PocTcp::ListenAndAccept(opt.oobPort, tcpErr);
        } else {
            oobFd = PocTcp::Connect(opt.peerIp, opt.oobPort, tcpErr);
        }
        if (oobFd < 0) {
            printf("[POC][ERROR] oob tcp failed: %s\n", tcpErr.c_str());
            break;
        }
        printf("[POC] oob tcp connected, fd=%d\n", oobFd);

        EndpointDesc peerDesc;
        uint16_t peerHcommPort = 0;
        if (ExchangePeerInfo(oobFd, isServer, localDesc, memDescLen, memDesc, opt.hcommPort, peerDesc, peerMemDesc,
                             peerHcommPort) != 0) {
            break;
        }
        printf("[POC] peer info ok, peerHcommPort=%u peerProtocol=%d peerAddrType=%d\n", peerHcommPort,
               static_cast<int>(peerDesc.protocol), static_cast<int>(peerDesc.commAddr.type));

        // ── 8. 导入对端内存 ──
        CommMem remoteMem {};
        ret = api.HcommMemImport(endpoint, peerMemDesc.data(), peerMemDesc.size(), &remoteMem);
        if (ret != 0) {
            printf("[POC][ERROR] HcommMemImport ret=%d\n", ret);
            break;
        }
        memImported = true;
        printf("[POC] MemImport ok, remote addr=%p size=%llu type=%d\n", remoteMem.addr,
               (unsigned long long)remoteMem.size, static_cast<int>(remoteMem.type));

        // ── 9. 创建 AIV 引擎通道（多通道：一次批量创建，通道名按下标对称配对） ──
        // API 第三参是 channelNum 个 desc 的数组（hcomm_res.h），须逐通道 DescInit 并配
        // 唯一 channelName（业务匹配标识）；两端按下标生成同名，无需带外交换
        channelsArr.resize(opt.channels);
        std::vector<HcommChannelDesc> chDescs(opt.channels);
        std::vector<std::string> chNames(opt.channels);
        for (uint32_t i = 0; i < opt.channels; i++) {
            if (HcommChannelDescInit(&chDescs[i], 1) != 0) {
                printf("[POC][ERROR] HcommChannelDescInit(%u) failed\n", i);
                ret = -1;
                break;
            }
            chDescs[i].remoteEndpoint = peerDesc;
            chDescs[i].notifyNum = 1;
            chDescs[i].exchangeAllMems = true;  // 两端 endpoint 各只注册 1 块内存
            chDescs[i].role = isServer ? HCOMM_SOCKET_ROLE_SERVER : HCOMM_SOCKET_ROLE_CLIENT;
            chDescs[i].port = opt.hcommPort;  // server: 本地监听端口；client: 对端监听端口（两端配同一值）
            chDescs[i].qos = 0;
            chNames[i] = "poc_aiv_urma_" + std::to_string(i);
            chDescs[i].channelName = chNames[i].c_str();
        }
        if (ret != 0) {
            break;
        }

        ret = api.HcommChannelCreate(endpoint, COMM_ENGINE_AIV, chDescs.data(), opt.channels, channelsArr.data());
        if (ret != 0 || channelsArr[0] == 0) {
            printf("[POC][ERROR] HcommChannelCreate(COMM_ENGINE_AIV, %u) ret=%d\n", opt.channels, ret);
            break;
        }
        printf("[POC] HcommChannelCreate ok, channels=%u first=0x%llx, polling status ...\n", opt.channels,
               (unsigned long long)channelsArr[0]);

        // ── 10. 轮询通道就绪（HCOMM_CHANNEL_STATUS_READY = 0；所有通道均须就绪） ──
        // 注意：HcommChannelGetStatus 第三参 statusList 是 listNum 长度的逐通道状态数组
        // 出参——必须传足额 int32_t[channels] 缓冲（误传单栈标量在通道数大时会被越界
        // 写砸调用方栈帧），READY 判定须所有通道 status==0 而非仅第 0 条
        std::vector<int32_t> chStatus(opt.channels, -1);
        bool ready = false;
        bool pollFailed = false;
        for (uint32_t waited = 0; waited < opt.statusTimeoutSec * 10U; waited++) {
            ret = api.HcommChannelGetStatus(channelsArr.data(), opt.channels, chStatus.data());
            if (ret != 0) {
                printf("[POC][ERROR] HcommChannelGetStatus ret=%d\n", ret);
                pollFailed = true;
                break;
            }
            bool allReady = true;
            for (uint32_t c = 0; c < opt.channels; c++) {
                if (chStatus[c] != 0) {
                    allReady = false;
                    break;
                }
            }
            if (allReady) {
                ready = true;
                break;
            }
            if (waited % 20U == 0U) {
                printf("[POC] channel[0/%u] status=%d (not ready yet) ...\n", opt.channels, chStatus[0]);
            }
            usleep(100 * 1000);
        }
        if (pollFailed || !ready) {
            printf("[POC][ERROR] channel not ready within %us\n", opt.statusTimeoutSec);
            break;
        }
        printf("[POC] channel READY\n");

        // ── 11. 数据面（client 侧 launch 内核；server 侧只做数据准备与校验） ──
        const bool iAmClient = !isServer;
        if (iAmClient) {
            // read 模式下等 server 先就绪 pattern
            if (opt.verify == "read") {
                char sig = 0;
                if (PocTcp::RecvAll(oobFd, &sig, 1) != 0 || sig != 'R') {
                    printf("[POC][ERROR] wait server-ready signal failed\n");
                    break;
                }
            }

            // 路由：多通道 / 校验模式统一走 poc_hcomm_mc（verify 经 salt 门控，布局恒为
            // 按核分片）；单通道无校验保留老两内核基线路径（布局恒等：1 片 = 整块）
            const bool useMc = (opt.channels > 1) || opt.verifyData;
            if (useMc) {
                if (SetupMcLaunch(api, opt, devBuf, statusBuf, overflowBuf, remoteMem, channelsArr, plan) != 0) {
                    if (opt.verify == "read") {
                        (void)NotifyReadResult(oobFd, false);
                    }
                    break;
                }
            } else {
                SetupLegacyLaunch(opt, devBuf, statusBuf, overflowBuf, channelsArr[0], remoteMem, plan);
            }
            void *func = nullptr;
            const std::string kernelImage =
                opt.kernelImage.empty() ? DefaultKernelImagePath() : opt.kernelImage;
            if (LoadPocKernel(api, kernelImage, plan.funcName, kernelBin, binHandle, func) != 0) {
                if (opt.verify == "read") {
                    (void)NotifyReadResult(oobFd, false);
                }
                break;
            }

            PocRunStats stats;
            if (RunRounds(api, opt, func, devBuf, statusBuf, stream, oobFd, plan, stats) != 0) {
                if (opt.verifyData) {
                    // 失败取证：D2H 判"GM 有数据而 AIV 读不到（L2 遮蔽）"vs"GM 全零（未执行）"
                    PocVerifyForensics(api, opt, devBuf);
                }
                break;  // 失败已打印；read 模式已在 RunRounds 内通知 server
            }
            PrintRunStats(opt, plan, stats, useMc);
            if (opt.verify == "read") {
                // 全量数据校验（read 模式：本地是校验方，salt 是 server 的；经典校验模式下
                // 末轮从零恢复，全量比对即新鲜性铁证；E1 轮转模式按末轮窗口映射比对）
                size_t badIdx = 0;
                const int chk = opt.verifyRotate
                    ? CheckBufferRotated(api, devBuf, opt.size, opt.channels,
                                         static_cast<uint64_t>(opt.warmup + opt.repeats),
                                         0xA5A5A5A5A5A5A5A5ULL, badIdx)
                    : CheckBuffer(api, devBuf, opt.size, 0xA5A5A5A5A5A5A5ULL, badIdx);
                // 无论成功失败都通知server，保证远端buffer/channel在client完成读操作前保持存活
                if (NotifyReadResult(oobFd, chk == 0) != 0) {
                    break;
                }
                if (chk != 0) {
                    printf("[POC][RESULT][FAIL] read verify mismatch, chk=%d firstBadWord=%zu\n", chk, badIdx);
                    break;
                }
                printf("[POC][RESULT][PASS] read path verified (%llu bytes%s)\n", (unsigned long long)opt.size,
                       opt.verifyRotate ? ", E1 rotate mode" : (opt.verifyData ? ", data-consistency mode" : ""));
            } else {
                // 通知 server 校验
                const char sig = 'R';
                if (PocTcp::SendAll(oobFd, &sig, 1) != 0) {
                    printf("[POC][ERROR] notify server failed\n");
                    break;
                }
            }
        } else {
            // server 侧
            if (opt.verify == "write") {
                char sig = 0;
                printf("[POC] server waiting client write ...\n");
                if (PocTcp::RecvAll(oobFd, &sig, 1) != 0 || sig != 'R') {
                    printf("[POC][ERROR] wait client-done signal failed\n");
                    break;
                }
                size_t badIdx = 0;
                const int chk = CheckBuffer(api, devBuf, opt.size, 0x5A5A5A5A5A5A5A5AULL, badIdx);
                if (chk != 0) {
                    printf("[POC][RESULT][FAIL] write verify mismatch, chk=%d firstBadWord=%zu\n", chk, badIdx);
                    break;
                }
                printf("[POC][RESULT][PASS] write path verified (%llu bytes)\n", (unsigned long long)opt.size);
            } else {
                const char sig = 'R';
                if (PocTcp::SendAll(oobFd, &sig, 1) != 0) {
                    printf("[POC][ERROR] notify client failed\n");
                    break;
                }
                printf("[POC] server pattern ready, waiting client pull ...\n");

                // client完成ReadNbi/Drain/本地校验后返回D，收到前必须保持远端buffer/channel存活
                char done = 0;
                if (PocTcp::RecvAll(oobFd, &done, 1) != 0) {
                    printf("[POC][ERROR] wait client read-done signal failed\n");
                    break;
                }
                if (done != 'D') {
                    printf("[POC][ERROR] client read failed or returned unexpected signal: %c\n",
                           (done != 0) ? done : '?');
                    break;
                }
                printf("[POC] client pull done, server resources can be released\n");
            }
        }

        exitCode = 0;
    } while (false);

    // ── 清理 ──
    if (!channelsArr.empty() && channelsArr[0] != 0) {
        (void)api.HcommChannelDestroy(channelsArr.data(), static_cast<uint32_t>(channelsArr.size()));
    }
    if (plan.bufTblBuf != nullptr) {
        (void)api.aclrtFree(plan.bufTblBuf);
    }
    if (plan.channelTblBuf != nullptr) {
        (void)api.aclrtFree(plan.channelTblBuf);
    }
    if (memImported && !peerMemDesc.empty()) {
        (void)api.HcommMemUnimport(endpoint, peerMemDesc.data(), static_cast<uint32_t>(peerMemDesc.size()));
    }
    if (memHandle != nullptr) {
        (void)api.HcommMemUnreg(endpoint, memHandle);
    }
    if (endpoint != nullptr) {
        (void)api.HcommEndpointDestroy(endpoint);
    }
    if (binHandle != nullptr) {
        (void)api.aclrtBinaryUnLoad(binHandle);
    }
    if (stream != nullptr) {
        (void)api.aclrtDestroyStream(stream);
    }
    if (statusBuf != nullptr) {
        (void)api.aclrtFree(statusBuf);
    }
    if (overflowBuf != nullptr) {
        (void)api.aclrtFree(overflowBuf);
    }
    if (devBuf != nullptr) {
        (void)api.aclrtFree(devBuf);
    }
    PocTcp::Close(oobFd);
    if (deviceSet) {
        (void)api.aclrtResetDevice(opt.device);
    }
    if (aclInited) {
        (void)api.aclFinalize();
    }
    printf("[POC] exit, code=%d\n", exitCode);
    return exitCode;
}
