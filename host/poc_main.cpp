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
    std::string api = "batch";              // classic | batch：单/多通道经典路径 or 批量接口路径
    uint32_t commitWqe = 32;                // batch 路径每多少次 Nbi 追加做一次 BatchCommit（1..32）
    uint32_t repeats = 1;                   // 实验统计：计时段内同一内核连发次数（末尾一次 sync，稳态值=wall/N）
    uint32_t warmup = 0;                    // 实验统计：计时段前丢弃的热身下发次数（吸收首次物化/调度/内核冷启动）
    bool verifyData = false;                // 数据一致性校验模式：每核独立切分 + 每轮读前清零 + 内核读回校验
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
           "  --channels N        channel count = AIV blockDim (default 1, each core one channel)\n"
           "  --api classic|batch batch: MakeBatchHandle/BatchCommit/Drain(handle) (default);\n"
           "                      classic: Nbi<false> + Commit + Drain\n"
           "  --commit-wqe N      WQEs per BatchCommit in batch mode, 1..32 (default 32)\n"
           "  --warmup N          discarded warm-up launches before timing (default 0)\n"
           "  --repeats N         back-to-back timed launches, single sync at end (default 1)\n"
           "  --verify-data       data-consistency mode (read only): per-core disjoint buffers,\n"
           "                      zero buffer before each round, kernel read-back check after Drain\n",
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
        } else if (k == "--api") {
            opt.api = next("--api");
        } else if (k == "--commit-wqe") {
            opt.commitWqe = static_cast<uint32_t>(atoi(next("--commit-wqe")));
        } else if (k == "--warmup") {
            opt.warmup = static_cast<uint32_t>(atoi(next("--warmup")));
        } else if (k == "--repeats") {
            opt.repeats = static_cast<uint32_t>(atoi(next("--repeats")));
        } else if (k == "--verify-data") {
            opt.verifyData = true;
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
    if (opt.channels == 0 || opt.channels > 256) {
        printf("[POC][ERROR] --channels must be in 1..256\n");
        return -1;
    }
    if (opt.api != "classic" && opt.api != "batch") {
        printf("[POC][ERROR] --api must be classic or batch\n");
        return -1;
    }
    if (opt.api == "batch") {
        if (opt.commitWqe == 0 || opt.commitWqe > POC_MC_BATCH_WQEBB_MAX) {
            printf("[POC][ERROR] --commit-wqe must be in 1..%u\n", POC_MC_BATCH_WQEBB_MAX);
            return -1;
        }
        if (opt.chunk > 0xFFFFFFFFULL) {
            printf("[POC][ERROR] batch api requires --chunk <= %llu (uint32 len param)\n",
                   (unsigned long long)0xFFFFFFFFULL);
            return -1;
        }
    }
    if (opt.repeats == 0 || opt.repeats > 100000) {
        printf("[POC][ERROR] --repeats must be in 1..100000\n");
        return -1;
    }
    if (opt.warmup > 10000) {
        printf("[POC][ERROR] --warmup must be in 0..10000\n");
        return -1;
    }
    if (opt.verifyData) {
        if (opt.verify != "read") {
            printf("[POC][ERROR] --verify-data only supports --verify read (client pulls from server)\n");
            return -1;
        }
        if (opt.channels == 1 && opt.api != "batch") {
            printf("[POC][ERROR] --verify-data requires the poc_hcomm_mc path (--channels > 1 or --api batch)\n");
            return -1;
        }
        if (opt.size % opt.channels != 0) {
            printf("[POC][ERROR] --verify-data requires --size divisible by --channels (per-core disjoint slice)\n");
            return -1;
        }
        if (opt.size / opt.channels < 8) {
            printf("[POC][ERROR] --verify-data requires per-core slice >= 8 bytes\n");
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
        case POC_STAGE_BATCH_OK:
            return "MakeBatchHandle 成功，停在批量追加/BatchCommit 中（仅 poc_hcomm_mc）";
        default:
            break;
    }
    if (st >= POC_STATUS_FAIL_BASE) {
        const uint64_t code = st - POC_STATUS_FAIL_BASE;
        const char *stage = (code >= 0x900) ? "verify 读回校验（数据未按期到达/不匹配）"
                          : (code >= 0x800) ? "Drain(batchHandle)" : (code >= 0x700) ? "BatchCommit"
                          : (code >= 0x600) ? "批量 Nbi 追加" : (code >= 0x500) ? "MakeBatchHandle"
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
int LaunchPocKernel(PocDynApi &api, void *func, uint32_t blockDim, void *stream, void *hostArgs,
                    size_t argsSize)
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

}  // namespace

int main(int argc, char **argv)
{
    PocOptions opt;
    if (ParseArgs(argc, argv, opt) != 0) {
        return 1;
    }
    const bool isServer = (opt.role == "server");
    const uint64_t salt = isServer ? 0xA5A5A5A5A5A5A5A5ULL : 0x5A5A5A5A5A5A5A5AULL;
    printf("[POC] role=%s verify=%s size=%llu chunk=%llu device=%d\n", opt.role.c_str(), opt.verify.c_str(),
           (unsigned long long)opt.size, (unsigned long long)opt.chunk, opt.device);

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
    void *channelTblBuf = nullptr;    // poc_hcomm_mc：GM 通道句柄表（blockDim*8B）
    void *bufTblBuf = nullptr;        // poc_hcomm_mc：GM 搬运基址表（blockDim*2*8B，交错 [local,remote]）
    std::vector<uint64_t> channels;   // 通道句柄表（server/client 对称创建，下标即核号）
    EndpointHandle endpoint = nullptr;
    HcommMemHandle memHandle = nullptr;
    void *memDesc = nullptr;
    uint32_t memDescLen = 0;
    bool memImported = false;
    std::vector<uint8_t> peerMemDesc;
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
        const size_t statusBytes = static_cast<size_t>(opt.channels) * 64;  // 每核 64B 状态槽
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
        channels.resize(opt.channels);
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
            chNames[i] = "poc_aiv_urma_" + std::to_string(i);  // 两端按下标生成同名，无需带外交换
            chDescs[i].channelName = chNames[i].c_str();
        }
        if (ret != 0) {
            break;
        }

        ret = api.HcommChannelCreate(endpoint, COMM_ENGINE_AIV, chDescs.data(), opt.channels,
                                     channels.data());
        if (ret != 0) {
            printf("[POC][ERROR] HcommChannelCreate(COMM_ENGINE_AIV, %u) ret=%d\n", opt.channels, ret);
            break;
        }
        printf("[POC] HcommChannelCreate ok, channels=%u first=0x%llx, polling status ...\n",
               opt.channels, (unsigned long long)channels[0]);

        // ── 10. 轮询通道就绪（HCOMM_CHANNEL_STATUS_READY = 0） ──
        // 注意：GetStatus 第三参 statusList 是 listNum 长度的逐通道状态数组出参（见
        // include/hcomm/hcomm_res.h），必须传足额缓冲：传单个栈标量会越界写砸栈帧
        // （48 通道写 192B 曾致 READY 后段错误，8 通道仅溢出 28B 侥幸存活）。
        // 且 READY 须全部通道就绪，不能只看第 0 条。
        bool ready = false;
        std::vector<int32_t> chStatus(opt.channels, -1);
        for (uint32_t waited = 0; waited < opt.statusTimeoutSec * 10U; waited++) {
            ret = api.HcommChannelGetStatus(channels.data(), opt.channels, chStatus.data());
            if (ret != 0) {
                printf("[POC][ERROR] HcommChannelGetStatus ret=%d\n", ret);
                break;
            }
            uint32_t notReady = opt.channels;  // 首个未就绪通道下标；等于 channels 表示全部就绪
            for (uint32_t c = 0; c < opt.channels; c++) {
                if (chStatus[c] != 0) {
                    notReady = c;
                    break;
                }
            }
            if (notReady == opt.channels) {
                ready = true;
                break;
            }
            if (waited % 20U == 0U) {
                printf("[POC] channel[%u/%u] status=%d (not ready yet) ...\n", notReady, opt.channels,
                       chStatus[notReady]);
            }
            usleep(100 * 1000);
        }
        if (!ready) {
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

            // 方案 B：channel READY 后加载 fatbin 并取 Function（仅 client 需要启动内核）
            const std::string kernelImage =
                opt.kernelImage.empty() ? DefaultKernelImagePath() : opt.kernelImage;
            // 多通道或 batch 接口走 poc_hcomm_mc（blockDim=通道数）；单通道 classic 保持原两 kernel
            const bool useMc = (opt.channels > 1) || (opt.api == "batch");
            const char *funcName = nullptr;
            uint64_t kargs[9] {};
            uint32_t blockDim = 1;
            if (useMc) {
                funcName = "poc_hcomm_mc";
                // 通道句柄表下发：GM buffer 填 blockDim 个句柄，kernel 按 GetBlockIdx() 取本核通道
                ret = api.aclrtMalloc(&channelTblBuf, opt.channels * sizeof(uint64_t), 0);
                if (ret != 0 || channelTblBuf == nullptr) {
                    printf("[POC][ERROR] aclrtMalloc channelTbl ret=%d\n", ret);
                    if (opt.verify == "read") {
                        (void)NotifyReadResult(oobFd, false);
                    }
                    break;
                }
                ret = api.aclrtMemcpy(channelTblBuf, opt.channels * sizeof(uint64_t), channels.data(),
                                      opt.channels * sizeof(uint64_t), 1 /*H2D*/);
                if (ret != 0) {
                    printf("[POC][ERROR] channelTbl H2D ret=%d\n", ret);
                    if (opt.verify == "read") {
                        (void)NotifyReadResult(oobFd, false);
                    }
                    break;
                }
                // 搬运基址表下发：交错 [2*core]=本地基址, [2*core+1]=对端基址。verify-data 模式
                // 每核独立切分（[core*perCore, (core+1)*perCore)，互不重叠）；复制模式全表同值
                ret = api.aclrtMalloc(&bufTblBuf, opt.channels * 2 * sizeof(uint64_t), 0);
                if (ret != 0 || bufTblBuf == nullptr) {
                    printf("[POC][ERROR] aclrtMalloc bufTbl ret=%d\n", ret);
                    if (opt.verify == "read") {
                        (void)NotifyReadResult(oobFd, false);
                    }
                    break;
                }
                const uint64_t perCore = opt.size / opt.channels;
                std::vector<uint64_t> bufTblHost(opt.channels * 2, 0);
                for (uint32_t c = 0; c < opt.channels; c++) {
                    if (opt.verifyData) {
                        bufTblHost[c * 2] = reinterpret_cast<uint64_t>(devBuf) + c * perCore;
                        bufTblHost[c * 2 + 1] = reinterpret_cast<uint64_t>(remoteMem.addr) + c * perCore;
                    } else {
                        bufTblHost[c * 2] = reinterpret_cast<uint64_t>(devBuf);
                        bufTblHost[c * 2 + 1] = reinterpret_cast<uint64_t>(remoteMem.addr);
                    }
                }
                ret = api.aclrtMemcpy(bufTblBuf, opt.channels * 2 * sizeof(uint64_t), bufTblHost.data(),
                                      opt.channels * 2 * sizeof(uint64_t), 1 /*H2D*/);
                if (ret != 0) {
                    printf("[POC][ERROR] bufTbl H2D ret=%d\n", ret);
                    if (opt.verify == "read") {
                        (void)NotifyReadResult(oobFd, false);
                    }
                    break;
                }
                blockDim = opt.channels;
                const uint64_t commitWqe = (opt.api == "batch") ? opt.commitWqe : 0;
                const uint64_t isRead = (opt.verify == "read") ? 1 : 0;
                // 参数拍平为 8 个 uint64（channelTbl/bufTbl/ioBytes/chunk/commitWqe/isRead/status/salt，
                // 与 kernel 签名一致）+ 8B overflow 尾槽 = 72B，与 fatbin __CCE_KernelArgSize NOTE 口径对齐
                kargs[0] = reinterpret_cast<uint64_t>(channelTblBuf);
                kargs[1] = reinterpret_cast<uint64_t>(bufTblBuf);
                kargs[2] = opt.verifyData ? perCore : opt.size;
                kargs[3] = opt.chunk;
                kargs[4] = commitWqe;
                kargs[5] = isRead;
                kargs[6] = reinterpret_cast<uint64_t>(statusBuf);
                kargs[7] = opt.verifyData ? 0xA5A5A5A5A5A5A5A5ULL : 0;  // server 侧 pattern 盐（0=关闭校验）
                kargs[8] = reinterpret_cast<uint64_t>(overflowBuf);
                printf("[POC] launch args(mc): chTbl=%#llx bufTbl=%#llx ioBytes=%llu chunk=%llu commitWqe=%llu "
                       "isRead=%llu status=%#llx salt=%#llx verify=%u blocks=%u\n",
                       (unsigned long long)kargs[0], (unsigned long long)kargs[1], (unsigned long long)kargs[2],
                       (unsigned long long)kargs[3], (unsigned long long)kargs[4], (unsigned long long)kargs[5],
                       (unsigned long long)kargs[6], (unsigned long long)kargs[7],
                       opt.verifyData ? 1u : 0u, blockDim);
            } else {
                funcName = (opt.verify == "write") ? "poc_hcomm_write" : "poc_hcomm_read";
                // 参数拍平为 6 个 uint64（与 kernel 签名一致）+ 8B overflow 尾槽 = 56B
                kargs[0] = channels[0];
                kargs[1] = reinterpret_cast<uint64_t>(devBuf);
                kargs[2] = reinterpret_cast<uint64_t>(remoteMem.addr);
                kargs[3] = opt.size;
                kargs[4] = opt.chunk;
                kargs[5] = reinterpret_cast<uint64_t>(statusBuf);
                kargs[6] = reinterpret_cast<uint64_t>(overflowBuf);
                printf("[POC] launch args: channel=%#llx local=%#llx remote=%#llx size=%llu chunk=%llu status=%#llx\n",
                       (unsigned long long)kargs[0], (unsigned long long)kargs[1],
                       (unsigned long long)kargs[2], (unsigned long long)kargs[3],
                       (unsigned long long)kargs[4], (unsigned long long)kargs[5]);
            }
            void *func = nullptr;
            if (LoadPocKernel(api, kernelImage, funcName, kernelBin, binHandle, func) != 0) {
                if (opt.verify == "read") {
                    (void)NotifyReadResult(oobFd, false);
                }
                break;
            }

            // ── 下发循环（两种口径） ──
            // 默认（复制/统计模式）：warmup 丢弃段 + repeats 连发计时段（末尾一次 sync），
            //   稳态值 = wall/N；单次 launch 无法摊销固定开销（LAZY_LOAD 首次物化/调度/内核
            //   冷启动），warmup 段专门吸收，计时段把 per-launch host 开销摊薄到 enqueue 级。
            // verify-data 模式：逐轮 [同步清零 -> 下发 -> sync -> 读状态]，清零不计时——
            //   读前清零保证新鲜性：buffer 若含正确数据必为本轮写入（陈旧/缓存遗留必然暴露）。
            const size_t argsSize = sizeof(uint64_t) * (useMc ? 9 : 7);
            std::vector<uint64_t> statusSlots(blockDim * 8, 0);
            std::vector<double> iterWallUs;    // verify 模式：逐轮计时墙钟
            std::vector<double> iterVerifyCyc; // verify 模式：逐轮 verify 等待周期（核间最大）
            uint64_t wallUs = 0;
            double steadyUs = 0.0;
            uint64_t aggBytes = 0;
            bool launchFailed = false;
            if (opt.verifyData) {
                const uint32_t totalRounds = opt.warmup + opt.repeats;
                for (uint32_t r = 0; r < totalRounds && !launchFailed; r++) {
                    ret = api.aclrtMemset(devBuf, opt.size, 0, opt.size);  // 同步清零，不计时
                    if (ret != 0) {
                        printf("[POC][ERROR] aclrtMemset(0) ret=%d (round %u/%u)\n", ret, r + 1, totalRounds);
                        launchFailed = true;
                        break;
                    }
                    const bool timed = (r >= opt.warmup);
                    const uint64_t t0 = timed ? PocNowUs() : 0;
                    ret = LaunchPocKernel(api, func, blockDim, stream, kargs, argsSize);
                    if (ret != 0) {
                        printf("[POC][ERROR] aclrtLaunchKernelWithHostArgs(%s) ret=%d (round %u/%u)\n", funcName, ret,
                               r + 1, totalRounds);
                        launchFailed = true;
                        break;
                    }
                    ret = api.aclrtSynchronizeStream(stream);
                    if (ret != 0) {
                        printf("[POC][ERROR] SynchronizeStream ret=%d (round %u/%u)\n", ret, r + 1, totalRounds);
                        launchFailed = true;
                        break;
                    }
                    const uint64_t t1 = timed ? PocNowUs() : 0;
                    ret = api.aclrtMemcpy(statusSlots.data(), statusSlots.size() * sizeof(uint64_t), statusBuf,
                                          statusSlots.size() * sizeof(uint64_t), 2 /*D2H*/);
                    if (ret != 0) {
                        printf("[POC][ERROR] read kernel status ret=%d (round %u/%u)\n", ret, r + 1, totalRounds);
                        launchFailed = true;
                        break;
                    }
                    // 逐轮内核状态检查（含 verify 0x9xx）：失败当场定位哪一轮哪一核
                    for (uint32_t c = 0; c < blockDim; c++) {
                        if (statusSlots[c * 8] != POC_STATUS_OK) {
                            printf("[POC][ERROR] round %u core %u status not OK: 0x%llx (%s)\n", r + 1, c,
                                   (unsigned long long)statusSlots[c * 8],
                                   DecodeKernelStatus(statusSlots[c * 8]).c_str());
                            launchFailed = true;
                            break;
                        }
                    }
                    if (launchFailed) {
                        break;
                    }
                    if (timed) {
                        double vMax = 0.0;
                        for (uint32_t c = 0; c < blockDim; c++) {
                            const double v = static_cast<double>(statusSlots[c * 8 + 7]);
                            if (v > vMax) {
                                vMax = v;
                            }
                        }
                        iterWallUs.push_back(static_cast<double>(t1 - t0));
                        iterVerifyCyc.push_back(vMax);
                        printf("[POC] iter %u/%u: wall=%llu us, verify-wait(max over cores)=%llu cyc\n",
                               r + 1 - opt.warmup, opt.repeats, (unsigned long long)(t1 - t0),
                               (unsigned long long)vMax);
                    }
                }
                if (launchFailed) {
                    if (opt.verify == "read") {
                        (void)NotifyReadResult(oobFd, false);
                    }
                    break;
                }
                double sumW = 0.0;
                for (double w : iterWallUs) {
                    sumW += w;
                }
                wallUs = static_cast<uint64_t>(sumW);
                steadyUs = iterWallUs.empty() ? 0.0 : (sumW / iterWallUs.size());
                aggBytes = opt.size * static_cast<uint64_t>(opt.repeats);  // 每字节每轮恰好读一次
            } else {
                for (uint32_t i = 0; i < opt.warmup; i++) {
                    ret = LaunchPocKernel(api, func, blockDim, stream, kargs, argsSize);
                    if (ret != 0) {
                        printf("[POC][ERROR] aclrtLaunchKernelWithHostArgs(%s) ret=%d (warmup %u/%u)\n", funcName, ret,
                               i + 1, opt.warmup);
                        launchFailed = true;
                        break;
                    }
                }
                if (!launchFailed && opt.warmup > 0) {
                    ret = api.aclrtSynchronizeStream(stream);
                    if (ret != 0) {
                        printf("[POC][ERROR] warmup SynchronizeStream ret=%d\n", ret);
                        launchFailed = true;
                    }
                }
                if (launchFailed) {
                    if (opt.verify == "read") {
                        (void)NotifyReadResult(oobFd, false);
                    }
                    break;
                }
                if (opt.warmup > 0) {
                    printf("[POC] warmup %u launch(es) done (discarded)\n", opt.warmup);
                }

                const uint64_t t0 = PocNowUs();
                for (uint32_t i = 0; i < opt.repeats; i++) {
                    ret = LaunchPocKernel(api, func, blockDim, stream, kargs, argsSize);
                    if (ret != 0) {
                        printf("[POC][ERROR] aclrtLaunchKernelWithHostArgs(%s) ret=%d (timed %u/%u)\n", funcName, ret,
                               i + 1, opt.repeats);
                        launchFailed = true;
                        break;
                    }
                }
                if (!launchFailed) {
                    ret = api.aclrtSynchronizeStream(stream);
                    if (ret != 0) {
                        printf("[POC][ERROR] SynchronizeStream ret=%d\n", ret);
                        launchFailed = true;
                    }
                }
                if (launchFailed) {
                    if (opt.verify == "read") {
                        (void)NotifyReadResult(oobFd, false);
                    }
                    break;
                }
                const uint64_t t1 = PocNowUs();

                ret = api.aclrtMemcpy(statusSlots.data(), statusSlots.size() * sizeof(uint64_t), statusBuf,
                                      statusSlots.size() * sizeof(uint64_t), 2 /*D2H*/);
                if (ret != 0) {
                    printf("[POC][ERROR] read kernel status ret=%d\n", ret);
                    if (opt.verify == "read") {
                        (void)NotifyReadResult(oobFd, false);
                    }
                    break;
                }
                wallUs = t1 - t0;
                steadyUs = static_cast<double>(wallUs) / opt.repeats;  // repeats >= 1，解析处已保证
                aggBytes = opt.size * blockDim * static_cast<uint64_t>(opt.repeats);
            }
            uint32_t badCore = blockDim;
            for (uint32_t c = 0; c < blockDim; c++) {
                if (statusSlots[c * 8] != POC_STATUS_OK) {
                    badCore = c;
                    break;
                }
            }
            if (opt.verifyData) {
                double wMin = 0.0;
                double wMax = 0.0;
                if (!iterWallUs.empty()) {
                    wMin = wMax = iterWallUs[0];
                    for (double w : iterWallUs) {
                        if (w < wMin) {
                            wMin = w;
                        }
                        if (w > wMax) {
                            wMax = w;
                        }
                    }
                }
                printf("[POC] kernel done in %llu us (repeats=%u, steady avg=%.1f/min=%.1f/max=%.1f us/iter), "
                       "agg=%llu bytes, bw(avg)=%.1f GB/s, cores=%u%s\n",
                       (unsigned long long)wallUs, opt.repeats, steadyUs, wMin, wMax, (unsigned long long)aggBytes,
                       (wallUs > 0) ? (static_cast<double>(aggBytes) / wallUs / 1000.0) : 0.0,
                       blockDim, (badCore == blockDim) ? " all OK" : "");
            } else {
                printf("[POC] kernel done in %llu us (repeats=%u, steady=%.1f us/iter), agg=%llu bytes, bw=%.1f GB/s, "
                       "cores=%u%s\n",
                       (unsigned long long)wallUs, opt.repeats, steadyUs, (unsigned long long)aggBytes,
                       (wallUs > 0) ? (static_cast<double>(aggBytes) / wallUs / 1000.0) : 0.0,
                       blockDim, (badCore == blockDim) ? " all OK" : "");
            }
            if (useMc) {
                // 阶段耗时统计：kernel 每核回写 word[1..7]=total/init/append/commit/drain 周期数、
                // wqe 数与 verify 等待（连发/逐轮模式下均为最后一遍回放的计数），
                // 标定分母用稳态单次耗时（wall/repeats）
                uint64_t totCyc = 0;
                for (uint32_t c = 0; c < blockDim; c++) {
                    totCyc += statusSlots[c * 8 + 1];
                }
                // 连发摊薄 host 开销后，该标定收敛于 GetSystemCycle 计数器真实频率
                // （log.txt 三组数据拟合 ~1 GHz 固定计数器），不再把固定开销误读成降频
                const double impliedMhz =
                    (wallUs > 0 && totCyc > 0)
                        ? static_cast<double>(totCyc) / static_cast<double>(blockDim) / steadyUs
                        : 1.0;  // 无有效计数时退化为 1.0 防除零，数值仅作占位
                const double mhz = impliedMhz > 0.0 ? impliedMhz : 1.0;
                printf("[POC] phase timing (implied core clock %.0f MHz; cells are cycles/us):\n", impliedMhz);
                printf("[POC] %4s %14s %14s %14s %14s %14s %14s %9s %11s\n", "core", "total", "init",
                       "append(sqe)", "commit", "drain(cq)", "verify(cq)", "wqe", "append ns/wqe");
                double sum[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
                for (uint32_t c = 0; c < blockDim; c++) {
                    const uint64_t *w = &statusSlots[c * 8];
                    const double appNs = (w[6] > 0)
                        ? static_cast<double>(w[3]) / mhz * 1000.0 / static_cast<double>(w[6]) : 0.0;
                    printf("[POC] %4u %7llu/%6.1f %7llu/%6.1f %7llu/%6.1f %7llu/%6.1f %7llu/%6.1f %7llu/%6.1f "
                           "%9llu %11.1f\n",
                           c, (unsigned long long)w[1], w[1] / mhz, (unsigned long long)w[2], w[2] / mhz,
                           (unsigned long long)w[3], w[3] / mhz, (unsigned long long)w[4], w[4] / mhz,
                           (unsigned long long)w[5], w[5] / mhz, (unsigned long long)w[7], w[7] / mhz,
                           (unsigned long long)w[6], appNs);
                    for (int k = 0; k < 5; k++) {
                        sum[k] += static_cast<double>(w[1 + k]);
                    }
                    sum[5] += static_cast<double>(w[7]);
                }
                printf("[POC] %4s %7.0f/%6.1f %7.0f/%6.1f %7.0f/%6.1f %7.0f/%6.1f %7.0f/%6.1f %7.0f/%6.1f\n", "avg",
                       sum[0] / blockDim, sum[0] / blockDim / mhz, sum[1] / blockDim, sum[1] / blockDim / mhz,
                       sum[2] / blockDim, sum[2] / blockDim / mhz, sum[3] / blockDim, sum[3] / blockDim / mhz,
                       sum[4] / blockDim, sum[4] / blockDim / mhz, sum[5] / blockDim, sum[5] / blockDim / mhz);
                if (opt.verifyData && !iterVerifyCyc.empty()) {
                    double vSum = 0.0;
                    double vMax = 0.0;
                    for (double v : iterVerifyCyc) {
                        vSum += v;
                        if (v > vMax) {
                            vMax = v;
                        }
                    }
                    printf("[POC] verify-wait: avg=%.1f us, max=%.1f us (每轮取核间最大，@implied clock；\n"
                           "       判读：≈0=Drain 时数据已落；大=CQE 完成不含数据落盘，真带宽≈size/(drain+verify))\n",
                           vSum / iterVerifyCyc.size() / mhz, vMax / mhz);
                }
            }
            if (badCore != blockDim) {
                printf("[POC][ERROR] core %u status not OK: 0x%llx (%s)\n", badCore,
                       (unsigned long long)statusSlots[badCore * 8],
                       DecodeKernelStatus(statusSlots[badCore * 8]).c_str());
                if (opt.verify == "read") {
                    (void)NotifyReadResult(oobFd, false);
                }
                break;
            }

            if (opt.verify == "read") {
                // 本地校验（read 模式：本地是校验方，salt 是 server 的）
                size_t badIdx = 0;
                const int chk = CheckBuffer(api, devBuf, opt.size, 0xA5A5A5A5A5A5A5A5ULL, badIdx);
                // 无论成功失败都通知server，保证远端buffer/channel在client完成读操作前保持存活
                if (NotifyReadResult(oobFd, chk == 0) != 0) {
                    break;
                }
                if (chk != 0) {
                    printf("[POC][RESULT][FAIL] read verify mismatch, chk=%d firstBadWord=%zu\n", chk, badIdx);
                    break;
                }
                printf("[POC][RESULT][PASS] read path verified (%llu bytes%s)\n", (unsigned long long)opt.size,
                       opt.verifyData ? ", data-consistency mode: per-round zeroed + per-core slices + read-back"
                                      : "");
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
    if (!channels.empty() && channels[0] != 0) {
        (void)api.HcommChannelDestroy(channels.data(), static_cast<uint32_t>(channels.size()));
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
    if (channelTblBuf != nullptr) {
        (void)api.aclrtFree(channelTblBuf);
    }
    if (bufTblBuf != nullptr) {
        (void)api.aclrtFree(bufTblBuf);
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
