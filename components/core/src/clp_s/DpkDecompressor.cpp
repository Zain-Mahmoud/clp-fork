// Decompresses DEFLATE blocks through a dp_manager that is already running (dpKernels' run.sh), so
// each clp-s run connects to it instead of starting its own copy of dpKernels.
//
// Each clp-s thread leases a TaskSet: `depth` dpKernels tasks with their own shared-memory input
// and output buffers, all handled by one dp_manager thread. To decompress, the thread copies up to
// `depth` blocks into free tasks, submits them in one batch, polls their completion flags, copies
// finished outputs to their destinations, and refills the freed tasks with the next blocks.
#include "DpkDecompressor.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <dpm_interface.hpp>
#include <fcntl.h>
#include <libdeflate.h>
#include <spdlog/spdlog.h>
#include <sys/mman.h>
#include <unistd.h>

#include "ZstdCompressor.hpp"

namespace clp_s {
namespace {
constexpr uint32_t cBufIn = cDeflateBlockSize + cDeflateBlockSize / 8 + 4096;
constexpr uint32_t cBufOut = cDeflateBlockSize;
constexpr uint32_t cDefaultDepth = 32;
constexpr uint32_t cMaxDepth = 1024;
constexpr size_t cMaxSubmitBatch = 128;  // tasks per dpm_submit_task_msgq_batched call
constexpr size_t cBlockHeaderSize = 2 * sizeof(uint32_t);
constexpr auto cTimeout = std::chrono::seconds(10);

struct Block {
    size_t in_offset;
    uint32_t in_size;
    size_t out_offset;
    uint32_t out_size;
};

struct Slot {
    dpkernel_task* task{nullptr};
    shm_ptr in{0};  // the task's buffers, as offsets into dp_manager's shared memory
    shm_ptr out{0};
    bool has_buffers{false};
    bool has_doca_task{false};
    Block const* block{nullptr};  // the block in flight, or null if the slot is free
};

struct TaskSet {
    uint32_t dpm_thread{0};  // dp_manager thread (and submission ring) that handles these tasks
    std::vector<Slot> slots;
    bool broken{false};  // a task timed out, so its buffers may still be in use by dp_manager
};

std::mutex g_setup_mutex;  // guards connecting and creating/freeing/leasing task sets
bool g_connected{false};
uint32_t g_depth{cDefaultDepth};
uint32_t g_next_dpm_thread{0};
std::vector<std::unique_ptr<TaskSet>> g_task_sets;  // every set created
std::vector<TaskSet*> g_free_task_sets;  // sets not leased by a thread

std::atomic<uint64_t> g_blocks_on_device[DEVICE_LAST]{};
bool const g_print_stats = nullptr != std::getenv("CLP_S_DPK_STATS");

bool const g_verify = nullptr != std::getenv("CLP_S_DPK_VERIFY");
std::mutex g_verify_mutex;
uint64_t g_verified_blocks{0};
uint64_t g_mismatches{0};

// Debugging: decompress with libdeflate too, report differences, and keep the software output.
void verify(char const* in, size_t in_size, char* out, size_t out_size) {
    std::lock_guard<std::mutex> const lock{g_verify_mutex};
    static libdeflate_decompressor* decompressor = libdeflate_alloc_decompressor();
    static std::vector<char> expected;
    expected.resize(out_size);
    size_t actual = 0;
    ++g_verified_blocks;
    if (LIBDEFLATE_SUCCESS
                != libdeflate_deflate_decompress(
                        decompressor,
                        in,
                        in_size,
                        expected.data(),
                        out_size,
                        &actual
                )
        || actual != out_size || 0 == std::memcmp(expected.data(), out, out_size))
    {
        return;
    }
    size_t first = 0;
    size_t num_diff = 0;
    for (size_t i = out_size; i-- > 0;) {
        if (expected[i] != out[i]) {
            first = i;
            ++num_diff;
        }
    }
    if (++g_mismatches <= 20) {
        std::fprintf(
                stderr,
                "[clp-s dpk verify] block %llu: %zu -> %zu bytes, %zu bytes differ, first at %zu\n",
                static_cast<unsigned long long>(g_verified_blocks),
                in_size,
                out_size,
                num_diff,
                first
        );
    }
    std::memcpy(out, expected.data(), out_size);
}

// Waits for dp_manager to finish `status`, giving up after cTimeout (e.g. if it was stopped).
template <typename Status>
dpkernel_error wait_for(Status const& status) {
    auto const deadline = std::chrono::steady_clock::now() + cTimeout;
    for (uint32_t i = 1;; ++i) {
        dpkernel_error const s = status.load(std::memory_order_acquire);
        if (DPK_ONGOING != s) {
            return s;
        }
        if (0 == i % 4096 && std::chrono::steady_clock::now() > deadline) {
            return DPK_ERROR_FAILED;
        }
    }
}

auto get_depth() -> uint32_t {
    char const* value = std::getenv("CLP_S_DPK_DEPTH");
    if (nullptr == value) {
        return cDefaultDepth;
    }
    long const depth = std::strtol(value, nullptr, 10);
    if (depth < 1 || depth > cMaxDepth) {
        SPDLOG_WARN("Ignoring CLP_S_DPK_DEPTH={}; using {}", value, cDefaultDepth);
        return cDefaultDepth;
    }
    return static_cast<uint32_t>(depth);
}

// dpKernels prints with printf; send that to stderr so it doesn't mix with clp-s's results.
class StdoutToStderr {
public:
    StdoutToStderr() {
        std::fflush(stdout);
        m_saved_stdout = dup(STDOUT_FILENO);
        dup2(STDERR_FILENO, STDOUT_FILENO);
    }

    ~StdoutToStderr() {
        std::fflush(stdout);
        dup2(m_saved_stdout, STDOUT_FILENO);
        close(m_saved_stdout);
    }

    StdoutToStderr(StdoutToStderr const&) = delete;
    auto operator=(StdoutToStderr const&) -> StdoutToStderr& = delete;

private:
    int m_saved_stdout{-1};
};

// Requires g_setup_mutex.
void free_slot(Slot& slot, uint32_t dpm_thread) {
    if (nullptr == slot.task) {
        return;
    }
    slot.task->base.in = slot.in;
    slot.task->base.out = slot.out;
    if (slot.has_doca_task) {
        if (dpm_mem_req* req = dpm_free_task_async_on_thread(slot.task, dpm_thread); nullptr != req) {
            wait_for(req->completion);
        }
    }
    if (slot.has_buffers) {
        if (dpm_mem_req* req = dpm_free_mem_buf_async_on_thread(slot.task, dpm_thread);
            nullptr != req)
        {
            wait_for(req->completion);
        }
    }
    app_free_task_request(slot.task);
    slot = Slot{};
}

// Requires g_setup_mutex.
auto setup_slot(Slot& slot, uint32_t dpm_thread) -> bool {
    if (false == app_alloc_task_request(&slot.task)) {
        slot.task = nullptr;
        return false;
    }
    dpkernel_task* task = slot.task;
    task->base.task = TASK_DECOMPRESS_DEFLATE;
    task->base.device = DEVICE_NONE;  // let dp_manager choose the engine or the Arm cores
    task->bf3.callback_owner_thread_id = dpm_thread;
    dpm_set_task_lazy_bind_mode(task, true);  // reuse the same DOCA buffers for every block

    dpm_mem_req* req = dpm_alloc_mem_buf_async_on_thread(cBufIn, cBufOut, task, dpm_thread);
    if (nullptr == req || DPK_SUCCESS != wait_for(req->completion)) {
        return false;
    }
    slot.has_buffers = true;
    slot.in = task->base.in;
    slot.out = task->base.out;

    // The BF-3 kernel only runs tasks that have a DOCA task preallocated for them.
    task->bf3.callback_owner_thread_id = dpm_thread;
    req = dpm_alloc_task_async_on_thread(task, dpm_thread);
    if (nullptr == req || DPK_SUCCESS != wait_for(req->completion)) {
        return false;
    }
    slot.has_doca_task = true;
    return true;
}

// Requires g_setup_mutex and a connection. Spreads task sets over dp_manager's threads.
auto create_task_set() -> TaskSet* {
    auto set = std::make_unique<TaskSet>();
    set->dpm_thread = g_next_dpm_thread++ % N_DPM_THREADS;
    set->slots.resize(g_depth);
    StdoutToStderr const redirect;
    for (auto& slot : set->slots) {
        if (false == setup_slot(slot, set->dpm_thread)) {
            SPDLOG_ERROR(
                    "dpKernels: couldn't get {} tasks and buffers from dp_manager (lower "
                    "CLP_S_DPK_DEPTH?)",
                    g_depth
            );
            for (auto& s : set->slots) {
                free_slot(s, set->dpm_thread);
            }
            return nullptr;
        }
    }
    g_task_sets.push_back(std::move(set));
    return g_task_sets.back().get();
}

// Requires g_setup_mutex.
auto connect_dpk() -> bool {
    if (g_connected) {
        return true;
    }
    // Without a running dp_manager, dpm_frontend_initialize() would create (and fill) its 5 GB of
    // shared memory itself before failing, so first check that the manager's queues exist.
    std::string const ring = std::string{RING_BUFFER_SHM_NAME} + "0";
    int const fd = shm_open(ring.c_str(), O_RDWR, 0);
    if (fd < 0) {
        SPDLOG_ERROR("dpKernels: no dp_manager running (start it with DP-Kernels' run.sh)");
        return false;
    }
    close(fd);

    g_depth = get_depth();
    bool ok{false};
    {
        StdoutToStderr const redirect;
        ok = dpm_frontend_initialize();
    }
    if (false == ok) {
        SPDLOG_ERROR("dpKernels: couldn't connect to dp_manager");
        return false;
    }
    g_connected = true;
    return true;
}

// The calling thread's task set, leased on its first block and returned when the thread exits.
class TaskSetLease {
public:
    TaskSetLease() = default;

    ~TaskSetLease() {
        if (nullptr != m_set && false == m_set->broken) {
            std::lock_guard<std::mutex> const lock{g_setup_mutex};
            g_free_task_sets.push_back(m_set);
        }
    }

    TaskSetLease(TaskSetLease const&) = delete;
    auto operator=(TaskSetLease const&) -> TaskSetLease& = delete;

    auto get() -> TaskSet* {
        if (nullptr != m_set) {
            return m_set;
        }
        std::lock_guard<std::mutex> const lock{g_setup_mutex};
        if (false == connect_dpk()) {
            return nullptr;
        }
        if (false == g_free_task_sets.empty()) {
            m_set = g_free_task_sets.back();
            g_free_task_sets.pop_back();
        } else {
            m_set = create_task_set();
        }
        return m_set;
    }

private:
    TaskSet* m_set{nullptr};
};

thread_local TaskSetLease t_task_set_lease;

// Collects finished tasks: copies their output to the block's destination and frees the slot.
// @return Whether every finished task succeeded.
auto collect(TaskSet& set, char const* in_base, char* out_base, size_t& num_in_flight) -> bool {
    bool ok{true};
    for (auto& slot : set.slots) {
        if (nullptr == slot.block) {
            continue;
        }
        dpkernel_error const status = app_check_task_completion(slot.task);
        if (DPK_ONGOING == status) {
            continue;
        }
        Block const& block = *slot.block;
        if (DPK_SUCCESS != status || slot.task->base.actual_out_size != block.out_size) {
            ok = false;
        } else {
            char* dest = out_base + block.out_offset;
            std::memcpy(dest, app_get_output_ptr_from_shmptr(slot.out), block.out_size);
            if (g_verify) {
                verify(in_base + block.in_offset, block.in_size, dest, block.out_size);
            }
        }
        // dp_manager records where the task actually ran (the engine or the Arm cores).
        auto const device = static_cast<size_t>(slot.task->base.device);
        if (device < DEVICE_LAST) {
            ++g_blocks_on_device[device];
        }
        slot.block = nullptr;
        --num_in_flight;
    }
    return ok;
}

// Decompresses `blocks` (offsets into in_base/out_base), keeping up to `depth` in flight.
auto decompress_blocks(TaskSet& set, std::vector<Block> const& blocks, char const* in_base, char* out_base)
        -> bool {
    if (set.broken) {
        return false;
    }
    size_t next_block{0};
    size_t num_in_flight{0};
    bool ok{true};
    std::vector<dpkernel_task*> batch;
    batch.reserve(std::min<size_t>(set.slots.size(), cMaxSubmitBatch));
    auto last_progress = std::chrono::steady_clock::now();

    while (next_block < blocks.size() || num_in_flight > 0) {
        // Put the next blocks into free slots and submit them together.
        batch.clear();
        for (auto& slot : set.slots) {
            if (false == ok || next_block >= blocks.size() || batch.size() >= cMaxSubmitBatch) {
                break;
            }
            if (nullptr != slot.block) {
                continue;
            }
            Block const& block = blocks[next_block++];
            std::memcpy(
                    app_get_input_ptr_from_shmptr(slot.in),
                    in_base + block.in_offset,
                    block.in_size
            );
            dpkernel_task* task = slot.task;
            task->base.in = slot.in;
            task->base.out = slot.out;
            task->base.in_size = block.in_size;
            task->base.out_size = block.out_size;
            task->base.actual_out_size = 0;
            task->bf3.callback_owner_thread_id = set.dpm_thread;
            slot.block = &block;
            batch.push_back(task);
        }
        if (false == batch.empty()) {
            // Also resets each task's device to DEVICE_NONE so dp_manager schedules it afresh.
            dpm_submit_task_msgq_batched(
                    static_cast<int>(set.dpm_thread),
                    batch.data(),
                    static_cast<int>(batch.size()),
                    DEVICE_NONE
            );
            num_in_flight += batch.size();
        }

        size_t const before = num_in_flight;
        if (false == collect(set, in_base, out_base, num_in_flight)) {
            ok = false;  // stop submitting; keep collecting what's in flight
        }
        if (num_in_flight < before || false == batch.empty()) {
            last_progress = std::chrono::steady_clock::now();
        } else if (std::chrono::steady_clock::now() - last_progress > cTimeout) {
            // dp_manager may still write into these tasks' buffers, so never reuse this set.
            SPDLOG_ERROR("dpKernels: {} blocks didn't finish within the timeout", num_in_flight);
            set.broken = true;
            return false;
        }
    }
    return ok;
}
}  // namespace

bool dpk_deflate_init(size_t num_threads) {
    std::lock_guard<std::mutex> const lock{g_setup_mutex};
    if (false == connect_dpk()) {
        return false;
    }
    // Set up the task sets now, so the threads don't pay for it on their first block.
    while (g_task_sets.size() < num_threads) {
        TaskSet* set = create_task_set();
        if (nullptr == set) {
            return false;
        }
        g_free_task_sets.push_back(set);
    }
    return true;
}

bool dpk_deflate_decompress(char const* in, size_t in_size, char* out, size_t out_size) {
    if (0 == in_size || in_size > cBufIn || 0 == out_size || out_size > cBufOut) {
        return false;
    }
    TaskSet* set = t_task_set_lease.get();
    if (nullptr == set) {
        return false;
    }
    std::vector<Block> const blocks{
            {0, static_cast<uint32_t>(in_size), 0, static_cast<uint32_t>(out_size)}
    };
    return decompress_blocks(*set, blocks, in, out);
}

bool dpk_deflate_decompress_stream(char const* in, size_t in_size, char* out, size_t out_size) {
    // Find every block first; the headers are tiny and this lets all blocks be submitted at once.
    std::vector<Block> blocks;
    size_t in_pos{0};
    size_t out_pos{0};
    while (true) {
        if (in_pos + cBlockHeaderSize > in_size) {
            SPDLOG_ERROR("dpKernels: DEFLATE block stream ends without an end marker");
            return false;
        }
        uint32_t header[2];
        std::memcpy(header, in + in_pos, sizeof(header));
        in_pos += cBlockHeaderSize;
        uint32_t const block_out_size = header[0];
        uint32_t const block_in_size = header[1];
        if (0 == block_out_size && 0 == block_in_size) {
            break;
        }
        if (0 == block_out_size || block_out_size > cBufOut || 0 == block_in_size
            || block_in_size > cBufIn || in_pos + block_in_size > in_size
            || out_pos + block_out_size > out_size)
        {
            SPDLOG_ERROR("dpKernels: malformed DEFLATE block at byte {}", in_pos);
            return false;
        }
        blocks.push_back({in_pos, block_in_size, out_pos, block_out_size});
        in_pos += block_in_size;
        out_pos += block_out_size;
    }
    if (out_pos != out_size) {
        SPDLOG_ERROR("dpKernels: stream decompresses to {} bytes, expected {}", out_pos, out_size);
        return false;
    }
    if (blocks.empty()) {
        return true;
    }

    TaskSet* set = t_task_set_lease.get();
    if (nullptr == set) {
        return false;
    }
    return decompress_blocks(*set, blocks, in, out);
}

void dpk_deflate_exit_if_started(int exit_code) {
    {
        std::lock_guard<std::mutex> const lock{g_setup_mutex};
        if (false == g_connected) {
            return;
        }
        if (g_verify) {
            std::fprintf(
                    stderr,
                    "[clp-s dpk verify] %llu blocks, %llu differed from software decompression\n",
                    static_cast<unsigned long long>(g_verified_blocks),
                    static_cast<unsigned long long>(g_mismatches)
            );
        }
        if (g_print_stats) {
            std::fprintf(
                    stderr,
                    "[clp-s dpk stats] blocks on BlueField-3 engine: %llu, on Arm cores: %llu,"
                    " device not recorded: %llu\n",
                    static_cast<unsigned long long>(g_blocks_on_device[DEVICE_BLUEFIELD_3].load()),
                    static_cast<unsigned long long>(g_blocks_on_device[DEVICE_SOFTWARE].load()),
                    static_cast<unsigned long long>(g_blocks_on_device[DEVICE_NONE].load())
            );
        }
        // Give every task and buffer back, or each clp-s run would use up some of dp_manager's
        // memory. A broken set's tasks may still be in use by dp_manager, so leave those.
        for (auto& set : g_task_sets) {
            if (set->broken) {
                continue;
            }
            for (auto& slot : set->slots) {
                free_slot(slot, set->dpm_thread);
            }
        }
    }

    std::cout.flush();
    std::cerr.flush();
    std::fflush(nullptr);
    _exit(exit_code);
}
}  // namespace clp_s
