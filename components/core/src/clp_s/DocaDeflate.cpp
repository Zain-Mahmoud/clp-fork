// Decompresses raw-DEFLATE blocks on the BlueField-3 engine with DOCA Compress.
//
// Shared by all threads (set up once): the device, and one memory region registered with it
// (registration is most of DOCA's setup time).
//
// Per thread (an Engine): a compress context, its progress engine, and `depth` slots, each with an
// input and an output area in the registered region and two doca_bufs pointing at them. The
// doca_bufs are created once at setup and re-pointed at each block's data, so decompressing needs
// no buffer inventory (not thread-safe) and no lock. A thread only ever submits to, and progresses,
// its own context, so completion callbacks also run on that thread.
#include "DocaDeflate.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <vector>

#include <doca_buf.h>
#include <doca_buf_inventory.h>
#include <doca_compress.h>
#include <doca_ctx.h>
#include <doca_dev.h>
#include <doca_mmap.h>
#include <doca_pe.h>
#include <spdlog/spdlog.h>

#include "ZstdCompressor.hpp"

namespace clp_s {
namespace {
constexpr size_t cSlotInSize = 2 * cDeflateBlockSize;  // room for blocks that don't compress
constexpr size_t cSlotOutSize = cDeflateBlockSize;
constexpr size_t cSlotSize = cSlotInSize + cSlotOutSize;
constexpr uint32_t cDefaultDepth = 32;
constexpr uint32_t cMaxDepth = 1024;
constexpr size_t cBlockHeaderSize = 2 * sizeof(uint32_t);
constexpr auto cTimeout = std::chrono::seconds(10);

struct Engine;

struct Slot {
    Engine* engine{nullptr};
    char* in{nullptr};  // input area in the registered region
    char* out{nullptr};  // output area in the registered region
    doca_buf* src{nullptr};  // created once, re-pointed at each block's input
    doca_buf* dst{nullptr};  // created once, emptied for each block's output
    doca_compress_task_decompress_deflate* task{nullptr};
    char* dest{nullptr};  // where the block's output goes once it completes
    size_t out_size{0};
};

// One thread's DOCA context and slots.
struct Engine {
    doca_compress* compress{nullptr};
    doca_pe* pe{nullptr};
    doca_buf_inventory* inventory{nullptr};  // only used at setup, to create the slots' doca_bufs
    std::vector<Slot> slots;
    std::vector<Slot*> free_slots;
    size_t num_in_flight{0};
    bool failed{false};  // a block in the current call failed
    uint64_t num_blocks{0};
};

doca_dev* g_dev = nullptr;
doca_mmap* g_mmap = nullptr;
char* g_arena = nullptr;
uint32_t g_depth = cDefaultDepth;
std::vector<std::unique_ptr<Engine>> g_engines;
std::atomic<size_t> g_next_engine{0};
double g_setup_ms = 0;
double g_shared_setup_ms = 0;
bool const g_print_stats = nullptr != std::getenv("CLP_S_DOCA_STATS");

auto as_task(doca_compress_task_decompress_deflate* task) -> doca_task* {
    return doca_compress_task_decompress_deflate_as_task(task);
}

void release_slot(Slot* slot) {
    if (nullptr != slot->task) {
        doca_task_free(as_task(slot->task));
        slot->task = nullptr;
    }
    slot->engine->free_slots.push_back(slot);
}

// Runs inside doca_pe_progress, on the thread that owns the slot's engine, for both successful and
// failed tasks.
void on_done(doca_compress_task_decompress_deflate* task, doca_data task_user_data, doca_data) {
    auto* slot = static_cast<Slot*>(task_user_data.ptr);
    Engine& e = *slot->engine;
    size_t len{0};
    if (DOCA_SUCCESS != doca_task_get_status(as_task(task))
        || DOCA_SUCCESS != doca_buf_get_data_len(slot->dst, &len) || len != slot->out_size)
    {
        e.failed = true;
    } else {
        std::memcpy(slot->dest, slot->out, slot->out_size);
    }
    release_slot(slot);
    --e.num_in_flight;
}

auto get_depth() -> uint32_t {
    char const* value = std::getenv("CLP_S_DOCA_DEPTH");
    if (nullptr == value) {
        return cDefaultDepth;
    }
    long const depth = std::strtol(value, nullptr, 10);
    if (depth < 1 || depth > cMaxDepth) {
        SPDLOG_WARN("Ignoring CLP_S_DOCA_DEPTH={}; using {}", value, cDefaultDepth);
        return cDefaultDepth;
    }
    return static_cast<uint32_t>(depth);
}

// Sets up the context and slots of engine `index`, whose slots are its part of the arena.
auto create_engine(size_t index) -> std::unique_ptr<Engine> {
    auto e = std::make_unique<Engine>();
    bool const ok
            = DOCA_SUCCESS == doca_compress_create(g_dev, &e->compress)
              && DOCA_SUCCESS == doca_pe_create(&e->pe)
              && DOCA_SUCCESS == doca_pe_connect_ctx(e->pe, doca_compress_as_ctx(e->compress))
              // Reserves `depth` tasks, which bounds how many blocks can be in flight.
              && DOCA_SUCCESS
                         == doca_compress_task_decompress_deflate_set_conf(
                                 e->compress,
                                 on_done,
                                 on_done,
                                 g_depth
                         )
              && DOCA_SUCCESS == doca_ctx_start(doca_compress_as_ctx(e->compress))
              && DOCA_SUCCESS == doca_buf_inventory_create(2 * g_depth, &e->inventory)
              && DOCA_SUCCESS == doca_buf_inventory_start(e->inventory);
    if (false == ok) {
        return nullptr;
    }

    char* const base = g_arena + index * g_depth * cSlotSize;
    e->slots.resize(g_depth);
    e->free_slots.reserve(g_depth);
    for (uint32_t i = 0; i < g_depth; ++i) {
        Slot& slot = e->slots[i];
        slot.engine = e.get();
        slot.in = base + i * cSlotSize;
        slot.out = slot.in + cSlotInSize;
        if (DOCA_SUCCESS
                    != doca_buf_inventory_buf_get_by_addr(
                            e->inventory,
                            g_mmap,
                            slot.in,
                            cSlotInSize,
                            &slot.src
                    )
            || DOCA_SUCCESS
                       != doca_buf_inventory_buf_get_by_addr(
                               e->inventory,
                               g_mmap,
                               slot.out,
                               cSlotOutSize,
                               &slot.dst
                       ))
        {
            return nullptr;
        }
        e->free_slots.push_back(&slot);
    }
    return e;
}

auto init(size_t num_threads) -> bool {
    auto const start = std::chrono::steady_clock::now();
    g_depth = get_depth();

    doca_devinfo** list = nullptr;
    uint32_t n = 0;
    if (DOCA_SUCCESS != doca_devinfo_create_list(&list, &n)) {
        return false;
    }
    for (uint32_t i = 0; i < n && nullptr == g_dev; ++i) {
        if (DOCA_SUCCESS == doca_compress_cap_task_decompress_deflate_is_supported(list[i])) {
            doca_dev_open(list[i], &g_dev);
        }
    }
    doca_devinfo_destroy_list(list);

    // One region for every thread's slots, registered once.
    size_t const arena_size = num_threads * g_depth * cSlotSize;
    g_arena = static_cast<char*>(std::aligned_alloc(4096, arena_size));
    bool const ok = nullptr != g_dev && nullptr != g_arena
                    && DOCA_SUCCESS == doca_mmap_create(&g_mmap)
                    && DOCA_SUCCESS == doca_mmap_set_memrange(g_mmap, g_arena, arena_size)
                    && DOCA_SUCCESS
                               == doca_mmap_set_permissions(
                                       g_mmap,
                                       DOCA_ACCESS_FLAG_LOCAL_READ_WRITE
                               )
                    && DOCA_SUCCESS == doca_mmap_add_dev(g_mmap, g_dev)
                    && DOCA_SUCCESS == doca_mmap_start(g_mmap);
    if (false == ok) {
        SPDLOG_ERROR("DOCA: couldn't open the BlueField-3 decompression engine");
        return false;
    }
    g_shared_setup_ms
            = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
                      .count();

    for (size_t i = 0; i < num_threads; ++i) {
        auto engine = create_engine(i);
        if (nullptr == engine) {
            SPDLOG_ERROR(
                    "DOCA: couldn't set up a context for thread {} (lower CLP_S_DOCA_DEPTH?)",
                    i
            );
            return false;
        }
        g_engines.push_back(std::move(engine));
    }
    g_setup_ms
            = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
                      .count();

    if (g_print_stats) {
        std::atexit([] {
            uint64_t num_blocks{0};
            for (auto const& e : g_engines) {
                num_blocks += e->num_blocks;
            }
            std::fprintf(
                    stderr,
                    "[clp-s doca stats] setup %.1f ms (device + registration %.1f ms, %zu thread "
                    "contexts %.1f ms), depth %u, %llu blocks\n",
                    g_setup_ms,
                    g_shared_setup_ms,
                    g_engines.size(),
                    g_setup_ms - g_shared_setup_ms,
                    g_depth,
                    static_cast<unsigned long long>(num_blocks)
            );
        });
    }
    return true;
}

// The calling thread's engine, claimed on its first block.
auto this_thread_engine() -> Engine* {
    if (false == doca_deflate_init()) {
        return nullptr;
    }
    thread_local size_t const index = g_next_engine.fetch_add(1);
    if (index >= g_engines.size()) {
        static std::once_flag warned;
        std::call_once(warned, [] {
            SPDLOG_ERROR(
                    "DOCA: more threads decompressing than the {} given to doca_deflate_init",
                    g_engines.size()
            );
        });
        return nullptr;
    }
    return g_engines[index].get();
}

// Puts one block on the engine. Requires a free slot.
auto submit(Engine& e, char const* in, size_t in_size, char* dest, size_t out_size) -> bool {
    Slot* slot = e.free_slots.back();
    e.free_slots.pop_back();

    std::memcpy(slot->in, in, in_size);
    slot->dest = dest;
    slot->out_size = out_size;
    doca_data user_data{};
    user_data.ptr = slot;
    bool const ok = DOCA_SUCCESS == doca_buf_set_data(slot->src, slot->in, in_size)
                    && DOCA_SUCCESS == doca_buf_reset_data_len(slot->dst)
                    && DOCA_SUCCESS
                               == doca_compress_task_decompress_deflate_alloc_init(
                                       e.compress,
                                       slot->src,
                                       slot->dst,
                                       user_data,
                                       &slot->task
                               )
                    && DOCA_SUCCESS == doca_task_submit(as_task(slot->task));
    if (false == ok) {
        release_slot(slot);
        return false;
    }
    ++e.num_in_flight;
    ++e.num_blocks;
    return true;
}

// Progresses the engine until nothing is in flight, or the timeout passes.
auto drain(Engine& e) -> bool {
    auto const deadline = std::chrono::steady_clock::now() + cTimeout;
    for (uint32_t i = 1; e.num_in_flight > 0; ++i) {
        doca_pe_progress(e.pe);
        if (0 == i % 4096 && std::chrono::steady_clock::now() > deadline) {
            SPDLOG_ERROR("DOCA: {} blocks didn't finish within the timeout", e.num_in_flight);
            return false;
        }
    }
    return true;
}
}  // namespace

bool doca_deflate_init(size_t num_threads) {
    static bool const ready = init(0 == num_threads ? 1 : num_threads);
    return ready;
}

bool doca_deflate_decompress(char const* in, size_t in_size, char* out, size_t out_size) {
    if (0 == in_size || in_size > cSlotInSize || 0 == out_size || out_size > cSlotOutSize) {
        return false;
    }
    Engine* e = this_thread_engine();
    if (nullptr == e) {
        return false;
    }
    e->failed = false;
    if (false == submit(*e, in, in_size, out, out_size)) {
        return false;
    }
    return drain(*e) && false == e->failed;
}

bool doca_deflate_decompress_stream(char const* in, size_t in_size, char* out, size_t out_size) {
    Engine* engine = this_thread_engine();
    if (nullptr == engine) {
        return false;
    }
    Engine& e = *engine;
    e.failed = false;

    size_t in_pos{0};
    size_t out_pos{0};
    bool reached_end{false};
    bool malformed{false};
    auto last_progress = std::chrono::steady_clock::now();
    while (true) {
        // Fill every free slot with the next block.
        while (false == reached_end && false == malformed && false == e.failed
               && false == e.free_slots.empty())
        {
            if (in_pos + cBlockHeaderSize > in_size) {
                malformed = true;
                break;
            }
            uint32_t header[2];
            std::memcpy(header, in + in_pos, sizeof(header));
            size_t const block_out_size = header[0];
            size_t const block_in_size = header[1];
            in_pos += cBlockHeaderSize;
            if (0 == block_out_size && 0 == block_in_size) {
                reached_end = true;
                break;
            }
            if (0 == block_out_size || block_out_size > cSlotOutSize || 0 == block_in_size
                || block_in_size > cSlotInSize || in_pos + block_in_size > in_size
                || out_pos + block_out_size > out_size)
            {
                malformed = true;
                break;
            }
            if (false == submit(e, in + in_pos, block_in_size, out + out_pos, block_out_size)) {
                e.failed = true;
                break;
            }
            in_pos += block_in_size;
            out_pos += block_out_size;
        }
        if (0 == e.num_in_flight) {
            break;
        }
        // Collect completions, which free slots for the next blocks.
        if (doca_pe_progress(e.pe) > 0) {
            last_progress = std::chrono::steady_clock::now();
        } else if (std::chrono::steady_clock::now() - last_progress > cTimeout) {
            SPDLOG_ERROR("DOCA: {} blocks didn't finish within the timeout", e.num_in_flight);
            return false;
        }
    }

    if (malformed) {
        SPDLOG_ERROR("DOCA: malformed DEFLATE block stream at byte {}", in_pos);
    }
    return reached_end && false == malformed && false == e.failed && out_pos == out_size;
}
}  // namespace clp_s
