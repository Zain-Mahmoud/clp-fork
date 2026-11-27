// Decompresses raw-DEFLATE blocks on the BlueField-3 engine with DOCA Compress, one at a time.
// Each block is copied into a buffer registered with the device, decompressed, and copied back.
//
// Threads: the DOCA objects are set up once and shared. Each thread that decompresses gets its own
// slot (an input + output area) in the registered buffer, so the copies in and out need no lock;
// a mutex lets only one thread at a time use the shared objects (submit and wait for a block).
#include "DocaDeflate.hpp"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>

#include <doca_buf.h>
#include <doca_buf_inventory.h>
#include <doca_compress.h>
#include <doca_ctx.h>
#include <doca_dev.h>
#include <doca_mmap.h>
#include <doca_pe.h>

#include "ZstdCompressor.hpp"

namespace clp_s {
namespace {
constexpr size_t cInSize = 2 * cDeflateBlockSize;  // room for blocks that don't compress
constexpr size_t cSlotSize = cInSize + cDeflateBlockSize;  // input, then output

doca_dev* g_dev = nullptr;
doca_compress* g_compress = nullptr;
doca_pe* g_pe = nullptr;
doca_mmap* g_mmap = nullptr;
doca_buf_inventory* g_inventory = nullptr;
char* g_buf = nullptr;  // g_num_slots slots of cSlotSize bytes
size_t g_num_slots = 0;
std::atomic<size_t> g_next_slot{0};

std::mutex g_mutex;  // guards the DOCA objects above, and g_done/g_status
bool g_done = false;
doca_error_t g_status = DOCA_SUCCESS;

void on_done(doca_compress_task_decompress_deflate* task, doca_data, doca_data) {
    g_status = doca_task_get_status(doca_compress_task_decompress_deflate_as_task(task));
    g_done = true;
}

bool init(size_t num_slots) {
    g_num_slots = num_slots;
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

    g_buf = static_cast<char*>(std::aligned_alloc(4096, num_slots * cSlotSize));
    return nullptr != g_dev && nullptr != g_buf
           && DOCA_SUCCESS == doca_compress_create(g_dev, &g_compress)
           && DOCA_SUCCESS == doca_pe_create(&g_pe)
           && DOCA_SUCCESS == doca_pe_connect_ctx(g_pe, doca_compress_as_ctx(g_compress))
           && DOCA_SUCCESS
                      == doca_compress_task_decompress_deflate_set_conf(
                              g_compress,
                              on_done,
                              on_done,
                              1
                      )
           && DOCA_SUCCESS == doca_ctx_start(doca_compress_as_ctx(g_compress))
           && DOCA_SUCCESS == doca_mmap_create(&g_mmap)
           && DOCA_SUCCESS == doca_mmap_set_memrange(g_mmap, g_buf, num_slots * cSlotSize)
           && DOCA_SUCCESS == doca_mmap_set_permissions(g_mmap, DOCA_ACCESS_FLAG_LOCAL_READ_WRITE)
           && DOCA_SUCCESS == doca_mmap_add_dev(g_mmap, g_dev)
           && DOCA_SUCCESS == doca_mmap_start(g_mmap)
           && DOCA_SUCCESS == doca_buf_inventory_create(2, &g_inventory)
           && DOCA_SUCCESS == doca_buf_inventory_start(g_inventory);
}
}  // namespace

bool doca_deflate_init(size_t num_threads) {
    // Runs once, on the first call from anywhere; later calls return the same result.
    static bool const ready = init(0 == num_threads ? 1 : num_threads);
    return ready;
}

bool doca_deflate_decompress(char const* in, size_t in_size, char* out, size_t out_size) {
    if (false == doca_deflate_init() || in_size > cInSize || out_size > cDeflateBlockSize) {
        return false;
    }
    // This thread's slot, picked on its first block.
    thread_local size_t const slot = g_next_slot.fetch_add(1);
    if (slot >= g_num_slots) {
        std::fprintf(
                stderr,
                "DocaDeflate: more threads decompressing than the %zu given to doca_deflate_init\n",
                g_num_slots
        );
        return false;
    }
    char* const slot_in = g_buf + slot * cSlotSize;
    char* const slot_out = slot_in + cInSize;
    std::memcpy(slot_in, in, in_size);

    std::unique_lock lock{g_mutex};

    doca_buf* src = nullptr;
    doca_buf* dst = nullptr;
    doca_compress_task_decompress_deflate* task = nullptr;
    g_done = false;
    bool ok = DOCA_SUCCESS
                      == doca_buf_inventory_buf_get_by_data(g_inventory, g_mmap, slot_in, in_size, &src)
              && DOCA_SUCCESS
                         == doca_buf_inventory_buf_get_by_addr(
                                 g_inventory,
                                 g_mmap,
                                 slot_out,
                                 out_size,
                                 &dst
                         )
              && DOCA_SUCCESS
                         == doca_compress_task_decompress_deflate_alloc_init(
                                 g_compress,
                                 src,
                                 dst,
                                 {},
                                 &task
                         )
              && DOCA_SUCCESS
                         == doca_task_submit(doca_compress_task_decompress_deflate_as_task(task));
    while (ok && false == g_done) {
        doca_pe_progress(g_pe);
    }

    size_t len = 0;
    ok = ok && DOCA_SUCCESS == g_status && DOCA_SUCCESS == doca_buf_get_data_len(dst, &len)
         && len == out_size;
    if (nullptr != task) {
        doca_task_free(doca_compress_task_decompress_deflate_as_task(task));
    }
    if (nullptr != src) {
        doca_buf_dec_refcount(src, nullptr);
    }
    if (nullptr != dst) {
        doca_buf_dec_refcount(dst, nullptr);
    }
    lock.unlock();

    if (ok) {
        std::memcpy(out, slot_out, out_size);  // this thread's slot: no lock needed
    }
    return ok;
}
}  // namespace clp_s
