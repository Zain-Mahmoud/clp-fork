#include "SwDeflate.hpp"

#include <cstddef>
#include <memory>

#include <libdeflate.h>

namespace clp_s {
namespace {
struct DecompressorDeleter {
    void operator()(libdeflate_decompressor* d) const { libdeflate_free_decompressor(d); }
};

thread_local std::unique_ptr<libdeflate_decompressor, DecompressorDeleter> t_decompressor{
        libdeflate_alloc_decompressor()
};
}  // namespace

bool sw_deflate_init([[maybe_unused]] size_t num_threads) {
    return true;
}

bool sw_deflate_decompress(char const* in, size_t in_size, char* out, size_t out_size) {
    if (nullptr == t_decompressor) {
        return false;
    }
    size_t actual_out_size{0};
    return LIBDEFLATE_SUCCESS
                   == libdeflate_deflate_decompress(
                           t_decompressor.get(),
                           in,
                           in_size,
                           out,
                           out_size,
                           &actual_out_size
                   )
           && actual_out_size == out_size;
}
}  // namespace clp_s
