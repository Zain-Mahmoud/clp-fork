#ifndef CLP_S_SWDEFLATE_HPP
#define CLP_S_SWDEFLATE_HPP

#include <cstddef>

// Decompresses DEFLATE blocks on the CPU with libdeflate, for machines without a BlueField-3 engine
// (e.g. the host), so they can read the same archives and run the same benchmarks.
namespace clp_s {
/**
 * Nothing to set up; exists so batch mode can call every backend the same way.
 * @return true
 */
bool sw_deflate_init(size_t num_threads = 1);

/**
 * Decompresses one raw-DEFLATE block with libdeflate. Thread-safe (one decompressor per thread).
 * @return Whether the block decompressed to exactly `out_size` bytes.
 */
bool sw_deflate_decompress(char const* in, size_t in_size, char* out, size_t out_size);
}  // namespace clp_s

#endif  // CLP_S_SWDEFLATE_HPP
