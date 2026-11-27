#ifndef CLP_S_DOCADEFLATE_HPP
#define CLP_S_DOCADEFLATE_HPP

#include <cstddef>

namespace clp_s {
/**
 * Sets up the DOCA engine now instead of on the first block. Safe to call more than once: setup
 * only runs the first time, and later calls (including the one inside doca_deflate_decompress)
 * return the same result.
 * @param num_threads How many threads may call doca_deflate_decompress. Each gets its own area of
 * the engine's buffer, so this must be set on the first call; extra threads will fail to decompress.
 * @return Whether the engine is ready.
 */
bool doca_deflate_init(size_t num_threads = 1);

/**
 * Decompresses one raw-DEFLATE block on the BlueField-3 engine with DOCA Compress.
 * @return Whether the block decompressed to exactly `out_size` bytes.
 */
bool doca_deflate_decompress(char const* in, size_t in_size, char* out, size_t out_size);
}  // namespace clp_s

#endif  // CLP_S_DOCADEFLATE_HPP
