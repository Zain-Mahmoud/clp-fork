#ifndef CLP_S_DOCADEFLATE_HPP
#define CLP_S_DOCADEFLATE_HPP

#include <cstddef>

// Decompresses raw-DEFLATE blocks on the BlueField-3 engine with DOCA Compress.
//
// The device and one registered memory region are set up once per process. Each thread that
// decompresses gets its own DOCA context and progress engine, with CLP_S_DOCA_DEPTH slots
// (default 32) in the shared region, so threads never wait on each other and each keeps up to
// that many blocks on the engine at once.
//
// Environment variables:
// - CLP_S_DOCA_DEPTH: blocks in flight per thread, 1-1024.
// - CLP_S_DOCA_STATS=1: print setup time and block counts to stderr at exit.
namespace clp_s {
/**
 * Sets up the device, the registered memory and `num_threads` per-thread contexts now, instead of
 * on the first block. Only the first call sets up; later calls return the same result.
 * @param num_threads How many threads may decompress at once. Must be set on the first call; any
 * extra thread will fail to decompress.
 * @return Whether the engine is ready.
 */
bool doca_deflate_init(size_t num_threads = 1);

/**
 * Decompresses one raw-DEFLATE block, waiting for it to finish. Thread-safe.
 * @return Whether the block decompressed to exactly `out_size` bytes.
 */
bool doca_deflate_decompress(char const* in, size_t in_size, char* out, size_t out_size);

/**
 * Decompresses a whole stream in the block format written by ZstdCompressor
 * ([uint32 uncompressed_size][uint32 compressed_size][raw DEFLATE]..., ended by [0][0]), keeping
 * up to CLP_S_DOCA_DEPTH blocks on the engine at once. Thread-safe.
 * @return Whether the stream was well formed and decompressed to exactly `out_size` bytes.
 */
bool doca_deflate_decompress_stream(char const* in, size_t in_size, char* out, size_t out_size);
}  // namespace clp_s

#endif  // CLP_S_DOCADEFLATE_HPP
