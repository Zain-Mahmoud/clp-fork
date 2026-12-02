#ifndef CLP_S_DPKDECOMPRESSOR_HPP
#define CLP_S_DPKDECOMPRESSOR_HPP

#include <cstddef>

// Decompresses DEFLATE blocks through dpKernels' dp_manager, which must already be running (see
// DP-Kernels' run.sh). dp_manager decides whether each block runs on the BlueField-3 engine or on
// the Arm cores (only when it is built with SCHEDULING; otherwise every block goes to the engine).
//
// Each clp-s thread gets its own set of CLP_S_DPK_DEPTH tasks (default 32), each with its own
// shared-memory buffers, bound to one dp_manager thread. A stream's blocks are submitted in batches
// so that up to CLP_S_DPK_DEPTH of them are in flight per clp-s thread.
//
// Environment variables:
// - CLP_S_DPK_DEPTH: tasks (blocks in flight) per clp-s thread, 1-1024.
// - CLP_S_DPK_STATS=1: at exit, print how many blocks ran on the engine vs. the Arm cores.
// - CLP_S_DPK_VERIFY=1: check every block against libdeflate (debugging; slow).
namespace clp_s {
/**
 * Connects to dp_manager and sets up `num_threads` task sets now, instead of on first use. Safe to
 * call more than once; later calls only add task sets if more threads are requested.
 * @param num_threads How many clp-s threads will decompress at once.
 * @return Whether clp-s is connected.
 */
bool dpk_deflate_init(size_t num_threads = 1);

/**
 * Decompresses one raw-DEFLATE block, waiting for it to finish. Thread-safe.
 * @return Whether the block decompressed to exactly `out_size` bytes.
 */
bool dpk_deflate_decompress(char const* in, size_t in_size, char* out, size_t out_size);

/**
 * Decompresses a whole stream in the block format written by ZstdCompressor
 * ([uint32 uncompressed_size][uint32 compressed_size][raw DEFLATE]..., ended by [0][0]), keeping
 * up to CLP_S_DPK_DEPTH blocks in flight. Thread-safe.
 * @return Whether the stream was well formed and decompressed to exactly `out_size` bytes.
 */
bool dpk_deflate_decompress_stream(char const* in, size_t in_size, char* out, size_t out_size);

/**
 * If clp-s connected to dp_manager, gives its tasks and buffers back, writes out all buffered
 * output and ends the process with `exit_code` right away, skipping exit-time cleanup (dpKernels'
 * library's global destructors crash the process at exit). Returns normally if clp-s never
 * connected. Call only once no thread is decompressing.
 */
void dpk_deflate_exit_if_started(int exit_code);
}  // namespace clp_s

#endif  // CLP_S_DPKDECOMPRESSOR_HPP
