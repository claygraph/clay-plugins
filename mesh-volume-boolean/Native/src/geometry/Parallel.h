#pragma once

/**
 * Clay Graph Geometry Engine — Parallel.h
 *
 * Dependency-free parallel_for over an integer range.
 * Workers race on an atomic chunk counter. The calling thread participates;
 * the participant count is bounded by hardware concurrency and chunk count.
 *
 * One expensive grid slice is the default chunk. For cheap inner loops,
 * increase the chunk size. Returns the participant count (zero for no work).
 *
 * Thread exceptions propagate via std::terminate (matching OpenMP semantics).
 * No external dependencies — just <thread> and <atomic>.
 */

#include <atomic>
#include <algorithm>
#include <thread>
#include <vector>

namespace clay::Geometry {

template<typename Func>
inline int parallel_for(int begin, int end, Func&& f, int chunkSize = 1)
{
    const int total = end - begin;
    if (total <= 0) return 0;
    chunkSize = std::max(1, chunkSize);
    const int chunkCount = 1 + (total - 1) / chunkSize;

    const int nThreads = static_cast<int>(std::min(
        static_cast<unsigned>(chunkCount),
        std::max(1u, std::thread::hardware_concurrency())));

    // Avoid thread-launch overhead for small workloads
    if (total <= chunkSize || nThreads == 1) {
        for (int i = begin; i < end; ++i) f(i);
        return 1;
    }

    std::atomic<int> nextChunk{0};

    auto worker = [&] {
        int c;
        while ((c = nextChunk.fetch_add(1, std::memory_order_relaxed)) < chunkCount) {
            const int lo = begin + c * chunkSize;
            const int hi = std::min(lo + chunkSize, end);
            for (int i = lo; i < hi; ++i) f(i);
        }
    };

    std::vector<std::thread> threads;
    threads.reserve(static_cast<size_t>(nThreads - 1));
    for (int t = 1; t < nThreads; ++t) threads.emplace_back(worker);
    worker();
    for (auto& t : threads) t.join();
    return nThreads;
}

} // namespace clay::Geometry
