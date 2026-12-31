/*
    tbb_compat.h -- Serial replacements for Intel TBB primitives.
    Used to build Instant Meshes without the TBB dependency.
*/

#pragma once

#include <mutex>
#include <algorithm>
#include <vector>
#include <queue>
#include <cstdint>
#include <functional>

namespace tbb {

// =========================================================================
// blocked_range
// =========================================================================
template <typename T>
class blocked_range {
public:
    blocked_range(T begin, T end, size_t /*grainsize*/ = 1)
        : begin_(begin), end_(end) {}
    T begin() const { return begin_; }
    T end()   const { return end_; }
    size_t size() const { return static_cast<size_t>(end_ - begin_); }
private:
    T begin_, end_;
};

// =========================================================================
// parallel_for  (range-based)
// =========================================================================
template <typename Range, typename Body>
void parallel_for(const Range &range, const Body &body) {
    body(range);
}

// =========================================================================
// parallel_for  (simple index-based)
// =========================================================================
template <typename Index, typename Body>
void parallel_for(Index first, Index last, const Body &body) {
    for (Index i = first; i < last; ++i)
        body(i);
}

// =========================================================================
// parallel_reduce
// =========================================================================
template <typename Range, typename Value, typename Map, typename Reduce>
Value parallel_reduce(const Range &range, const Value &identity,
                      const Map &map, const Reduce & /*reduce*/) {
    return map(range, identity);
}

template <typename Range, typename Value, typename Map, typename Reduce>
Value parallel_deterministic_reduce(const Range &range, const Value &identity,
                                    const Map &map, const Reduce & /*reduce*/) {
    return map(range, identity);
}

// =========================================================================
// parallel_sort
// =========================================================================
template <typename Iter, typename Comp>
void parallel_sort(Iter begin, Iter end, Comp comp) {
    std::sort(begin, end, comp);
}

template <typename Iter>
void parallel_sort(Iter begin, Iter end) {
    std::sort(begin, end);
}

// =========================================================================
// spin_mutex  (serial replacement using std::mutex)
// =========================================================================
class spin_mutex {
public:
    spin_mutex() = default;
    void lock() { m_.lock(); }
    void unlock() { m_.unlock(); }

    class scoped_lock {
    public:
        scoped_lock() : mutex_(nullptr) {}
        explicit scoped_lock(spin_mutex &m) : mutex_(&m) { mutex_->lock(); }
        ~scoped_lock() { if (mutex_) mutex_->unlock(); }
        scoped_lock(const scoped_lock &) = delete;
        scoped_lock &operator=(const scoped_lock &) = delete;
    private:
        spin_mutex *mutex_;
    };

private:
    std::mutex m_;
};

// =========================================================================
// task_scheduler_init  (no-op)
// =========================================================================
class task_scheduler_init {
public:
    static constexpr int automatic = -1;
    task_scheduler_init(int = automatic) {}
};

// =========================================================================
// concurrent_vector  (serial replacement using std::vector)
// =========================================================================
template <typename T>
class concurrent_vector : public std::vector<T> {
public:
    using std::vector<T>::vector;

    typename std::vector<T>::iterator push_back(const T &val) {
        std::vector<T>::push_back(val);
        return std::prev(std::vector<T>::end());
    }

    typename std::vector<T>::iterator push_back(T &&val) {
        std::vector<T>::push_back(std::move(val));
        return std::prev(std::vector<T>::end());
    }
};

// =========================================================================
// concurrent_priority_queue  (serial replacement using std::priority_queue)
// =========================================================================
template <typename T, typename Compare = std::less<T>>
class concurrent_priority_queue {
public:
    void push(const T &val) { pq_.push(val); }
    bool try_pop(T &val) {
        if (pq_.empty()) return false;
        val = pq_.top();
        pq_.pop();
        return true;
    }
    bool empty() const { return pq_.empty(); }
    size_t size() const { return pq_.size(); }
private:
    std::priority_queue<T, std::vector<T>, Compare> pq_;
};

} // namespace tbb

// =========================================================================
// pss::parallel_stable_sort  (serial replacement)
// =========================================================================
namespace pss {
template <typename Iter, typename Comp>
void parallel_stable_sort(Iter begin, Iter end, Comp comp) {
    std::stable_sort(begin, end, comp);
}
} // namespace pss
