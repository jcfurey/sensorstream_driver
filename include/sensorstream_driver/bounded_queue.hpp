#pragma once

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>

namespace sensorstream {

struct QueueStatus {
  std::size_t pending;
  std::chrono::microseconds oldest_age;
};

// A capacity of one gives latest-frame semantics. Never block the transport
// waiting for space in a slow publisher's queue.
template <typename T>
class BoundedQueue {
public:
  using Clock = std::chrono::steady_clock;
  struct Entry {
    T value;
    Clock::time_point arrival;
  };

  explicit BoundedQueue(std::size_t capacity)
      : capacity_(capacity) {
    if (capacity == 0) throw std::invalid_argument("Queue capacity must be positive");
  }

  // Returns false when a sample was dropped.
  bool push(T item) {
    bool full;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (closed_) return false;
      full = items_.size() == capacity_;
      if (full) items_.pop_front();
      items_.push_back({std::move(item), Clock::now()});
    }
    ready_.notify_one();
    return !full;
  }

  std::optional<Entry> pop() {
    std::unique_lock<std::mutex> lock(mutex_);
    ready_.wait(lock, [this] { return closed_ || !items_.empty(); });
    if (closed_) return std::nullopt;
    Entry item = std::move(items_.front());
    items_.pop_front();
    return item;
  }

  QueueStatus status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto age =
        items_.empty() ? Clock::duration::zero() : Clock::now() - items_.front().arrival;
    return {items_.size(), std::chrono::duration_cast<std::chrono::microseconds>(age)};
  }

  void close() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      closed_ = true;
      items_.clear();
    }
    ready_.notify_all();
  }

private:
  const std::size_t capacity_;
  mutable std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<Entry> items_;
  bool closed_{false};
};

}  // namespace sensorstream
