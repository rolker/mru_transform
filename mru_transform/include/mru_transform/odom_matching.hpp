#ifndef MRU_TRANSFORM_ODOM_MATCHING_HPP
#define MRU_TRANSFORM_ODOM_MATCHING_HPP

// Stamp matching for /odom (mru_transform#55). Header-only and free of ROS so
// the rule can be unit-tested without a node. Times are int64 nanoseconds.
//
// A history is a std::deque of samples with a `stamp` member, kept sorted by
// stamp (oldest first). StreamHistory adds what the publish rule needs to know
// about the stream: when its newest sample was received and its recent stamp
// gaps (to tell a slow stream from one worth waiting for).

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <optional>
#include <vector>

namespace mru_transform
{
namespace odom_matching
{

using Nanoseconds = std::int64_t;

/// Gaps kept for the period estimate.
constexpr std::size_t kGapWindow = 8;
/// Gaps needed before a stream's period is judged at all (fewer: warming up).
constexpr std::size_t kMinGaps = 2;

/// Insert `sample` keeping the history sorted by stamp; an equal stamp goes
/// after the existing one.
template<class T>
void insertSorted(std::deque<T> & history, T sample)
{
  auto it = std::upper_bound(history.begin(), history.end(), sample.stamp,
    [](Nanoseconds stamp, const T & s) {return stamp < s.stamp;});
  history.insert(it, std::move(sample));
}

/// The sample nearest `stamp`, ties to the earlier; nullptr if empty.
template<class T>
const T * nearest(const std::deque<T> & history, Nanoseconds stamp)
{
  const T * best = nullptr;
  Nanoseconds best_distance = 0;
  for (const auto & sample : history) {
    const Nanoseconds distance = std::llabs(sample.stamp - stamp);
    // Sorted oldest first, so strict < keeps the earlier on a tie.
    if (best == nullptr || distance < best_distance) {
      best = &sample;
      best_distance = distance;
    }
  }
  return best;
}

/// Whether the history holds a sample stamped at or after `stamp`, i.e. the
/// nearest sample to `stamp` can no longer change by a later, in-order one.
template<class T>
bool hasAtOrAfter(const std::deque<T> & history, Nanoseconds stamp)
{
  return !history.empty() && history.back().stamp >= stamp;
}

/// Drop samples more than `max_age` behind the newest, keeping at least two.
/// With `keep_from` (the oldest stamp a velocity still waits on), the last
/// sample at or before it and everything after are kept, whatever their age,
/// so a forward stamp jump cannot prune the sample a waiting velocity needs.
template<class T>
void pruneByAge(
  std::deque<T> & history, Nanoseconds max_age,
  std::optional<Nanoseconds> keep_from = std::nullopt)
{
  if (history.empty()) {
    return;
  }
  const Nanoseconds newest = history.back().stamp;
  while (history.size() > 2 && newest - history.front().stamp > max_age &&
    !(keep_from && history[1].stamp > *keep_from))
  {
    history.pop_front();
  }
}

/// Lower median of `gaps`, or nullopt with fewer than kMinGaps of them. The
/// lower median leans towards "fast", so a doubtful stream is waited for.
inline std::optional<Nanoseconds> medianGap(const std::deque<Nanoseconds> & gaps)
{
  if (gaps.size() < kMinGaps) {
    return std::nullopt;
  }
  std::vector<Nanoseconds> sorted(gaps.begin(), gaps.end());
  std::sort(sorted.begin(), sorted.end());
  return sorted[(sorted.size() - 1) / 2];
}

/// Throttle: true (and records `now`) when nothing was logged yet, at least
/// `interval` has passed, or the clock went back (a sim-time restart).
inline bool throttleDue(std::optional<Nanoseconds> & last, Nanoseconds now, Nanoseconds interval)
{
  if (last && now >= *last && now - *last < interval) {
    return false;
  }
  last = now;
  return true;
}

/// A stream's sample history plus what the publish rule needs to know about it.
template<class T>
struct StreamHistory
{
  std::deque<T> samples;              // sorted by stamp
  std::deque<Nanoseconds> gaps;       // last kGapWindow positive stamp gaps
  std::optional<Nanoseconds> last_receipt;  // node clock, newest arrival

  /// Add a sample received at `receipt` (node clock; 0 = clock not set yet)
  /// and prune to `max_age`, keeping what `keep_from` needs (pruneByAge).
  void add(
    T sample, Nanoseconds receipt, Nanoseconds max_age,
    std::optional<Nanoseconds> keep_from = std::nullopt)
  {
    if (!samples.empty() && sample.stamp > samples.back().stamp) {
      gaps.push_back(sample.stamp - samples.back().stamp);
      if (gaps.size() > kGapWindow) {
        gaps.pop_front();
      }
    }
    insertSorted(samples, std::move(sample));
    pruneByAge(samples, max_age, keep_from);
    // A receipt at 0 (sim time before the first /clock) is not a time: keep
    // it out, or the stream would look stale as soon as the clock starts.
    if (receipt != 0) {
      last_receipt = receipt;
    }
  }

  bool delivered() const {return !samples.empty();}

  /// Observed period exceeds `max_wait`: waiting for it cannot help.
  bool slow(Nanoseconds max_wait) const
  {
    const auto period = medianGap(gaps);
    return period && *period > max_wait;
  }

  /// Period not yet known (fewer than kMinGaps gaps).
  bool warmingUp() const {return gaps.size() < kMinGaps;}

  /// Newest sample received more than `timeout` before `now`.
  /// Newest sample received more than `timeout` before `now`, or after it
  /// (the clock stepped back: its age is unknown, so it is not waited for).
  bool stale(Nanoseconds now, Nanoseconds timeout) const
  {
    return last_receipt && (now < *last_receipt || now - *last_receipt > timeout);
  }
};

}  // namespace odom_matching
}  // namespace mru_transform

#endif  // MRU_TRANSFORM_ODOM_MATCHING_HPP
