#pragma once
#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace fleet::detail {
// A unit step changes the undirected shortest distance by at most one.
// Thus f=t+d never decreases and can grow by at most two. Three rotating
// buckets suffice. Within a bucket the smallest t*map_size+cell is exactly
// the original time-then-cell tiebreak. No node can be discovered twice.
class Frontier {
 public:
  Frontier(int first, int states)
      : current_(first),
        words_((states + 63) / 64),
        blocks_((words_ + 63) / 64),
        bits_(3 * words_),
        mask_(3 * blocks_),
        minimum_{blocks_, blocks_, blocks_} {}

  bool empty() const { return count_ == 0; }

  void push(int f, int key) {
    if (f < current_ || f - current_ > 2)
      throw std::logic_error("inconsistent distance heuristic");
    int bucket = f % 3, word = key / 64, block = word / 64;
    bits_[bucket * words_ + word] |= std::uint64_t{1} << (key % 64);
    mask_[bucket * blocks_ + block] |= std::uint64_t{1} << (word % 64);
    minimum_[bucket] = std::min(minimum_[bucket], block);
    ++count_;
  }

  int pop() {
    if (empty())
      throw std::logic_error("empty frontier");
    while (minimum_[current_ % 3] == blocks_)
      ++current_;
    int bucket = current_ % 3;
    auto& block = minimum_[bucket];
    auto& mask = mask_[bucket * blocks_ + block];
    int word = block * 64 + std::countr_zero(mask);
    auto& bits = bits_[bucket * words_ + word];
    int key = word * 64 + std::countr_zero(bits);
    bits &= bits - 1;
    if (!bits) {
      mask &= mask - 1;
      while (block < blocks_ && !mask_[bucket * blocks_ + block])
        ++block;
    }
    --count_;
    return key;
  }

 private:
  int current_, words_, blocks_, count_ = 0;
  std::vector<std::uint64_t> bits_, mask_;
  std::array<int, 3> minimum_;
};
}  // namespace fleet::detail
