// The warehouse floor as a grid of free / blocked cells (row, col).
#pragma once

#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fleet_core {

using Cell = std::pair<int, int>;  // (row, col)

class Grid {
 public:
  Grid(int rows, int cols, std::vector<std::uint8_t> free_cells)
      : rows_(rows), cols_(cols), free_(std::move(free_cells)) {
    if (rows <= 0 || cols <= 0 || static_cast<int>(free_.size()) != rows * cols) {
      throw std::invalid_argument("free_cells must have rows * cols entries");
    }
  }

  int rows() const { return rows_; }
  int cols() const { return cols_; }
  int index(const Cell& c) const { return c.first * cols_ + c.second; }

  bool is_free(const Cell& c) const {
    return c.first >= 0 && c.first < rows_ && c.second >= 0 && c.second < cols_ && free_[index(c)] != 0;
  }

  // Free neighbours in the same order as the Python code: up, down, left, right.
  std::vector<Cell> neighbors(const Cell& c) const {
    std::vector<Cell> out;
    out.reserve(4);
    const Cell candidates[4] = {{c.first - 1, c.second}, {c.first + 1, c.second},
                                {c.first, c.second - 1}, {c.first, c.second + 1}};
    for (const auto& n : candidates) {
      if (is_free(n)) out.push_back(n);
    }
    return out;
  }

 private:
  int rows_;
  int cols_;
  std::vector<std::uint8_t> free_;
};

}  // namespace fleet_core
