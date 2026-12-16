#pragma once

#include <algorithm>
#include <limits>
#include <vector>

namespace dynamuhsim_perception
{

/**
 * @brief Minimum-cost assignment with dummy "unmatched" columns at threshold max_cost.
 *
 * Costs >= max_cost are never matched (returning -1 for that row).
 */
inline std::vector<int> solve_hungarian_with_gating(
  const std::vector<std::vector<double>> & cost,
  double max_cost)
{
  const std::size_t rows = cost.size();
  std::vector<int> result(rows, -1);
  if (rows == 0U) {
    return result;
  }
  const std::size_t cols = cost.front().size();
  if (cols == 0U) {
    return result;
  }

  // Augment each row with its own dummy "unmatched" slot at cost max_cost so
  // blocked pairs cannot prevent valid matches on other rows.
  const std::size_t aug_cols = cols + rows;
  const std::size_t dim = aug_cols;
  const double inf = std::numeric_limits<double>::infinity();

  std::vector<double> u(dim + 1U, 0.0);
  std::vector<double> v(dim + 1U, 0.0);
  std::vector<std::size_t> p(dim + 1U, 0U);
  std::vector<std::size_t> way(dim + 1U, 0U);

  auto matrix_cost = [&](std::size_t r1, std::size_t c1) -> double {
    const std::size_t r = r1 - 1U;
    const std::size_t c = c1 - 1U;
    if (r >= rows) {
      return 0.0;
    }
    if (c < cols) {
      return cost[r][c] < max_cost ? cost[r][c] : 1e6 * max_cost;
    }
    return (c - cols == r) ? max_cost : 1e6 * max_cost;
  };

  for (std::size_t i = 1U; i <= rows; ++i) {
    p[0] = i;
    std::size_t j0 = 0U;
    std::vector<double> minv(dim + 1U, inf);
    std::vector<bool> used(dim + 1U, false);
    do {
      used[j0] = true;
      const std::size_t i0 = p[j0];
      double delta = inf;
      std::size_t j1 = 0U;
      for (std::size_t j = 1U; j <= dim; ++j) {
        if (used[j]) {
          continue;
        }
        const double cur = matrix_cost(i0, j) - u[i0] - v[j];
        if (cur < minv[j]) {
          minv[j] = cur;
          way[j] = j0;
        }
        if (minv[j] < delta) {
          delta = minv[j];
          j1 = j;
        }
      }
      for (std::size_t j = 0U; j <= dim; ++j) {
        if (used[j]) {
          u[p[j]] += delta;
          v[j] -= delta;
        } else {
          minv[j] -= delta;
        }
      }
      j0 = j1;
    } while (p[j0] != 0U);

    do {
      const std::size_t j1 = way[j0];
      p[j0] = p[j1];
      j0 = j1;
    } while (j0 != 0U);
  }

  for (std::size_t j = 1U; j <= cols; ++j) {
    if (p[j] >= 1U && p[j] <= rows) {
      const std::size_t r = p[j] - 1U;
      const std::size_t c = j - 1U;
      if (cost[r][c] < max_cost) {
        result[r] = static_cast<int>(c);
      }
    }
  }
  return result;
}

}  // namespace dynamuhsim_perception
