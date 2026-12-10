#include "robotarm/time_optimal.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <optional>

namespace robotarm {

namespace {

// alpha*u + beta*x <= gamma
struct HalfPlane {
  double alpha = 0.0;
  double beta = 0.0;
  double gamma = 0.0;
};

// Far beyond any real move (|sddot| of a million path-lengths per s^2), so
// they never bind - they only keep the polygon bounded, so the extremes of
// x sit at its corners.
constexpr double kBoxU = 1e6;
constexpr double kBoxX = 1e8;

bool satisfies(const HalfPlane &h, double u, double x) {
  return h.alpha * u + h.beta * x <= h.gamma + 1e-9 * (1.0 + std::abs(h.gamma));
}

// Rows `lower <= a*u + b*x_used + c <= upper` at one grid point, where the x
// actually there is x + shift*u (shift = 2*ds at the segment's far end, 0
// at its near end) - added as half-planes in (u, x).
void add_rows(std::vector<HalfPlane> &planes, const PathConstraints &rows, double shift) {
  for (Eigen::Index j = 0; j < rows.a.size(); j++) {
    const double alpha = rows.a(j) + shift * rows.b(j);
    const double beta = rows.b(j);
    if (std::isfinite(rows.upper(j))) {
      planes.push_back({alpha, beta, rows.upper(j) - rows.c(j)});
    }
    if (std::isfinite(rows.lower(j))) {
      planes.push_back({-alpha, -beta, rows.c(j) - rows.lower(j)});
    }
  }
}

// The half-planes on (u, x) for segment k: its constraints at both ends,
// x >= 0, the next x (x + 2*ds*u) inside [next_low, next_high], and the box.
std::vector<HalfPlane> segment_planes(const PathConstraints &here, const PathConstraints &next, double ds,
                                      double next_low, double next_high) {
  std::vector<HalfPlane> planes;
  add_rows(planes, here, 0.0);
  add_rows(planes, next, 2.0 * ds);
  planes.push_back({0.0, -1.0, 0.0});
  planes.push_back({2.0 * ds, 1.0, next_high});
  planes.push_back({-2.0 * ds, -1.0, -next_low});
  planes.push_back({1.0, 0.0, kBoxU});
  planes.push_back({-1.0, 0.0, kBoxU});
  planes.push_back({0.0, 1.0, kBoxX});
  return planes;
}

struct Interval {
  double low = 0.0;
  double high = 0.0;
};

// The range of x over the polygon the half-planes cut out - a linear
// program in two variables, solved exactly by visiting its corners (every
// pair of edges that meet inside all the others). Empty if there's no
// polygon.
std::optional<Interval> x_range(const std::vector<HalfPlane> &planes) {
  std::optional<Interval> range;
  for (size_t i = 0; i < planes.size(); i++) {
    for (size_t j = i + 1; j < planes.size(); j++) {
      const HalfPlane &p = planes[i];
      const HalfPlane &q = planes[j];
      const double det = p.alpha * q.beta - p.beta * q.alpha;
      if (std::abs(det) < 1e-14) {
        continue;
      }
      const double u = (p.gamma * q.beta - p.beta * q.gamma) / det;
      const double x = (p.alpha * q.gamma - p.gamma * q.alpha) / det;
      if (!std::all_of(planes.begin(), planes.end(), [&](const HalfPlane &h) { return satisfies(h, u, x); })) {
        continue;
      }
      if (!range) {
        range = Interval{x, x};
      } else {
        range->low = std::min(range->low, x);
        range->high = std::max(range->high, x);
      }
    }
  }
  return range;
}

} // namespace

PathTiming time_optimal_timing(const std::vector<double> &grid, const std::vector<PathConstraints> &constraints) {
  assert(grid.size() == constraints.size());
  assert(grid.size() >= 2);
  const size_t n = grid.size() - 1;

  PathTiming timing;
  timing.s = grid;

  // 1. Backward: the controllable sets, from at rest at the end.
  std::vector<Interval> controllable(n + 1);
  controllable[n] = {0.0, 0.0};
  for (size_t k = n; k-- > 0;) {
    const double ds = grid[k + 1] - grid[k];
    const std::optional<Interval> range = x_range(segment_planes(
        constraints[k], constraints[k + 1], ds, controllable[k + 1].low, controllable[k + 1].high));
    if (!range) {
      timing.stuck_at = k;
      return timing;
    }
    controllable[k] = {std::max(0.0, range->low), range->high};
  }
  if (controllable[0].low > 1e-12) {
    timing.stuck_at = 0; // the start can't be held still
    return timing;
  }

  // 2. Forward: from rest, the largest sddot that stays controllable.
  timing.x.assign(n + 1, 0.0);
  timing.u.assign(n, 0.0);
  timing.times.assign(n + 1, 0.0);
  for (size_t k = 0; k < n; k++) {
    const double ds = grid[k + 1] - grid[k];
    const double x = timing.x[k];
    double u_low = -kBoxU;
    double u_high = kBoxU;
    for (const HalfPlane &h : segment_planes(constraints[k], constraints[k + 1], ds, controllable[k + 1].low,
                                             controllable[k + 1].high)) {
      const double room = h.gamma - h.beta * x;
      if (h.alpha > 1e-14) {
        u_high = std::min(u_high, room / h.alpha);
      } else if (h.alpha < -1e-14) {
        u_low = std::max(u_low, room / h.alpha);
      } else if (room < -1e-9 * (1.0 + std::abs(h.gamma))) {
        u_high = -kBoxU; // a row this segment can't meet whatever u is
      }
    }
    if (u_high < u_low - 1e-9 * (1.0 + std::abs(u_low))) {
      timing.stuck_at = k;
      return timing;
    }
    const double u = std::max(u_high, u_low);
    timing.u[k] = u;
    timing.x[k + 1] = std::clamp(x + 2.0 * ds * u, 0.0, controllable[k + 1].high);

    // Constant sddot: the distance is the average speed times the time.
    const double speeds = std::sqrt(x) + std::sqrt(timing.x[k + 1]);
    if (speeds <= 1e-12) {
      timing.stuck_at = k; // stopped with no way to start again
      return timing;
    }
    timing.times[k + 1] = timing.times[k] + 2.0 * ds / speeds;
  }
  timing.ok = true;
  return timing;
}

PathState sample(const PathTiming &timing, double t) {
  if (timing.s.empty()) {
    return {};
  }
  if (!timing.ok || t <= 0.0) {
    return {timing.s.front(), 0.0, 0.0};
  }
  if (t >= timing.duration()) {
    return {timing.s.back(), 0.0, 0.0};
  }
  const size_t k = static_cast<size_t>(std::upper_bound(timing.times.begin(), timing.times.end(), t) -
                                       timing.times.begin()) -
                   1;
  const double tau = t - timing.times[k];
  const double speed = std::sqrt(timing.x[k]);
  const double u = timing.u[k];
  const double s = std::clamp(timing.s[k] + speed * tau + 0.5 * u * tau * tau, timing.s[k], timing.s[k + 1]);
  return {s, std::max(0.0, speed + u * tau), u};
}

PathTiming slowed(const PathTiming &timing, double speed) {
  PathTiming result = timing;
  for (double &x : result.x) {
    x *= speed * speed;
  }
  for (double &u : result.u) {
    u *= speed * speed;
  }
  for (double &t : result.times) {
    t /= speed;
  }
  return result;
}

PathTiming smoothed(const PathTiming &timing, double window, double step) {
  if (!timing.ok || window <= 0.0 || timing.duration() <= 0.0) {
    return timing;
  }
  const double total = timing.duration() + window;
  const size_t n = std::max<size_t>(2, static_cast<size_t>(std::ceil(total / step)));
  const double dt = total / static_cast<double>(n);
  // sdot of the average of s over [t - window, t].
  std::vector<double> v(n + 1, 0.0);
  for (size_t k = 1; k < n; k++) {
    const double t = dt * static_cast<double>(k);
    v[k] = std::max(0.0, (sample(timing, t).s - sample(timing, t - window).s) / window);
  }
  // s by the trapezoid rule, scaled to land exactly on the end (sdot and
  // sddot with it, which keeps the three consistent).
  std::vector<double> s(n + 1, timing.s.front());
  for (size_t k = 0; k < n; k++) {
    s[k + 1] = s[k] + 0.5 * (v[k] + v[k + 1]) * dt;
  }
  const double scale = (timing.s.back() - timing.s.front()) / (s[n] - s[0]);
  PathTiming result;
  result.ok = true;
  for (size_t k = 0; k <= n; k++) {
    s[k] = timing.s.front() + scale * (s[k] - timing.s.front());
    v[k] *= scale;
    result.times.push_back(dt * static_cast<double>(k));
    result.x.push_back(v[k] * v[k]);
  }
  s[n] = timing.s.back();
  for (size_t k = 0; k < n; k++) {
    result.u.push_back((v[k + 1] - v[k]) / dt);
  }
  result.s = std::move(s);
  return result;
}

} // namespace robotarm
