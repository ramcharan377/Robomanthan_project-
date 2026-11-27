#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

namespace edubot
{
// The costmap has already restored static costs in this update window.
// Save which live returns are new obstacles. Keep exterior seeds so their
// overlapping disks survive partial updates at the edge of the window.
inline void updateSeeds(std::vector<unsigned char> & seeds, const unsigned char * live,
  const unsigned char * underlay, int width, int x0, int y0, int x1, int y1)
{
  for (int y = y0; y < y1; ++y) {
    for (int x = x0; x < x1; ++x) {
      const int i = y * width + x;
      seeds[i] = live[i] == 254 && underlay[i] < 253;
    }
  }
}

inline void applyClearance(unsigned char * grid, const unsigned char * live,
  const std::vector<unsigned char> & seeds, int width, int height,
  int x0, int y0, int x1, int y1, double radius, double robot_x, double robot_y)
{
  const int padding = static_cast<int>(std::ceil(radius));
  for (int y = std::max(0, y0-padding); y < std::min(height, y1+padding); ++y) {
    for (int x = std::max(0, x0-padding); x < std::min(width, x1+padding); ++x) {
      const int i = y * width + x;
      if (!seeds[i] || live[i] != 254) {continue;}
      // A near-field detection should still allow a path leading away.
      // Real lethal returns and the local footprint safety checks stay intact.
      const double reach = std::min(radius, std::hypot(x-robot_x, y-robot_y) - 1.5);
      if (reach <= 0) {continue;}
      for (int row = std::max(y0, y-padding); row < std::min(y1, y+padding+1); ++row) {
        const double span_sq = reach*reach - (row-y)*(row-y);
        if (span_sq < 0) {continue;}
        const int span = static_cast<int>(std::sqrt(span_sq));
        for (int col = std::max(x0, x-span); col < std::min(x1, x+span+1); ++col) {
          auto & cost = grid[row*width+col];
          cost = std::max(cost, static_cast<unsigned char>(253));
        }
      }
    }
  }
}
}
