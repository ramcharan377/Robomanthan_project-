// Standalone regression for the grid computation shared with the Nav2 plugin.
#include "../src/edubot_bringup/src/detour_clearance.hpp"
#include <cassert>
#include <queue>

int main()
{
  constexpr int w=81, h=41, start=20*w+5, goal=20*w+75;
  std::vector<unsigned char> live(w*h), base(w*h), seeds(w*h), grid;
  base[8*w+40]=254;
  base[8*w+41]=255;
  auto update = [&]() {
    grid=base;
    edubot::updateSeeds(seeds, live.data(), grid.data(), w, 0, 0, w, h);
    for (int i=0; i<w*h; ++i) {grid[i]=std::max(grid[i], live[i]);}
    edubot::applyClearance(grid.data(), live.data(), seeds, w, h, 0, 0, w, h, 6, 5, 20);
  };
  // Shortest four-connected path with the same start and destination each time.
  auto distance = [&]() {
    std::vector<int> steps(w*h, -1);
    std::queue<int> queue;
    steps[start]=0;
    queue.push(start);
    while (!queue.empty()) {
      const int i=queue.front(); queue.pop();
      if (i==goal) {return steps[i];}
      for (const int next : {i-1, i+1, i-w, i+w}) {
        if (next<0 || next>=w*h || std::abs(next%w-i%w)>1 ||
          steps[next]>=0 || grid[next]>=253) {continue;}
        steps[next]=steps[i]+1;
        queue.push(next);
      }
    }
    return -1;
  };
  update();
  assert(distance()==70);
  live[20*w+40]=254;
  update();
  assert(grid[20*w+46]==253 && distance()>70);
  // An overlapping partial update must preserve the disk of an exterior seed.
  grid[20*w+44]=0;
  edubot::applyClearance(grid.data(), live.data(), seeds, w, h, 44,20,45,21,6,5,20);
  assert(grid[20*w+44]==253);
  live[20*w+40]=0;
  live[32*w+40]=254;
  update();
  assert(grid[20*w+40]==0 && grid[32*w+42]==253 && distance()==70);
  live[8*w+40]=254;
  update();
  assert(grid[9*w+40]==0 && grid[8*w+41]==255);
  for (int y=0; y<h; ++y) {live[y*w+40]=254;}
  update();
  assert(distance()==-1);
  std::fill(live.begin(),live.end(),0);
  update();
  assert(distance()==70);
}
