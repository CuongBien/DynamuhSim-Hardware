#include "../src/grid.hpp"

int main()
{
  using namespace social_grid;
  Grid g;
  if (valid(g)) {return 1;}
  g.header.stamp.sec = 1;
  g.width = 3;
  g.height = 2;
  g.resolution = 0.5;
  g.origin_x = -1.;
  g.data.resize(13 * 6);
  g.data[6 * 5 + 1] = 100;
  g.data.back() = 75;
  if (!valid(g)) {return 2;}
  if (sample(g, -.25, .25, .5) != 1 || sample(g, -.25, .25, .4) != 0 ||
    sample(g, -.25, .25, .45) != .5f || sample(g, -.5, .5, .5) != .25f) {return 3;}
  if (sample(g, .25, .75, 1.2) != .75f || sample(g, .25, .75, 1.21) != 0 ||
    sample(g, -.25, .25, NAN) != 0 || sample(g, -2., .25, .5) != 0) {return 4;}
  g.cost_scale = 2.f;
  if (!valid(g) || sample(g, -.25, .25, .45) != 1.f) {return 7;}
  g.cost_scale = NAN;
  if (valid(g)) {return 8;}
  g.cost_scale = 1.f;
  g.step_ns = 400000000u;
  if (!valid(g) || sample(g, -.25, .25, 2.) != 1 ||
    sample(g, -.25, .25, 1.8) != .5f || sample(g, -.25, .25, .5) != 0 ||
    sample(g, .25, .75, 4.8) != .75f || sample(g, .25, .75, 4.81) != 0) {return 9;}
  g.step_ns = 0;
  if (valid(g) || sample(g, -.25, .25, 0.) != 0) {return 10;}
  g.step_ns = 200000000u;
  if (!valid(g) || sample(g, .25, .75, 2.4) != .75f || sample(g, .25, .75, 2.41) != 0) {return 11;}
  g.step_ns = 300000000u;
  if (valid(g)) {return 12;}
  g.step_ns = 100000000u;
  g.data.back() = 101;
  if (valid(g)) {return 5;}
  g.data.pop_back();
  return valid(g) ? 6 : 0;
}
