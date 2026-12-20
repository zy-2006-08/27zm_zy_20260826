#include "vision/detection/ArmorIdentity.hpp"

#include <cassert>
#include <climits>

int main()
{
  using namespace auto_aim;
  constexpr ArmorName legacy[] = {one, two, three, four, five, sentry, outpost, base, not_armor};
  constexpr ArmorName current[] = {one, not_armor, three, four, not_armor, sentry, outpost, base, not_armor};
  for (int i = 0; i < 9; ++i)
  {
    assert(legacy[i] == i);
    assert(classifier_name(i) == legacy[i]);
    assert(classifier_name(i, true) == current[i]);
    assert(yolov8_type(legacy[i], false) == (i == 0 || i == 7 ? big : small));
    if (current[i] != not_armor) assert(yolov8_type(current[i], true) == small);
  }
  constexpr int invalid[] = {INT_MIN, -1, 9, INT_MAX};
  for (int label : invalid)
  {
    assert(classifier_name(label) == not_armor);
    assert(classifier_name(label, true) == not_armor);
  }
}
