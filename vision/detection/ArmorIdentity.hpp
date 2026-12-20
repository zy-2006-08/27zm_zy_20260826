#pragma once

namespace auto_aim
{
  enum ArmorType
  {
    big,
    small
  };

  enum ArmorName
  {
    one,
    two,
    three,
    four,
    five,
    sentry,
    outpost,
    base,
    not_armor
  };

  // 2027 地面：1 重装、3/4 步兵、哨兵各四块小板。基地和前哨只处理普通装甲。
  constexpr bool valid_rmuc_2027(ArmorName name)
  {
    return name == one || name == three || name == four || name == sentry || name == outpost || name == base;
  }

  constexpr ArmorName classifier_name(int label, bool rmuc_2027 = false)
  {
    // 旧数字分类权重的输出顺序，禁用的类别仍占原来的位置。
    constexpr ArmorName labels[] = {one, two, three, four, five, sentry, outpost, base, not_armor};
    if (label < 0 || label >= static_cast<int>(sizeof(labels) / sizeof(labels[0]))) return not_armor;
    const auto name = labels[label];
    return rmuc_2027 && !valid_rmuc_2027(name) ? not_armor : name;
  }

  constexpr ArmorType yolov8_type(ArmorName name, bool rmuc_2027)
  {
    return !rmuc_2027 && (name == one || name == base) ? big : small;
  }
}
