partdown 3
assembly "Haptic feedback gloves" {
  use right = assembly("glove_jaw.asm")
  use left = assembly("glove.asm", mirror: yz)
  frame right_place = place(origin: [-94 mm, 0, 0], z: [0, 0, 1], x: [1, 0, 0])
  frame left_place = place(origin: [94 mm, 0, 0], z: [0, 0, 1], x: [-1, 0, 0])
  joint right_on = fixed(right_place, right.palm.back, same_way: true)
  joint left_on = fixed(left_place, left.palm.back, same_way: true)
  // why: the right index's plain cap. It is used until the jaw has proved itself, so it still has to be printed.
  use spare_cap = part("cap.part", tip_r: 7.1 mm)
  frame spare_place = place(origin: [-56.1 mm, -77.1 mm, 13.6 mm], z: [0.0228, -0.1722, 0.9848], x: [0.9914, 0.1305, 0])
  joint spare_on = fixed(spare_place, spare_cap.seat, same_way: true)
}
