# Hardware plan: SO-101 leader + follower, self-printed

Prices are from Indian listings checked on 2026-11-28 and include 18% GST. Check stock and current prices before ordering.

## Shopping list

| Item | Qty | Where | Price |
|---|---|---|---|
| **STS3215-C018**: 12V, 1/345, 30 kg·cm (follower, all joints) | 6 | [Evelta](https://evelta.com/feetech/?page=2) | ₹2,419 each |
| **STS3215-C018**: spare (fits any follower joint, or the leader shoulder in a pinch) | 1 | Evelta | ₹2,419 |
| **STS3215-C001**: 7.4V, 1/345 (leader shoulder lift) | 1 | Evelta, or [GetSetRobotics](https://getsetrobotics.com/explore/sts3215) (₹2,100, backorder) | ₹2,224 |
| **STS3215-C044**: 7.4V, 1/191 (leader base + elbow) | 2 | Evelta | ₹2,224 each |
| **STS3215-C046**: 7.4V, 1/147 (leader wrist flex, wrist roll, gripper) | 3 | Evelta | ₹2,224 each |
| **Waveshare Bus Servo Adapter (A)**, USB-C, SKU 25514 | 2 | [Hubtronics](https://hubtronics.in/bus-servo-adapter-a) ₹449, [Robu](https://robu.in/product/waveshare-serial-bus-servo-driver-board-integrates-servo-power-supply-and-control-circuit-applicable-for-st-sc-series-serial-bus-servos/) ₹475 | ~₹920 |
| 12V 5A+ power supply, 5.5×2.1 mm barrel (follower) | 1 | Robu or a local shop | ~₹500 |
| 5V 4A power supply, 5.5×2.1 mm barrel (leader) | 1 | same | ~₹400 |
| USB-C data cables | 2 | anywhere | |
| Table / G-clamps | 2 | hardware shop | ~₹600 with cables |
| M2×6 and M3×6 screw assortment (backup) | 1 | Robu or a hardware shop | ~₹300 |
| PLA+ filament | ~1 kg | any | ~₹1,200 |
| USB webcams (front view + optional wrist) | 1–2 | any | |

**Total: about ₹34,500 including the spare servo**, plus shipping. That's about the same as a complete
kit (~₹30–33K from ThinkRobotics or GetSetRobotics). Building it yourself doesn't save money; it gets
you a 12V follower of your choice, spare parts, and the option to reprint or modify parts.

### Gotchas

- Buy the Waveshare **Bus Servo Adapter (A)**, not the ESP32 "Serial Bus Servo Driver Board", which has a very similar name.
- The board listing says "9–12.6V input". Ignore that for the leader: the official build runs 7.4V servos from 5V through this same board.
- **Never connect the 12V supply to the leader**, because it will damage the 7.4V servos. Label each supply and each arm's base.
- Label the leader's servos by gear ratio as soon as they arrive. They look identical.
- Set each servo's ID with `lerobot-setup-motors` **before** assembly, one servo at a time.
- On the Waveshare board, set both jumpers to **B** (USB).

### Import alternatives

- Alibaba sells STS3215 6-packs at about $15 per servo, but you pay shipping and import duty and wait weeks.
- Seeed's servo-only "Pro" kit is $281, not including printed parts, shipping and duty. It's also listed on [Amazon.in](https://www.amazon.in/Robotic-Arm-Kit-Servo-Motors/dp/B0FH8CPXP7).

## Why 7.4V on the leader and 12V on the follower

The STS3215 comes in two motor versions that are physically identical: same size, mounting holes, cable and software.

| | 7.4V | 12V |
|---|---|---|
| Max (stall) torque | ~16.5–19 kg·cm | 30 kg·cm |
| Power supply in the SO-101 build | 5V | 12V |

30 kg·cm is about 1 kg held at 30 cm, the arm's reach, at the absolute limit. The arm's own weight
uses a lot of that, and a servo near its limit shakes and overheats.

- **Follower: 12V.** It lifts, grips and holds still at full reach, so the extra torque matters.
- **Leader: 7.4V with mixed gears.** During teleoperation LeRobot switches off the leader's motors, and
  the servos only report their angles, so torque doesn't matter there. Gear ratio does: the 1/147 and
  1/191 gears make the leader easy to move by hand, which gives smoother demonstrations. Those ratios
  only come in the 7.4V version. An all-12V (all 1/345) leader works, like the older SO-100, but it's stiffer.

## Printing

Files are in [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100):

- `STL/SO101/Follower/` and `STL/SO101/Leader/` are all-in-one plates: `Ender_*` for a 220×220 mm bed, `Prusa_*` for 205×250 mm.
- `STL/SO101/Individual/` has single parts, for smaller beds or reprints.
- Print `STL/Gauges/` first and check the fit against a real servo.
- Settings: PLA+, 0.4 mm nozzle, 0.2 mm layers, 15% infill. Use supports everywhere except slopes steeper than 45°, and none inside horizontal screw holes.

## Laptop limits

This laptop has a Ryzen 5 3500U, 8 GB RAM and no NVIDIA GPU. It can:
- run the MuJoCo simulation
- teleoperate the arms and record demonstrations
- run a trained ACT policy, probably slowly

It **cannot** train policies or run Isaac Sim. Train on Google Colab or a rented GPU and bring the checkpoint back.
