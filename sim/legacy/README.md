# SITL 模型状态输出

`make fly` 默认用 UDP 接收模型位置、速度、姿态和原始仿真时间。雷达与 IMU 由这些物理状态合成。飞行结束后，验收独立核对机载 DataFlash 的 `SIM2`。

- `apm-0001-sitl-truth-tap.patch` 在每个模型步导出相对 Home 的 NED 位置和模型时刻。
- `truth_rx.py` 记录 `tap.csv`，发布 `/sim/truth/odom`、`/clock` 和 `/sim/rtf`，并将抽取后的原始样本转发给传感器仿真。
- `bash setup/patch_ardupilot_tap.sh --build` 预构建 `arducopter.tap-patched`。默认飞行入口也会在首次需要时构建。
- `TRUTH_SRC=simstate` 可重跑历史 MAVLink SIM_STATE 对照。
