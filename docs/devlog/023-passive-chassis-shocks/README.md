# 023 — Passive chassis shocks

Legacy RoR shocks already contributed to the imported mass distribution. Only the records used for wheel suspension contributed spring and damper forces. A shock between sprung nodes now supplies those forces to the chassis, including passive door dampers.

![A stretched spring and damper between nodes A and B pull the nodes toward each other with equal and opposite forces](axial-shock.svg)

Along the axis from A to B, the force on A is `k(L − L₀) + c dL/dt`, and B receives the opposite force. `L₀` is the authored spawn length times the precompression factor. The solver uses metres, newtons per metre, and newton-seconds per metre. The explicit and implicit chassis solvers share the axial force model. Reset restores the launch state and the authored free length.

The importer records passive shocks in source order and keeps their travel allowances. Wheel shocks still supply the wheel slider and its travel limits. Chassis shock end stops, active shocks, and progressive variants await simulation support. [RoR shock records](https://docs.rigsofrods.org/vehicle-creation/fileformat-truck/#shocks)

## Reproduce

```sh
cargo test --locked --workspace
cargo run --locked --release -p vehicle_lab -- --deformable-drive-report
```

The report displaces a project-owned three-node panel by 50 mm relative to its three-node mount. It measures the panel’s RMS speed relative to the mount during the final second of a three-second run, once with the authored damping and once with zero damping. It requires the damped speed to be at most half the control and repeats both runs after reset.

In the release report, RMS speed fell from 0.218462 m/s to 0.000715 m/s with 8 N·s/m of damping on each of the three shock links.
