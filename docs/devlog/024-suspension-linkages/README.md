# 024 — Suspension and anti-roll links

The scene conversion previously omitted beams joining a chassis node to an upright, and beams joining different uprights. These beams now carry their authored axial spring and damping forces. An endpoint can be a sprung node or a point fixed to a non-spinning upright. Upright offsets use rest vehicle axes, with +X left, +Y up, and +Z forward, in metres.

![Upright attachment points connected by inclined anti-roll beams, with equal travel preserving beam length and opposite travel changing it](upright-links.svg)

`PreparedDeformableVehicle::with_linkages` validates endpoints, coefficients, and rest lengths. The generalized backward-Euler solve includes all chassis axial forces and the four uprights’ translation and rotation. Each axial link contributes a rank-one term using the attachment point’s moment arm. Block-preconditioned conjugate gradient checks the residual, with up to 128 iterations. Compression supports use the existing active-set rule and release in extension.

Wheel sliders constrain the resulting trial velocities before tyre obstacle sweeps. The existing rim hinge retains free wheel spin. The sliders still approximate suspension motion and orientation. This milestone restores beam forces while full wishbone kinematics remain upcoming.

Linkage damage has its own index order and preserves the imported yield-only material behaviour. Damage is staged against final trial geometry and commits only after chassis contact and validation succeed. Respawning restores initial geometry and material history. Source edge indices appear in configured startup and the reference crash report. Internal upright braces remain represented by the rigid upright.

## Reproduce

```sh
cargo test --locked --workspace
cargo run --locked --release -p vehicle_lab -- --deformable-drive-report
```

All report geometry is generated from committed project source. The linkage fixture adds symmetric inclined links between the front and rear upright pairs of the reference assembly. The settling run drops the vehicle onto level ground for ten seconds and requires final-two-second vertical RMS speed below 0.01 m/s, roll RMS below 0.1°, finite loads, and zero permanent beam change. Reset repeats the initial one-second trace.

The release settling run measured vertical RMS speed below 0.000001 m/s and roll RMS of 0.028000°. The original source edge indices for linkage damage are separate from chassis beam damage indices.

The paired bump runs use identical cars, tyres, initial velocities, and triangle roads, with and without linkage forces. Both bumps rise 60 mm under one side of the car. The broad bump has a 500 mm entrance, plateau, and exit. The sharp bump uses 100 mm for each segment. Both require finite, measurable roll below five degrees. Core tests independently verify restoring response during opposite wheel travel and less than 1% of that response during equal travel. Off-centre impulse tests check linear and angular momentum at 3,840 substeps/s and under a rotated rest frame.

The planned 20% reduction in peak bump roll was not achieved. Symmetric links reduced the broad-bump peak from 1.7840° to 1.5884°, about 11%. On the sharp bump, peak roll increased from 1.0603° to 1.9090°. These outcomes show the effect of retaining the wheel sliders and the sensitivity of bump response to linkage stiffness and geometry. The report records both cases. Full authored suspension kinematics remain necessary to assess fidelity to an imported vehicle.
