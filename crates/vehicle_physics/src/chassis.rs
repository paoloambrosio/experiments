//! Free node-and-beam structures in world space. Positions are in metres, with +Y
//! up, +Z forward at spawn and +X to vehicle left. The crash wall faces −Z.

use std::{error::Error, fmt, ops::RangeInclusive};

use bevy_math::DVec3;

use crate::beam_damage::{BeamDamage, BeamDamageConfig};
pub use crate::elastic_tyre::BeamCoefficients;
use crate::static_collision::{
    CONTACT_GAP_M, StaticCollisionMesh, StaticReaction, SweepMode, face_normal,
};

#[cfg(feature = "avian")]
mod implicit;
#[cfg(feature = "avian")]
pub(crate) use implicit::{Edge as CoupledEdge, RigidStep};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChassisNode {
    pub mass_kg: f64,
    pub position_m: DVec3,
    pub velocity_mps: DVec3,
}

#[derive(Debug, Clone, Copy)]
pub struct ChassisBeamSpec {
    /// Indices into the chassis node array.
    pub endpoints: [usize; 2],
    pub coefficients: BeamCoefficients,
    pub kind: ChassisBeamKind,
    /// Optional axial yielding and fracture limits.
    pub material: Option<BeamDamageConfig>,
}

/// Passive axial spring and damper between two chassis nodes.
#[derive(Debug, Clone, Copy)]
pub struct ChassisAxialSpringSpec {
    /// Indices into the chassis node array.
    pub endpoints: [usize; 2],
    /// Stiffness in N/m and damping in N·s/m.
    pub coefficients: BeamCoefficients,
    /// Stress-free length in metres, independent of the spawn geometry.
    pub free_length_m: f64,
}

/// Axial force law in the chassis rest geometry.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum ChassisBeamKind {
    #[default]
    Bilateral,
    /// Resists shortening. A support goes slack beyond its stress-free length.
    CompressionSupport,
}

#[derive(Debug, Clone, PartialEq)]
pub struct WallFace {
    z_m: f64,
    x_m: RangeInclusive<f64>,
    y_m: RangeInclusive<f64>,
}

impl WallFace {
    /// A finite, frictionless face at fixed world Z. Contact acts from the lower-Z side.
    pub fn new(
        z_m: f64,
        x_m: RangeInclusive<f64>,
        y_m: RangeInclusive<f64>,
    ) -> Result<Self, ChassisError> {
        let valid_span = |span: &RangeInclusive<f64>| {
            span.start().is_finite() && span.end().is_finite() && span.start() < span.end()
        };
        if !z_m.is_finite() || !valid_span(&x_m) || !valid_span(&y_m) {
            return Err(ChassisError::InvalidWall);
        }
        Ok(Self { z_m, x_m, y_m })
    }

    fn contact(&self, previous: DVec3, travel: DVec3, node: &mut ChassisNode) -> Option<f64> {
        if travel.z <= 0.0 || previous.z > self.z_m || node.position_m.z < self.z_m {
            return None;
        }
        let fraction = (self.z_m - previous.z) / travel.z;
        let crossing = previous + fraction * travel;
        if !self.x_m.contains(&crossing.x) || !self.y_m.contains(&crossing.y) {
            return None;
        }
        let trial_depth_m = node.position_m.z - self.z_m;
        node.position_m.z = self.z_m;
        node.velocity_mps.z = 0.0;
        Some(trial_depth_m)
    }
}

/// Contact from a successful chassis step.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct WallReaction {
    /// Sum of wall impulses on the chassis along world +Z, in N·s.
    pub impulse_z_ns: f64,
    pub struck_nodes: usize,
    /// Largest distance an unconstrained node would have passed through the face.
    pub max_trial_depth_m: f64,
}

/// Prepared indices for a chassis collision surface, in chassis node order.
#[derive(Debug, Clone)]
pub struct ChassisCollision {
    node_count: usize,
    nodes: Vec<usize>,
    panels: Vec<[usize; 3]>,
}

impl ChassisCollision {
    /// Panel corners also participate as collision nodes.
    pub fn new(
        chassis: &Chassis,
        mut nodes: Vec<usize>,
        panels: Vec<[usize; 3]>,
    ) -> Result<Self, ChassisError> {
        let node_count = chassis.nodes.len();
        if let Some(&index) = nodes.iter().find(|&&index| index >= node_count) {
            return Err(ChassisError::InvalidCollisionNode(index));
        }
        for (index, &panel) in panels.iter().enumerate() {
            let [Some(a), Some(b), Some(c)] = panel.map(|i| chassis.initial.get(i)) else {
                return Err(ChassisError::InvalidCollisionPanel(index));
            };
            if face_normal([a.position_m, b.position_m, c.position_m]).is_none() {
                return Err(ChassisError::InvalidCollisionPanel(index));
            }
            nodes.extend(panel);
        }
        nodes.sort_unstable();
        nodes.dedup();
        Ok(Self {
            node_count,
            nodes,
            panels,
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChassisError {
    NoNodes,
    InvalidNode(usize),
    InvalidBeam(usize),
    InvalidAxialSpring(usize),
    InvalidWall,
    InvalidCollisionNode(usize),
    InvalidCollisionPanel(usize),
    CollisionNodeCount,
    ContactLimit,
    InvalidTimestep,
    CollapsedBeam(usize),
    #[cfg(feature = "avian")]
    BeamSolveDidNotConverge,
    NonFiniteStep,
}

impl fmt::Display for ChassisError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::NoNodes => f.write_str("the chassis needs at least one node"),
            Self::InvalidNode(index) => write!(f, "invalid motion or mass at chassis node {index}"),
            Self::InvalidBeam(index) => write!(
                f,
                "invalid endpoints, length, or coefficients at chassis beam {index}"
            ),
            Self::InvalidAxialSpring(index) => write!(
                f,
                "invalid endpoints, length, or coefficients at chassis axial spring {index}"
            ),
            Self::InvalidWall => {
                f.write_str("the wall needs finite coordinates and positive width and height")
            }
            Self::InvalidCollisionNode(index) => write!(f, "invalid collision node {index}"),
            Self::InvalidCollisionPanel(index) => {
                write!(f, "invalid chassis collision panel {index}")
            }
            Self::CollisionNodeCount => {
                f.write_str("collision surface and chassis node counts differ")
            }
            Self::ContactLimit => f.write_str("chassis exceeded the contact iteration limit"),
            Self::InvalidTimestep => f.write_str("the timestep must be positive and finite"),
            Self::CollapsedBeam(index) => {
                write!(f, "chassis beam {index} collapsed to zero length")
            }
            #[cfg(feature = "avian")]
            Self::BeamSolveDidNotConverge => {
                f.write_str("the implicit chassis beam solve did not converge")
            }
            Self::NonFiniteStep => {
                f.write_str("the chassis step produced non-finite motion, geometry, or impulse")
            }
        }
    }
}

impl Error for ChassisError {}

#[derive(Debug, Clone, Copy)]
struct Beam {
    spec: ChassisBeamSpec,
    damage: BeamDamage,
}

/// A free node-and-beam chassis with an initial geometry and launch state for reset.
#[derive(Debug, Clone)]
pub struct Chassis {
    initial: Vec<ChassisNode>,
    nodes: Vec<ChassisNode>,
    beams: Vec<Beam>,
    structural_beams: usize,
    forces: Vec<DVec3>,
    next_nodes: Vec<ChassisNode>,
    next_damage: Vec<BeamDamage>,
    #[cfg(feature = "avian")]
    implicit_beams: Option<implicit::BeamSolver>,
}

impl Chassis {
    pub fn new(nodes: Vec<ChassisNode>, specs: Vec<ChassisBeamSpec>) -> Result<Self, ChassisError> {
        Self::new_with_axial_springs(nodes, specs, &[])
    }

    /// Add independent spring-damper links with authored free lengths.
    pub fn new_with_axial_springs(
        nodes: Vec<ChassisNode>,
        specs: Vec<ChassisBeamSpec>,
        springs: &[ChassisAxialSpringSpec],
    ) -> Result<Self, ChassisError> {
        if nodes.is_empty() {
            return Err(ChassisError::NoNodes);
        }
        for (index, node) in nodes.iter().enumerate() {
            if !node.mass_kg.is_finite()
                || node.mass_kg <= 0.0
                || !node.position_m.is_finite()
                || !node.velocity_mps.is_finite()
            {
                return Err(ChassisError::InvalidNode(index));
            }
        }
        let structural_beams = specs.len();
        let links = specs
            .into_iter()
            .enumerate()
            .map(|(index, spec)| (spec, None, ChassisError::InvalidBeam(index)))
            .chain(springs.iter().enumerate().map(|(index, spring)| {
                (
                    ChassisBeamSpec {
                        endpoints: spring.endpoints,
                        coefficients: spring.coefficients,
                        kind: ChassisBeamKind::Bilateral,
                        material: None,
                    },
                    Some(spring.free_length_m),
                    ChassisError::InvalidAxialSpring(index),
                )
            }));
        let beams: Vec<_> = links
            .map(|(spec, free_length, invalid)| {
                let [a, b] = spec.endpoints;
                let a = nodes.get(a).ok_or(invalid)?;
                let b = nodes.get(b).ok_or(invalid)?;
                let length = a.position_m.distance(b.position_m);
                if !length.is_finite() || length <= 0.0 {
                    return Err(invalid);
                }
                let damage = BeamDamage::new(free_length.unwrap_or(length)).ok_or(invalid)?;
                let coefficients = spec.coefficients;
                if [coefficients.stiffness, coefficients.damping]
                    .into_iter()
                    .any(|value| !value.is_finite() || value < 0.0)
                {
                    return Err(invalid);
                }
                Ok(Beam { spec, damage })
            })
            .collect::<Result<_, _>>()?;
        Ok(Self {
            initial: nodes.clone(),
            next_nodes: nodes.clone(),
            forces: vec![DVec3::ZERO; nodes.len()],
            next_damage: beams.iter().map(|beam| beam.damage).collect(),
            #[cfg(feature = "avian")]
            implicit_beams: None,
            nodes,
            beams,
            structural_beams,
        })
    }

    /// Node states in constructor order.
    pub fn nodes(&self) -> &[ChassisNode] {
        &self.nodes
    }

    /// Beam material states in constructor order.
    pub fn beam_damage(&self) -> impl ExactSizeIterator<Item = BeamDamage> + '_ {
        self.beams[..self.structural_beams]
            .iter()
            .map(|beam| beam.damage)
    }

    /// Restore the initial geometry, launch velocities, and stress-free lengths.
    pub fn reset(&mut self) {
        self.nodes.copy_from_slice(&self.initial);
        for beam in &mut self.beams {
            beam.damage.reset();
        }
        #[cfg(feature = "avian")]
        if let Some(solver) = &mut self.implicit_beams {
            solver.reset();
        }
    }

    /// Advance by one semi-implicit substep under internal beam forces and an optional
    /// wall reaction. On error the previously committed node and beam states remain valid.
    pub fn step(
        &mut self,
        dt_seconds: f64,
        wall: Option<&WallFace>,
    ) -> Result<WallReaction, ChassisError> {
        self.predict(dt_seconds, DVec3::ZERO)?;
        let mut reaction = WallReaction::default();
        if let Some(wall) = wall {
            for (previous, next) in self.nodes.iter().zip(&mut self.next_nodes) {
                let travel = next.velocity_mps * dt_seconds;
                let speed = next.velocity_mps.z;
                if let Some(depth) = wall.contact(previous.position_m, travel, next) {
                    reaction.impulse_z_ns -= previous.mass_kg * speed;
                    reaction.struck_nodes += 1;
                    reaction.max_trial_depth_m = reaction.max_trial_depth_m.max(depth);
                }
            }
        }
        if !reaction.impulse_z_ns.is_finite() || !reaction.max_trial_depth_m.is_finite() {
            return Err(ChassisError::NonFiniteStep);
        }
        self.finish_step()?;
        Ok(reaction)
    }

    /// Apply beam forces and sweep the chassis surface through a static world
    /// over one substep. Contact is frictionless with zero normal restitution.
    /// Errors preserve the last committed motion and beam history.
    pub fn step_with_static_world(
        &mut self,
        dt_seconds: f64,
        surface: &ChassisCollision,
        world: &StaticCollisionMesh,
    ) -> Result<StaticReaction, ChassisError> {
        self.predict(dt_seconds, DVec3::ZERO)?;
        self.complete_loaded_step(dt_seconds, Some((surface, world)), |_| {
            Ok::<_, ChassisError>(())
        })
    }

    pub(crate) fn complete_loaded_step<E: From<ChassisError>>(
        &mut self,
        dt_seconds: f64,
        world: Option<(&ChassisCollision, &StaticCollisionMesh)>,
        validate: impl FnOnce(&[ChassisNode]) -> Result<(), E>,
    ) -> Result<StaticReaction, E> {
        if world.is_some_and(|(surface, _)| surface.node_count != self.nodes.len()) {
            return Err(ChassisError::CollisionNodeCount.into());
        }
        let mut positions: Vec<_> = self.nodes.iter().map(|node| node.position_m).collect();
        let mut travel = vec![DVec3::ZERO; positions.len()];
        let mut reaction = StaticReaction::default();
        let mut remaining = dt_seconds;
        // A hard cap bounds work in a jammed set of contacts. The caller can
        // retry a smaller substep without replaying beam damage or impulses.
        let limit = world.map_or(1, |(surface, _)| {
            surface.nodes.len().saturating_mul(2).max(128)
        });
        for _ in 0..limit {
            for (delta, next) in travel.iter_mut().zip(&self.next_nodes) {
                *delta = next.velocity_mps * remaining;
                if !delta.is_finite() {
                    return Err(ChassisError::NonFiniteStep.into());
                }
            }
            let hit = world.and_then(|(surface, world)| {
                let mut min = DVec3::splat(f64::INFINITY);
                let mut max = DVec3::splat(f64::NEG_INFINITY);
                for &i in &surface.nodes {
                    let start = positions[i];
                    let end = start + travel[i];
                    min = min.min(start.min(end));
                    max = max.max(start.max(end));
                }
                if !world.overlaps_bounds(min, max) {
                    return None;
                }
                world.first_hit(
                    &positions,
                    &travel,
                    &surface.nodes,
                    &surface.panels,
                    SweepMode::AdvanceToContact,
                    |_| true,
                )
            });
            let fraction = hit.map_or(1.0, |hit| hit.time);
            for (point, &delta) in positions.iter_mut().zip(&travel) {
                *point += fraction * delta;
            }
            let Some(hit) = hit else {
                for (node, point) in self.next_nodes.iter_mut().zip(positions) {
                    node.position_m = point;
                }
                validate(&self.next_nodes)?;
                self.finish_step()?;
                return Ok(reaction);
            };

            let normal = hit.contact.normal;
            let inverse_mass: f64 = hit
                .weights()
                .map(|(i, weight)| weight * weight / self.next_nodes[i].mass_kg)
                .sum();
            let normal_velocity: f64 = hit
                .weights()
                .map(|(i, weight)| weight * self.next_nodes[i].velocity_mps.dot(normal))
                .sum();
            let impulse = normal * (-normal_velocity / inverse_mass);
            let depth = (hit.contact.position_m - hit.interpolate(&positions)).dot(normal);
            let correction = normal * ((depth + CONTACT_GAP_M).max(0.0) / inverse_mass);
            for (i, weight) in hit.weights() {
                let factor = weight / self.next_nodes[i].mass_kg;
                self.next_nodes[i].velocity_mps += factor * impulse;
                positions[i] += factor * correction;
                if !self.next_nodes[i].velocity_mps.is_finite() || !positions[i].is_finite() {
                    return Err(ChassisError::NonFiniteStep.into());
                }
            }
            let residual = (hit.contact.position_m - hit.interpolate(&positions)).dot(normal);
            reaction.first.get_or_insert(hit.contact);
            reaction.contacts += 1;
            reaction.impulse_ns += impulse;
            reaction.max_residual_depth_m = reaction.max_residual_depth_m.max(residual);
            if !reaction.impulse_ns.is_finite() {
                return Err(ChassisError::NonFiniteStep.into());
            }
            remaining *= 1.0 - fraction;
        }
        Err(ChassisError::ContactLimit.into())
    }

    #[cfg(feature = "avian")]
    pub(crate) fn stage_loaded_step(
        &mut self,
        dt_seconds: f64,
        gravity: DVec3,
    ) -> Result<&mut [ChassisNode], ChassisError> {
        if let Some(solver) = &mut self.implicit_beams {
            solver.predict(
                &self.nodes,
                &self.beams,
                &mut self.next_nodes,
                dt_seconds,
                gravity,
            )?;
            return Ok(&mut self.next_nodes);
        }
        self.predict(dt_seconds, gravity)?;
        for (trial, previous) in self.next_nodes.iter_mut().zip(&self.nodes) {
            trial.position_m = previous.position_m;
        }
        Ok(&mut self.next_nodes)
    }

    #[cfg(feature = "avian")]
    pub(crate) fn use_implicit_beams(&mut self) {
        self.implicit_beams = Some(implicit::BeamSolver::new(
            self.nodes.len(),
            self.beams.len(),
        ));
    }

    #[cfg(feature = "avian")]
    pub(crate) fn stage_coupled_step(
        &mut self,
        dt: f64,
        gravity: DVec3,
        bodies: &[RigidStep],
        links: &[CoupledEdge],
    ) -> Result<Vec<DVec3>, ChassisError> {
        if self.implicit_beams.is_none() {
            self.use_implicit_beams();
        }
        self.implicit_beams.as_mut().unwrap().predict_coupled(
            &self.nodes,
            &self.beams,
            &mut self.next_nodes,
            dt,
            gravity,
            bodies,
            links,
        )
    }

    #[cfg(feature = "avian")]
    pub(crate) fn trial_nodes(&mut self) -> &mut [ChassisNode] {
        &mut self.next_nodes
    }

    fn predict(&mut self, dt_seconds: f64, gravity: DVec3) -> Result<(), ChassisError> {
        if !dt_seconds.is_finite() || dt_seconds <= 0.0 {
            return Err(ChassisError::InvalidTimestep);
        }
        self.forces.fill(DVec3::ZERO);
        for (index, beam) in self.beams.iter().enumerate() {
            if beam.damage.broken() {
                continue;
            }
            let [a, b] = beam.spec.endpoints;
            let offset = self.nodes[b].position_m - self.nodes[a].position_m;
            let length = checked_length(offset, index)?;
            let axis = offset / length;
            let speed = (self.nodes[b].velocity_mps - self.nodes[a].velocity_mps).dot(axis);
            let coefficients = beam.spec.coefficients;
            let extension = length - beam.damage.stress_free_length_m();
            let axial = coefficients.stiffness * extension + coefficients.damping * speed;
            let force = axis
                * match beam.spec.kind {
                    ChassisBeamKind::Bilateral => axial,
                    ChassisBeamKind::CompressionSupport if extension <= 0.0 => axial.min(0.0),
                    ChassisBeamKind::CompressionSupport => 0.0,
                };
            self.forces[a] += force;
            self.forces[b] -= force;
        }

        for ((next, previous), force) in self
            .next_nodes
            .iter_mut()
            .zip(&self.nodes)
            .zip(&self.forces)
        {
            let velocity =
                previous.velocity_mps + (gravity + *force / previous.mass_kg) * dt_seconds;
            let travel = velocity * dt_seconds;
            let position = previous.position_m + travel;
            if !velocity.is_finite() || !travel.is_finite() || !position.is_finite() {
                return Err(ChassisError::NonFiniteStep);
            }
            *next = ChassisNode {
                mass_kg: previous.mass_kg,
                position_m: position,
                velocity_mps: velocity,
            };
        }
        Ok(())
    }

    fn finish_step(&mut self) -> Result<(), ChassisError> {
        if self
            .next_nodes
            .iter()
            .any(|node| !node.position_m.is_finite())
        {
            return Err(ChassisError::NonFiniteStep);
        }
        for (index, (beam, next)) in self.beams.iter().zip(&mut self.next_damage).enumerate() {
            *next = beam.damage;
            if beam.damage.broken() {
                continue;
            }
            let [a, b] = beam.spec.endpoints;
            let offset = self.next_nodes[b].position_m - self.next_nodes[a].position_m;
            let length = checked_length(offset, index)?;
            if let Some(material) = beam.spec.material
                && (beam.spec.kind == ChassisBeamKind::Bilateral
                    || length < beam.damage.stress_free_length_m())
            {
                *next = beam
                    .damage
                    .at_length(length, material)
                    .ok_or(ChassisError::NonFiniteStep)?;
            }
        }

        std::mem::swap(&mut self.nodes, &mut self.next_nodes);
        for (beam, &next) in self.beams.iter_mut().zip(&self.next_damage) {
            beam.damage = next;
        }
        Ok(())
    }
}

fn checked_length(offset: DVec3, beam: usize) -> Result<f64, ChassisError> {
    let length = offset.length();
    if length == 0.0 {
        return Err(ChassisError::CollapsedBeam(beam));
    }
    if !length.is_finite() {
        return Err(ChassisError::NonFiniteStep);
    }
    Ok(length)
}

#[cfg(test)]
mod axial_spring_tests {
    use super::*;

    fn nodes() -> Vec<ChassisNode> {
        [DVec3::ZERO, DVec3::X]
            .map(|position_m| ChassisNode {
                mass_kg: 2.0,
                position_m,
                velocity_mps: DVec3::ZERO,
            })
            .to_vec()
    }

    const SPRING: ChassisAxialSpringSpec = ChassisAxialSpringSpec {
        endpoints: [0, 1],
        coefficients: BeamCoefficients {
            stiffness: 40.0,
            damping: 4.0,
        },
        free_length_m: 0.75,
    };

    #[test]
    fn axial_spring_rejects_invalid_specs() {
        for spring in [
            ChassisAxialSpringSpec {
                endpoints: [0, 0],
                ..SPRING
            },
            ChassisAxialSpringSpec {
                endpoints: [0, 2],
                ..SPRING
            },
            ChassisAxialSpringSpec {
                free_length_m: 0.0,
                ..SPRING
            },
            ChassisAxialSpringSpec {
                free_length_m: f64::NAN,
                ..SPRING
            },
            ChassisAxialSpringSpec {
                coefficients: BeamCoefficients {
                    stiffness: 40.0,
                    damping: -4.0,
                },
                ..SPRING
            },
        ] {
            assert_eq!(
                Chassis::new_with_axial_springs(nodes(), vec![], &[spring]).unwrap_err(),
                ChassisError::InvalidAxialSpring(0),
            );
        }
    }

    #[test]
    fn passive_spring_preloads_damps_and_resets() {
        let dt = 0.01;
        let modes = [
            false,
            #[cfg(feature = "avian")]
            true,
        ];
        for implicit in modes {
            let mut chassis = Chassis::new_with_axial_springs(nodes(), vec![], &[SPRING]).unwrap();
            let advance = |chassis: &mut Chassis| {
                #[cfg(feature = "avian")]
                if implicit {
                    chassis.stage_loaded_step(dt, DVec3::ZERO).unwrap();
                    chassis
                        .complete_loaded_step(dt, None, |_| Ok::<_, ChassisError>(()))
                        .unwrap();
                    return;
                }
                chassis.step(dt, None).unwrap();
            };
            #[cfg(feature = "avian")]
            if implicit {
                chassis.use_implicit_beams();
            }
            advance(&mut chassis);
            let first_step = chassis.nodes().to_vec();
            let impedance = if implicit {
                4.0 * dt + 40.0 * dt * dt
            } else {
                0.0
            };
            let expected_speed = 10.0 * dt / (2.0 + 2.0 * impedance);
            assert!(
                first_step[0]
                    .velocity_mps
                    .abs_diff_eq(DVec3::X * expected_speed, 1e-12)
            );
            assert!(
                first_step[1]
                    .velocity_mps
                    .abs_diff_eq(-first_step[0].velocity_mps, 1e-12)
            );
            assert_eq!(chassis.beam_damage().len(), 0);

            for _ in 0..500 {
                advance(&mut chassis);
            }
            let [a, b] = [chassis.nodes()[0], chassis.nodes()[1]];
            let extension = a.position_m.distance(b.position_m) - SPRING.free_length_m;
            let energy = a.velocity_mps.length_squared()
                + b.velocity_mps.length_squared()
                + 0.5 * SPRING.coefficients.stiffness * extension * extension;
            assert!(energy < 1e-6);
            chassis.reset();
            assert_eq!(chassis.nodes(), nodes());
            advance(&mut chassis);
            assert_eq!(chassis.nodes(), first_step);
        }
    }
}
