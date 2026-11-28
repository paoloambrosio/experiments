//! Linearized backward Euler for nodal and upright axial links.
use super::{Beam, ChassisBeamKind, ChassisError, ChassisNode, checked_length};
use bevy_math::{DMat3, DVec3};

#[derive(Debug, Clone)]
pub(crate) struct Edge {
    pub terms: [(usize, DVec3); 4],
    pub count: usize,
    pub spring_impulse: f64,
    pub coefficient: f64,
    pub unilateral: bool,
    pub active: bool,
}
impl Edge {
    fn speed(&self, values: &[DVec3]) -> f64 {
        if self.count == 2 {
            let [(a, _), (b, axis), ..] = self.terms;
            return (values[b] - values[a]).dot(axis);
        }
        self.terms[..self.count]
            .iter()
            .map(|&(i, axis)| axis.dot(values[i]))
            .sum()
    }
    fn should_activate(&self, velocities: &[DVec3]) -> bool {
        self.spring_impulse + self.coefficient * self.speed(velocities) < 0.0
    }
}
pub(crate) struct RigidStep {
    pub mass: f64,
    pub inverse_inertia: DMat3,
    pub velocity: DVec3,
    pub angular_velocity: DVec3,
}
#[derive(Debug, Clone)]
pub(crate) struct BeamSolver {
    edges: Vec<Edge>,
    old_velocity: Vec<DVec3>,
    velocities: Vec<DVec3>,
    velocity_delta: Vec<DVec3>,
    rhs: Vec<DVec3>,
    masses: Vec<DMat3>,
    inverse_blocks: Vec<DMat3>,
    residual: Vec<DVec3>,
    direction: Vec<DVec3>,
    product: Vec<DVec3>,
}
impl BeamSolver {
    pub(super) fn new(nodes: usize, beams: usize) -> Self {
        Self {
            edges: Vec::with_capacity(beams),
            old_velocity: Vec::new(),
            velocities: vec![DVec3::ZERO; nodes],
            velocity_delta: vec![DVec3::ZERO; nodes],
            rhs: vec![DVec3::ZERO; nodes],
            masses: Vec::new(),
            inverse_blocks: vec![DMat3::ZERO; nodes],
            residual: vec![DVec3::ZERO; nodes],
            direction: vec![DVec3::ZERO; nodes],
            product: vec![DVec3::ZERO; nodes],
        }
    }
    pub(super) fn reset(&mut self) {
        self.velocity_delta.fill(DVec3::ZERO);
    }
    pub(super) fn predict(
        &mut self,
        nodes: &[ChassisNode],
        beams: &[Beam],
        next: &mut [ChassisNode],
        dt: f64,
        gravity: DVec3,
    ) -> Result<(), ChassisError> {
        self.predict_coupled(nodes, beams, next, dt, gravity, &[], &[])
            .map(|_| ())
    }
    pub(super) fn predict_coupled(
        &mut self,
        nodes: &[ChassisNode],
        beams: &[Beam],
        next: &mut [ChassisNode],
        dt: f64,
        gravity: DVec3,
        bodies: &[RigidStep],
        links: &[Edge],
    ) -> Result<Vec<DVec3>, ChassisError> {
        if !dt.is_finite() || dt <= 0.0 {
            return Err(ChassisError::InvalidTimestep);
        }
        let size = nodes.len() + 2 * bodies.len();
        for buffer in [
            &mut self.velocities,
            &mut self.velocity_delta,
            &mut self.rhs,
            &mut self.residual,
            &mut self.direction,
            &mut self.product,
        ] {
            buffer.resize(size, DVec3::ZERO);
        }
        self.inverse_blocks.resize(size, DMat3::ZERO);
        self.masses.clear();
        self.old_velocity.clear();
        for node in nodes {
            self.masses
                .push(DMat3::from_diagonal(DVec3::splat(node.mass_kg)));
            self.old_velocity.push(node.velocity_mps);
        }
        for body in bodies {
            self.masses.extend([
                DMat3::from_diagonal(DVec3::splat(body.mass)),
                body.inverse_inertia.inverse(),
            ]);
            self.old_velocity
                .extend([body.velocity, body.angular_velocity]);
        }
        self.velocities.copy_from_slice(&self.old_velocity);
        self.edges.clear();
        for (index, beam) in beams.iter().enumerate() {
            if beam.damage.broken() {
                continue;
            }
            let [a, b] = beam.spec.endpoints;
            let delta = nodes[b].position_m - nodes[a].position_m;
            let length = checked_length(delta, index)?;
            let extension = length - beam.damage.stress_free_length_m();
            let unilateral = beam.spec.kind == ChassisBeamKind::CompressionSupport;
            if unilateral && extension > 0.0 {
                continue;
            }
            let axis = delta / length;
            let material = beam.spec.coefficients;
            self.edges.push(Edge {
                count: 2,
                terms: [(a, -axis), (b, axis), (a, DVec3::ZERO), (a, DVec3::ZERO)],
                spring_impulse: dt * material.stiffness * extension,
                coefficient: dt * (material.damping + dt * material.stiffness),
                unilateral,
                active: true,
            });
        }
        self.edges.extend_from_slice(links);
        for edge in &mut self.edges {
            edge.active = !edge.unilateral || edge.should_activate(&self.velocities);
        }
        for _ in 0..8 {
            self.solve(nodes.len(), dt * gravity)?;
            for ((velocity, &old), &delta) in self
                .velocities
                .iter_mut()
                .zip(&self.old_velocity)
                .zip(&self.velocity_delta)
            {
                *velocity = old + delta;
            }
            let mut changed = false;
            for edge in self.edges.iter_mut().filter(|edge| edge.unilateral) {
                let active = edge.should_activate(&self.velocities);
                changed |= active != edge.active;
                edge.active = active;
            }
            if !changed {
                for ((trial, node), &velocity) in next.iter_mut().zip(nodes).zip(&self.velocities) {
                    *trial = ChassisNode {
                        velocity_mps: velocity,
                        ..*node
                    };
                }
                return Ok(self.velocity_delta[nodes.len()..].to_vec());
            }
        }
        Err(ChassisError::BeamSolveDidNotConverge)
    }
    fn solve(&mut self, nodes: usize, gravity_delta: DVec3) -> Result<(), ChassisError> {
        for (i, mass) in self.masses.iter().enumerate() {
            self.rhs[i] = if i < nodes {
                *mass * gravity_delta
            } else {
                DVec3::ZERO
            };
            self.inverse_blocks[i] = *mass;
        }
        for edge in self.edges.iter().filter(|edge| edge.active) {
            let impulse = edge.spring_impulse + edge.coefficient * edge.speed(&self.old_velocity);
            for &(i, axis) in &edge.terms[..edge.count] {
                self.rhs[i] -= impulse * axis;
                let scaled = edge.coefficient * axis;
                self.inverse_blocks[i] +=
                    DMat3::from_cols(axis.x * scaled, axis.y * scaled, axis.z * scaled);
            }
        }
        for block in &mut self.inverse_blocks {
            *block = block.inverse();
            if !block.is_finite() {
                return Err(ChassisError::NonFiniteStep);
            }
        }
        apply_matrix(
            &self.masses,
            nodes,
            &self.edges,
            &self.velocity_delta,
            &mut self.product,
        );
        let mut cold_error = 0.0;
        for i in 0..self.masses.len() {
            self.residual[i] = self.rhs[i] - self.product[i];
            self.direction[i] = self.inverse_blocks[i] * self.residual[i];
            cold_error += self.rhs[i].dot(self.inverse_blocks[i] * self.rhs[i]);
        }
        let mut error = dot(&self.residual, &self.direction);
        let tolerance = (cold_error * 1e-10).max(1e-16);
        for _ in 0..128 {
            if !error.is_finite() {
                return Err(ChassisError::NonFiniteStep);
            }
            if error <= tolerance {
                return Ok(());
            }
            apply_matrix(
                &self.masses,
                nodes,
                &self.edges,
                &self.direction,
                &mut self.product,
            );
            let alpha = error / dot(&self.direction, &self.product);
            if !alpha.is_finite() {
                return Err(ChassisError::NonFiniteStep);
            }
            let mut next_error = 0.0;
            for i in 0..self.masses.len() {
                self.velocity_delta[i] += alpha * self.direction[i];
                self.residual[i] -= alpha * self.product[i];
                self.product[i] = self.inverse_blocks[i] * self.residual[i];
                next_error += self.residual[i].dot(self.product[i]);
            }
            if next_error <= tolerance {
                return Ok(());
            }
            let beta = next_error / error;
            for (direction, &residual) in self.direction.iter_mut().zip(&self.product) {
                *direction = residual + beta * *direction;
            }
            error = next_error;
        }
        Err(ChassisError::BeamSolveDidNotConverge)
    }
}
fn apply_matrix(
    masses: &[DMat3],
    nodes: usize,
    edges: &[Edge],
    values: &[DVec3],
    result: &mut [DVec3],
) {
    for (i, ((result, &value), mass)) in result.iter_mut().zip(values).zip(masses).enumerate() {
        *result = if i < nodes {
            mass.x_axis.x * value
        } else {
            *mass * value
        };
    }
    for edge in edges.iter().filter(|edge| edge.active) {
        let response = edge.coefficient * edge.speed(values);
        for &(i, axis) in &edge.terms[..edge.count] {
            result[i] += response * axis;
        }
    }
}
fn dot(a: &[DVec3], b: &[DVec3]) -> f64 {
    a.iter().zip(b).map(|(a, b)| a.dot(*b)).sum()
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::chassis::{BeamCoefficients, Chassis, ChassisBeamSpec};

    #[test]
    fn stiff_beams_preserve_momentum_and_supports_release_in_extension() {
        let dt = 1.0 / 3840.0;
        let coefficients = BeamCoefficients {
            stiffness: 5e8,
            damping: 1e6,
        };
        let factor = 1.0
            + dt * (coefficients.damping + dt * coefficients.stiffness)
                * (0.5_f64.recip() + 200.0_f64.recip());
        for (kind, incoming, expected) in [
            (ChassisBeamKind::Bilateral, 1.0, 1.0 / factor),
            (ChassisBeamKind::CompressionSupport, -1.0, -1.0 / factor),
            (ChassisBeamKind::CompressionSupport, 1.0, 1.0),
        ] {
            let nodes = vec![
                ChassisNode {
                    mass_kg: 200.0,
                    position_m: DVec3::ZERO,
                    velocity_mps: DVec3::ZERO,
                },
                ChassisNode {
                    mass_kg: 0.5,
                    position_m: DVec3::X,
                    velocity_mps: incoming * DVec3::X,
                },
            ];
            let mut chassis = Chassis::new(
                nodes,
                vec![ChassisBeamSpec {
                    endpoints: [0, 1],
                    coefficients,
                    kind,
                    material: None,
                }],
            )
            .unwrap();
            chassis.use_implicit_beams();
            let trial = chassis.stage_loaded_step(dt, DVec3::ZERO).unwrap();
            let relative = (trial[1].velocity_mps - trial[0].velocity_mps).x;
            let momentum = trial
                .iter()
                .map(|node| node.mass_kg * node.velocity_mps.x)
                .sum::<f64>();
            assert!(
                (relative - expected).abs() < 1e-10,
                "{kind:?}: {relative} vs {expected}"
            );
            assert!((momentum - 0.5 * incoming).abs() < 1e-10);
        }
    }
}
