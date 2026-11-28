//! Authored axial links attached to sprung nodes and non-spinning uprights.

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chassis::{Chassis, RigidStep};

    fn spec() -> LinkageSpec {
        LinkageSpec {
            endpoints: [
                LinkageEndpoint::ChassisNode(0),
                LinkageEndpoint::Upright {
                    corner: 0,
                    offset_m: DVec3::Y,
                },
            ],
            coefficients: BeamCoefficients {
                stiffness: 5e8,
                damping: 1e6,
            },
            rest_length_m: 1.0,
            kind: ChassisBeamKind::Bilateral,
            material: None,
        }
    }

    #[test]
    fn cross_upright_link_distinguishes_heave_from_opposite_travel() {
        let nodes = [ChassisNode {
            mass_kg: 1.0,
            position_m: DVec3::ZERO,
            velocity_mps: DVec3::ZERO,
        }];
        let bodies = std::array::from_fn(|i| RimMotion {
            centre: DVec3::new(if i == 0 { 0.7 } else { -0.7 }, 0.0, 0.0),
            ..Default::default()
        });
        let spec = LinkageSpec {
            endpoints: [
                LinkageEndpoint::Upright {
                    corner: 0,
                    offset_m: 0.3 * DVec3::Y,
                },
                LinkageEndpoint::Upright {
                    corner: 1,
                    offset_m: -0.3 * DVec3::Y,
                },
            ],
            rest_length_m: DVec3::new(1.4, 0.6, 0.0).length(),
            ..spec()
        };
        let link = Linkage::prepare(spec, &nodes, &bodies).unwrap();
        let force = |left, right| {
            let mut moved = bodies;
            moved[0].centre.y += left;
            moved[1].centre.y += right;
            link.edge(&nodes, &moved, 0.001)
                .unwrap()
                .unwrap()
                .spring_impulse
                / 0.001
        };
        let differential = force(0.01, -0.01);
        assert!(differential > 1000.0);
        assert!(force(0.01, 0.01).abs() < differential * 0.01);
        assert!(force(-0.01, 0.01) < -1000.0);
    }
    #[test]
    fn off_centre_link_conserves_momentum_and_resists_motion_at_driving_rate() {
        for rotation in [DQuat::IDENTITY, DQuat::from_rotation_z(0.7)] {
            let nodes = vec![ChassisNode {
                mass_kg: 200.0,
                position_m: rotation * DVec3::Y,
                velocity_mps: DVec3::ZERO,
            }];
            let bodies = std::array::from_fn(|_| RimMotion {
                centre: rotation * DVec3::X,
                rotation,
                linear_velocity: rotation * DVec3::X,
                ..Default::default()
            });
            let link = Linkage::prepare(spec(), &nodes, &bodies).unwrap();
            let dt = 1.0 / 3840.0;
            let edge = link.edge(&nodes, &bodies, dt).unwrap().unwrap();
            let rigid = bodies.map(|body| RigidStep {
                mass: 20.0,
                inverse_inertia: DMat3::IDENTITY * 0.5,
                velocity: body.linear_velocity,
                angular_velocity: DVec3::ZERO,
            });
            let mut chassis = Chassis::new(nodes.clone(), vec![]).unwrap();
            let increments = chassis
                .stage_coupled_step(dt, DVec3::ZERO, &rigid, &[edge])
                .unwrap();
            let impulse = chassis.trial_nodes()[0].velocity_mps * 200.0;
            assert!((impulse + increments[0] * 20.0).length() < 1e-8);
            let angular = nodes[0].position_m.cross(impulse)
                + bodies[0].centre.cross(increments[0] * 20.0)
                + increments[1] * 2.0;
            assert!(angular.length() < 1e-8);
            let point_velocity =
                rigid[0].velocity + increments[0] + increments[1].cross(rotation * DVec3::Y);
            let relative =
                (point_velocity - chassis.trial_nodes()[0].velocity_mps).dot(rotation * DVec3::X);
            assert!(relative > 0.0 && relative < 0.01);
        }
    }
    #[test]
    fn links_validate_supports_release_and_damage_is_staged() {
        let nodes = vec![ChassisNode {
            mass_kg: 2.0,
            position_m: DVec3::Y,
            velocity_mps: DVec3::ZERO,
        }];
        let bodies = [RimMotion {
            centre: DVec3::X,
            ..Default::default()
        }; 4];
        for bad in [
            LinkageSpec {
                rest_length_m: f64::NAN,
                ..spec()
            },
            LinkageSpec {
                endpoints: [LinkageEndpoint::ChassisNode(8), spec().endpoints[1]],
                ..spec()
            },
            LinkageSpec {
                endpoints: [
                    spec().endpoints[0],
                    LinkageEndpoint::Upright {
                        corner: 4,
                        offset_m: DVec3::Y,
                    },
                ],
                ..spec()
            },
        ] {
            assert!(Linkage::prepare(bad, &nodes, &bodies).is_err());
        }
        let support = Linkage::prepare(
            LinkageSpec {
                kind: ChassisBeamKind::CompressionSupport,
                rest_length_m: 0.9,
                ..spec()
            },
            &nodes,
            &bodies,
        )
        .unwrap();
        assert!(support.edge(&nodes, &bodies, 0.001).unwrap().is_none());
        let link = Linkage::prepare(
            LinkageSpec {
                material: Some(BeamDamageConfig::yield_only(0.01, 0.01).unwrap()),
                ..spec()
            },
            &nodes,
            &bodies,
        )
        .unwrap();
        let mut displaced = bodies;
        displaced[0].centre.x += 0.1;
        assert!(link.trial_damage(&nodes, &displaced).unwrap().yielded());
        assert!(!link.damage.yielded());
        displaced[0].centre = DVec3::NAN;
        assert!(link.trial_damage(&nodes, &displaced).is_err());
        assert!(!link.damage.yielded());
    }

    #[test]
    fn rejected_coupled_substep_preserves_nodes_and_link_history() {
        let nodes = vec![ChassisNode {
            mass_kg: 2.0,
            position_m: DVec3::Y,
            velocity_mps: DVec3::ZERO,
        }];
        let bodies = [RimMotion {
            centre: DVec3::X * 1.1,
            ..Default::default()
        }; 4];
        let link = Linkage::prepare(
            LinkageSpec {
                material: Some(BeamDamageConfig::yield_only(0.001, 0.001).unwrap()),
                ..spec()
            },
            &nodes,
            &bodies,
        )
        .unwrap();
        let original = link.damage;
        let rigid = bodies.map(|body| RigidStep {
            mass: 20.0,
            inverse_inertia: DMat3::IDENTITY,
            velocity: body.linear_velocity,
            angular_velocity: DVec3::ZERO,
        });
        let mut chassis = Chassis::new(nodes.clone(), vec![]).unwrap();
        let edge = link.edge(&nodes, &bodies, 1.0 / 3840.0).unwrap().unwrap();
        chassis
            .stage_coupled_step(1.0 / 3840.0, DVec3::ZERO, &rigid, &[edge])
            .unwrap();
        let result = chassis.complete_loaded_step(1.0 / 3840.0, None, |trial| {
            let _damage = link.trial_damage(trial, &bodies)?;
            Err::<(), _>(DeformableError::InvalidMount(0))
        });
        assert!(result.is_err());
        assert_eq!(chassis.nodes(), nodes);
        assert_eq!(link.damage, original);
    }
}

use super::*;
use crate::{
    beam_damage::{BeamDamage, BeamDamageConfig},
    chassis::{BeamCoefficients, ChassisBeamKind, CoupledEdge},
};

/// Attachment in rest vehicle axes (+X left, +Y up, +Z forward), in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LinkageEndpoint {
    ChassisNode(usize),
    Upright { corner: usize, offset_m: DVec3 },
}
/// Axial beam whose endpoints may lie on different bodies.
#[derive(Clone, Copy, Debug)]
pub struct LinkageSpec {
    pub endpoints: [LinkageEndpoint; 2],
    pub coefficients: BeamCoefficients,
    pub rest_length_m: f64,
    pub kind: ChassisBeamKind,
    pub material: Option<BeamDamageConfig>,
}
#[derive(Clone)]
pub(super) struct Linkage {
    pub spec: LinkageSpec,
    pub damage: BeamDamage,
}
impl LinkageEndpoint {
    pub(super) fn point(self, nodes: &[ChassisNode], bodies: &[RimMotion; 4]) -> Option<DVec3> {
        match self {
            Self::ChassisNode(i) => nodes.get(i).map(|node| node.position_m),
            Self::Upright { corner, offset_m } => bodies
                .get(corner)
                .map(|body| body.centre + body.rotation * offset_m),
        }
    }
    fn terms(self, axis: DVec3, nodes: usize, bodies: &[RimMotion; 4]) -> [(usize, DVec3); 2] {
        match self {
            Self::ChassisNode(i) => [(i, axis), (i, DVec3::ZERO)],
            Self::Upright { corner, offset_m } => {
                let lever = bodies[corner].rotation * offset_m;
                [
                    (nodes + 2 * corner, axis),
                    (nodes + 2 * corner + 1, lever.cross(axis)),
                ]
            }
        }
    }
}
impl Linkage {
    pub(super) fn prepare(
        spec: LinkageSpec,
        nodes: &[ChassisNode],
        bodies: &[RimMotion; 4],
    ) -> Result<Self, DeformableError> {
        let invalid = || {
            DeformableError::Assembly(
                "invalid linkage endpoints, rest length, or coefficients".into(),
            )
        };
        let [Some(a), Some(b)] = spec.endpoints.map(|point| point.point(nodes, bodies)) else {
            return Err(invalid());
        };
        if !a.is_finite()
            || !b.is_finite()
            || a.distance(b) <= 0.0
            || spec.endpoints[0] == spec.endpoints[1]
            || [spec.coefficients.stiffness, spec.coefficients.damping]
                .into_iter()
                .any(|v| !v.is_finite() || v < 0.0)
        {
            return Err(invalid());
        }
        let damage = BeamDamage::new(spec.rest_length_m).ok_or_else(invalid)?;
        Ok(Self { spec, damage })
    }
    pub(super) fn edge(
        &self,
        nodes: &[ChassisNode],
        bodies: &[RimMotion; 4],
        dt: f64,
    ) -> Result<Option<CoupledEdge>, DeformableError> {
        if self.damage.broken() {
            return Ok(None);
        }
        let [Some(a), Some(b)] = self.spec.endpoints.map(|point| point.point(nodes, bodies)) else {
            return Err(DeformableError::Assembly("missing linkage endpoint".into()));
        };
        let length = a.distance(b);
        if !length.is_finite() || length <= 0.0 {
            return Err(ChassisError::NonFiniteStep.into());
        }
        let extension = length - self.damage.stress_free_length_m();
        let unilateral = self.spec.kind == ChassisBeamKind::CompressionSupport;
        if unilateral && extension > 0.0 {
            return Ok(None);
        }
        let axis = (b - a) / length;
        let [a0, a1] = self.spec.endpoints[0].terms(-axis, nodes.len(), bodies);
        let [b0, b1] = self.spec.endpoints[1].terms(axis, nodes.len(), bodies);
        Ok(Some(CoupledEdge {
            count: 4,
            terms: [a0, a1, b0, b1],
            spring_impulse: dt * self.spec.coefficients.stiffness * extension,
            coefficient: dt
                * (self.spec.coefficients.damping + dt * self.spec.coefficients.stiffness),
            unilateral,
            active: true,
        }))
    }
    pub(super) fn trial_damage(
        &self,
        nodes: &[ChassisNode],
        bodies: &[RimMotion; 4],
    ) -> Result<BeamDamage, DeformableError> {
        let [Some(a), Some(b)] = self.spec.endpoints.map(|point| point.point(nodes, bodies)) else {
            return Err(ChassisError::NonFiniteStep.into());
        };
        let length = a.distance(b);
        if !length.is_finite() || length <= 0.0 {
            return Err(ChassisError::NonFiniteStep.into());
        }
        if let Some(material) = self.spec.material
            && (self.spec.kind == ChassisBeamKind::Bilateral
                || length < self.damage.stress_free_length_m())
        {
            return self
                .damage
                .at_length(length, material)
                .ok_or(ChassisError::NonFiniteStep.into());
        }
        Ok(self.damage)
    }
}
