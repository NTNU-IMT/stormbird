// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

use serde::{Deserialize, Serialize};

use stormath::type_aliases::Float;
use stormath::consts::PI;

use crate::line_force_model::LineForceModel;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Determines where the tip loss correction is applied in an actuator line simulation
pub enum TipLossApplication {
    #[default]
    /// The correction is applied to the estimated circulation, and therefore affects both the
    /// forces on the wings and the forces that are projected to the CFD grid
    Circulation,
    /// The correction is only applied to the circulation used for the forces that are projected to
    /// the CFD grid. The forces on the wings are computed from the uncorrected circulation. If a
    /// lifting line correction is used, the model with the viscous core uses the projected
    /// circulation, while the reference model uses the uncorrected circulation.
    ProjectedForces,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// Empirical correction of the circulation close to the ends of the wings, with a shape similar to
/// the Prandtl tip loss factor
pub struct TipLossCorrection {
    /// Factor that determines how fast the correction approaches one away from the ends of the wings
    #[serde(default = "TipLossCorrection::default_exp_factor")]
    pub exp_factor: Float,
    /// If true, the corrected circulation on each wing is scaled so that the mean value over the
    /// span is the same as before the correction
    #[serde(default = "TipLossCorrection::default_maintain_mean_value")]
    pub maintain_mean_value: bool,
    /// Where the correction is applied
    #[serde(default)]
    pub application: TipLossApplication,
}

impl Default for TipLossCorrection {
    fn default() -> Self {
        Self {
            exp_factor: Self::default_exp_factor(),
            maintain_mean_value: Self::default_maintain_mean_value(),
            application: TipLossApplication::default(),
        }
    }
}

impl TipLossCorrection {
    fn default_exp_factor() -> Float {10.0}
    fn default_maintain_mean_value() -> bool {true}

    /// Lower limit for the mean value of the corrected circulation on a wing, relative to the mean
    /// of the absolute value of the uncorrected circulation, for the mean value to be maintained.
    /// Below this limit, the scaling would divide by a value close to zero, and the corrected
    /// circulation is used without scaling.
    const MIN_RELATIVE_CORRECTED_MEAN: Float = 1e-3;

    /// Returns the correction factor at the given non-dimensional span position, running from -0.5
    /// to 0.5: (2 / pi) * acos(exp(-exp_factor * (0.5 - |s|)))
    pub fn correction_factor(&self, non_dim_span_position: Float) -> Float {
        let s_in = 0.5 - non_dim_span_position.abs();

        let exp_value = (-self.exp_factor * s_in).exp();

        (2.0 / PI) * exp_value.acos()
    }

    /// Applies the correction to the circulation strength on all the wings in the line force model.
    ///
    /// If `maintain_mean_value` is true, the corrected circulation on each wing is scaled so that
    /// the mean value over the span, weighted with the length of each line segment, is the same as
    /// before the correction.
    pub fn apply(&self, circulation_strength: &mut [Float], line_force_model: &LineForceModel) {
        let non_dim_span_positions = &line_force_model.ctrl_point_spanwise_distances.circulation_model;

        for wing_indices in &line_force_model.wing_indices {
            let mut raw_integral = 0.0;
            let mut raw_absolute_integral = 0.0;
            let mut corrected_integral = 0.0;

            for i in wing_indices.clone() {
                let length = line_force_model.reference_span_lines[i].length();

                raw_integral += circulation_strength[i] * length;
                raw_absolute_integral += circulation_strength[i].abs() * length;

                circulation_strength[i] *= self.correction_factor(non_dim_span_positions[i]);

                corrected_integral += circulation_strength[i] * length;
            }

            let scaling_is_well_defined =
                corrected_integral.abs() > Self::MIN_RELATIVE_CORRECTED_MEAN * raw_absolute_integral;

            if self.maintain_mean_value && scaling_is_well_defined {
                let scale = raw_integral / corrected_integral;

                for i in wing_indices.clone() {
                    circulation_strength[i] *= scale;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use stormath::spatial_vector::SpatialVector;

    use crate::actuator_line::ActuatorLine;
    use crate::actuator_line::builder::ActuatorLineBuilder;
    use crate::line_force_model::builder::LineForceModelBuilder;
    use crate::line_force_model::builder::single_wing::WingBuilder;
    use crate::section_models::SectionModel;
    use crate::section_models::foil::Foil;

    /// Two straight wings along the z-axis, with different span lengths
    fn two_wings() -> LineForceModel {
        two_wings_builder().build().unwrap()
    }

    fn two_wings_builder() -> LineForceModelBuilder {
        let mut builder = LineForceModelBuilder::new(16);

        for (x, span) in [(0.0, 30.0), (20.0, 15.0)] {
            builder.add_wing(WingBuilder {
                section_points: vec![
                    SpatialVector::from([x, 0.0, 2.0]),
                    SpatialVector::from([x, 0.0, 2.0 + span]),
                ],
                chord_vectors: vec![SpatialVector::from([5.0, 0.0, 0.0]); 2],
                section_model: SectionModel::SingleElementFoil(Foil::default()),
                ..Default::default()
            });
        }

        builder
    }

    /// An actuator line model of the two wings after one time step with a uniform velocity that
    /// gives a non-zero angle of attack
    fn actuator_line_after_one_step(tip_loss_correction: Option<TipLossCorrection>) -> ActuatorLine {
        let mut actuator_line = ActuatorLineBuilder {
            tip_loss_correction,
            ..ActuatorLineBuilder::new(two_wings_builder())
        }.build().unwrap();

        actuator_line.ctrl_points_velocity = vec![
            SpatialVector::from([8.0, 1.0, 0.0]);
            actuator_line.line_force_model.nr_span_lines()
        ];

        actuator_line.do_step(0.0, 0.1);

        actuator_line
    }

    fn result_circulation_strength(actuator_line: &ActuatorLine) -> Vec<Float> {
        actuator_line.simulation_result.as_ref().unwrap().force_input.circulation_strength.clone()
    }

    /// Checks that the corrected circulation, relative to the raw circulation, is clearly smaller
    /// at the first end of each wing than in the middle
    fn assert_reduced_at_the_ends(
        corrected: &[Float],
        raw: &[Float],
        line_force_model: &LineForceModel
    ) {
        for wing_indices in &line_force_model.wing_indices {
            let end_index = wing_indices.start;
            let middle_index = (wing_indices.start + wing_indices.end) / 2;

            assert!(raw[end_index].abs() > 1e-3);

            let end_ratio = corrected[end_index] / raw[end_index];
            let middle_ratio = corrected[middle_index] / raw[middle_index];

            assert!(end_ratio < 0.75 * middle_ratio);
        }
    }

    fn wing_integrals(circulation_strength: &[Float], line_force_model: &LineForceModel) -> Vec<Float> {
        line_force_model.wing_indices.iter().map(|wing_indices| {
            wing_indices.clone().map(|i| {
                circulation_strength[i] * line_force_model.reference_span_lines[i].length()
            }).sum()
        }).collect()
    }

    #[test]
    fn correction_factor_is_zero_at_the_ends() {
        let correction = TipLossCorrection::default();

        assert!(correction.correction_factor(0.5).abs() < 1e-6);
        assert!(correction.correction_factor(-0.5).abs() < 1e-6);
        assert!(correction.correction_factor(0.0) > 0.99);
    }

    #[test]
    fn maintain_mean_value_keeps_the_mean_on_each_wing() {
        let line_force_model = two_wings();
        let nr_span_lines = line_force_model.nr_span_lines();

        let raw_circulation_strength: Vec<Float> = (0..nr_span_lines)
            .map(|i| 10.0 + i as Float)
            .collect();

        let mut corrected = raw_circulation_strength.clone();
        TipLossCorrection::default().apply(&mut corrected, &line_force_model);

        let raw_integrals = wing_integrals(&raw_circulation_strength, &line_force_model);
        let corrected_integrals = wing_integrals(&corrected, &line_force_model);

        for (raw, corrected) in raw_integrals.iter().zip(corrected_integrals.iter()) {
            assert!(((corrected - raw) / raw).abs() < 1e-4);
        }

        // The circulation is still reduced at the ends
        let first_index = line_force_model.wing_indices[0].start;
        assert!(corrected[first_index] < raw_circulation_strength[first_index]);
    }

    #[test]
    fn without_maintain_mean_value_the_mean_is_reduced() {
        let line_force_model = two_wings();
        let nr_span_lines = line_force_model.nr_span_lines();

        let raw_circulation_strength = vec![10.0; nr_span_lines];

        let mut corrected = raw_circulation_strength.clone();
        TipLossCorrection {
            maintain_mean_value: false,
            ..Default::default()
        }.apply(&mut corrected, &line_force_model);

        let raw_integrals = wing_integrals(&raw_circulation_strength, &line_force_model);
        let corrected_integrals = wing_integrals(&corrected, &line_force_model);

        for (raw, corrected) in raw_integrals.iter().zip(corrected_integrals.iter()) {
            assert!(corrected < raw);
        }
    }

    #[test]
    fn application_is_deserialized_with_circulation_as_default() {
        let correction: TipLossCorrection = serde_json::from_str(
            r#"{"exp_factor": 16.0, "application": "ProjectedForces"}"#
        ).unwrap();

        assert_eq!(correction.application, TipLossApplication::ProjectedForces);

        let correction: TipLossCorrection = serde_json::from_str("{}").unwrap();

        assert_eq!(correction.application, TipLossApplication::Circulation);
    }

    #[test]
    fn application_to_projected_forces_only_changes_the_projection() {
        let without_correction = actuator_line_after_one_step(None);
        let with_correction = actuator_line_after_one_step(Some(TipLossCorrection {
            application: TipLossApplication::ProjectedForces,
            ..Default::default()
        }));

        let raw_circulation_strength = result_circulation_strength(&without_correction);

        // The forces on the wings are not affected
        assert_eq!(result_circulation_strength(&with_correction), raw_circulation_strength);
        assert_eq!(without_correction.projected_circulation_strength, raw_circulation_strength);

        let line_force_model = &with_correction.line_force_model;

        // The projected circulation is reduced at the ends...
        assert_reduced_at_the_ends(
            &with_correction.projected_circulation_strength,
            &raw_circulation_strength,
            line_force_model
        );

        for wing_indices in &line_force_model.wing_indices {
            // ...but the total projected lift on each wing is the same, as the mean value is
            // maintained and the velocity is uniform
            let total_projected_lift = |actuator_line: &ActuatorLine| -> SpatialVector {
                wing_indices.clone()
                    .map(|i| actuator_line.sectional_lift_forces_to_project[i])
                    .sum()
            };

            let lift_without_correction = total_projected_lift(&without_correction);
            let lift_with_correction = total_projected_lift(&with_correction);

            assert!(
                (lift_with_correction - lift_without_correction).length() <
                1e-4 * lift_without_correction.length()
            );
        }
    }

    #[test]
    fn application_to_circulation_changes_the_forces_on_the_wings() {
        let without_correction = actuator_line_after_one_step(None);
        let with_correction = actuator_line_after_one_step(Some(TipLossCorrection::default()));

        let raw_circulation_strength = result_circulation_strength(&without_correction);
        let corrected_circulation_strength = result_circulation_strength(&with_correction);

        assert_reduced_at_the_ends(
            &corrected_circulation_strength,
            &raw_circulation_strength,
            &with_correction.line_force_model
        );

        // The projected forces are computed from the same circulation as the forces on the wings
        assert_eq!(with_correction.projected_circulation_strength, corrected_circulation_strength);
    }

    #[test]
    fn no_scaling_when_the_corrected_mean_is_close_to_zero() {
        let line_force_model = two_wings();
        let nr_span_lines = line_force_model.nr_span_lines();

        let raw_circulation_strength = vec![0.0; nr_span_lines];

        let mut corrected = raw_circulation_strength.clone();
        TipLossCorrection::default().apply(&mut corrected, &line_force_model);

        assert!(corrected.iter().all(|value| value.is_finite() && *value == 0.0));
    }
}
