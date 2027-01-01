// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! Tests for the line force model functionality.


pub mod motion;
pub mod indexing;
pub mod internal_state;
pub mod wing_internal_state;
pub mod force_models;
pub mod geometry;
pub mod unequal_line_lengths;

use crate::line_force_model::builder::single_wing::WingBuilder;
use crate::line_force_model::builder::LineForceModelBuilder;
use crate::line_force_model::LineForceModel;

use crate::section_models::SectionModel;
use crate::section_models::foil::Foil;

use stormath::spatial_vector::SpatialVector;

/// Returns an example line force model with two wings, oriented along the z-axis.
pub fn get_example_model() -> LineForceModel {
    get_example_builder().build().unwrap()
}

/// Returns the builder for the [example model](get_example_model)
pub fn get_example_builder() -> LineForceModelBuilder {
    let chord_length = 11.0;
    let span = 33.0;
    let start_height = 5.2;

    let mut builder = LineForceModelBuilder::new(5);

    let chord_vector = SpatialVector::from([chord_length, 0.0, 0.0]);

    let x_positions = vec![-1.5 * span, 1.32 * span];

    for x in x_positions {
        let wing = WingBuilder{
            section_points: vec![
                SpatialVector::from([x, 0.0, start_height]),
                SpatialVector::from([x, 0.0, start_height + span]),
            ],
            chord_vectors: vec![
                chord_vector,
                chord_vector,
            ],
            line_segment_is_virtual: None,
            section_model: SectionModel::SingleElementFoil(Foil::default()),
            non_zero_circulation_at_ends: [false, false],
            nr_sections: None,
            ..Default::default()
        };

        builder.add_wing(wing);
    }

    builder
}

#[test]
fn a_model_without_wings_can_not_be_built() {
    let builder = LineForceModelBuilder::new(10);

    assert!(builder.check_settings().is_err());
    assert!(builder.build().is_err());
}

#[test]
fn angle_of_attack_correction_from_json() {
    use crate::line_force_model::corrections::angle_of_attack::AngleOfAttackCorrection;

    let correction: AngleOfAttackCorrection = serde_json::from_str("\"None\"").unwrap();

    assert!(matches!(correction, AngleOfAttackCorrection::None));
    assert!(serde_json::from_str::<AngleOfAttackCorrection>("\"GaussianSmoothing\"").is_err());
}
