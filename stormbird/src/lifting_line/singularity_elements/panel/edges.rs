// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! The edges of a panel as vortex lines, which is the full model of a panel, used close to it.

use stormath::spatial_vector::SpatialVector;
use stormath::type_aliases::Float;

use super::FOUR_PI_INVERSE;
use super::super::vortex_line::{VortexLine, CLOSENESS_ERROR};

/// The number of edges of a panel
const NR_EDGES: usize = 4;

#[derive(Clone, Debug, Default)]
/// The four edges of a quadrilateral panel as vortex lines, which is the full model of the panel,
/// used close to it. Stored as a structure of arrays with one lane per edge, so that the velocity
/// from all four edges can be computed in one vectorized operation.
///
/// The data and the arithmetic are the same as for [`VortexLine`], one edge at the time. The
/// viscous core length is not part of the edges, but given when the velocity is computed.
pub struct PanelEdges {
    start: [[Float; NR_EDGES]; 3],
    end: [[Float; NR_EDGES]; 3],
    direction: [[Float; NR_EDGES]; 3],
    length: [Float; NR_EDGES],
}

impl PanelEdges {
    /// Creates the edges from the four corner points, where edge `i` goes from point `i` to the
    /// next point
    pub fn new(points: [SpatialVector; 4]) -> Self {
        let mut edges = Self::default();

        for i_edge in 0..NR_EDGES {
            let line = VortexLine::new([points[i_edge], points[(i_edge + 1) % NR_EDGES]]);

            for i in 0..3 {
                edges.start[i][i_edge] = line.points[0][i];
                edges.end[i][i_edge] = line.points[1][i];
                edges.direction[i][i_edge] = line.direction[i];
            }

            edges.length[i_edge] = line.length;
        }

        edges
    }

    #[inline(always)]
    /// The velocity induced by the four edges with unit strength, i.e., the same as
    /// [`VortexLine::induced_velocity_from_line_with_unit_strength`] for each edge, summed in the
    /// order of the edges.
    ///
    /// # Arguments
    /// * `point` - The point where the velocity is computed
    /// * `viscous_core_length` - The viscous core length of the panel
    // The edge index is used for several arrays, so a loop over a range is clearer than iterators
    #[allow(clippy::needless_range_loop)]
    pub fn induced_velocity_with_unit_strength(
        &self,
        point: [Float; 3],
        viscous_core_length: Float,
    ) -> [Float; 3] {
        let viscous_core_length_4 = viscous_core_length.powi(4);

        let mut velocity = [[0.0; NR_EDGES]; 3];

        for e in 0..NR_EDGES {
            let r_1: [Float; 3] = std::array::from_fn(|i| point[i] - self.start[i][e]);
            let r_2: [Float; 3] = std::array::from_fn(|i| point[i] - self.end[i][e]);

            let r_1_length_sq = r_1[0] * r_1[0] + r_1[1] * r_1[1] + r_1[2] * r_1[2];
            let r_1_length = r_1_length_sq.sqrt();
            let r_2_length = (r_2[0] * r_2[0] + r_2[1] * r_2[1] + r_2[2] * r_2[2]).sqrt();

            let r_1_r_2 = r_1_length * r_2_length;
            let r_1_dot_r_2 = r_1[0] * r_2[0] + r_1[1] * r_2[1] + r_1[2] * r_2[2];

            let denominator = (r_1_r_2 * (r_1_r_2 + r_1_dot_r_2)).max(CLOSENESS_ERROR);

            // Viscous core term, from the squared normal distance between the point and the line.
            // The clamping is written with max and min, rather than clamp, as clamp has a check
            // of the limits that stops the vectorization.
            let t = r_1[0] * self.direction[0][e] +
                r_1[1] * self.direction[1][e] +
                r_1[2] * self.direction[2][e];
            let t_clamped = t.max(0.0).min(self.length[e]);

            let distance_squared = t_clamped.mul_add(t_clamped - 2.0 * t, r_1_length_sq);

            let core_denominator = distance_squared.mul_add(
                distance_squared,
                viscous_core_length_4
            ).sqrt().max(CLOSENESS_ERROR);

            let viscous_core_term = distance_squared / core_denominator;

            let k = (r_1_length + r_2_length) / denominator;
            let scale = k * FOUR_PI_INVERSE;

            let cross = [
                r_1[1] * r_2[2] - r_1[2] * r_2[1],
                r_1[2] * r_2[0] - r_1[0] * r_2[2],
                r_1[0] * r_2[1] - r_1[1] * r_2[0],
            ];

            for i in 0..3 {
                velocity[i][e] = (viscous_core_term * cross[i]) * scale;
            }
        }

        velocity.map(|v| ((v[0] + v[1]) + v[2]) + v[3])
    }
}
