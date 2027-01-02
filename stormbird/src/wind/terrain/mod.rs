// Copyright (C) 2024, NTNU
// Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
// License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)

//! **Experimental**: a simple model of how the terrain, e.g., hills and mountains, disturbs the
//! wind.
//!
//! The model is the linearized potential flow over the terrain, i.e., the inviscid part of the
//! theory of Jackson and Hunt (1975), which is also the basis for the orographic models in, e.g.,
//! WAsP. For a uniform, horizontal wind `U` over a terrain with height `h(x, y)`, the disturbance
//! potential `φ` satisfies the Laplace equation above the terrain, decays far above it, and has
//! the linearized boundary condition `∂φ/∂z = U·∇h` at `z = 0`. In Fourier space, with the
//! wavenumber vector `k`, the solution is:
//!
//! - horizontal velocity: `k (k·U) / |k| ĥ e^{-|k| z}`
//! - vertical velocity: `i (k·U) ĥ e^{-|k| z}`
//!
//! The solution is linear in `U`, so it is computed once, for a unit wind along each of the two
//! horizontal axes of the terrain grid, on a set of heights above the ground. The disturbance for
//! any wind is the sum of the two solutions, weighted by the horizontal components of the wind.
//! The heights are measured above the local (smoothed) ground, i.e., in terrain-following
//! coordinates, as is common for this type of model.
//!
//! The model is only valid for gentle slopes. There is no separation, so the flow on the lee side
//! of a hill is the mirror of the flow on the windward side, and there is no effect of a stable
//! atmosphere, e.g., mountain waves. The optional limits in the [`TerrainBuilder`] can be used to
//! keep the disturbance within reasonable values for steep terrain.

use std::fmt;
use std::sync::Arc;

use serde::{Serialize, Deserialize};

use stormath::{
    type_aliases::Float,
    consts::PI,
    spatial_vector::SpatialVector,
    complex::Complex,
    fft,
    interpolation::binary_search,
};

use crate::error::Error;

/// The height of the first level above the ground, in the vertical grid for the disturbance,
/// relative to the horizontal spacing of the terrain grid
const FIRST_LEVEL_FRACTION: Float = 0.25;
/// The ratio between the heights of two consecutive levels in the vertical grid for the
/// disturbance
const LEVEL_RATIO: Float = 1.5;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
/// The input for a [`Terrain`]: the height of the terrain on a regular grid, and the settings for
/// the computation of the disturbance.
///
/// The grid lies in the horizontal plane, i.e., the plane normal to the `up_direction` of the
/// [`WindEnvironment`](super::environment::WindEnvironment). Its x axis is the `x_axis`
/// (projected onto the horizontal plane), and its y axis is the cross product of the up direction
/// and the x axis. The point `(i, j)` of the grid is at the coordinates
/// `(x_start + i spacing, y_start + j spacing)` along these axes.
pub struct TerrainBuilder {
    /// The height of the terrain at each point of the grid, along the up direction of the wind
    /// environment, i.e., in the same measure as the `water_plane_height`. The heights are stored
    /// with the x index changing fastest, i.e., the height of point `(i, j)` is at index
    /// `j * nr_points_x + i`.
    ///
    /// The heights should be of the surface that the wind flows over, so for areas with water, the
    /// height of the water surface, and not of the sea floor.
    pub heights: Vec<Float>,
    /// The number of points along the x axis of the grid
    pub nr_points_x: usize,
    /// The number of points along the y axis of the grid
    pub nr_points_y: usize,
    /// The distance between the points of the grid, in both directions
    pub spacing: Float,
    #[serde(default)]
    /// The coordinate of the first point of the grid along the x axis
    pub x_start: Float,
    #[serde(default)]
    /// The coordinate of the first point of the grid along the y axis
    pub y_start: Float,
    #[serde(default="TerrainBuilder::default_x_axis")]
    /// The direction of the x axis of the grid, in the world frame. It is projected onto the
    /// horizontal plane, so it must not be parallel to the up direction.
    pub x_axis: SpatialVector,
    #[serde(default)]
    /// The standard deviation of a Gaussian filter that is applied to the terrain, as a length.
    /// The filter removes small features, where the linear model is the least accurate. Zero
    /// means no filter.
    pub smoothing_length: Float,
    #[serde(default)]
    /// The width of the region along the edges of the grid where the terrain is blended into a
    /// flat terrain at the reference height (the mean height on the edges of the grid), with a
    /// cosine taper. This is needed as the solution is computed with Fourier transforms, which
    /// assume that the terrain is periodic. If not given, it is a tenth of the shortest side of
    /// the grid. Zero means no blending.
    pub edge_taper_width: Option<Float>,
    #[serde(default)]
    /// Optional limit on the slope of the terrain. If the largest slope of the (smoothed) terrain
    /// is larger than this value, the whole disturbance is scaled down with the ratio between the
    /// limit and the largest slope, i.e., it is the disturbance of a terrain with the same shape,
    /// but lower heights.
    pub max_slope: Option<Float>,
    #[serde(default)]
    /// Optional limit on the magnitude of the disturbance, relative to the horizontal wind
    /// velocity at the same point. Values below one make sure that the wind never reverses.
    pub max_relative_disturbance: Option<Float>,
}

impl TerrainBuilder {
    fn default_x_axis() -> SpatialVector {SpatialVector::from([1.0, 0.0, 0.0])}

    /// Creates a builder from the heights on a grid, with the default settings
    pub fn new(
        heights: Vec<Float>,
        nr_points_x: usize,
        nr_points_y: usize,
        spacing: Float
    ) -> Self {
        Self {
            heights,
            nr_points_x,
            nr_points_y,
            spacing,
            x_start: 0.0,
            y_start: 0.0,
            x_axis: Self::default_x_axis(),
            smoothing_length: 0.0,
            edge_taper_width: None,
            max_slope: None,
            max_relative_disturbance: None,
        }
    }

    /// Builds the terrain, i.e., computes the disturbance of the wind
    pub fn build(&self) -> Result<Terrain, Error> {
        self.validate()?;

        let nx = self.nr_points_x;
        let ny = self.nr_points_y;

        let reference_height = self.reference_height();
        let tapered_heights = self.tapered_relative_heights(reference_height);

        // The terrain is placed in a domain that is at least twice as large in both directions,
        // so that the periodic copies of the terrain are far away.
        let padded_nx = (2 * nx).next_power_of_two();
        let padded_ny = (2 * ny).next_power_of_two();

        let mut spectrum = vec![Complex::default(); padded_nx * padded_ny];

        for j in 0..ny {
            for i in 0..nx {
                spectrum[j * padded_nx + i] = Complex::from_real(tapered_heights[j * nx + i]);
            }
        }

        fft::fft_2d(&mut spectrum, padded_ny, padded_nx).map_err(fft_error)?;

        let wavenumbers = Wavenumbers::new(padded_nx, padded_ny, self.spacing);

        filter_spectrum(&mut spectrum, &wavenumbers, self.smoothing_length);

        // The ground, i.e., the terrain that the disturbance is computed for
        let mut ground_data = spectrum.clone();

        fft::ifft_2d(&mut ground_data, padded_ny, padded_nx).map_err(fft_error)?;

        let mut ground = vec![0.0; nx * ny];

        for j in 0..ny {
            for i in 0..nx {
                ground[j * nx + i] = reference_height + ground_data[j * padded_nx + i].re;
            }
        }

        // The disturbance on each level
        let levels = self.levels(padded_nx.max(padded_ny) as Float * self.spacing);

        let mut disturbance = [
            Vec::with_capacity(levels.len() * nx * ny),
            Vec::with_capacity(levels.len() * nx * ny)
        ];

        for &height in &levels {
            let fields = periodic_disturbance(&spectrum, &wavenumbers, height)?;

            for (basis_index, field) in fields.iter().enumerate() {
                for j in 0..ny {
                    for i in 0..nx {
                        disturbance[basis_index].push(field[j * padded_nx + i]);
                    }
                }
            }
        }

        // The vertical velocity at the ground, for a unit wind along each axis, is the slope of
        // the terrain along that axis.
        let max_terrain_slope = (0..nx * ny).map(|index| {
            disturbance[0][index][2].hypot(disturbance[1][index][2])
        }).fold(0.0, Float::max);

        let disturbance_scale = match self.max_slope {
            Some(max_slope) if max_terrain_slope > max_slope => max_slope / max_terrain_slope,
            _ => 1.0
        };

        Ok(Terrain {
            builder: Arc::new(self.clone()),
            reference_height,
            ground: Arc::new(ground),
            levels,
            disturbance: Arc::new(disturbance),
            max_terrain_slope,
            disturbance_scale,
        })
    }

    fn validate(&self) -> Result<(), Error> {
        if self.nr_points_x < 2 || self.nr_points_y < 2 {
            return Err(Error::invalid_input(
                "the terrain grid must have at least two points in each direction"
            ));
        }

        if self.heights.len() != self.nr_points_x * self.nr_points_y {
            return Err(Error::invalid_input(format!(
                "the terrain has {} heights, but the grid has {} x {} points",
                self.heights.len(), self.nr_points_x, self.nr_points_y
            )));
        }

        if self.heights.iter().any(|height| !height.is_finite()) {
            return Err(Error::invalid_input("the terrain heights must be finite"));
        }

        if !(self.spacing.is_finite() && self.spacing > 0.0) {
            return Err(Error::invalid_input("the terrain grid spacing must be positive"));
        }

        if !(self.x_start.is_finite() && self.y_start.is_finite()) {
            return Err(Error::invalid_input("the start of the terrain grid must be finite"));
        }

        if !(self.x_axis.length().is_finite() && self.x_axis.length() > 0.0) {
            return Err(Error::invalid_input("the x axis of the terrain must not be zero"));
        }

        if !(self.smoothing_length.is_finite() && self.smoothing_length >= 0.0) {
            return Err(Error::invalid_input(
                "the smoothing length of the terrain must be zero or positive"
            ));
        }

        if let Some(width) = self.edge_taper_width {
            if !(width.is_finite() && width >= 0.0) {
                return Err(Error::invalid_input(
                    "the edge taper width of the terrain must be zero or positive"
                ));
            }
        }

        if let Some(max_slope) = self.max_slope {
            if !(max_slope.is_finite() && max_slope > 0.0) {
                return Err(Error::invalid_input("the max slope of the terrain must be positive"));
            }
        }

        if let Some(max_disturbance) = self.max_relative_disturbance {
            if !(max_disturbance.is_finite() && max_disturbance >= 0.0) {
                return Err(Error::invalid_input(
                    "the max relative disturbance of the terrain must be zero or positive"
                ));
            }
        }

        Ok(())
    }

    /// The mean height of the points on the edges of the grid
    fn reference_height(&self) -> Float {
        let nx = self.nr_points_x;
        let ny = self.nr_points_y;

        let mut sum = 0.0;
        let mut count = 0;

        for j in 0..ny {
            for i in 0..nx {
                if i == 0 || j == 0 || i == nx - 1 || j == ny - 1 {
                    sum += self.heights[j * nx + i];
                    count += 1;
                }
            }
        }

        sum / count as Float
    }

    /// The heights relative to the reference height, blended to zero at the edges of the grid
    fn tapered_relative_heights(&self, reference_height: Float) -> Vec<Float> {
        let nx = self.nr_points_x;
        let ny = self.nr_points_y;

        let taper_width = self.edge_taper_width.unwrap_or(
            0.1 * ((nx.min(ny) - 1) as Float * self.spacing)
        );

        let weight = |index: usize, nr_points: usize| -> Float {
            let distance_to_edge = index.min(nr_points - 1 - index) as Float * self.spacing;

            if distance_to_edge >= taper_width {
                1.0
            } else {
                0.5 * (1.0 - (PI * distance_to_edge / taper_width).cos())
            }
        };

        let mut heights = vec![0.0; nx * ny];

        for j in 0..ny {
            for i in 0..nx {
                heights[j * nx + i] = weight(i, nx) * weight(j, ny) *
                    (self.heights[j * nx + i] - reference_height);
            }
        }

        heights
    }

    /// The heights above the ground where the disturbance is computed: zero, and then
    /// geometrically increasing heights up to the size of the padded domain, where the
    /// disturbance from the longest waves has decayed to less than `e^{-2π}` of its value at the
    /// ground.
    fn levels(&self, top_height: Float) -> Vec<Float> {
        let mut levels = vec![0.0];
        let mut height = FIRST_LEVEL_FRACTION * self.spacing;

        loop {
            levels.push(height);

            if height >= top_height {
                break;
            }

            height *= LEVEL_RATIO;
        }

        levels
    }
}

/// Converts an error from the Fourier transforms. The sizes of the padded grid are always powers
/// of two, so this is not expected to happen.
fn fft_error(error: stormath::error::Error) -> Error {
    Error::CustomStringError(format!("Fourier transform of the terrain failed: {}", error))
}

/// The wavenumbers, in radians per unit length, of the padded grid
struct Wavenumbers {
    x: Vec<Float>,
    y: Vec<Float>,
}

impl Wavenumbers {
    fn new(nr_points_x: usize, nr_points_y: usize, spacing: Float) -> Self {
        let to_wavenumber = |frequency: Float| 2.0 * PI * frequency;

        Self {
            x: fft::frequencies(nr_points_x, spacing).into_iter().map(to_wavenumber).collect(),
            y: fft::frequencies(nr_points_y, spacing).into_iter().map(to_wavenumber).collect(),
        }
    }

    /// Whether the index is the Nyquist frequency of a grid with an even number of points
    fn is_nyquist(index: usize, nr_points: usize) -> bool {
        nr_points % 2 == 0 && index == nr_points / 2
    }
}

/// Applies the Gaussian filter to the spectrum of the terrain, and removes the Nyquist
/// frequencies, which have no meaningful derivative. The mean value is kept, as it is part of the
/// ground, although it gives no disturbance.
fn filter_spectrum(spectrum: &mut [Complex], wavenumbers: &Wavenumbers, smoothing_length: Float) {
    let nx = wavenumbers.x.len();
    let ny = wavenumbers.y.len();

    for j in 0..ny {
        for i in 0..nx {
            let index = j * nx + i;

            if Wavenumbers::is_nyquist(i, nx) || Wavenumbers::is_nyquist(j, ny) {
                spectrum[index] = Complex::default();
                continue;
            }

            if smoothing_length > 0.0 {
                let k_squared = wavenumbers.x[i].powi(2) + wavenumbers.y[j].powi(2);

                spectrum[index] *= (-0.5 * k_squared * smoothing_length.powi(2)).exp();
            }
        }
    }
}

/// Computes the disturbance at the given height above the ground, for a unit wind along the x
/// axis (index 0) and the y axis (index 1), on the whole periodic grid, from the spectrum of the
/// terrain. Each value is the disturbance velocity along the x axis, the y axis and the up
/// direction.
fn periodic_disturbance(
    spectrum: &[Complex],
    wavenumbers: &Wavenumbers,
    height: Float
) -> Result<[Vec<[Float; 3]>; 2], Error> {
    let nx = wavenumbers.x.len();
    let ny = wavenumbers.y.len();

    // The velocity fields are real, so two of them are computed with each inverse transform, as
    // the real and imaginary parts of `A + iB`.
    let mut horizontal_x_wind = vec![Complex::default(); nx * ny];
    let mut horizontal_y_wind = vec![Complex::default(); nx * ny];
    let mut vertical = vec![Complex::default(); nx * ny];

    for j in 0..ny {
        for i in 0..nx {
            let index = j * nx + i;

            let kx = wavenumbers.x[i];
            let ky = wavenumbers.y[j];
            let k = kx.hypot(ky);

            if k == 0.0 {
                continue;
            }

            let height_spectrum = spectrum[index] * (-k * height).exp();

            // Horizontal velocities: k (k·U) / |k| ĥ, for U along x (k·U = kx) and y (k·U = ky)
            let u_x_wind = height_spectrum * (kx * kx / k);
            let v_x_wind = height_spectrum * (ky * kx / k);
            let u_y_wind = height_spectrum * (kx * ky / k);
            let v_y_wind = height_spectrum * (ky * ky / k);

            // Vertical velocities: i (k·U) ĥ
            let w_x_wind = Complex::I * height_spectrum * kx;
            let w_y_wind = Complex::I * height_spectrum * ky;

            horizontal_x_wind[index] = u_x_wind + Complex::I * v_x_wind;
            horizontal_y_wind[index] = u_y_wind + Complex::I * v_y_wind;
            vertical[index] = w_x_wind + Complex::I * w_y_wind;
        }
    }

    fft::ifft_2d(&mut horizontal_x_wind, ny, nx).map_err(fft_error)?;
    fft::ifft_2d(&mut horizontal_y_wind, ny, nx).map_err(fft_error)?;
    fft::ifft_2d(&mut vertical, ny, nx).map_err(fft_error)?;

    let x_wind = (0..nx * ny).map(|index| [
        horizontal_x_wind[index].re,
        horizontal_x_wind[index].im,
        vertical[index].re,
    ]).collect();

    let y_wind = (0..nx * ny).map(|index| [
        horizontal_y_wind[index].re,
        horizontal_y_wind[index].im,
        vertical[index].im,
    ]).collect();

    Ok([x_wind, y_wind])
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(try_from = "TerrainBuilder", into = "TerrainBuilder")]
/// **Experimental**: the terrain under the wind, and the disturbance of the wind from it. See the
/// [module documentation](self) for the model.
///
/// The terrain is built from a [`TerrainBuilder`], and is serialized as the builder. The large
/// data is shared between clones.
///
/// The ground is the terrain after the blending at the edges and the smoothing, i.e., the terrain
/// that the disturbance is computed for. Outside the grid, the ground is flat, at the reference
/// height, and there is no disturbance. The disturbance is also zero above the highest level of
/// the vertical grid, where it has decayed to a negligible value.
pub struct Terrain {
    builder: Arc<TerrainBuilder>,
    reference_height: Float,
    ground: Arc<Vec<Float>>,
    levels: Vec<Float>,
    disturbance: Arc<[Vec<[Float; 3]>; 2]>,
    max_terrain_slope: Float,
    disturbance_scale: Float,
}

impl TryFrom<TerrainBuilder> for Terrain {
    type Error = Error;

    fn try_from(builder: TerrainBuilder) -> Result<Self, Error> {
        builder.build()
    }
}

impl From<Terrain> for TerrainBuilder {
    fn from(terrain: Terrain) -> Self {
        (*terrain.builder).clone()
    }
}

impl fmt::Debug for Terrain {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.debug_struct("Terrain")
            .field("nr_points_x", &self.builder.nr_points_x)
            .field("nr_points_y", &self.builder.nr_points_y)
            .field("spacing", &self.builder.spacing)
            .field("reference_height", &self.reference_height)
            .field("nr_levels", &self.levels.len())
            .field("max_terrain_slope", &self.max_terrain_slope)
            .field("disturbance_scale", &self.disturbance_scale)
            .finish()
    }
}

#[derive(Clone, Copy)]
/// The position of a point relative to the terrain grid
struct GridPosition {
    /// The index of the grid cell along the x axis
    i: usize,
    /// The index of the grid cell along the y axis
    j: usize,
    /// The relative position inside the cell along the x axis, from 0 to 1
    fraction_x: Float,
    /// The relative position inside the cell along the y axis, from 0 to 1
    fraction_y: Float,
}

impl Terrain {
    /// The input that the terrain was built from
    pub fn builder(&self) -> &TerrainBuilder {
        &self.builder
    }

    /// The height of the flat terrain outside the grid: the mean height on the edges of the grid
    pub fn reference_height(&self) -> Float {
        self.reference_height
    }

    /// The heights above the ground where the disturbance is computed
    pub fn levels(&self) -> &[Float] {
        &self.levels
    }

    /// The largest slope of the ground
    pub fn max_terrain_slope(&self) -> Float {
        self.max_terrain_slope
    }

    /// The factor that the disturbance is scaled with, from the `max_slope` of the builder. One
    /// when there is no limit, or the terrain is less steep than the limit.
    pub fn disturbance_scale(&self) -> Float {
        self.disturbance_scale
    }

    /// The horizontal axes of the grid, in the world frame, for the given up direction
    pub fn horizontal_axes(&self, up_direction: SpatialVector) -> [SpatialVector; 2] {
        let up = up_direction.normalize();
        let x_axis = self.builder.x_axis.project_on_plane(up).normalize();

        [x_axis, up.cross(x_axis)]
    }

    /// The height of the ground below the location, along the up direction
    pub fn ground_height_at_location(
        &self,
        location: SpatialVector,
        up_direction: SpatialVector
    ) -> Float {
        let [x_axis, y_axis] = self.horizontal_axes(up_direction);

        self.ground_height(location.dot(x_axis), location.dot(y_axis))
    }

    /// The height of the ground at the given coordinates along the axes of the grid
    pub fn ground_height(&self, x: Float, y: Float) -> Float {
        match self.grid_position(x, y) {
            Some(position) => {
                let nx = self.builder.nr_points_x;

                bilinear(&position, |i, j| self.ground[j * nx + i])
            },
            None => self.reference_height
        }
    }

    /// The disturbance at the given coordinates along the axes of the grid and height above the
    /// ground, for a unit wind along the x axis (index 0) and along the y axis (index 1) of the
    /// grid. Each value is the disturbance along the x axis, the y axis and the up direction.
    ///
    /// The `max_slope` scaling is included, but not the `max_relative_disturbance`, as it depends
    /// on the wind.
    pub fn unit_disturbances(&self, x: Float, y: Float, height_above_ground: Float) -> [[Float; 3]; 2] {
        let mut result = [[0.0; 3]; 2];

        let top_height = *self.levels.last().unwrap();

        if height_above_ground > top_height {
            return result;
        }

        let position = match self.grid_position(x, y) {
            Some(position) => position,
            None => return result
        };

        let height = height_above_ground.max(0.0);

        let level_index = binary_search(height, &self.levels).min(self.levels.len() - 2);
        let level_fraction = (height - self.levels[level_index]) /
            (self.levels[level_index + 1] - self.levels[level_index]);

        let nx = self.builder.nr_points_x;
        let ny = self.builder.nr_points_y;

        for (basis_index, field) in self.disturbance.iter().enumerate() {
            for component in 0..3 {
                let value_at_level = |level: usize| bilinear(&position, |i, j| {
                    field[(level * ny + j) * nx + i][component]
                });

                let lower = value_at_level(level_index);
                let upper = value_at_level(level_index + 1);

                result[basis_index][component] = self.disturbance_scale *
                    (lower + level_fraction * (upper - lower));
            }
        }

        result
    }

    /// The disturbance of the wind at the location, for the given background wind, and the
    /// height of the location above the ground. Only the horizontal part of the background wind
    /// is disturbed by the terrain. Both limits of the builder are applied.
    pub fn disturbance_at_location(
        &self,
        location: SpatialVector,
        up_direction: SpatialVector,
        height_above_ground: Float,
        background_velocity: SpatialVector
    ) -> SpatialVector {
        let [x_axis, y_axis] = self.horizontal_axes(up_direction);

        let x = location.dot(x_axis);
        let y = location.dot(y_axis);

        let velocity_x = background_velocity.dot(x_axis);
        let velocity_y = background_velocity.dot(y_axis);

        let [x_wind, y_wind] = self.unit_disturbances(x, y, height_above_ground);

        let local: [Float; 3] = std::array::from_fn(|component| {
            velocity_x * x_wind[component] + velocity_y * y_wind[component]
        });

        let mut disturbance = local[0] * x_axis + local[1] * y_axis +
            local[2] * up_direction.normalize();

        if let Some(max_relative_disturbance) = self.builder.max_relative_disturbance {
            let max_disturbance = max_relative_disturbance * velocity_x.hypot(velocity_y);
            let magnitude = disturbance.length();

            if magnitude > max_disturbance {
                disturbance = disturbance * (max_disturbance / magnitude);
            }
        }

        disturbance
    }

    /// The position of the coordinates in the grid, or `None` if they are outside the grid
    fn grid_position(&self, x: Float, y: Float) -> Option<GridPosition> {
        let nx = self.builder.nr_points_x;
        let ny = self.builder.nr_points_y;

        let index_x = (x - self.builder.x_start) / self.builder.spacing;
        let index_y = (y - self.builder.y_start) / self.builder.spacing;

        let max_index_x = (nx - 1) as Float;
        let max_index_y = (ny - 1) as Float;

        if !(index_x >= 0.0 && index_x <= max_index_x && index_y >= 0.0 && index_y <= max_index_y) {
            return None;
        }

        let i = (index_x.floor() as usize).min(nx - 2);
        let j = (index_y.floor() as usize).min(ny - 2);

        Some(GridPosition {
            i,
            j,
            fraction_x: index_x - i as Float,
            fraction_y: index_y - j as Float,
        })
    }
}

/// Bilinear interpolation in a grid cell, with the values at the points given by a function of
/// the indices
#[inline]
fn bilinear(position: &GridPosition, value: impl Fn(usize, usize) -> Float) -> Float {
    let GridPosition { i, j, fraction_x, fraction_y } = *position;

    let lower = value(i, j) + fraction_x * (value(i + 1, j) - value(i, j));
    let upper = value(i, j + 1) + fraction_x * (value(i + 1, j + 1) - value(i, j + 1));

    lower + fraction_y * (upper - lower)
}

#[cfg(test)]
mod tests;
