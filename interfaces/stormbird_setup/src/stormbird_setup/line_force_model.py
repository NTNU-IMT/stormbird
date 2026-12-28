"""
Copyright (C) 2024, NTNU
Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)
"""

from .base_model import StormbirdSetupBaseModel
from .spatial_vector import SpatialVector
from .section_models import (
    SectionModel,
    RotatingCylinder,
    EffectiveWindSensor,
    DynamicStallModelBuilder
)

from .circulation_corrections import CirculationCorrectionBuilder

from .input_power import InputPowerModel

from enum import Enum
from pydantic import Field, model_validator
from typing import Iterator

class RotationType(Enum):
    '''
    The order in which the rotation angles around the x, y and z axes are applied, as rotations
    around the fixed axes. XYZ is the same as yaw, pitch and roll around the rotated axes.
    '''
    XYZ = "XYZ"
    XZY = "XZY"
    YXZ = "YXZ"
    YZX = "YZX"
    ZXY = "ZXY"
    ZYX = "ZYX"

class ForceCorrection(StormbirdSetupBaseModel):
    '''
    Empirical corrections of the forces on a wing. All corrections are zero by default.

    The lift-induced drag correction adds a drag coefficient equal to the factor times the square
    of the lift coefficient on each line element, computed from the total lift force. A positive
    value increases the drag, while a negative value decreases it.
    '''
    lift_induced_drag_correction: float = 0.0

class AddedMass(StormbirdSetupBaseModel):
    '''
    Strip theory model of the added mass forces on a wing. The coefficients are relative to the
    added mass of a flat plate accelerating normal to its chord, density * pi * chord^2 / 4 per
    span length. Typical values are:

    - Thin foil: normal_coefficient = 1.0, chordwise_coefficient = 0.0
    - Thick foil: normal_coefficient = 1.0, chordwise_coefficient = (thickness / chord)^2
    - Circular cylinder (rotor sail): normal_coefficient = 1.0, chordwise_coefficient = 1.0

    Both coefficients are zero by default, which means that the model is not used.
    '''
    normal_coefficient: float = 0.0
    chordwise_coefficient: float = 0.0

class GyroscopicMoment(StormbirdSetupBaseModel):
    '''
    Model of the gyroscopic moment from a rotor sail. The moment of inertia is the total moment of
    inertia of the rotor about its axis of rotation, in kg m^2. Only used together with the
    rotating cylinder section model. Zero by default, which means that the model is not used.
    '''
    moment_of_inertia: float = 0.0

class WingRotationAxis(StormbirdSetupBaseModel):
    '''
    The axis that a wing is rotated around by its local wing angle, given in the same coordinates
    as the section points of the wing, i.e., before any wing angle or motion is applied. The
    positive direction of the wing angle follows the right-hand rule around the direction.

    The direction does not need to have unit length, but can not be zero. An axis that is far from
    the wing is allowed, but means that the wing is moved by the wing angle.
    '''
    point: SpatialVector
    direction: SpatialVector

    @model_validator(mode='after')
    def check_direction(self) -> "WingRotationAxis":
        '''The direction must have a non-zero length'''
        if not self.direction.length() > 0.0:
            raise ValueError("The direction of the wing rotation axis must have a non-zero length")

        return self

class WingBuilder(StormbirdSetupBaseModel):
    '''
    Class for defining a wing model builder.

    The optional `rotation_axis` is the axis that the local wing angle rotates the wing around.
    The default, when it is not given, is the axis through the first section point, along the
    direction from the first to the second section point, i.e., the span axis of a straight wing.
    '''
    section_points: list[SpatialVector]
    chord_vectors: list[SpatialVector]
    section_model: SectionModel
    line_segment_is_virtual: list[bool] | None = None
    non_zero_circulation_at_ends: tuple[bool, bool] = (False, False)
    nr_sections: int | None = Field(default=None, ge=1)
    input_power_model: InputPowerModel = InputPowerModel()
    internal_compartment_boundaries: list[float] | None = None
    force_correction: ForceCorrection | None = None
    added_mass: AddedMass | None = None
    gyroscopic_moment: GyroscopicMoment | None = None
    dynamic_stall: DynamicStallModelBuilder | None = None
    rotation_axis: WingRotationAxis | None = None

    @model_validator(mode='after')
    def check_dynamic_stall(self) -> "WingBuilder":
        '''
        The parameters for the stall in the dynamic stall model modify the stall in the foil model,
        and are therefore only allowed together with section models that build on the foil model.
        The internal state time constant can be used for all section models.
        '''
        if (
            self.dynamic_stall is not None and
            self.dynamic_stall.has_foil_parameters() and
            isinstance(self.section_model.model, (RotatingCylinder, EffectiveWindSensor))
        ):
            raise ValueError(
                "The parameters for the stall in the dynamic stall model, i.e., "
                "pressure_time_constant, separation_time_constant, vortex_time_constant and "
                "vortex_passage_time, are only used together with section models that build on the "
                "foil model, i.e., Foil, MultiElementFoil and ActiveAirFlowFoil. Only the "
                "internal_state_time_constant can be set for other section models."
            )

        return self

    @model_validator(mode='after')
    def check_gyroscopic_moment(self) -> "WingBuilder":
        '''
        The gyroscopic moment uses the internal state of the wing as the rotational speed of the
        rotor, and is therefore only allowed together with the rotating cylinder section model.
        '''
        if (
            self.gyroscopic_moment is not None and
            self.gyroscopic_moment.moment_of_inertia != 0.0 and
            not isinstance(self.section_model.model, RotatingCylinder)
        ):
            raise ValueError(
                "The gyroscopic moment model is only used together with the rotating cylinder "
                "section model"
            )

        return self

    @model_validator(mode='after')
    def check_internal_compartments(self) -> "WingBuilder":
        '''
        The internal compartments divide the internal volume of the wing into sealed compartments,
        defined by the non-dimensional span locations of their boundaries, including the ends of
        the wing at -0.5 and 0.5. More than one compartment is only allowed for section models with
        an internal flow model.
        '''
        boundaries = self.internal_compartment_boundaries

        if boundaries is None:
            return self

        if len(boundaries) < 2:
            raise ValueError(
                "The internal compartment boundaries must at least contain the two ends of the wing"
            )

        if abs(boundaries[0] + 0.5) > 1e-12 or abs(boundaries[-1] - 0.5) > 1e-12:
            raise ValueError("The internal compartment boundaries must start at -0.5 and end at 0.5")

        if any(b <= a for a, b in zip(boundaries[:-1], boundaries[1:])):
            raise ValueError("The internal compartment boundaries must be strictly increasing")

        if len(boundaries) > 2 and not self.section_model.uses_internal_compartments():
            raise ValueError(
                "Internal compartments are only used by section models with an internal flow "
                "model, i.e., an active air flow foil with the PowerToInternalFlow or "
                "FanSpeedToInternalFlow conversion"
            )

        return self

    def real_line_segments(self) -> Iterator[int]:
        '''
        The indices of the line segments that are not virtual. Line segment `i` goes from section
        point `i` to section point `i + 1`. Virtual segments represent things like end plates, and
        are not a part of the wing itself, so they are left out of the span and the projected area.
        '''
        for i in range(len(self.section_points) - 1):
            if self.line_segment_is_virtual is None or not self.line_segment_is_virtual[i]:
                yield i

    def span(self) -> float:
        '''
        The span of the wing, which is the length of the line that the section points define.
        Virtual line segments are not included.
        '''
        return sum(
            (self.section_points[i + 1] - self.section_points[i]).length()
            for i in self.real_line_segments()
        )

    def projected_area(self) -> float:
        '''
        The projected area of the wing, which is the chord length integrated over the span. Virtual
        line segments are not included. The chord length is assumed to vary linearly between two
        section points, so each line segment contributes its own length multiplied with the average
        of the chord lengths at its two ends.
        '''
        total = 0.0

        for i in self.real_line_segments():
            segment_length = (self.section_points[i + 1] - self.section_points[i]).length()
            mean_chord = 0.5 * (
                self.chord_vectors[i].length() + self.chord_vectors[i + 1].length()
            )

            total += segment_length * mean_chord

        return total
    
class ForceCalculationSettings(StormbirdSetupBaseModel):
    include_viscous_lift_in_the_circulation: bool = False

class LineForceModelBuilder(StormbirdSetupBaseModel):
    '''
    Interface to the line force model builder
    '''
    wing_builders: list[WingBuilder] = []
    nr_sections: int = Field(default=32, ge=1)
    density: float = 1.225
    local_wing_angles: list[float] = []
    internal_states: list[float] | None = None
    """
    Initial internal state for each wing, as a constant value along the span. The meaning depends
    on the section model, e.g., the flap angle for multi-element foils, the revolutions per second
    for rotor sails, or the wing internal state of an active air flow foil. None means that all
    wings start with the default internal state of zero.

    The values are kept until they are changed, e.g., by a controller. This makes it possible to
    run simulations with a fixed internal state without a controller, for instance in actuator line
    simulations. Requires Stormbird 0.13.1 or later. The field is not written to the JSON input when
    it is None, so the builder can still be used with older versions when it is not set.
    """
    rotation: SpatialVector = SpatialVector()
    translation: SpatialVector = SpatialVector()
    rotation_type: RotationType = RotationType.XYZ
    circulation_correction: CirculationCorrectionBuilder = CirculationCorrectionBuilder()
    force_calculation_settings: ForceCalculationSettings = ForceCalculationSettings()

    @model_validator(mode='after')
    def check_internal_states(self) -> "LineForceModelBuilder":
        '''
        The number of internal states must match the number of wings, if they are given. The check
        is only done when the internal states are set, as wings are often added after the builder
        is created.
        '''
        if self.internal_states is not None and len(self.internal_states) != len(self.wing_builders):
            raise ValueError(
                f"The number of internal states ({len(self.internal_states)}) does not match the "
                f"number of wings ({len(self.wing_builders)})"
            )

        return self

    def add_wing_builder(self, wing_builder: WingBuilder) -> None:
        self.wing_builders.append(wing_builder)
        self.local_wing_angles.append(0.0)

        if self.internal_states is not None:
            self.internal_states.append(0.0)

    def has_dynamic_stall(self) -> bool:
        '''Returns true if any of the wings have a dynamic stall model'''
        return any(wing_builder.dynamic_stall is not None for wing_builder in self.wing_builders)

    def spans(self) -> list[float]:
        '''The span of each wing, see `WingBuilder.span`'''
        return [wing_builder.span() for wing_builder in self.wing_builders]

    def projected_areas(self) -> list[float]:
        '''The projected area of each wing, see `WingBuilder.projected_area`'''
        return [wing_builder.projected_area() for wing_builder in self.wing_builders]

    def mean_chord_length(self) -> float:
        '''
        The mean chord length of all the wings, i.e., the total projected area divided by the total
        span, see `WingBuilder.projected_area` and `WingBuilder.span`
        '''
        total_span = sum(self.spans())

        if total_span <= 0.0:
            raise ValueError("The mean chord length requires wings with a span larger than zero")

        return sum(self.projected_areas()) / total_span

    def minimum_distance_between_wings(self) -> float | None:
        '''
        The smallest distance between the line segments of two different wings, from the section
        points, or `None` if there are less than two wings. The local wing angles are not included,
        as the line segments are the span lines of the wings before they are rotated.
        '''
        if len(self.wing_builders) < 2:
            return None

        segments = [
            [
                (wing.section_points[i], wing.section_points[i + 1])
                for i in range(len(wing.section_points) - 1)
            ]
            for wing in self.wing_builders
        ]

        return min(
            _distance_between_segments(segment_a, segment_b)
            for index_a, segments_a in enumerate(segments)
            for segments_b in segments[index_a + 1:]
            for segment_a in segments_a
            for segment_b in segments_b
        )


def _distance_between_segments(
    segment_a: tuple[SpatialVector, SpatialVector],
    segment_b: tuple[SpatialVector, SpatialVector]
) -> float:
    '''
    The smallest distance between two line segments, from the closest points on the segments, see
    Ericson (2005), Real-Time Collision Detection, section 5.1.9.
    '''
    p1, q1 = segment_a
    p2, q2 = segment_b

    d1 = q1 - p1
    d2 = q2 - p2
    r = p1 - p2

    a = d1.dot(d1)
    e = d2.dot(d2)
    f = d2.dot(r)

    def clamp(value: float) -> float:
        return min(max(value, 0.0), 1.0)

    if a == 0.0 and e == 0.0:
        return r.length()

    if a == 0.0:
        s = 0.0
        t = clamp(f / e)
    else:
        c = d1.dot(r)

        if e == 0.0:
            t = 0.0
            s = clamp(-c / a)
        else:
            b = d1.dot(d2)
            denominator = a * e - b * b

            # Parallel segments: any s, here the start of the first segment
            s = clamp((b * f - c * e) / denominator) if denominator > 0.0 else 0.0
            t = (b * s + f) / e

            if t < 0.0:
                t = 0.0
                s = clamp(-c / a)
            elif t > 1.0:
                t = 1.0
                s = clamp((b - c) / a)

    closest_a = p1 + d1 * s
    closest_b = p2 + d2 * t

    return (closest_a - closest_b).length()
