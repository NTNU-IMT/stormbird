"""
Copyright (C) 2024, NTNU
Author: Jarle Vinje Kramer <jarlekramer@gmail.com; jarle.a.kramer@ntnu.no>
License: GPL v3.0 (see separate file LICENSE or https://www.gnu.org/licenses/gpl-3.0.html)
"""

from .base_model import StormbirdSetupBaseModel

import math

class SpatialVector(StormbirdSetupBaseModel):
    '''
    Class for defining a spatial vector
    '''
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    
    @classmethod
    def from_dict(cls, dict_in: dict[str, float]) -> "SpatialVector":
        return cls(x = dict_in["x"], y = dict_in["y"], z = dict_in["z"])
        
    @classmethod
    def from_list(cls, list_in: list[float]) -> "SpatialVector":
        return cls(x = list_in[0], y = list_in[1], z = list_in[2])
        
    def as_list(self) -> list[float]:
        return [self.x, self.y, self.z]
        
    def as_tuple(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.z)
        
    def length(self) -> float:
        return math.sqrt(self.x**2 + self.y**2 + self.z**2)
        
    def length_squared(self) -> float:
        return self.x**2 + self.y**2 + self.z**2
        
    def dot(self, rhs: "SpatialVector") -> float:
        return self.x * rhs.x + self.y * rhs.y + self.z * rhs.z
        
    def cross(self, rhs: "SpatialVector") -> "SpatialVector":
        x = self.y * rhs.z - self.z * rhs.y
        y = self.z * rhs.x - self.x * rhs.z
        z = self.x * rhs.y - self.y * rhs.x
        
        return SpatialVector(x = x, y = y, z = z)
        
    def __imul__(self, scalar: float) -> "SpatialVector":
        if isinstance(scalar, float):
            self.x *= scalar
            self.y *= scalar
            self.z *= scalar
            
            return self
        else:
            return NotImplemented
            
    def __mul__(self, scalar: float) -> "SpatialVector":
            if isinstance(scalar, float):
                return SpatialVector(
                    x = self.x * scalar,
                    y = self.y * scalar,
                    z = self.z * scalar
                )
            else:
                return NotImplemented
                
    def __add__(self, other: "SpatialVector") -> "SpatialVector":
        return SpatialVector(
            x = self.x + other.x,
            y = self.y + other.y,
            z = self.z + other.z
        )
            
    def __sub__(self, other: "SpatialVector") -> "SpatialVector":
        return SpatialVector(
            x = self.x - other.x,
            y = self.y - other.y,
            z = self.z - other.z
        )
            
    def normalize(self) -> "SpatialVector":
        length = self.length()
        
        return SpatialVector(
            x = self.x / length,
            y = self.y / length,
            z = self.z / length
        )
        
    def absolute_angle_between(self, rhs: "SpatialVector") -> float:
        self_len_sq = self.length_squared()
        rhs_len_sq = rhs.length_squared()

        if self_len_sq == 0.0 or rhs_len_sq == 0.0:
            return 0.0

        cosine_value = self.dot(rhs) / math.sqrt(self_len_sq * rhs_len_sq)

        clipped_cosine_value = min(max(cosine_value, (-1.0)), 1.0)

        return math.acos(clipped_cosine_value)
        
    def signed_angle_between(self, rhs: "SpatialVector", axis: "SpatialVector") -> float:
        triple_product = self.dot(rhs.cross(axis))

        absolute_angle = self.absolute_angle_between(rhs)

        if triple_product > 0.0:
            return absolute_angle
        else:
            return -absolute_angle

    def signed_angle_around_axis(self, rhs: "SpatialVector", axis: "SpatialVector") -> float:
        '''
        The signed angle from this vector to `rhs` around the axis, i.e., the angle between the two
        vectors after both are projected onto the plane normal to the axis, as
        `SpatialVector::signed_angle_around_axis` in Stormath. The components along the axis do
        not affect the result, in contrast to `signed_angle_between`.

        The sign follows the right-hand rule around the axis, and the result is in (-pi, pi]. The
        axis does not need to be normalized. Zero is returned if the axis or one of the projected
        vectors is zero.
        '''
        if axis.length_squared() == 0.0:
            return 0.0

        axis = axis.normalize()

        sine_part = axis.dot(self.cross(rhs))
        cosine_part = self.dot(rhs) - self.dot(axis) * rhs.dot(axis)

        if sine_part == 0.0 and cosine_part == 0.0:
            return 0.0

        return math.atan2(sine_part, cosine_part)
            
    def rotate_around_axis(self, angle: float, axis: "SpatialVector") -> "SpatialVector":
        axis_normalized = axis.normalize()

        cos_angle = math.cos(angle)
        sin_angle = math.sin(angle)

        term1 = self * cos_angle
        term2 = axis_normalized.cross(self) * sin_angle
        term3 = axis_normalized * axis_normalized.dot(self) * (1.0 - cos_angle)

        return term1 + term2 + term3
