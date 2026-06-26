#pragma once

// Copyright (c) 2026, Parasol Lab at the University of Illinois
// Urbana-Champaign
// SPDX-License-Identifier: Apache-2.0
//
// CoMotion addition notice:
// This file was added by Parasol Lab at the University of Illinois
// Urbana-Champaign in 2026 to provide sphere-cylinder collision support.

#include <algorithm>
#include <cmath>

#include <vamp/collision/math.hh>
#include <vamp/collision/shapes.hh>

namespace vamp::collision
{
    template <typename DataT>
    inline constexpr auto sphere_cylinder_abs(const DataT &v) noexcept -> DataT
    {
        return v.abs();
    }

    template <>
    inline constexpr auto sphere_cylinder_abs<float>(const float &v) noexcept -> float
    {
        return std::abs(v);
    }

    template <typename DataT>
    inline constexpr auto sphere_cylinder_max_zero(const DataT &v) noexcept -> DataT
    {
        return v.max(0.F);
    }

    template <>
    inline constexpr auto sphere_cylinder_max_zero<float>(const float &v) noexcept -> float
    {
        return std::max(v, 0.F);
    }

    template <typename DataT>
    inline constexpr auto sphere_cylinder(
        const Cylinder<DataT> &c,
        const DataT &x,
        const DataT &y,
        const DataT &z,
        const DataT &r) noexcept -> DataT
    {
        const auto center_scale = static_cast<DataT>(0.5F);
        const auto center_x = c.x1 + c.xv * center_scale;
        const auto center_y = c.y1 + c.yv * center_scale;
        const auto center_z = c.z1 + c.zv * center_scale;

        const auto dx = x - center_x;
        const auto dy = y - center_y;
        const auto dz = z - center_z;

        const auto len_sq = dot_3(c.xv, c.yv, c.zv, c.xv, c.yv, c.zv);
        const auto len = sqrt(len_sq);

        const auto dot_axis = dot_3(dx, dy, dz, c.xv, c.yv, c.zv);
        const auto axial = dot_axis / len;
        const auto cross_x = dy * c.zv - dz * c.yv;
        const auto cross_y = dz * c.xv - dx * c.zv;
        const auto cross_z = dx * c.yv - dy * c.xv;
        const auto radial_sq = sphere_cylinder_max_zero(
            dot_3(cross_x, cross_y, cross_z, cross_x, cross_y, cross_z) / len_sq);
        const auto radial = sqrt(radial_sq);

        const auto half_length = len * center_scale;
        const auto axial_excess =
            sphere_cylinder_max_zero(sphere_cylinder_abs(axial) - half_length);
        const auto radial_excess = sphere_cylinder_max_zero(radial - c.r);

        return (axial_excess * axial_excess) + (radial_excess * radial_excess) - (r * r);
    }

    template <typename DataT>
    inline constexpr auto sphere_cylinder(const Cylinder<DataT> &c, const Sphere<DataT> &s) noexcept -> DataT
    {
        return sphere_cylinder(c, s.x, s.y, s.z, s.r);
    }
}  // namespace vamp::collision
