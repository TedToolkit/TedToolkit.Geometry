// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from smgu_FrenetFromDerivatives in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The local differential geometry of a curve with a nonzero first derivative.</summary>
/// <param name="Position">The evaluated point.</param>
/// <param name="Tangent">The unit tangent along increasing parameter.</param>
/// <param name="Speed">The length of the first parametric derivative.</param>
/// <param name="CurvatureVector">The derivative of the unit tangent with respect to arc length.</param>
/// <param name="Torsion">The signed torsion when the binormal and third derivative are available.</param>
public readonly record struct FrenetFrame3d(
    Point3d Position, Vector3d Tangent, double Speed, Vector3d CurvatureVector, double? Torsion)
{
    /// <summary>The nonnegative magnitude of the curvature vector.</summary>
    public double Curvature => CurvatureVector.Length;

    /// <summary>The unit principal normal, or null when the curvature is zero.</summary>
    public Vector3d? Normal => CurvatureVector.TryNormalizeDirection(out var unit) ? unit : null;

    /// <summary>The cross product of the tangent and principal normal, when defined.</summary>
    public Vector3d? Binormal => Normal is { } normal ? Tangent.Cross(normal) : null;

    /// <summary>The binormal scaled by signed torsion, when both are defined.</summary>
    public Vector3d? TorsionVector => Torsion is { } torsion && Binormal is { } binormal ? binormal.Scale(torsion) : null;
}
