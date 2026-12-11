// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/cone/p2.rs::Cone::lean_cylinder and error/surface.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Why a bounded cylindrical spline could not take a linear radial draft.</summary>
public enum CylinderLeanFailure
{
    /// <summary>The chart or stated radius does not define the given cylinder.</summary>
    NotACylinder,
    /// <summary>The slope, neutral height, computed radius or displaced controls exceed the finite range.</summary>
    LeanNotFinite,
    /// <summary>The radius reaches the axis within the control net's height span.</summary>
    ConeClosesWithinSpan,
    /// <summary>The displaced spline does not certify against the requested cone over its whole chart.</summary>
    NetNotCertified,
}

public sealed partial class BSplineSurface
{
    /// <summary>Leans a cylindrical spline by scaling each column's radial displacement at its own axial height.</summary>
    /// <param name="cylinder">The cylinder supplying the axis, reference origin and neutral radius.</param>
    /// <param name="slope">The signed radial change per unit of axial height.</param>
    /// <param name="neutralHeight">The height above the cylinder's frame origin where the radius stays fixed.</param>
    /// <param name="leaned">The certified spline with the original degrees, weights, knots and UV domain on success.</param>
    /// <param name="failure">The reason the lean was refused, or null on success.</param>
    /// <returns>True when the whole control net supplies the requested radial law.</returns>
    public bool TryLeanCylinder(CylinderSurface3d cylinder, double slope, double neutralHeight,
        [NotNullWhen(true)] out BSplineSurface? leaned, out CylinderLeanFailure? failure)
    {
        ArgumentNullException.ThrowIfNull(cylinder);
        leaned = null;
        if (!(cylinder.Radius > Line3d.EffectiveZero) || !LiesOnAnalyticSupport(cylinder))
        {
            failure = CylinderLeanFailure.NotACylinder;
            return false;
        }
        if (!double.IsFinite(slope) || !double.IsFinite(neutralHeight))
        {
            failure = CylinderLeanFailure.LeanNotFinite;
            return false;
        }
        var frame = cylinder.Frame;
        var axis = frame.ZAxis;
        var points = new Point3d[_controlPoints.Length];
        var anchor = frame;
        var anchorRadius = cylinder.Radius;
        for (var i = 0; i < points.Length; i++)
        {
            var delta = _controlPoints[i].OffsetFrom(frame.Origin);
            var height = delta.Dot(axis);
            var radius = cylinder.Radius + slope * (height - neutralHeight);
            if (!double.IsFinite(radius))
            {
                failure = CylinderLeanFailure.LeanNotFinite;
                return false;
            }
            if (radius <= Line3d.EffectiveZero)
            {
                failure = CylinderLeanFailure.ConeClosesWithinSpan;
                return false;
            }
            var center = frame.Origin.Along(axis, height);
            var radial = delta.Subtract(axis.Scale(height));
            points[i] = center.Along(radial, radius / cylinder.Radius);
            if (!points[i].IsFinite)
            {
                failure = CylinderLeanFailure.LeanNotFinite;
                return false;
            }
            // A positive radius is known here even if the extended cone crosses the original frame origin.
            if (i == 0)
            {
                if (!Frame3d.TryReadOrthonormalAxes(center, frame.XAxis, frame.YAxis, out anchor))
                {
                    failure = CylinderLeanFailure.LeanNotFinite;
                    return false;
                }
                anchorRadius = radius;
            }
        }
        var result = CreateUnclamped(DegreeU, DegreeV, points, _knotsU, _knotsV, _weights);
        if (!result.LiesOnCone(anchor, anchorRadius, slope))
        {
            failure = CylinderLeanFailure.NetNotCertified;
            return false;
        }
        leaned = result;
        failure = null;
        return true;
    }
}
