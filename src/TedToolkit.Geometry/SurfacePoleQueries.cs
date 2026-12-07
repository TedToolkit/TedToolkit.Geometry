// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts analytic SurfaceEval::collapse from eval/surface.rs and eval/collapse.rs.

namespace TedToolkit.Geometry;

/// <summary>Classifies collapsed parameter directions of analytic surfaces.</summary>
public static class SurfacePoleQueries
{
    private const double UnitRoundoff = 1d / (1L << 53);

    /// <summary>Classifies the two isocurves through a point of an analytic surface.</summary>
    /// <param name="surface">A plane, circular cylinder, cone, sphere, or ring torus.</param>
    /// <param name="parameters">The coordinates in the surface's own chart.</param>
    /// <param name="directions">The collapsed directions on success.</param>
    /// <param name="reach">The finite nonnegative diameter in model units allowed at a pole. Zero tests collapse to rounding.</param>
    /// <returns>True if the supplied surface and query admit a classification.</returns>
    /// <remarks>A direction whose circles never exceed the reach is classified using rounding alone. A cone's
    /// circular sections are tested against the supplied reach across its full analytic chart.</remarks>
    public static bool TryClassifyAnalyticPoles(this ISurface3d surface, Point2d parameters,
        out SurfaceSingularDirections directions, double reach = 0)
    {
        ArgumentNullException.ThrowIfNull(surface);
        directions = default;
        if (!ValidQuery(parameters, reach))
            return false;

        return surface switch
        {
            PlanarSurface3d => true,
            CylinderSurface3d cylinder => ClassifyCylinder(cylinder.Radius, reach, out directions),
            ConeSurface3d cone => ClassifyCone(cone.RadiusAtOrigin, cone.Slope, parameters.Y, reach, out directions),
            SphereSurface3d sphere => ClassifySphere(sphere.Radius, parameters.Y, reach, out directions),
            TorusSurface3d torus => ClassifyTorus(torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians,
                parameters.Y, reach, out directions),
            _ => false,
        };
    }

    /// <summary>Classifies the two isocurves in the analytic chart of a B-rep surface label.</summary>
    /// <param name="label">A circular cylinder, cone, sphere, or torus label.</param>
    /// <param name="parameters">The coordinates in the label's analytic chart. A face's spline chart can differ.</param>
    /// <param name="directions">The collapsed directions on success.</param>
    /// <param name="reach">The finite nonnegative diameter in model units allowed at a pole. Zero tests collapse to rounding.</param>
    /// <returns>True if the supplied label and query admit a classification.</returns>
    public static bool TryClassifyAnalyticPoles(this IBrepFaceLabel label, Point2d parameters,
        out SurfaceSingularDirections directions, double reach = 0)
    {
        ArgumentNullException.ThrowIfNull(label);
        directions = default;
        if (!ValidQuery(parameters, reach))
            return false;

        return label switch
        {
            CylinderFaceLabel cylinder when cylinder.Radius >= 0 => ClassifyCylinder(cylinder.Radius, reach, out directions),
            ConeFaceLabel cone when cone.RadiusAtOrigin >= 0 && Math.Abs(cone.HalfAngleRadians) < Math.PI / 2 =>
                ClassifyCone(cone.RadiusAtOrigin, Math.Tan(cone.HalfAngleRadians), parameters.Y, reach, out directions),
            SphereFaceLabel sphere when sphere.Radius >= 0 => ClassifySphere(sphere.Radius, parameters.Y, reach, out directions),
            TorusFaceLabel torus when torus.MajorRadius >= 0 && torus.MinorRadius >= 0 =>
                ClassifyTorus(torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians, parameters.Y, reach, out directions),
            _ => false,
        };
    }

    private static bool ValidQuery(Point2d parameters, double reach) =>
        parameters.IsFinite && double.IsFinite(reach) && reach >= 0;

    private static bool ClassifyCylinder(double radius, double reach, out SurfaceSingularDirections directions) =>
        ClassifyRadii(radius, 0, LimitedReach(radius, reach), null, 0, out directions);

    private static bool ClassifyCone(double radius, double slope, double v, double reach, out SurfaceSingularDirections directions)
    {
        var change = v * slope;
        return ClassifyRadii(radius + change, CertifiedGeometry.Gamma(2) * (radius + Math.Abs(change)), reach, null, 0, out directions);
    }

    private static bool ClassifySphere(double radius, double v, double reach, out SurfaceSingularDirections directions)
    {
        var roundoff = radius * (CertifiedGeometry.Gamma(3) + 2 * UnitRoundoff * Math.Abs(v));
        var limited = LimitedReach(radius, reach);
        return ClassifyRadii(radius * Math.Cos(v), roundoff, limited, radius, limited, out directions);
    }

    private static bool ClassifyTorus(double major, double minor, double phase, double v, double reach,
        out SurfaceSingularDirections directions)
    {
        var angle = v + phase;
        var widest = major + minor;
        var roundoff = CertifiedGeometry.Gamma(4) * widest + minor * 2 * UnitRoundoff * Math.Abs(angle);
        return ClassifyRadii(major + minor * Math.Cos(angle), roundoff, LimitedReach(widest, reach),
            minor, LimitedReach(minor, reach), out directions);
    }

    private static bool ClassifyRadii(double radiusU, double roundoffU, double reachU, double? radiusV, double reachV,
        out SurfaceSingularDirections directions)
    {
        directions = default;
        if (!double.IsFinite(radiusU) || !double.IsFinite(roundoffU) || radiusV is { } other && !double.IsFinite(other))
            return false;
        if (CircleIsCollapsed(radiusU, roundoffU, reachU))
            directions |= SurfaceSingularDirections.U;
        if (radiusV is { } alongV && CircleIsCollapsed(alongV, 0, reachV))
            directions |= SurfaceSingularDirections.V;
        return true;
    }

    private static double LimitedReach(double widest, double reach) => 2 * widest > reach ? reach : 0;

    internal static bool CircleIsCollapsed(double radius, double roundoff, double reach, double scale = 1)
    {
        if (!double.IsFinite(radius) || !double.IsFinite(roundoff))
            throw new ArithmeticException("A pole radius is not finite.");
        var size = Math.Abs(radius);
        return size <= roundoff || (reach > 0 && 2 * (scale * (size + roundoff)) <= reach);
    }
}

