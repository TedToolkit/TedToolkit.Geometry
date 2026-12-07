// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded two-view extrusion in intersect/views.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Reconstructs spatial spline curves by matching two directional projections.</summary>
    /// <param name="first">The first curve, with finite controls and an optional set of positive weights.</param>
    /// <param name="firstDirection">The first projection direction. Its length must be at least 1e-12.</param>
    /// <param name="second">The second curve, with finite controls and an optional set of positive weights.</param>
    /// <param name="secondDirection">The second projection direction. Its length must be at least 1e-12.</param>
    /// <param name="tolerance">The finite positive model-space bound used to fit the intersection to the two extrusions.</param>
    /// <returns>The positive-length spline sections, or an empty array if no such section is found.</returns>
    /// <remarks>The input curves can be spatial. Translating the input along its projection direction preserves its
    /// projection. The sine of the angle between the two directions must be at least the radian value of 0.0001 degrees.</remarks>
    /// <exception cref="ArgumentNullException">Either curve is null.</exception>
    /// <exception cref="ArgumentException">A direction is invalid, the directions are parallel within the angle threshold,
    /// a curve has a full interior knot break, or the combined control bounds cannot define a finite sweep.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The extruded control net or an intersection cannot be represented at the requested precision.</exception>
    public static BSplineCurve[] ReconstructFromProjections(BSplineCurve first, Vector3d firstDirection,
        BSplineCurve second, Vector3d secondDirection, double tolerance = 5e-6)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSectionTolerance(tolerance);
        var a = UnitProjectionDirection(firstDirection, nameof(firstDirection));
        var b = UnitProjectionDirection(secondDirection, nameof(secondDirection));
        var sine = a.Cross(b).Length;
        const double angularZero = 1e-4 * (Math.PI / 180);
        if (sine < angularZero)
            throw new ArgumentException("The two projection directions must be distinct.", nameof(secondDirection));

        var bounds = new Bounds3d(first.ControlPoints[0]);
        foreach (var point in first.ControlPoints)
            bounds = bounds.Include(point);
        foreach (var point in second.ControlPoints)
            bounds = bounds.Include(point);

        // Projecting the difference of any two generating points normal to the other
        // direction gives |travel| sin(angle) <= the diagonal of the combined control box.
        var diagonal = bounds.Size.Length;
        var reach = 2 * (diagonal / sine);
        if (!(reach > 0 && double.IsFinite(2 * reach)))
            throw new ArgumentException("The combined control bounds must give a finite nonzero extrusion interval.");

        var range = new ParameterInterval(-reach, reach);
        var sheetA = BSplineSurface.CreateParameterizedExtrusion(first, a, range);
        var sheetB = BSplineSurface.CreateParameterizedExtrusion(second, b, range);
        var sections = IntersectSplines(sheetA, new(first.DomainStart, -reach, first.DomainEnd, reach),
            sheetB, new(second.DomainStart, -reach, second.DomainEnd, reach), tolerance).Curves;
        var curves = new BSplineCurve[sections.Length];
        for (var i = 0; i < sections.Length; i++)
            curves[i] = sections[i].Curve;
        return curves;
    }

    private static Vector3d UnitProjectionDirection(Vector3d direction, string name)
    {
        if (!direction.TryGetLengthAndDirection(out var length, out var unit) || length < 1e-12)
            throw new ArgumentException("The projection direction must be finite and have length of at least 1e-12.", name);
        return unit;
    }
}
