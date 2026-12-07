// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's weld bead arc and its rational control row. See NOTICE.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Constructs and evaluates the exact circular cross-section of a weld bead.</summary>
public static partial class WeldBeadGeometry
{
    /// <summary>Gets the radius and positive sweep of a circular arc over a chord at a signed sagitta.</summary>
    /// <param name="chord">The positive distance between the arc's endpoints.</param>
    /// <param name="sagitta">The nonzero signed height of the arc above the chord.</param>
    /// <param name="radius">The circle radius on success.</param>
    /// <param name="sweepRadians">The arc's positive central angle on success.</param>
    /// <returns>True when both dimensions are finite and a circular arc exists.</returns>
    public static bool TryGetArcDimensions(double chord, double sagitta, out double radius, out double sweepRadians)
    {
        radius = sweepRadians = 0;
        var height = Math.Abs(sagitta);
        if (!(double.IsFinite(chord) && chord > 0 && double.IsFinite(height) && height > 0))
            return false;
        var measured = (chord * chord / 4 + height * height) / (2 * height);
        var sweep = 4 * Math.Atan(2 * height / chord);
        if (!double.IsFinite(measured) || !double.IsFinite(sweep))
            return false;
        radius = measured;
        sweepRadians = sweep;
        return true;
    }

    /// <summary>Constructs the bead's circular arc between its two toes.</summary>
    /// <param name="first">The first toe point on the chord.</param>
    /// <param name="second">The second toe point on the chord.</param>
    /// <param name="along">The joint's direction, normal to the transverse section.</param>
    /// <param name="outward">A vector pointing into the positive sagitta side.</param>
    /// <param name="sagitta">The signed height of the arc above the chord.</param>
    /// <param name="arc">The circular arc, with its start angle at zero, on success.</param>
    /// <returns>True when the feet, joint direction and sagitta define a finite spatial arc.</returns>
    public static bool TryCreateArc(Point3d first, Point3d second, Vector3d along, Vector3d outward, double sagitta,
        out CircularArc3d arc)
    {
        arc = default;
        var chord = second.OffsetFrom(first);
        if (!TryGetArcDimensions(chord.Length, sagitta, out var radius, out var sweep) ||
            !chord.TryUnitize(out var across) || !along.TryUnitize(out var normal))
            return false;
        var side = outward.Subtract(across.Scale(outward.Dot(across))).Subtract(normal.Scale(outward.Dot(normal)));
        if (!side.TryUnitize(out var convex))
            return false;
        var apex = first.Along(chord, .5).Along(convex, sagitta);
        var center = apex.Along(convex, -Math.Sign(sagitta) * radius);
        if (!first.OffsetFrom(center).TryUnitize(out var x))
            return false;
        var chordToApex = apex.OffsetFrom(center);
        if (!chordToApex.Subtract(x.Scale(chordToApex.Dot(x))).TryUnitize(out var y) ||
            !Frame3d.TryReadOrthonormalAxes(center, x, y, out var frame))
            return false;
        arc = new(new(frame, radius), 0, sweep);
        return true;
    }

    /// <summary>Gets the arc as two rational quadratic spans sharing their middle control.</summary>
    /// <param name="arc">The positively oriented arc with sweep strictly below one turn.</param>
    /// <returns>Five Cartesian controls and their weights. The two spans meet at the third control.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The arc has zero radius, zero sweep or a full turn.</exception>
    public static (ImmutableArray<Point3d> Controls, ImmutableArray<double> Weights) GetRationalRow(CircularArc3d arc)
    {
        var start = arc.StartAngleRadians;
        var end = arc.EndAngleRadians;
        var sweep = end - start;
        if (!(arc.Circle.Radius > 0 && sweep > 0 && sweep < Math.Tau))
            throw new ArgumentOutOfRangeException(nameof(arc));
        var weight = Math.Cos(sweep / 4);
        var middle = start + sweep / 2;
        return ([arc.Circle.Evaluate(start), Corner(start + sweep / 4), arc.Circle.Evaluate(middle),
            Corner(middle + sweep / 4), arc.Circle.Evaluate(end)], [1, weight, 1, weight, 1]);

        Point3d Corner(double angle)
        {
            var (sin, cos) = Math.SinCos(angle);
            var distance = arc.Circle.Radius / weight;
            return arc.Circle.Frame.EvaluatePlane(new(distance * cos, distance * sin));
        }
    }

    internal static bool TryCreateSectionCurve(Point3d root, Point3d firstToe, Point3d secondToe, Vector3d along,
        double sagitta, [NotNullWhen(true)] out BSplineCurve? section)
    {
        section = null;
        if (!root.IsFinite || !firstToe.IsFinite || !secondToe.IsFinite || firstToe == secondToe)
            return false;
        if (sagitta == 0)
        {
            section = new(1, [firstToe, secondToe], [0, 0, 1, 1]);
            return true;
        }
        if (!TryCreateArc(firstToe, secondToe, along, firstToe.Midpoint(secondToe).OffsetFrom(root), sagitta, out var arc) ||
            !(arc.EndAngleRadians < Math.Tau))
            return false;
        var (controls, weights) = GetRationalRow(arc);
        foreach (var point in controls)
            if (!point.IsFinite)
                return false;
        section = new(2, controls.AsSpan(), [0, 0, 0, .5, .5, 1, 1, 1], weights.AsSpan());
        return true;
    }
}
