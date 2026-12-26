// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/extend/uniform.rs::rows_are_square_translates on spline control nets.

using Exact = TedToolkit.Geometry.FloatingPointExpansion;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Tests whether one extension step gives the same distance across a whole spline side.</summary>
    /// <param name="side">The single active boundary to extend.</param>
    /// <returns>True when the control rows are exact translates with proportional weights and each
    /// translation is perpendicular to every leg of the row. False when the proof is unavailable.</returns>
    /// <remarks>For all four continuation modes this sufficient condition makes each across-side curve
    /// a shortest path perpendicular to the side and gives every such curve the same length. A loft
    /// or skew extrusion can require a varying trim to attain the midpoint length everywhere.
    /// The test uses the authored net and exact comparisons, independently of the body tolerance.
    /// A product outside the safe range of the homogeneous expansions leaves the proof unresolved.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The side is invalid or combines several sides.</exception>
    public bool IsExtensionDistanceUniform(SurfaceBoundarySides side)
    {
        var (alongU, boundary) = ReadMeasureSide(side, ActiveSurfaceBounds);
        var fromStart = side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MinimumV;
        var knots = alongU ? _knotsU : _knotsV;
        var rows = alongU ? ControlPointCountV : ControlPointCountU;
        var count = alongU ? ControlPointCountU : ControlPointCountV;
        if (boundary != (fromStart ? knots[0] : knots[^1]))
            return false;

        // Local::of presents the net as rows ending at the side to extend.
        var origin = Read(0, 0);
        for (var i = 1; i < rows; i++)
        {
            var first = Read(i, 0);
            for (var j = 1; j < count; j++)
            {
                var reference = Read(0, j);
                var current = Read(i, j);
                if (!TryExtensionCrossDifference(current.Weight, origin.Weight, first.Weight, reference.Weight, out var ratio) ||
                    !Exact.IsZero(ratio) ||
                    !IsSquareExtensionCell(origin, first, reference, current))
                    return false;
            }
        }
        return true;

        (Point3d Point, double Weight) Read(int row, int column)
        {
            var (point, weight) = ReadStoredSurfaceControl(alongU, !fromStart, row, column);
            return (new(point.X * weight, point.Y * weight, point.Z * weight), weight);
        }
    }

    // Let a, b, c, d denote positions 00, i0, 0j and ij, respectively. Clear
    // the denominators of (d - c) - (b - a) with all four positive weights.
    // Every operation follows uniform.rs::product4, including refusal if just
    // one scaled product is beyond the safe range of exact expansions.
    private static bool IsSquareExtensionCell((Point3d Point, double Weight) a, (Point3d Point, double Weight) b,
        (Point3d Point, double Weight) c, (Point3d Point, double Weight) d)
    {
        double[] dot = [];
        return CheckAxis(a.Point.X, b.Point.X, c.Point.X, d.Point.X) &&
            CheckAxis(a.Point.Y, b.Point.Y, c.Point.Y, d.Point.Y) &&
            CheckAxis(a.Point.Z, b.Point.Z, c.Point.Z, d.Point.Z) && Exact.IsZero(dot);

        bool CheckAxis(double x, double y, double z, double w)
        {
            if (x == 0 && y == 0 && z == 0 && w == 0)
                return true;
            var p = Product4(w, c.Weight, b.Weight, a.Weight);
            var q = Product4(z, d.Weight, b.Weight, a.Weight);
            var r = Product4(y, d.Weight, c.Weight, a.Weight);
            var s = Product4(x, d.Weight, c.Weight, b.Weight);
            if (p is null || q is null || r is null || s is null ||
                !Exact.IsZero(Exact.Subtract(Exact.Subtract(p, q), Exact.Subtract(r, s))))
                return false;

            // The leg and the translation each start at the first control.
            // Their weighted dot product must vanish exactly in all three coordinates together.
            if (!TryExtensionCrossDifference(a.Weight, z, c.Weight, x, out var leg) ||
                !TryExtensionCrossDifference(a.Weight, y, b.Weight, x, out var shift))
                return false;
            foreach (var component in shift)
            {
                if (!Exact.TryScale(leg, component, out var product))
                    return false;
                dot = Exact.Add(dot, product);
            }
            return true;
        }

        static double[]? Product4(double x, double u, double v, double w) =>
            Exact.TryProduct(x, u, out var pair) && Exact.TryScale(pair, v, out var triple) &&
            Exact.TryScale(triple, w, out var product) ? product : null;
    }

    private static bool TryExtensionCrossDifference(double a, double b, double c, double d, out double[] difference)
    {
        difference = [];
        if (!Exact.TryProduct(a, b, out var left) || !Exact.TryProduct(c, d, out var right))
            return false;
        difference = Exact.Subtract(left, right);
        return true;
    }
}
