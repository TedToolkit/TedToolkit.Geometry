// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts guide_regularization and coons in SolidCore's geom/form_fill.rs.

namespace TedToolkit.Geometry;

/// <summary>Builds and parameterizes spline patches for surface filling.</summary>
public static partial class FormFill
{
    internal const int MaximumControls = 1 << 20;
    private const double MinimumNormalWeight = 2.2250738585072014e-308;
    private const double CornerPositionTolerance = 1e-9;
    private const double RelativeCornerWeightTolerance = 256 * 2.2204460492503131e-16;

    /// <summary>Gets the fairing weight from the tolerance and the combined extent of controls and guides.</summary>
    /// <param name="controls">The patch control points.</param>
    /// <param name="guides">The guide constraints. An empty span uses the ordinary fairing weight.</param>
    /// <param name="tolerance">The model-space fitting tolerance.</param>
    /// <returns>The coefficient for the fairing term.</returns>
    public static double GetGuideRegularization(ReadOnlySpan<Point3d> controls, ReadOnlySpan<Point3d> guides, double tolerance)
    {
        const double ordinaryWeight = 1e-7;
        if (guides.IsEmpty)
            return ordinaryWeight;
        var min = guides[0];
        var max = min;
        Include(controls, ref min, ref max);
        Include(guides[1..], ref min, ref max);
        var diagonal = Math.Sqrt(max.OffsetFrom(min).LengthSquared);
        return double.MinNumber(ordinaryWeight, .01 * tolerance / double.MaxNumber(tolerance, diagonal));

        static void Include(ReadOnlySpan<Point3d> points, ref Point3d min, ref Point3d max)
        {
            foreach (var p in points)
            {
                min = new(double.MinNumber(min.X, p.X), double.MinNumber(min.Y, p.Y), double.MinNumber(min.Z, p.Z));
                max = new(double.MaxNumber(max.X, p.X), double.MaxNumber(max.Y, p.Y), double.MaxNumber(max.Z, p.Z));
            }
        }
    }

    /// <summary>Blends compatible homogeneous boundary rows into a rational or polynomial Coons patch.</summary>
    /// <param name="u">The normalized clamped space of the bottom and top rows.</param>
    /// <param name="v">The normalized clamped space of the left and right rows.</param>
    /// <param name="bottom">The row directed along U at the minimum V.</param>
    /// <param name="top">The row directed along U at the maximum V.</param>
    /// <param name="left">The row directed along V at the minimum U.</param>
    /// <param name="right">The row directed along V at the maximum U.</param>
    /// <returns>The patch in the supplied spaces. Bottom and top own the joined corner controls.</returns>
    /// <exception cref="ArgumentException">A space is nonunit, the rows do not fit, or the paired corners disagree.</exception>
    /// <exception cref="ArithmeticException">A blended control has no finite positive-weight projection.</exception>
    public static BSplineSurface CreateCoonsPatch(SplineSpace u, SplineSpace v, ReadOnlySpan<HomogeneousPoint3d> bottom,
        ReadOnlySpan<HomogeneousPoint3d> top, ReadOnlySpan<HomogeneousPoint3d> left, ReadOnlySpan<HomogeneousPoint3d> right)
    {
        ArgumentNullException.ThrowIfNull(u);
        ArgumentNullException.ThrowIfNull(v);
        if (u.Domain != (0d, 1d) || v.Domain != (0d, 1d))
            throw new ArgumentException("Coons boundaries require unit knot domains.");
        var nu = u.ControlCount;
        var nv = v.ControlCount;
        if (nu * nv > MaximumControls)
            throw new ArgumentException("The Coons patch exceeds the control count limit.");
        ValidateRow(bottom, nu, nameof(bottom));
        ValidateRow(top, nu, nameof(top));
        ValidateRow(left, nv, nameof(left));
        ValidateRow(right, nv, nameof(right));
        if (!CompatibleCorner(bottom[0], left[0]) || !CompatibleCorner(bottom[^1], right[0]) ||
            !CompatibleCorner(top[0], left[^1]) || !CompatibleCorner(top[^1], right[^1]))
            throw new ArgumentException("The paired Coons corners must agree in position and weight.");

        var uSites = GetGrevilleSites(u);
        var vSites = GetGrevilleSites(v);
        var points = new Point3d[nu * nv];
        var weights = new double[points.Length];
        var rational = false;
        for (var i = 0; i < nu; i++)
        {
            var x = uSites[i];
            var lower = Blend(bottom[0], bottom[^1], x);
            var upper = Blend(top[0], top[^1], x);
            for (var j = 0; j < nv; j++)
            {
                HomogeneousPoint3d control;
                if (j == 0)
                    control = bottom[i];
                else if (j == nv - 1)
                    control = top[i];
                else if (i == 0)
                    control = left[j];
                else if (i == nu - 1)
                    control = right[j];
                else
                {
                    var y = vSites[j];
                    var a = Blend(bottom[i], top[i], y);
                    var b = Blend(left[j], right[j], x);
                    var corner = Blend(lower, upper, y);
                    control = new(a.Numerator.Add(b.Numerator).Subtract(corner.Numerator), a.Weight + b.Weight - corner.Weight);
                }

                var index = i * nv + j;
                if (!(control.Weight > MinimumNormalWeight) || !control.TryGetCartesianPoint(out points[index]))
                    throw new ArithmeticException("The Coons blend requires finite controls with positive weights.");
                weights[index] = control.Weight;
                rational |= control.Weight != 1;
            }
        }
        return new(u.Degree, v.Degree, points, u.Knots, v.Knots, rational ? weights : []);
    }

    private static double[] GetGrevilleSites(SplineSpace space)
    {
        var sites = new double[space.ControlCount];
        for (var i = 0; i < sites.Length; i++)
            SplineKnots.TryGetGrevilleAbscissa(space.Knots, space.Degree, i, out sites[i]);
        return sites;
    }

    private static HomogeneousPoint3d Blend(HomogeneousPoint3d a, HomogeneousPoint3d b, double t) =>
        new(a.Numerator.Scale(1 - t).Add(b.Numerator.Scale(t)), a.Weight * (1 - t) + b.Weight * t);

    private static bool CompatibleCorner(HomogeneousPoint3d a, HomogeneousPoint3d b) =>
        Math.Sqrt(a.Numerator.Divide(a.Weight).Subtract(b.Numerator.Divide(b.Weight)).LengthSquared) <= CornerPositionTolerance &&
        Math.Abs(a.Weight - b.Weight) <= RelativeCornerWeightTolerance * Math.Max(a.Weight, b.Weight);

    private static void ValidateRow(ReadOnlySpan<HomogeneousPoint3d> row, int length, string name)
    {
        if (row.Length != length)
            throw new ArgumentException("The control count must match its knot space.", name);
        foreach (var control in row)
            if (!(control.Weight > MinimumNormalWeight) || !control.TryGetCartesianPoint(out _))
                throw new ArgumentException("The boundary must have finite controls with positive weights.", name);
    }
}
