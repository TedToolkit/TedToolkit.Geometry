// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the entity 126 and 128 import in SolidCore's nurbs/iges.rs. See NOTICE.

namespace TedToolkit.Geometry.Convert;

/// <summary>Converts parsed IGES spline entities to the managed geometry types.</summary>
public static partial class IgesSplineConverter
{
    internal const int MaximumDegree = 17;
    private const double MinimumWeight = 1e-3;
    private const double MaximumWeight = 100;

    /// <summary>Imports the spatial curve geometry of an IGES entity 126.</summary>
    /// <param name="degree">The spline degree, from one through seventeen.</param>
    /// <param name="controlPoints">The finite Euclidean controls in parameter order.</param>
    /// <param name="knots">The finite nondecreasing expanded knot vector.</param>
    /// <param name="bounds">The strictly increasing authored interval inside the active knot interval.</param>
    /// <param name="weights">One weight in [0.001, 100] per control, or an empty span for unit weights.</param>
    /// <returns>A spline clamped to the authored interval with excess knot multiplicities corrected.</returns>
    /// <exception cref="ArgumentException">The degree, controls, knots, bounds or weights are invalid.</exception>
    /// <exception cref="ArithmeticException">Clamping or correcting the spline exceeds the available precision.</exception>
    public static BSplineCurve ImportCurve(int degree, ReadOnlySpan<Point3d> controlPoints, ReadOnlySpan<double> knots,
        (double Start, double End) bounds, ReadOnlySpan<double> weights = default)
    {
        ValidateAxis(degree, controlPoints.Length, knots, bounds, nameof(knots));
        var weighted = ReadControls(controlPoints, weights, out var rational);
        var (rows, importedKnots) = ImportCurveRows(weighted, degree, knots, bounds);
        if (ReferenceEquals(rows.Controls, weighted))
            return new(degree, controlPoints, importedKnots, rational ? weights : []);
        var (points, importedWeights) = ReadCartesian(rows.Controls, rational);
        return new(degree, points, importedKnots, importedWeights);
    }

    /// <summary>Imports the planar curve geometry of an IGES entity 126.</summary>
    /// <inheritdoc cref="ImportCurve" path="/param|/exception"/>
    /// <returns>A planar polynomial or rational spline, with the authored interval and corrected knots.</returns>
    public static ICurve2d ImportCurve2d(int degree, ReadOnlySpan<Point2d> controlPoints, ReadOnlySpan<double> knots,
        (double Start, double End) bounds, ReadOnlySpan<double> weights = default)
    {
        ValidateAxis(degree, controlPoints.Length, knots, bounds, nameof(knots));
        var rational = ReadWeights(weights, controlPoints.Length);
        var controls = new WeightedControl[controlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = WeightedControl.FromPoint(new(controlPoints[i].X, controlPoints[i].Y, 0), rational ? weights[i] : 1);
        var (rows, importedKnots) = ImportCurveRows(controls, degree, knots, bounds);
        if (rational)
        {
            var points = new HomogeneousPoint2d[rows.Count];
            for (var i = 0; i < points.Length; i++)
            {
                var control = rows.Controls[i];
                var numerator = control.Numerator.ToVector();
                if (!numerator.IsFinite)
                    throw new ArithmeticException("An imported planar numerator exceeds the finite range.");
                points[i] = new(new(numerator.X, numerator.Y), control.Weight);
            }
            return new HomogeneousBSplineCurve2d(degree, points, importedKnots);
        }

        var polynomial = new Point2d[rows.Count];
        for (var i = 0; i < polynomial.Length; i++)
        {
            var point = rows.Controls[i].ToPoint(rational: false);
            polynomial[i] = new(point.X, point.Y);
        }
        return new BSplineCurve2d(degree, polynomial, importedKnots);
    }

    /// <summary>Imports the surface geometry of an IGES entity 128.</summary>
    /// <param name="degreeU">The U degree, from one through seventeen.</param>
    /// <param name="degreeV">The V degree, from one through seventeen.</param>
    /// <param name="countU">The number of control rows.</param>
    /// <param name="countV">The number of controls per row.</param>
    /// <param name="controlPoints">The finite Euclidean controls in U-major order, with V varying fastest.</param>
    /// <param name="knotsU">The finite nondecreasing expanded U knot vector.</param>
    /// <param name="knotsV">The finite nondecreasing expanded V knot vector.</param>
    /// <param name="boundsU">The strictly increasing authored U interval inside the active U knots.</param>
    /// <param name="boundsV">The strictly increasing authored V interval inside the active V knots.</param>
    /// <param name="weights">One weight in [0.001, 100] per control in the same order, or an empty span for unit weights.</param>
    /// <returns>The surface with both axes clamped to their authored intervals and excess multiplicities corrected.</returns>
    /// <exception cref="ArgumentException">An axis, point count, control, or weight is invalid.</exception>
    /// <exception cref="ArithmeticException">Clamping or correcting the spline exceeds the available precision.</exception>
    public static BSplineSurface ImportSurface(int degreeU, int degreeV, int countU, int countV,
        ReadOnlySpan<Point3d> controlPoints, ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV,
        (double Start, double End) boundsU, (double Start, double End) boundsV, ReadOnlySpan<double> weights = default)
    {
        ValidateAxis(degreeU, countU, knotsU, boundsU, nameof(knotsU));
        ValidateAxis(degreeV, countV, knotsV, boundsV, nameof(knotsV));
        if ((long)countU * countV != controlPoints.Length)
            throw new ArgumentException("The control points must match the declared rectangular grid.", nameof(controlPoints));
        var controls = ReadControls(controlPoints, weights, out var rational);
        var (rowsU, importedU) = ClampAxis(new(controls, countV, true), knotsU.ToArray(), degreeU, boundsU);
        var (rowsV, importedV) = ClampAxis(rowsU.OtherAxis(), knotsV.ToArray(), degreeV, boundsV);
        (rowsU, importedU) = CorrectAxis(rowsV.OtherAxis(), importedU, degreeU);
        (rowsV, importedV) = CorrectAxis(rowsU.OtherAxis(), importedV, degreeV);
        if (ReferenceEquals(rowsV.Controls, controls))
            return new(degreeU, degreeV, controlPoints, importedU, importedV, rational ? weights : []);
        var (points, importedWeights) = ReadCartesian(rowsV.Controls, rational);
        return new(degreeU, degreeV, points, importedU, importedV, importedWeights);
    }

    private static (ControlRows Rows, double[] Knots) ImportCurveRows(WeightedControl[] points, int degree,
        ReadOnlySpan<double> knots, (double Start, double End) bounds)
    {
        var (rows, clampedKnots) = ClampAxis(new(points, 1, true), knots.ToArray(), degree, bounds);
        return CorrectAxis(rows, clampedKnots, degree);
    }

    private static void ValidateAxis(int degree, int count, ReadOnlySpan<double> knots,
        (double Start, double End) bounds, string name)
    {
        if (degree is < 1 or > MaximumDegree)
            throw new ArgumentOutOfRangeException(nameof(degree));
        if (count <= degree || knots.Length != (long)count + degree + 1)
            throw new ArgumentException("The knot and control counts must match the degree.", name);
        for (var i = 0; i < knots.Length; i++)
            if (!double.IsFinite(knots[i]) || i > 0 && knots[i - 1] > knots[i])
                throw new ArgumentException("Knots must be finite and nondecreasing.", name);
        if (!(knots[degree] <= bounds.Start && bounds.Start < bounds.End && bounds.End <= knots[count]))
            throw new ArgumentOutOfRangeException(nameof(bounds), "The authored interval must lie inside the active knots.");
    }

    private static bool ReadWeights(ReadOnlySpan<double> weights, int count)
    {
        if (weights.IsEmpty)
            return false;
        if (weights.Length != count)
            throw new ArgumentException("Supply one weight per control point.", nameof(weights));
        foreach (var weight in weights)
            if (!(weight >= MinimumWeight && weight <= MaximumWeight))
                throw new ArgumentOutOfRangeException(nameof(weights), "Weights must be within the IGES spline range.");
        return weights.ContainsAnyExcept(weights[0]);
    }

    private static WeightedControl[] ReadControls(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights, out bool rational)
    {
        rational = ReadWeights(weights, points.Length);
        var controls = new WeightedControl[points.Length];
        for (var i = 0; i < points.Length; i++)
            controls[i] = WeightedControl.FromPoint(points[i], rational ? weights[i] : 1);
        return controls;
    }

    private static (Point3d[] Points, double[] Weights) ReadCartesian(WeightedControl[] controls, bool rational)
    {
        var points = new Point3d[controls.Length];
        var weights = rational ? new double[controls.Length] : [];
        for (var i = 0; i < controls.Length; i++)
        {
            points[i] = controls[i].ToPoint(rational);
            if (rational)
                weights[i] = controls[i].Weight;
        }
        return (points, weights);
    }

    private readonly record struct WeightedControl(ScaledVector3d Numerator, double Weight)
    {
        internal static WeightedControl FromPoint(Point3d point, double weight)
        {
            if (!point.IsFinite)
                throw new ArgumentException("Control points must be finite.");
            return new(ScaledVector3d.From(point.OffsetFrom(default)).Scale(ScaledNumber.From(weight)), weight);
        }

        internal WeightedControl Add(WeightedControl other) => new(Numerator.Add(other.Numerator), Weight + other.Weight);

        internal WeightedControl Scale(double factor) => new(Numerator.Scale(ScaledNumber.From(factor)), Weight * factor);

        internal Point3d ToPoint(bool rational)
        {
            var position = rational ? Numerator.Scale(ScaledNumber.From(1).Divide(ScaledNumber.From(Weight))) : Numerator;
            var point = position.ToVector().AsPoint();
            return point.IsFinite ? point : throw new ArithmeticException("An imported control exceeds the finite range.");
        }
    }
}
