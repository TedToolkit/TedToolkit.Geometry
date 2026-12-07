// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts fit_spline_bounds in SolidCore's solidcore-ops/src/curve_fit.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>One cubic Bézier piece of a fitted curve, in traversal order.</summary>
/// <param name="Start">The first fit point.</param>
/// <param name="FirstControl">The control next to the first fit point.</param>
/// <param name="SecondControl">The control next to the last fit point.</param>
/// <param name="End">The last fit point.</param>
public readonly record struct CubicFitSpan(Coordinate3 Start, Coordinate3 FirstControl, Coordinate3 SecondControl, Coordinate3 End);

/// <summary>A source point merged into a fit point of a piecewise cubic spline.</summary>
/// <param name="FitPointIndex">The zero-based index of the fit point in the chain.</param>
/// <param name="Position">The original point, in model space.</param>
public readonly record struct FitPointObservation(int FitPointIndex, Coordinate3 Position);

/// <summary>Certified bounds for a fitted cubic spline, in model units.</summary>
/// <param name="Deviation">The bound from the merged observations to their assigned points on the curve.</param>
/// <param name="Bulge">The bound from the curve to the polygon through the fit points, at corresponding parameters.</param>
public readonly record struct FitSplineBounds(double Deviation, double Bulge);

public static partial class CurveOperations
{
    private const int MaximumFitControlPoints = 100_000;
    private const double MaximumFitCoordinate = 1e9;

    /// <summary>Certifies the bulge and fit deviation of a cubic Bézier chain.</summary>
    /// <param name="pieces">Connected cubic pieces in traversal order, with each endpoint shared by adjoining pieces.</param>
    /// <param name="observations">Optional source points assigned to a fit point. There are no merged-point deviations when empty.</param>
    /// <returns>The two certificates in model units.</returns>
    /// <remarks>The bound compares each piece with its chord over an equal, unit-domain parameter span.</remarks>
    /// <exception cref="ArgumentException">The chain is empty, disconnected, or exceeds the control budget, or a point or index is invalid.</exception>
    /// <exception cref="ArithmeticException">A certificate exceeds the finite coordinate range.</exception>
    public static FitSplineBounds GetFitSplineBounds(ReadOnlySpan<CubicFitSpan> pieces,
        ReadOnlySpan<FitPointObservation> observations = default)
    {
        if (pieces.IsEmpty || pieces.Length > (MaximumFitControlPoints - 1) / 3)
            throw new ArgumentOutOfRangeException(nameof(pieces), "The chain must fit the spline control budget.");

        var splinePoints = new Point3d[3 * pieces.Length + 1];
        var splineKnots = new double[splinePoints.Length + 4];
        var polygonPoints = new Point3d[pieces.Length + 1];
        var polygonKnots = new double[polygonPoints.Length + 2];
        splinePoints[0] = polygonPoints[0] = ReadFitPoint(pieces[0].Start, nameof(pieces));
        for (var i = 0; i < pieces.Length; i++)
        {
            var piece = pieces[i];
            if (i > 0 && piece.Start != pieces[i - 1].End)
                throw new ArgumentException("Every piece must start where the previous piece ends.", nameof(pieces));
            var first = 3 * i + 1;
            splinePoints[first] = ReadFitPoint(piece.FirstControl, nameof(pieces));
            splinePoints[first + 1] = ReadFitPoint(piece.SecondControl, nameof(pieces));
            splinePoints[first + 2] = polygonPoints[i + 1] = ReadFitPoint(piece.End, nameof(pieces));

            var knot = (i + 1d) / pieces.Length;
            splineKnots.AsSpan(first + 3, 3).Fill(knot);
            polygonKnots[i + 2] = knot;
        }
        splineKnots[^1] = polygonKnots[^1] = 1;

        var parameters = new double[observations.Length];
        var points = new Point3d[observations.Length];
        for (var i = 0; i < observations.Length; i++)
        {
            var observation = observations[i];
            if ((uint)observation.FitPointIndex >= polygonPoints.Length)
                throw new ArgumentException("An observation names a missing fit point.", nameof(observations));
            parameters[i] = polygonKnots[observation.FitPointIndex + 1];
            points[i] = ReadFitPoint(observation.Position, nameof(observations));
        }

        var spline = new BSplineCurve(3, splinePoints, splineKnots);
        var polygon = new BSplineCurve(1, polygonPoints, polygonKnots);
        var bulge = spline.GetCertifiedDeviationBound(polygon);
        var deviation = observations.IsEmpty ? 0 : spline.GetCertifiedInterpolationBound(parameters, points);
        return new(deviation, bulge);
    }

    private static Point3d ReadFitPoint(Coordinate3 point, string argument)
    {
        if (!(Math.Abs(point.X) <= MaximumFitCoordinate && Math.Abs(point.Y) <= MaximumFitCoordinate &&
            Math.Abs(point.Z) <= MaximumFitCoordinate))
            throw new ArgumentException("The point exceeds the supported finite coordinate range.", argument);
        return new(point.X, point.Y, point.Z);
    }
}
