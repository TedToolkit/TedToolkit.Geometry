// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_ApproxCrossBoundaryDerivs in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Fits the endpoint rates of a polynomial cross-boundary vector field.</summary>
    /// <param name="startRate">The derivative of the vector field at the start, in the input parameter units.</param>
    /// <param name="endRate">The derivative of the vector field at the end, in the input parameter units.</param>
    /// <param name="angularToleranceRadians">
    /// The allowed direction change for each adjusted endpoint-adjacent control vector, from zero to π radians.
    /// </param>
    /// <returns>A field with the original active domain and endpoint vectors and the requested endpoint rates.</returns>
    /// <remarks>
    /// The fit checks the adjacent controls against the source in the refined basis. It can insert knots near
    /// the ends and can raise the degree when the endpoint constraints share controls. The direction of a
    /// zero vector can only match another zero vector within a tolerance below π. With zero tolerance,
    /// an edit is accepted only when the adjacent control directions already satisfy the exact angular check.
    /// </remarks>
    /// <exception cref="ArgumentException">The field is rational or an endpoint rate is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The angular tolerance is outside the finite interval [0, π].</exception>
    /// <exception cref="InvalidOperationException">The specified rate and direction tolerance cannot be met by endpoint refinement.</exception>
    /// <exception cref="ArithmeticException">A required control point or refinement knot cannot be represented.</exception>
    public BSplineCurve FitCrossBoundaryDerivativeField(Vector3d startRate, Vector3d endRate, double angularToleranceRadians)
    {
        if (!(angularToleranceRadians >= 0 && angularToleranceRadians <= Math.PI))
            throw new ArgumentOutOfRangeException(nameof(angularToleranceRadians));
        if (!Weights.IsEmpty)
            throw new ArgumentException("Cross-boundary derivative fitting requires a polynomial field.");
        if (!startRate.IsFinite || !endRate.IsFinite)
            throw new ArgumentException("The endpoint rates must be finite.");

        var curve = IsClamped ? this : Extract(new(DomainStart, DomainEnd));
        Span<double> insertions = stackalloc double[2];
        // The native estimate normally needs one refinement. The recheck covers narrow domains and roundoff.
        for (var pass = 0; pass <= 32; pass++)
        {
            var start = curve.GetCrossBoundaryFieldEdit(startRate, angularToleranceRadians, atStart: true);
            var end = curve.GetCrossBoundaryFieldEdit(endRate, angularToleranceRadians, atStart: false);
            if (!start.RequiresKnot && !end.RequiresKnot)
            {
                var points = curve._controlPoints;
                if (start.Neighbor == points[1] && end.Neighbor == points[^2])
                    return curve;
                if (points.Length >= 4 || points.Length == 3 && start.Neighbor == end.Neighbor)
                {
                    var fitted = (Point3d[])points.Clone();
                    fitted[1] = start.Neighbor;
                    fitted[^2] = end.Neighbor;
                    return FromControlNet(curve.Degree, fitted, curve._knots);
                }

                // A quadratic Bézier field has only one adjacent control shared by both ends.
                curve = curve.ElevateDegree(3);
                continue;
            }

            var count = 0;
            if (start.RequiresKnot)
                insertions[count++] = curve.GetCrossBoundaryFieldKnot(start.KnotDistance, atStart: true);
            if (end.RequiresKnot)
                insertions[count++] = curve.GetCrossBoundaryFieldKnot(end.KnotDistance, atStart: false);
            if (count == 2 && curve._controlPoints.Length == curve.Degree + 1 &&
                insertions[1] - insertions[0] < .25 * (curve.DomainEnd - curve.DomainStart))
            {
                var middle = curve.DomainStart + .5 * (curve.DomainEnd - curve.DomainStart);
                if (!(curve.DomainStart < middle && middle < curve.DomainEnd))
                    throw new ArithmeticException("The field domain cannot represent a midpoint refinement knot.");
                insertions[0] = middle;
                count = 1;
            }
            curve = curve.InsertKnots(insertions[..count]);
        }
        throw new InvalidOperationException("Endpoint refinement cannot satisfy the specified direction tolerance.");
    }

    private (Point3d Neighbor, bool RequiresKnot, double KnotDistance) GetCrossBoundaryFieldEdit(
        Vector3d rate, double tolerance, bool atStart)
    {
        var endpoint = atStart ? _controlPoints[0] : _controlPoints[^1];
        var oldNeighbor = atStart ? _controlPoints[1] : _controlPoints[^2];
        var span = atStart ? _knots[Degree + 1] - DomainStart : DomainEnd - _knots[_controlPoints.Length - 1];
        var degree = ScaledNumber.From(Degree);
        var interval = ScaledNumber.From(atStart ? span : -span);
        var newRate = ScaledVector3d.From(rate);
        var originalRate = FieldControlVector(oldNeighbor).Subtract(FieldControlVector(endpoint)).Scale(degree.Divide(interval));
        if (originalRate.ToVector() == rate)
            return (oldNeighbor, false, 0);

        var estimate = FieldControlVector(endpoint).Add(newRate.Scale(interval.Divide(degree))).ToVector();
        if (estimate.TryNormalizeDirection(out var nextDirection))
        {
            if (oldNeighbor.OffsetFrom(default).TryNormalizeDirection(out var previousDirection))
            {
                var directionChange = Math.Atan2(previousDirection.Cross(nextDirection).Length, previousDirection.Dot(nextDirection));
                if (directionChange <= tolerance)
                    return (estimate.AsPoint(), false, 0);
            }
            else if (tolerance == Math.PI)
                return (estimate.AsPoint(), false, 0);
        }
        else if (estimate.IsFinite && (oldNeighbor == default || tolerance == Math.PI))
            return (estimate.AsPoint(), false, 0);

        var sine = ScaledNumber.From(Math.Sin(tolerance));
        var divisor = newRate.Subtract(originalRate).Length.Add(originalRate.Length.Multiply(sine));
        var distance = divisor.IsZero ? 0 : FieldControlVector(endpoint).Length.Multiply(sine).Multiply(degree).Divide(divisor).ToDouble();
        return (default, true, distance);
    }

    private double GetCrossBoundaryFieldKnot(double distance, bool atStart)
    {
        if (!(distance > 0))
            throw new InvalidOperationException("The requested rate needs a positive refinement distance for this direction tolerance.");
        var endpoint = atStart ? DomainStart : DomainEnd;
        var next = atStart ? _knots[Degree + 1] : _knots[_controlPoints.Length - 1];
        var knot = atStart ? endpoint + distance : endpoint - distance;
        if (knot == endpoint)
            throw new ArithmeticException("The refinement knot rounds to the end of the field domain.");
        if (!(DomainStart < knot && knot < DomainEnd) || (atStart ? knot > next : knot < next))
            throw new InvalidOperationException("The requested rate needs a refinement knot outside the endpoint span.");
        return knot;
    }

    private static ScaledVector3d FieldControlVector(Point3d point) =>
        new(ScaledNumber.From(point.X), ScaledNumber.From(point.Y), ScaledNumber.From(point.Z));
}
