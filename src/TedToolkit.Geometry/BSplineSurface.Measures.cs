// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts N_SrfGetAverageLen, SmSurface::ApproximateSize and ApproxDerivativeLengths
// in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Measures the Cartesian control polygons along the U and V axes.</summary>
    /// <returns>The mean polygon lengths in U and V and the product of the longest lengths as an area estimate.</returns>
    /// <remarks>All control points participate, including controls of an unclamped axis. Weights do not affect these measures.</remarks>
    /// <exception cref="ArithmeticException">A returned measure exceeds the finite double range.</exception>
    public (double AverageLengthU, double AverageLengthV, double AreaEstimate) GetControlNetMeasures()
    {
        var u = MeasureControlPolygons(alongU: true);
        var v = MeasureControlPolygons(alongU: false);
        return (ToFiniteMeasure(u.Mean), ToFiniteMeasure(v.Mean), ToFiniteMeasure(u.Longest.Multiply(v.Longest)));
    }

    /// <summary>Estimates the U and V sizes from the midpoint isocurves.</summary>
    /// <param name="domain">A rectangle in the active domain whose center selects the two isocurves, or null for the active rectangle.</param>
    /// <returns>The lengths of five uniform-parameter chords along each isocurve over its full active interval.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle lies outside the active parameter domain or has invalid bounds.</exception>
    /// <exception cref="ArithmeticException">The samples or chord lengths cannot be represented.</exception>
    public (double LengthU, double LengthV) ApproximateSize(Bounds2d? domain = null)
    {
        var rectangle = ValidateActiveDomain(domain, nameof(domain));
        var u = new ParameterInterval(DomainU.Start, DomainU.End);
        var v = new ParameterInterval(DomainV.Start, DomainV.End);
        var middleU = rectangle.U.Evaluate(.5);
        var middleV = rectangle.V.Evaluate(.5);
        return (CurveLength.MeasureChords(u, 5, (t, _) => Evaluate(t, middleV), SplineKnotSide.Left),
            CurveLength.MeasureChords(v, 5, (t, _) => Evaluate(middleU, t), SplineKnotSide.Left));
    }

    /// <summary>Estimates the mean lengths of the first partial derivatives on a four-by-four parameter grid.</summary>
    /// <param name="domain">A rectangle in the active domain, or null to sample the whole active domain.</param>
    /// <returns>The average U and V derivative lengths in model units per respective parameter unit.</returns>
    /// <remarks>The grid uses fractions 0.15, 0.35, 0.65, and 0.85 along each axis. A zero partial contributes zero.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle lies outside the active parameter domain or has invalid bounds.</exception>
    /// <exception cref="ArithmeticException">A sampled point or a returned mean exceeds the finite double range.</exception>
    public (double AverageLengthU, double AverageLengthV) EstimateDerivativeLengths(Bounds2d? domain = null)
    {
        var rectangle = ValidateActiveDomain(domain, nameof(domain));
        var (u, v) = MeasureDerivativeLengths(rectangle);
        return (ToFiniteMeasure(u), ToFiniteMeasure(v));
    }

    private (ScaledNumber U, ScaledNumber V) MeasureDerivativeLengths(Bounds2d rectangle)
    {
        var u = rectangle.U;
        var v = rectangle.V;
        ReadOnlySpan<double> samples = [.15, .35, .65, .85];
        var sumU = new ScaledNumber();
        var sumV = new ScaledNumber();
        foreach (var s in samples)
            foreach (var t in samples)
            {
                ReadScaledSurfaceTangents(u.Evaluate(s), v.Evaluate(t),
                    SplineKnotSide.Right, SplineKnotSide.Right, out var du, out var dv);
                sumU = sumU.Add(ScaledLength(du.X, du.Y, du.Z));
                sumV = sumV.Add(ScaledLength(dv.X, dv.Y, dv.Z));
            }
        var count = ScaledNumber.From(samples.Length * samples.Length);
        return (sumU.Divide(count), sumV.Divide(count));
    }

    private (ScaledNumber Mean, ScaledNumber Longest) MeasureControlPolygons(bool alongU)
    {
        var polygonCount = alongU ? ControlPointCountV : ControlPointCountU;
        var polygonSize = alongU ? ControlPointCountU : ControlPointCountV;
        var stride = alongU ? ControlPointCountV : 1;
        var total = new ScaledNumber();
        var longest = new ScaledNumber();
        for (var i = 0; i < polygonCount; i++)
        {
            var first = alongU ? i : i * ControlPointCountV;
            var length = new ScaledNumber();
            for (var j = 1; j < polygonSize; j++)
            {
                var index = first + j * stride;
                var point = _controlPoints[index];
                var previous = _controlPoints[index - stride];
                length = length.Add(ScaledLength(
                    ScaledNumber.From(point.X).Subtract(ScaledNumber.From(previous.X)),
                    ScaledNumber.From(point.Y).Subtract(ScaledNumber.From(previous.Y)),
                    ScaledNumber.From(point.Z).Subtract(ScaledNumber.From(previous.Z))));
            }
            total = total.Add(length);
            if (!length.MagnitudeWithin(longest))
                longest = length;
        }
        return (total.Divide(ScaledNumber.From(polygonCount)), longest);
    }

    private static ScaledNumber ScaledLength(ScaledNumber x, ScaledNumber y, ScaledNumber z) =>
        x.Multiply(x).Add(y.Multiply(y)).Add(z.Multiply(z)).SquareRoot();

    private static double ToFiniteMeasure(ScaledNumber measure)
    {
        var value = measure.ToDouble();
        if (!double.IsFinite(value))
            throw new ArithmeticException("A surface measure exceeds the finite double range.");
        return value;
    }
}
