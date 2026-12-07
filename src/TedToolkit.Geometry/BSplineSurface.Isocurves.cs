// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineSurface::CreateIsoParametricCurve and N_SrfExtractIsoCrv
// from USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Extracts the exact V-direction B-spline curve at a fixed U parameter.</summary>
    /// <param name="u">A finite parameter in the inclusive U domain.</param>
    /// <param name="interval">A positive subinterval of the V domain, or null to retain the entire V domain.</param>
    /// <returns>The section in the surface's V parameterization, with clamped ends when clipped.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The fixed parameter or the interval is outside its domain, or the interval is empty or has zero width.</exception>
    /// <exception cref="ArithmeticException">A section control point or weight cannot be represented.</exception>
    public BSplineCurve CreateIsoCurveAtU(double u, ParameterInterval? interval = null) =>
        ExtractIsocurve(u, nameof(u), interval, fixedU: true);

    /// <summary>Extracts the exact U-direction B-spline curve at a fixed V parameter.</summary>
    /// <param name="v">A finite parameter in the inclusive V domain.</param>
    /// <param name="interval">A positive subinterval of the U domain, or null to retain the entire U domain.</param>
    /// <returns>The section in the surface's U parameterization, with clamped ends when clipped.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The fixed parameter or the interval is outside its domain, or the interval is empty or has zero width.</exception>
    /// <exception cref="ArithmeticException">A section control point or weight cannot be represented.</exception>
    public BSplineCurve CreateIsoCurveAtV(double v, ParameterInterval? interval = null) =>
        ExtractIsocurve(v, nameof(v), interval, fixedU: false);

    internal BSplineCurve ExtractIsocurve(double parameter, string parameterName, ParameterInterval? interval, bool fixedU,
        SplineKnotSide fixedSide = SplineKnotSide.Right)
    {
        var fixedKnots = fixedU ? _knotsU : _knotsV;
        var fixedDomain = fixedU ? DomainU : DomainV;
        if (!(fixedDomain.Start <= parameter && parameter <= fixedDomain.End))
            throw new ArgumentOutOfRangeException(parameterName);

        var varyingKnots = fixedU ? _knotsV : _knotsU;
        var varyingDomain = fixedU ? DomainV : DomainU;
        var full = new ParameterInterval(varyingDomain.Start, varyingDomain.End);
        var domain = interval ?? full;
        if (!(full.Min <= domain.Min && domain.Min < domain.Max && domain.Max <= full.Max))
            throw new ArgumentOutOfRangeException(nameof(interval), "Use a positive interval within the varying parameter domain.");

        var basisSize = (fixedU ? DegreeU : DegreeV) + 1;
        Span<double> basis = basisSize <= 64 ? stackalloc double[basisSize] : new double[basisSize];
        var first = SplineBasis.Evaluate(fixedKnots, parameter, basis, Span<double>.Empty, fixedSide);
        var fixedStride = fixedU ? _countV : 1;
        var varyingStride = fixedU ? 1 : _countV;
        var varyingCount = fixedU ? _countV : ControlPointCountU;
        var varyingDegree = fixedU ? DegreeV : DegreeU;
        var points = new Point3d[varyingCount];
        var weights = _weights.Length == 0 ? [] : new double[varyingCount];

        // Normalize the fixed-axis basis by its common sum when projecting section weights.
        // This leaves their ratios unchanged and keeps even very large weights in range.
        var basisSum = new ScaledNumber();
        foreach (var value in basis)
            basisSum = basisSum.Add(ScaledNumber.From(value));
        var active = basis.IndexOfAnyExcept(0d);
        if (active >= 0 && basis[(active + 1)..].IndexOfAnyExcept(0d) < 0)
        {
            // At an edge or a knot of full degree multiplicity, preserve the original controls.
            first += active;
            basis = basis.Slice(active, 1);
        }

        for (var index = 0; index < varyingCount; index++)
        {
            var start = first * fixedStride + index * varyingStride;
            var (point, weight) = EvaluateIsocurveControl(start, fixedStride, basis, basisSum);
            points[index] = point;
            if (weights.Length != 0)
                weights[index] = weight;
        }

        var section = BSplineCurve.CreateUnclamped(varyingDegree, points, varyingKnots, weights);
        return interval is null || (domain == full && section.IsClamped) ? section : section.Extract(domain);
    }

    private (Point3d Point, double Weight) EvaluateIsocurveControl(
        int start, int stride, ReadOnlySpan<double> basis, ScaledNumber basisSum)
    {
        var rational = _weights.Length != 0;
        if (basis.Length == 1)
            return (_controlPoints[start], rational ? _weights[start] : 1);

        var x = new ScaledNumber();
        var y = new ScaledNumber();
        var z = new ScaledNumber();
        var weight = new ScaledNumber();
        for (var local = 0; local < basis.Length; local++)
        {
            var coefficient = basis[local];
            if (coefficient == 0)
                continue;
            var index = start + local * stride;
            var point = _controlPoints[index];
            var controlWeight = rational ? _weights[index] : 1;
            var homogeneous = ScaledNumber.From(coefficient).Multiply(ScaledNumber.From(controlWeight));
            x = x.Add(homogeneous.Multiply(ScaledNumber.From(point.X)));
            y = y.Add(homogeneous.Multiply(ScaledNumber.From(point.Y)));
            z = z.Add(homogeneous.Multiply(ScaledNumber.From(point.Z)));
            weight = weight.Add(homogeneous);
        }

        var projected = new Point3d(x.Divide(weight).ToDouble(), y.Divide(weight).ToDouble(), z.Divide(weight).ToDouble());
        var projectedWeight = weight.Divide(basisSum).ToDouble();
        if (!projected.IsFinite || !double.IsFinite(projectedWeight) || projectedWeight <= 0)
            throw new ArithmeticException("The isocurve control net exceeded the finite double-precision range.");
        return (projected, projectedWeight);
    }
}
