// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts AdjustBoundaryCurve and N_SrfModifyBoundaryCrv in USD BRep v1.0.2.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Creates a surface with one boundary replaced by the supplied spline.</summary>
    /// <param name="side">One side of the active parameter rectangle.</param>
    /// <param name="replacement">A continuous curve in the direction of increasing parameter along the side.</param>
    /// <param name="affectedFraction">A value from zero to one giving the fraction of the perpendicular domain affected.</param>
    /// <param name="knotTolerance">A finite, nonnegative distance for pairing nearby knots along the side. Zero merges equal knots only.</param>
    /// <returns>The edited surface over the original parameter rectangle, with clamped edges.</returns>
    /// <remarks>
    /// The replacement's active interval is affinely mapped to the varying interval.
    /// The inward cutoff snaps within one millionth of the perpendicular interval length.
    /// A cutoff at an endpoint moves inward by that distance, or to the nearest interior double if rounding would keep it at the endpoint.
    /// The edit adds a compactly supported homogeneous displacement. Nearby knots paired
    /// by a positive <paramref name="knotTolerance"/> can also move outside the affected band.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The replacement is null.</exception>
    /// <exception cref="ArgumentException">The replacement has a full interior knot break.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The side, fraction, or tolerance is invalid, or the refined net is too large.</exception>
    /// <exception cref="ArithmeticException">The result cannot be represented with finite controls and positive weights.</exception>
    public BSplineSurface WithBoundaryCurve(SurfaceBoundarySides side, BSplineCurve replacement, double affectedFraction, double knotTolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(replacement);
        if (!(affectedFraction >= 0 && affectedFraction <= 1))
            throw new ArgumentOutOfRangeException(nameof(affectedFraction));
        if (!(knotTolerance >= 0 && double.IsFinite(knotTolerance)))
            throw new ArgumentOutOfRangeException(nameof(knotTolerance));
        var (fixedU, atStart) = side switch
        {
            SurfaceBoundarySides.MinimumU => (true, true),
            SurfaceBoundarySides.MaximumU => (true, false),
            SurfaceBoundarySides.MinimumV => (false, true),
            SurfaceBoundarySides.MaximumV => (false, false),
            _ => throw new ArgumentOutOfRangeException(nameof(side)),
        };

        var u = DomainU;
        var v = DomainV;
        var (varyingStart, varyingEnd) = fixedU ? v : u;
        var surface = Extract(new Bounds2d(u.Start, v.Start, u.End, v.End));
        var degree = Math.Max(fixedU ? DegreeV : DegreeU, replacement.Degree);
        surface = surface.ElevateDegree(!fixedU, degree);
        var boundary = replacement.Extract(new(replacement.DomainStart, replacement.DomainEnd));
        if (boundary.DomainStart != varyingStart || boundary.DomainEnd != varyingEnd)
            boundary = boundary.Reparameterize(new(varyingStart, varyingEnd));
        boundary = boundary.ElevateDegree(degree);

        var (start, end) = fixedU ? u : v;
        var edge = atStart ? start : end;
        var current = fixedU ? surface.CreateIsoCurveAtU(edge) : surface.CreateIsoCurveAtV(edge);
        var (commonKnots, edits) = BSplineCurve.PlanKnotAlignment([boundary, current], degree, knotTolerance);
        var surfaceEdit = edits[1];
        if (surfaceEdit.Breaks.Count != 0)
            throw new ArgumentException("The replacement must have no full interior knot break.", nameof(replacement));
        boundary = boundary.ApplyKnotAlignment(edits[0], commonKnots, rational: false, nameof(replacement));
        if (surfaceEdit.Snapped is { } knots)
            surface = CreateUnclamped(surface.DegreeU, surface.DegreeV, surface._controlPoints,
                fixedU ? surface._knotsU : knots, fixedU ? knots : surface._knotsV, surface._weights);
        if (surfaceEdit.Insertions.Count > 0)
            surface = surface.InsertKnots(!fixedU, CollectionsMarshal.AsSpan(surfaceEdit.Insertions));

        var cutoff = SnapBoundaryCutoff(fixedU ? surface.KnotsU : surface.KnotsV, fixedU ? DegreeU : DegreeV,
            start, end, atStart ? affectedFraction : 1 - affectedFraction);
        var fixedKnots = fixedU ? surface.KnotsU : surface.KnotsV;
        if (fixedKnots.IndexOf(cutoff) < 0)
            surface = surface.InsertKnot(fixedU, cutoff, 1);
        return surface.ApplyBoundaryDisplacement(fixedU, atStart, cutoff, boundary);
    }

    private static double SnapBoundaryCutoff(ReadOnlySpan<double> knots, int degree, double start, double end, double fraction)
    {
        const double margin = 1e-6;
        var cutoff = new ParameterInterval(start, end).Evaluate(fraction);
        var span = SplineBasis.FindSpan(knots, degree, cutoff, SplineKnotSide.Left);
        var tolerance = (end - start) * margin;
        if (cutoff - knots[span] < tolerance)
            cutoff = knots[span];
        else if (knots[span + 1] - cutoff < tolerance)
            cutoff = knots[span + 1];
        if (cutoff == start)
            cutoff = Math.Max(start + tolerance, Math.BitIncrement(start));
        if (cutoff == end)
            cutoff = Math.Min(end - tolerance, Math.BitDecrement(end));
        if (!(cutoff > start && cutoff < end))
            throw new ArithmeticException("The affected interval requires a representable interior parameter.");
        return cutoff;
    }

    private BSplineSurface ApplyBoundaryDisplacement(bool fixedU, bool atStart, double cutoff, BSplineCurve boundary)
    {
        var knots = fixedU ? KnotsU : KnotsV;
        var degree = fixedU ? DegreeU : DegreeV;
        var fixedCount = fixedU ? ControlPointCountU : ControlPointCountV;
        var varyingCount = boundary.ControlPoints.Length;
        var fixedStride = fixedU ? _countV : 1;
        var varyingStride = fixedU ? 1 : _countV;
        var sideIndex = atStart ? 0 : fixedCount - 1;
        var width = ScaledNumber.From(atStart ? cutoff - knots[0] : knots[^1] - cutoff);
        var points = (Point3d[])_controlPoints.Clone();
        var weights = _weights.Length == 0 && boundary.Weights.IsEmpty ? [] : new double[points.Length];
        if (weights.Length != 0)
        {
            if (_weights.Length == 0)
                Array.Fill(weights, 1);
            else
                _weights.CopyTo(weights, 0);
        }

        // The taper is a degree-sized product of truncated linear factors on
        // each refined knot tuple. A tuple touching the cutoff has zero displacement.
        var factors = new ScaledNumber[fixedCount];
        for (var i = 0; i < fixedCount; i++)
        {
            var window = knots.Slice(i + 1, degree);
            if (atStart ? window[^1] >= cutoff : window[0] <= cutoff)
                continue;
            var factor = ScaledNumber.From(1);
            foreach (var knot in window)
            {
                var distance = atStart ? cutoff - knot : knot - cutoff;
                factor = factor.Multiply(ScaledNumber.From(distance).Divide(width));
            }
            factors[i] = factor;
        }

        for (var j = 0; j < varyingCount; j++)
        {
            var sideControl = sideIndex * fixedStride + j * varyingStride;
            var replacementWeight = boundary.Weights.IsEmpty ? 1 : boundary.Weights[j];
            var replacement = boundary.ControlPoints[j];
            points[sideControl] = replacement;
            if (weights.Length != 0)
                weights[sideControl] = replacementWeight;

            var source = ToBoundaryControl(_controlPoints[sideControl], ReadWeight(sideControl));
            var target = ToBoundaryControl(replacement, replacementWeight);
            var delta = target.Subtract(source);
            for (var i = 0; i < fixedCount; i++)
            {
                if (i == sideIndex || factors[i].IsZero)
                    continue;
                var k = i * fixedStride + j * varyingStride;
                var control = ToBoundaryControl(_controlPoints[k], ReadWeight(k)).Add(delta.Scale(factors[i]));
                if (control.Weight.Significand <= 0)
                    throw new ArithmeticException("The deformation produces a nonpositive surface weight.");
                points[k] = control.Project(ScaledNumber.From(1).Divide(control.Weight)).ToVector().AsPoint();
                if (weights.Length != 0)
                {
                    var weight = control.Weight.ToDouble();
                    if (!(weight > 0 && double.IsFinite(weight)))
                        throw new ArithmeticException("The deformation produces an unrepresentable surface weight.");
                    weights[k] = weight;
                }
            }
        }

        return CreateUnclamped(DegreeU, DegreeV, points, _knotsU, _knotsV, weights);

        double ReadWeight(int i) => _weights.Length == 0 ? 1 : _weights[i];
    }

    private static SurfaceTaylorControl ToBoundaryControl(Point3d point, double weight)
    {
        var scaledWeight = ScaledNumber.From(weight);
        return new(ScaledNumber.From(point.X).Multiply(scaledWeight), ScaledNumber.From(point.Y).Multiply(scaledWeight),
            ScaledNumber.From(point.Z).Multiply(scaledWeight), scaledWeight);
    }
}
