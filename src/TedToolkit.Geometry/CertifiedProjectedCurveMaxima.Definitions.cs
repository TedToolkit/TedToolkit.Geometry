// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the projected-pair definition and native span partition in solidcore/src/curve/curve/projected_pair.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

public static partial class CertifiedProjectedCurveMaxima
{
    private static MaximumCurve ReadMaximumCurve(ICurve3d curve, ParameterInterval range)
    {
        if (ReadAffine(curve, null, range) is { } line)
            return new(curve, range, [new(new(range.Min, range.Max), t => new(line.At(t), line.Derivative))]);
        if (curve is HermiteCurve3d cubic)
        {
            var origin = Vector.From(cubic.Start);
            var travel = Vector.From(cubic.End) - origin;
            var first = Vector.From(cubic.StartDerivative);
            var last = Vector.From(cubic.EndDerivative);
            var quadratic = travel * 3 - first * 2 - last;
            var third = first + last - travel * 2;
            return new(curve, range, [new(new(range.Min, range.Max), t => new(
                origin + (first + (quadratic + third * t) * t) * t,
                first + (quadratic * 2 + third * (3 * t)) * t))]);
        }
        if (curve is Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d)
        {
            var spans = CurveTaylorSpan.ReadLiftCurve(curve, range, default);
            if (spans is [var conic])
                return new(curve, range, PartitionConic(conic, curve, range));
            throw Refused("The analytic conic has no exact enclosure.");
        }

        var spline = curve is Polyline3d chain ? ReadSpline(chain.ToBSplineCurve()) : ReadSpline(curve);
        if (spline is null)
            throw Refused("The curve does not supply an exact projected-distance enclosure.");
        const int maximumDegree = 18;
        if (spline.Degree is < 1 or > maximumDegree || spline.ControlPoints.Length > MaximumBoxes)
            throw Refused("The spline degree or control count exceeds the enclosure limit.");
        var knots = spline.Knots;
        if (knots[0] != knots[spline.Degree] || knots[^1] != knots[spline.ControlPoints.Length])
            throw Refused("The whole-domain certificate requires clamped spline ends.");
        foreach (var control in spline.ControlPoints)
            if (!(control.Weight > 0))
                throw Refused("The spline definition requires positive weights.");

        var pieces = new List<MaximumPiece>();
        foreach (var span in CurveTaylorSpan.Read(spline, range, default, continuity: -1, includeEndpointSpans: true))
        {
            var lo = Math.Max(span.Domain.Min, range.Min);
            var hi = Math.Min(span.Domain.Max, range.Max);
            if (lo <= hi)
                pieces.Add(MakePiece(span, new(lo, hi)));
        }
        if (pieces.Count == 0)
            throw Refused("The search interval does not contain an enclosable spline span.");
        return new(curve, range, [.. pieces], GetPositionBreaks(spline));
    }

    private static MaximumPiece[] PartitionConic(CurveTaylorSpan definition, ICurve3d curve, ParameterInterval range)
    {
        // Keep each angular interval within the reduction window of the verified sine/cosine series.
        const double maximumAngle = .4;
        var frequency = curve is EllipticalArc3d arc ? Math.Abs(arc.SweepRadians) : 1;
        var count = Math.Max(1, Math.Ceiling(range.Length * frequency / maximumAngle));
        if (!(count <= MaximumBoxes))
            throw Refused("The conic exceeds the angular enclosure budget.");
        var pieces = new MaximumPiece[(int)count];
        var lo = range.Min;
        for (var i = 0; i < pieces.Length; i++)
        {
            var hi = i == pieces.Length - 1 ? range.Max : double.Lerp(range.Min, range.Max, (i + 1d) / pieces.Length);
            pieces[i] = MakePiece(definition, new(lo, hi));
            lo = hi;
        }
        return pieces;
    }

    private static HashSet<double>? GetPositionBreaks(HomogeneousBSplineCurve spline)
    {
        var degree = spline.Degree;
        var knots = spline.Knots;
        HashSet<double>? breaks = null;
        for (var i = degree + 1; i + degree < spline.ControlPoints.Length; i++)
            if (knots[i] > spline.DomainStart && knots[i] < spline.DomainEnd && knots[i] == knots[i + degree])
                (breaks ??= []).Add(knots[i]);
        return breaks;
    }

    private static MaximumPiece MakePiece(CurveTaylorSpan definition, ParameterInterval range) =>
        new(new(range.Min, range.Max), t =>
        {
            if (definition.TryReadFirstJet(t.Low, t.High, out var point, out var derivative))
                return new(point, derivative);
            throw Refused("The curve value or derivative has no finite definition enclosure.");
        });

    private readonly record struct MaximumJet(Vector Point, Vector Derivative);

    private readonly record struct MaximumPiece(Interval Range, Func<Interval, MaximumJet> Read);

    private readonly record struct MaximumBox(MaximumPiece First, MaximumPiece Second, int Depth);

    private readonly record struct MaximumSample(double Parameter, SplineKnotSide Side, Point3d Point, Vector Enclosure);

    private sealed class MaximumCurve(ICurve3d curve, ParameterInterval domain, MaximumPiece[] pieces,
        HashSet<double>? positionBreaks = null)
    {
        internal ParameterInterval Domain => domain;
        internal MaximumPiece[] Pieces => pieces;
        internal bool HasPositionBreak(double parameter) => positionBreaks?.Contains(parameter) == true;

        internal MaximumSample At(double parameter)
        {
            // Choose the right limit at interior knots and the in-domain limit at the last knot.
            var lo = 0;
            var hi = pieces.Length;
            while (lo + 1 < hi)
            {
                var middle = lo + (hi - lo) / 2;
                if (pieces[middle].Range.Low <= parameter)
                    lo = middle;
                else
                    hi = middle;
            }
            var point = pieces[lo].Read(parameter).Point;
            var side = parameter == curve.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
            return new(parameter, side, curve.Evaluate(parameter, side), point);
        }
    }
}
