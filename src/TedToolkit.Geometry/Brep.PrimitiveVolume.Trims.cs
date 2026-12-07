// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the template trim checks and the strip inputs in topology/brep/primitive_outward.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record PrimitiveTrimCheck(Interval Error, Interval OpenLength, Interval PoleLength, List<PrimitiveTrimEdge> Edges);

    private sealed record PrimitiveTrimEdge(BrepEdgeId Edge, bool Forward, RoundedSplineControl[] Ideal, Interval UvError,
        Interval Speed, Interval ParameterError);

    private static readonly RoundedVector3d[] PrimitiveCorners = [default, new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)];

    private static PrimitiveTrimCheck? ReadPrimitiveRectangle(BrepLoop loop, Bounds2d domain, PrimitiveFace template,
        RoundedSplineControl[] actual, PrimitiveChart u, PrimitiveChart v)
    {
        if (loop.TrimCount != 4 || loop.Vertex.HasValue)
            return null;
        var edges = new List<PrimitiveTrimEdge>(4);
        Interval error = default, open = default, poleLength = default;
        RoundedVector3d first = default, previous = default;
        var startingSide = 0;
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            if (!TryReadPrimitiveLine(trim.ParameterCurve, domain, out var a, out var b))
                return null;
            if (trim.IsReversed)
                (a, b) = (b, a);
            if (i == 0)
            {
                first = a;
                startingSide = (a.X.Low > .5, a.Y.Low > .5) switch
                {
                    (false, false) => 0,
                    (true, false) => 1,
                    (true, true) => 2,
                    _ => 3,
                };
            }
            else
                open = open.TightAdd(Magnitude(Difference(a, previous)));
            previous = b;

            var side = (startingSide + i) % 4;
            var uvError = Math.Max(Magnitude(Difference(a, PrimitiveCorners[side])),
                Magnitude(Difference(b, PrimitiveCorners[(side + 1) % 4])));
            error = Math.Max(error.High, uvError);
            var alongU = side is 0 or 2;
            var chart = alongU ? u : v;
            if (template.PoleEnds && alongU)
            {
                if (trim.Edge.HasValue || !trim.SingularVertex.HasValue || uvError != 0 ||
                    !TryBoundPrimitivePole(template.Boundary(actual, side, false), chart.Slope, out var length))
                    return null;
                poleLength = poleLength.TightAdd(length);
                continue;
            }
            if (trim.Edge is not { } edge)
                return null;

            var reversed = trim.IsReversed ^ (side >= 2);
            var ideal = template.Boundary(template.Net, side, reversed);
            if (!TryBoundPrimitiveNet(ideal, ideal, UniformPrimitiveSlope(ideal.Length), 0, out var edgeBounds))
                return null;
            edges.Add(new(edge, !trim.IsReversed, ideal, uvError, Magnitude(Difference(b, a)),
                chart.KnotDrift.TightMultiply(edgeBounds.U)));
        }
        open = open.TightAdd(Magnitude(Difference(first, previous)));
        return new(error, open, poleLength, edges);
    }

    private static bool TryBoundPrimitivePole(RoundedSplineControl[] row, Interval slope, out Interval length)
    {
        // Translate before dividing homogeneous coordinates so that changing weights at a pole do not inflate its speed.
        var anchor = row[0].Project();
        for (var i = 0; i < row.Length; i++)
            row[i] = Homogeneous(Difference(row[i].Project(), anchor), row[i].Weight);
        var valid = TryBoundPrimitiveNet(row, row, slope, 0, out var bounds);
        length = bounds.U;
        return valid;
    }

    private static PrimitiveTrimCheck? ReadPrimitiveDisc(BrepLoop loop, Bounds2d domain, PrimitiveFace template)
    {
        if (loop.TrimCount != 1 || loop.Vertex.HasValue)
            return null;
        var trim = loop.GetTrim(0);
        var bottom = template.Trim == PrimitiveTrim.BottomDisc;
        if (trim.Edge is not { } edge || trim.IsReversed != bottom ||
            ReadPrimitiveTrimSpline(trim.ParameterCurve) is not { Degree: 2 } spline || spline.ControlPoints.Length != 9 ||
            !TryReadPrimitiveChart(spline.Knots, 2, 9, out var chart))
            return null;

        var actual = new RoundedSplineControl[9];
        var ideal = new RoundedSplineControl[9];
        var spatial = new RoundedSplineControl[9];
        var basis = PrimitiveCircle();
        var weights = spline.Weights;
        var origin = template.Net[0].Project();
        var u = Difference(template.Net[2].Project(), origin);
        var v = Difference(template.Net[1].Project(), origin);
        for (var i = 0; i < actual.Length; i++)
        {
            var p = spline.ControlPoints[i];
            actual[i] = Homogeneous(new(NormalizePrimitive(p.X, domain.U), NormalizePrimitive(p.Y, domain.V), 0),
                weights.IsEmpty ? 1 : weights[i]);
            var (x, y, w) = basis[i];
            if (bottom)
                (x, y) = (y, x);
            double s = (x + 1) / 2, t = (y + 1) / 2;
            ideal[i] = Homogeneous(new(s, t, 0), w);
            spatial[i] = Homogeneous(origin + u * s + v * t, w);
        }
        if (!TryBoundPrimitiveNet(actual, ideal, chart.Slope, 0, out var uv) ||
            !TryBoundPrimitiveNet(spatial, spatial, UniformPrimitiveSlope(spatial.Length), 0, out var trace))
            return null;
        var gap = Magnitude(Difference(actual[0].Project(), actual[^1].Project()));
        return new(uv.PositionError, gap, default,
            [new(edge, !trim.IsReversed, spatial, uv.PositionError, uv.U, chart.KnotDrift.TightMultiply(trace.U))]);
    }

    private static BSplineCurve? ReadPrimitiveTrimSpline(ICurve3d? source)
    {
        while (source is BoundedUvCurve bounded && bounded.DomainStart == bounded.Source.DomainStart &&
            bounded.DomainEnd == bounded.Source.DomainEnd)
            source = bounded.Source;
        return source as BSplineCurve;
    }

    private static bool TryReadPrimitiveLine(ICurve3d? curve, Bounds2d domain, out RoundedVector3d a, out RoundedVector3d b)
    {
        a = default;
        b = default;
        if (curve is null || !(curve.DomainStart < curve.DomainEnd) ||
            !CertifiedCurveSegments.TryRead(curve, new(curve.DomainStart, curve.DomainEnd), false, 0, out var nets) ||
            nets.Count != 1 || nets[0] is not [var first, var last] || first.Weight != last.Weight ||
            first.Weight.Low != first.Weight.High || !(first.Weight.Low > 0))
            return false;
        a = Normalize(first.Project());
        b = Normalize(last.Project());
        return InDomain(a) && InDomain(b);

        RoundedVector3d Normalize(RoundedVector3d point) =>
            new(NormalizePrimitive(point.X, domain.U), NormalizePrimitive(point.Y, domain.V), 0);

        static bool InDomain(RoundedVector3d point) =>
            point.X.Low >= 0 && point.X.High <= 1 && point.Y.Low >= 0 && point.Y.High <= 1;
    }

    private static Interval NormalizePrimitive(Interval parameter, ParameterInterval domain)
    {
        if (parameter == (Interval)domain.Min)
            return 0;
        if (parameter == (Interval)domain.Max)
            return 1;
        return parameter.TightSubtract(domain.Min).TightDivide(((Interval)domain.Max).TightSubtract(domain.Min));
    }
}
