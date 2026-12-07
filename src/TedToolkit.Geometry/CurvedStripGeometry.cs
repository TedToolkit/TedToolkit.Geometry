// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the enclosed UV boundary and whole-strip proof in boolean/topology_intersector/curved_strip.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal readonly record struct CurvedStripBoundary(ICurve3d Trim, double From, double To)
{
    internal ParameterInterval Interval => new(From, To);

    internal Point2d Evaluate(double parameter, SplineKnotSide side)
    {
        var point = Trim.Evaluate(parameter, side);
        return new(point.X, point.Y);
    }

    internal Point2d Start => Evaluate(From, From < To ? SplineKnotSide.Right : SplineKnotSide.Left);
    internal Point2d End => Evaluate(To, From < To ? SplineKnotSide.Left : SplineKnotSide.Right);
}

internal static class CurvedStripGeometry
{
    private const int PieceCount = 32;
    private const double DomainRoundoff = 64 * 2.2204460492503131e-16;

    internal static bool IsWithinSupport(BSplineSurface net, ISurface3d support, double deviation,
        double tolerance, ReadOnlySpan<CurvedStripBoundary> boundary, CancellationToken cancellationToken)
    {
        var domain = net.ActiveSurfaceBounds;
        var cover = new List<Bounds2d>(boundary.Length * (PieceCount + 1));
        var previous = Bounds2d.Empty;
        var first = Bounds2d.Empty;
        for (var i = 0; i < boundary.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var piece = boundary[i];
            var boxes = PieceBoxes(piece);
            if (boxes.Length == 0)
                return false;
            if (i == 0)
                first = boxes[0];
            else if (Join(previous, boxes[0], boundary[i - 1].End, piece.Start, domain) is { } junction)
                cover.Add(junction);
            else
                return false;
            cover.AddRange(boxes);
            previous = boxes[^1];
        }
        if (boundary.IsEmpty || Join(previous, first, boundary[^1].End, boundary[0].Start, domain) is not { } closing)
            return false;
        cover.Add(closing);
        foreach (var slab in Slabs(cover))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (slab is not { } rectangle || !TryRestrictToDomain(rectangle, domain, out var bounded) ||
                !net.IsWithinStripSupport(bounded, support, deviation, tolerance, cancellationToken))
                return false;
        }
        return true;
    }

    internal static Bounds2d? Join(Bounds2d first, Bounds2d second, Point2d a, Point2d b, Bounds2d domain) =>
        Math.Abs(a.X - b.X) < .5 * domain.Width && Math.Abs(a.Y - b.Y) < .5 * domain.Height
            ? first.Union(second) : null;

    internal static Bounds2d?[] Slabs(IReadOnlyList<Bounds2d> boxes)
    {
        var span = Bounds2d.Empty;
        foreach (var box in boxes)
            span = span.Union(box);
        var slabs = new Bounds2d?[PieceCount];
        if (span.IsInitial || !double.IsFinite(span.Width))
            return slabs;
        var start = span.Min.X;
        for (var i = 1; i <= PieceCount; i++)
        {
            var end = i == PieceCount ? span.Max.X : Math.Max(start, span.Min.X + span.Width * ((double)i / PieceCount));
            var v = ParameterInterval.Empty;
            foreach (var box in boxes)
                if (box.Min.X <= end && start <= box.Max.X)
                    v = v.Union(box.V);
            if (!v.IsInitial)
                slabs[i - 1] = new Bounds2d(new(start, end), v);
            start = end;
        }
        return slabs;
    }

    private static Bounds2d[] PieceBoxes(CurvedStripBoundary piece)
    {
        if (!TryReadControls(piece.Trim, out var curve, out var controls, out var scale))
            return [];
        var range = piece.Interval;
        if (!CertifiedSplinePieceBounds.CanClip(curve.Knots, curve.Degree, range))
            return [];
        var result = new Bounds2d[PieceCount];
        var start = range.Min;
        for (var i = 1; i <= PieceCount; i++)
        {
            var end = i == PieceCount ? range.Max : range.Min + range.Length * ((double)i / PieceCount);
            var slice = new ParameterInterval(start, end);
            if (!(end > start) || !CertifiedSplinePieceBounds.CanClip(curve.Knots, curve.Degree, slice))
                return [];
            var clipped = CertifiedSplinePieceBounds.Clip(controls, curve.Knots, curve.Degree, 1, slice);
            if (!CertifiedSplinePieceBounds.TryEnclose(clipped, scale, out var hull))
                return [];
            result[piece.From < piece.To ? i - 1 : PieceCount - i] = new(hull.Min.X, hull.Min.Y, hull.Max.X, hull.Max.Y);
            start = end;
        }
        return result;
    }

    private static bool TryReadControls(ICurve3d trim, out HomogeneousBSplineCurve curve,
        out RoundedSplineControl[] controls, out double scale)
    {
        controls = [];
        scale = 1;
        if (trim is BSplineCurve spline)
        {
            curve = spline.ToHomogeneousCurve();
            controls = CertifiedSplinePieceBounds.ReadControls(spline.ControlPoints, spline.Weights, out scale);
            return true;
        }
        var homogeneous = trim switch
        {
            BSplineCurve2d uv => uv.EmbeddedCurve,
            HomogeneousBSplineCurve2d uv => uv.EmbeddedCurve,
            HomogeneousBSplineCurve spatial => spatial,
            _ => null,
        };
        curve = homogeneous!;
        return homogeneous is not null && CertifiedSplinePieceBounds.TryReadControls(homogeneous.ControlPoints, out controls);
    }

    private static bool TryRestrictToDomain(Bounds2d rectangle, Bounds2d domain, out Bounds2d bounded)
    {
        bounded = default;
        var u = DomainRoundoff * Math.Max(1, domain.U.MaximumMagnitude);
        var v = DomainRoundoff * Math.Max(1, domain.V.MaximumMagnitude);
        if (rectangle.Min.X < domain.Min.X - u || rectangle.Max.X > domain.Max.X + u ||
            rectangle.Min.Y < domain.Min.Y - v || rectangle.Max.Y > domain.Max.Y + v)
            return false;
        if (!domain.TryIntersect(rectangle, out bounded))
            return false;
        // A constant coordinate still needs a positive-width patch for the enclosure.
        return bounded.Width > 0 && bounded.Height > 0;
    }

    internal static bool IsEventOnEdgePiece(BrepClosestPoint witness, BrepEdgeId edge, BrepVertexId near,
        BrepVertexId? far, double farParameter, ParameterInterval range)
    {
        if (witness.Vertex is { } vertex)
            return vertex != near && vertex == far && range.Contains(farParameter);
        var t = witness.EdgeParameter ?? double.NaN;
        return witness.Edge == edge && !(t < range.Min || t > range.Max);
    }

    internal static bool? EndAt(BrepEdge edge, BrepVertexId vertex) =>
        (edge.StartVertex == vertex, edge.EndVertex == vertex) switch
        {
            (true, false) => true,
            (false, true) => false,
            _ => null,
        };

    internal static bool IsLiftWithin(ICurve3d spatial, CurvedStripBoundary piece, BSplineSurface net,
        double deviation, double tolerance, double floor, CancellationToken cancellationToken)
    {
        var reach = ((Interval)tolerance).TightSubtract(deviation).Low;
        return double.IsFinite(reach) && reach >= 0 &&
            spatial.TryBoundLiftGap(piece.Trim, net, out var bound, piece.Interval, floor, reach, cancellationToken) && bound <= reach;
    }
}
