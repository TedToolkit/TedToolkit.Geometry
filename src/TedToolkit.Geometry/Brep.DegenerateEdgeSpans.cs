// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cut_degenerate_pieces in heal/tolerance_defects.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents the certified removal of interior spline spans from one edge.</summary>
/// <param name="Edge">The edge in both snapshots.</param>
/// <param name="SpanCount">The number of removed spans.</param>
/// <param name="MovementBound">The cumulative displacement bound in model units.</param>
public readonly record struct BrepDegenerateSpanCut(BrepEdgeId Edge, int SpanCount, double MovementBound);

/// <summary>Identifies why a candidate spline span was kept.</summary>
public enum BrepDegenerateSpanRefusalKind
{
    /// <summary>The combined cut bound exceeds the spatial edge tolerance.</summary>
    Movement,
    /// <summary>The replacement endpoint could not be certified within its vertex tolerance.</summary>
    Endpoint,
    /// <summary>The replacement trim could not be certified within half the edge tolerance.</summary>
    FaceSupport,
    /// <summary>The reparameterized spline could not be represented.</summary>
    Precision,
}

/// <summary>Represents the first unaccepted span removal on an edge.</summary>
/// <param name="Edge">The edge in the input snapshot.</param>
/// <param name="Kind">The failed condition.</param>
/// <param name="Bound">The measured upper bound when available.</param>
/// <param name="Face">The affected face for a failed trim proof.</param>
public readonly record struct BrepDegenerateSpanRefusal(BrepEdgeId Edge, BrepDegenerateSpanRefusalKind Kind,
    double? Bound = null, BrepFaceId? Face = null);

/// <summary>Represents a candidate body and the evidence for its spline span cuts.</summary>
/// <param name="Body">The candidate with the certified cuts, or the input snapshot when nothing changed.</param>
/// <param name="Cuts">The accepted span cuts, grouped by spatial edge in input order.</param>
/// <param name="Refusals">Candidate cuts that could not be certified.</param>
public sealed record BrepDegenerateSpanResult(Brep Body, IReadOnlyList<BrepDegenerateSpanCut> Cuts,
    IReadOnlyList<BrepDegenerateSpanRefusal> Refusals);

public sealed partial class Brep
{
    /// <summary>Removes certified near-point Bézier spans between two interior C0 joints of an edge spline.</summary>
    /// <param name="cancellationToken">Cancels candidate construction and trim certification.</param>
    /// <returns>A candidate body with the accepted cuts and any refusals.</returns>
    /// <remarks>The input snapshot, topology IDs, and stored tolerances are preserved. Each accepted curve
    /// retains its endpoints within vertex tolerance and has updated trims on all incident faces.
    /// A later refusal on the same edge preserves its earlier accepted cuts.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepDegenerateSpanResult CutDegenerateEdgeSpans(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        BrepEdge[]? edges = null;
        BrepLoop[]? loops = null;
        var cuts = new List<BrepDegenerateSpanCut>();
        var refusals = new List<BrepDegenerateSpanRefusal>();
        for (var index = 0; index < _edges.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[index];
            if (edge.Curve is not (BSplineCurve or HomogeneousBSplineCurve) || !(edge.Interval.Length > 0))
                continue;
            var id = new BrepEdgeId(index);
            var count = 0;
            var moved = 0d;
            BSplineCurve? accepted = null;
            Dictionary<(BrepLoopId Loop, int Trim), CertifiedReplacementTrim>? acceptedTrims = null;
            try
            {
                if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } current)
                    continue;
                var conversionError = 0d;
                if (edge.Curve is HomogeneousBSplineCurve homogeneous)
                {
                    var weight = homogeneous.ControlPoints[0].Weight;
                    if (!(weight > 0))
                        continue;
                    var uniform = true;
                    foreach (var control in homogeneous.ControlPoints)
                        uniform &= control.Weight == weight;
                    if (!uniform)
                        continue;
                    foreach (var point in current.ControlPoints)
                        conversionError = Math.Max(conversionError, point.MaximumMagnitude);
                    conversionError *= 12 * (double.BitIncrement(1d) - 1);
                }
                while (TryCutDegenerateSpan(current, cancellationToken, out var replacement, out var bound))
                {
                    var next = replacement!;
                    var total = Math.BitIncrement((count == 0 ? conversionError : moved) + bound);
                    if (!(total <= edge.Tolerance && double.IsFinite(total)))
                    {
                        refusals.Add(new(id, BrepDegenerateSpanRefusalKind.Movement, total));
                        break;
                    }
                    if (!TryCertifyReplacementTrims(id, next, edge.Tolerance / 2, out var updated, out var refusal, cancellationToken))
                    {
                        refusals.Add(new(id, BrepDegenerateSpanRefusalKind.FaceSupport, refusal.Bound, refusal.Face));
                        break;
                    }
                    if (CheckCutEndpoints(edge, id, next) is { } endpoint)
                    {
                        refusals.Add(endpoint);
                        break;
                    }
                    accepted = current = next;
                    acceptedTrims = updated;
                    count++;
                    moved = total;
                }
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
            {
                refusals.Add(new(id, BrepDegenerateSpanRefusalKind.Precision));
            }
            if (accepted is null)
                continue;
            edges ??= (BrepEdge[])_edges.Clone();
            loops ??= (BrepLoop[])_loops.Clone();
            edges[index] = edge with { Curve = accepted, Interval = new(accepted.DomainStart, accepted.DomainEnd), CurveLabel = null };
            foreach (var group in acceptedTrims!.GroupBy(pair => pair.Key.Loop))
            {
                var loop = loops[group.Key.Index];
                var trims = new BrepTrim[loop.TrimCount];
                for (var i = 0; i < trims.Length; i++)
                    trims[i] = loop.GetTrim(i);
                foreach (var (location, trim) in group)
                    trims[location.Trim] = trims[location.Trim] with { ParameterCurve = trim.Curve };
                loops[group.Key.Index] = new(trims, loop.Vertex);
            }
            cuts.Add(new(id, count, moved));
        }
        var body = edges is null ? this : new(_vertices, edges, loops!, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        return new(body, cuts.AsReadOnly(), refusals.AsReadOnly());
    }

    private static bool TryCutDegenerateSpan(BSplineCurve spline, CancellationToken cancellationToken,
        out BSplineCurve? replacement, out double bound)
    {
        replacement = null;
        bound = 0;
        var degree = spline.Degree;
        var knots = spline.Knots;
        var controls = spline.ControlPoints;
        var weights = spline.Weights;
        if (!spline.IsClamped || degree == 0 || (!weights.IsEmpty && weights.IndexOfAnyExcept(weights[0]) >= 0))
            return false;

        var end = controls.Length;
        for (var a = degree + 1; a < end;)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var b = a + 1;
            while (b < end && knots[b] == knots[a])
                b++;
            var after = b + 1;
            while (after < end && knots[after] == knots[b])
                after++;
            if (b < end && b - a == degree && after - b == degree)
            {
                var keep = b - 1 - degree;
                var anchor = new RoundedVector3d(controls[keep]);
                var displacement = 0d;
                for (var i = keep + 1; i < b; i++)
                    displacement = Math.Max(displacement, (new RoundedVector3d(controls[i]) - anchor).Length().High);
                if (displacement <= SplineControlCoincidenceTolerance)
                {
                    var points = new Point3d[controls.Length - degree];
                    controls[..(keep + 1)].CopyTo(points);
                    controls[b..].CopyTo(points.AsSpan(keep + 1));
                    var newKnots = new double[knots.Length - degree];
                    knots[..b].CopyTo(newKnots);
                    var width = knots[b] - knots[a];
                    for (var i = after; i < knots.Length; i++)
                    {
                        var mapped = knots[i] - width;
                        if (knots[i] > knots[i - 1] && !(mapped > newKnots[i - degree - 1]))
                            throw new ArithmeticException("Removing the span would merge distinct knots.");
                        newKnots[i - degree] = mapped;
                    }
                    // A common positive weight defines the same polynomial curve.
                    var newWeights = weights.IsEmpty ? [] : weights[..points.Length].ToArray();
                    replacement = BSplineCurve.FromControlNet(degree, points, newKnots, newWeights);
                    bound = displacement;
                    return true;
                }
            }
            a = b;
        }
        return false;
    }

    private BrepDegenerateSpanRefusal? CheckCutEndpoints(BrepEdge edge, BrepEdgeId id, BSplineCurve replacement)
    {
        if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
            return new(id, BrepDegenerateSpanRefusalKind.Endpoint);
        var first = GetVertex(start);
        var last = GetVertex(end);
        var firstGap = (new RoundedVector3d(replacement.ControlPoints[0]) - new RoundedVector3d(first.Point)).Length().High;
        var lastGap = (new RoundedVector3d(replacement.ControlPoints[^1]) - new RoundedVector3d(last.Point)).Length().High;
        if (!(firstGap <= first.Tolerance))
            return new(id, BrepDegenerateSpanRefusalKind.Endpoint, firstGap);
        return lastGap <= last.Tolerance ? null : new(id, BrepDegenerateSpanRefusalKind.Endpoint, lastGap);
    }

    private readonly record struct CertifiedReplacementTrim(ICurve3d Curve, BrepFaceId Face, double Gap);

    private bool TryCertifyReplacementTrims(BrepEdgeId edge, BSplineCurve replacement, double limit,
        out Dictionary<(BrepLoopId Loop, int Trim), CertifiedReplacementTrim> trims, out (BrepFaceId Face, double? Bound) refusal,
        CancellationToken cancellationToken)
    {
        trims = [];
        refusal = default;
        foreach (var use in GetRadialEdgeUses(edge))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loop = GetFace(use.Face).Loops[use.LoopIndex];
            var trim = TryCertifyReplacementTrim(use, replacement, limit, false, out var bound, cancellationToken);
            if (trim is not { } certified || !trims.TryAdd((loop, use.TrimIndex), certified))
            {
                refusal = (use.Face, bound);
                return false;
            }
        }
        return true;
    }

    private CertifiedReplacementTrim? TryCertifyReplacementTrim(BrepEdgeUseReference use, BSplineCurve replacement,
        double limit, bool reverseOriginal, out double? failedBound, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        failedBound = null;
        var face = GetFace(use.Face);
        if (face.ProceduralBlend is not null || face.ProceduralSweep is not null)
            return null;
        ICurve3d trim;
        var range = new ParameterInterval(replacement.DomainStart, replacement.DomainEnd);
        var support = face.Surface;
        var gap = 0d;
        if ((face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(support, relativeTolerance: 0)) is { } plane)
        {
            var controls = new Point3d[replacement.ControlPoints.Length];
            var origin = new RoundedVector3d(plane.Origin);
            var u = new RoundedVector3d(plane.AxisU);
            var v = new RoundedVector3d(plane.AxisV);
            for (var i = 0; i < controls.Length; i++)
            {
                var point = replacement.ControlPoints[i];
                var uv = plane.GetParameters(point);
                controls[i] = new(uv.X, uv.Y, 0);
                var residual = new RoundedVector3d(point) - origin - u * uv.X - v * uv.Y;
                gap = Math.Max(gap, residual.Length().High);
            }
            if (!(gap <= limit))
            {
                failedBound = gap;
                return null;
            }
            trim = BSplineCurve.FromControlNet(replacement.Degree, controls, replacement.Knots, replacement.Weights);
        }
        else
        {
            var fitTolerance = Math.Clamp(limit / 4, 1e-12, SurfaceParameterCurves.MaximumTolerance);
            if (!SurfaceParameterCurves.TryRecoverFittedEdge(support, new(replacement, range, false), out var fit,
                    fitTolerance, support.ActiveSurfaceBounds))
                return null;
            trim = (ICurve3d)fit;
            var original = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            if (!RetainsReplacementTrimChart(support, original, trim, reverseOriginal))
                return null;
        }
        // Even an inferred affine chart can differ from its stored spline by roundoff.
        if (face.Plane is null)
        {
            var measured = replacement.TryBoundLiftGap(trim, support, out gap, range, resolution: limit / 50,
                sufficientBound: limit, cancellationToken: cancellationToken);
            if (!measured || !(gap <= limit))
            {
                failedBound = measured ? gap : null;
                return null;
            }
        }
        return new(trim, use.Face, gap);
    }

    private static bool RetainsReplacementTrimChart(BSplineSurface surface, ICurve3d original, ICurve3d replacement, bool reverse)
    {
        var periodicU = surface.IsPeriodic(SurfaceParameterAxis.U);
        var periodicV = surface.IsPeriodic(SurfaceParameterAxis.V);
        if (!periodicU && !periodicV)
            return true;
        var bounds = surface.ActiveSurfaceBounds;
        // A point on a seam can have two exact lifts. Keep the use's existing chart side.
        var start = original.Evaluate(original.DomainStart);
        var end = original.Evaluate(original.DomainEnd, SplineKnotSide.Left);
        return SameSide(reverse ? end : start, replacement.Evaluate(replacement.DomainStart)) &&
            SameSide(reverse ? start : end, replacement.Evaluate(replacement.DomainEnd, SplineKnotSide.Left));

        bool SameSide(Point3d before, Point3d after) =>
            (!periodicU || Math.Abs(after.X - before.X) < bounds.Width / 2) &&
            (!periodicV || Math.Abs(after.Y - before.Y) < bounds.Height / 2);
    }
}
