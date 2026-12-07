// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/trim_extend.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Associates an edge on the source face with its continuation in the extended sheet.</summary>
public readonly record struct BrepTrimEdgeContinuation(BrepEdgeId Source, BrepEdgeId Result);

/// <summary>An isolated sheet with the grown planar trim and the provenance of its edges.</summary>
/// <param name="Body">The new sheet on the original plane chart.</param>
/// <param name="Face">The extended face in the new sheet.</param>
/// <param name="Edges">The continuations of the source face's outer and inner edges.</param>
/// <param name="AddedEdges">New straight links from curved neighbors to the moved edge.</param>
public sealed record BrepPlanarTrimExtension(Brep Body, BrepFaceId Face,
    ImmutableArray<BrepTrimEdgeContinuation> Edges, ImmutableArray<BrepEdgeId> AddedEdges);

public sealed partial class Brep
{
    /// <summary>Extends one planar face outward at the selected outer edge.</summary>
    /// <param name="face">The planar face to isolate and extend.</param>
    /// <param name="edge">An edge used once in the outer loop.</param>
    /// <param name="distance">The finite positive displacement in model units.</param>
    /// <param name="cancellationToken">Cancels construction and validation.</param>
    /// <returns>A new sheet with the extended trim and edge provenance.</returns>
    /// <remarks>Straight neighbors lengthen. Curved neighbors keep their shape and join the moved edge by tangent segments.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An ID or the distance is invalid.</exception>
    /// <exception cref="ArgumentException">The edge is absent from the outer loop.</exception>
    /// <exception cref="NotSupportedException">The face or its extension does not define supported, valid planar trims.</exception>
    /// <exception cref="ArithmeticException">The offset cannot be represented within a tenth of the body tolerance.</exception>
    public BrepPlanarTrimExtension ExtendPlanarTrim(BrepFaceId face, BrepEdgeId edge, double distance,
        CancellationToken cancellationToken = default)
    {
        if (!(distance > 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));
        return ExtendPlanarTrimCore(face, edge, distance, null, cancellationToken);
    }

    /// <summary>Extends a straight outer edge so a new corner passes through a point.</summary>
    /// <param name="face">The planar face to isolate and extend.</param>
    /// <param name="edge">A straight edge used once in the outer loop.</param>
    /// <param name="through">The finite point that must lie within ten body tolerances of a new corner.</param>
    /// <param name="cancellationToken">Cancels construction and validation.</param>
    /// <returns>A new sheet with the extended trim and edge provenance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An ID is invalid.</exception>
    /// <exception cref="ArgumentException">The point is nonfinite or the edge is absent from the outer loop.</exception>
    /// <exception cref="NotSupportedException">The point is inside the edge, misses its new corners, or the extension is invalid.</exception>
    public BrepPlanarTrimExtension ExtendPlanarTrimThrough(BrepFaceId face, BrepEdgeId edge, Point3d through,
        CancellationToken cancellationToken = default)
    {
        if (!through.IsFinite)
            throw new ArgumentException("The through point must be finite.", nameof(through));
        return ExtendPlanarTrimCore(face, edge, 0, through, cancellationToken);
    }

    private BrepPlanarTrimExtension ExtendPlanarTrimCore(BrepFaceId face, BrepEdgeId edge, double distance,
        Point3d? through, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = RequireFaceForQuery(face);
        if ((uint)edge.Index >= (uint)_edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        var plane = source.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(source.Surface)
            ?? throw new NotSupportedException("The face must have an affine planar chart.");
        if (source.Loops.IsEmpty)
            throw new NotSupportedException("The face must have an outer loop.");
        var loops = new PlanarTrimUse[source.Loops.Length][];
        for (var i = 0; i < loops.Length; i++)
        {
            var loop = GetLoop(source.Loops[i]);
            if (loop.Vertex.HasValue || loop.TrimCount != loop.Edges.Length || loop.TrimCount == 0)
                throw new NotSupportedException("Every trim must represent a spatial edge.");
            loops[i] = new PlanarTrimUse[loop.TrimCount];
            for (var j = 0; j < loop.TrimCount; j++)
            {
                var use = loop.Edges[j];
                loops[i][j] = new(use.Edge, GetEdge(use.Edge), use.IsReversed, use.ParameterCurve);
            }
        }

        var outer = loops[0];
        var index = Array.FindIndex(outer, use => use.Source == edge);
        if (index < 0)
            throw new ArgumentException("The edge must belong to the outer loop.", nameof(edge));
        if (outer.Length == 2 || Array.FindLastIndex(outer, use => use.Source == edge) != index)
            throw new NotSupportedException("The outer boundary must have one closed edge or distinct edges with two neighbors.");

        var picked = outer[index];
        var straight = IsStraightTrim(picked.Edge);
        if (through.HasValue && (!straight || outer.Length < 3))
            throw new NotSupportedException("A through point requires a straight edge with two neighbors.");
        var start = picked.Point(false);
        var end = picked.Point(true);
        var normal = plane.Normal;
        var along = straight ? PlanarTrimDirection(end.OffsetFrom(start)) : default;
        var outward = along.Cross(normal);
        if (through is { } point)
        {
            distance = point.OffsetFrom(start).Dot(outward);
            if (!(distance > Tolerance && double.IsFinite(distance)))
                throw new NotSupportedException("The through point must lie outside the selected edge.");
        }

        var moved = straight ? default : OffsetPlanarTrim(picked, normal, distance);
        if (outer.Length == 1)
        {
            if (straight)
                throw new NotSupportedException("A single straight edge cannot enclose a face.");
            loops[0] = [moved];
        }
        else
        {
            var reach = 100 * (distance + outer.Sum(use => use.Point(true).OffsetFrom(use.Point(false)).Length));
            if (!double.IsFinite(reach))
                throw new ArithmeticException("The neighbor search distance exceeds the finite range.");
            var before = outer[(index + outer.Length - 1) % outer.Length];
            var after = outer[(index + 1) % outer.Length];
            var beforeRay = before.Direction(true);
            var afterRay = after.Direction(false).Scale(-1);
            var first = straight ? HitMovedLine(start, beforeRay, outward, distance, reach) : HitMovedCurve(start, beforeRay, normal, moved, reach);
            var last = straight ? HitMovedLine(end, afterRay, outward, distance, reach) : HitMovedCurve(end, afterRay, normal, moved, reach);
            if (straight && last.Point.OffsetFrom(first.Point).Dot(along) <= Tolerance ||
                !straight && !(picked.Reversed ? first.Parameter > last.Parameter : first.Parameter < last.Parameter))
                throw new NotSupportedException("The neighboring extensions meet the moved edge in reverse order.");
            if (through is { } corner && Math.Min(corner.OffsetFrom(first.Point).Length, corner.OffsetFrom(last.Point).Length) > 10 * Tolerance)
                throw new NotSupportedException("The through point must coincide with a new corner.");

            var expanded = new List<PlanarTrimUse>(outer.Length + 2);
            for (var i = 2; i < outer.Length - 1; i++)
                expanded.Add(outer[(index + i) % outer.Length]);
            if (IsStraightTrim(before.Edge))
                expanded.Add(TrimSegment(before.Point(false), first.Point, before, before.Vertex(false), null));
            else
            {
                expanded.Add(before);
                expanded.Add(TrimSegment(start, first.Point, null, picked.Vertex(false), null));
            }
            expanded.Add(straight ? TrimSegment(first.Point, last.Point, picked) : moved.Restrict(first.Parameter, last.Parameter));
            if (IsStraightTrim(after.Edge))
                expanded.Add(TrimSegment(last.Point, after.Point(true), after, null, after.Vertex(true)));
            else
            {
                expanded.Add(TrimSegment(last.Point, end, null, null, picked.Vertex(true)));
                expanded.Add(after);
            }
            loops[0] = expanded.ToArray();
        }
        return BuildPlanarTrimExtension(source, plane, distance, loops, cancellationToken);
    }

    private bool IsStraightTrim(BrepEdge edge)
    {
        if (edge.Curve is Line3d or LineSegment3d)
            return true;
        var spline = edge.Curve switch
        {
            BSplineCurve s => s,
            HomogeneousBSplineCurve h when h.TryToBSplineCurve(out var s) => s,
            _ => null,
        };
        if (spline is null)
            return false;
        var active = spline.Trim(edge.Interval);
        var controls = active.ControlPoints;
        if (!controls[^1].OffsetFrom(controls[0]).TryNormalizeDirection(out var direction))
            return false;
        foreach (var control in controls)
            if (control.OffsetFrom(controls[0]).Cross(direction).Length > Tolerance)
                return false;
        return true;
    }

    private PlanarTrimUse OffsetPlanarTrim(PlanarTrimUse use, Vector3d normal, double distance)
    {
        var side = use.Reversed ? normal.Scale(-1) : normal;
        var edge = use.Edge;
        var circle = edge.Curve switch
        {
            Circle3d c => c,
            CircularArc3d a => a.Circle,
            _ => edge.CurveLabel is Circle3d label ? label : (Circle3d?)null,
        };
        if (circle is { } oldCircle)
        {
            var radius = oldCircle.Radius + distance * Math.Sign(oldCircle.Frame.ZAxis.Dot(side));
            if (!(radius > 0 && double.IsFinite(radius)))
                throw new NotSupportedException("The circular offset collapses or exceeds the finite range.");
            var shifted = new Circle3d(oldCircle.Frame, radius);
            var (form, interval) = edge.Curve switch
            {
                HomogeneousBSplineCurve h => (Scale(h), edge.Interval),
                BSplineCurve s => (Scale(s.ToHomogeneousCurve()), edge.Interval),
                _ => ConicSplineForm.Create(shifted, edge.Interval.Min, edge.Interval.Max),
            };
            return use with { Edge = new(form, interval, null, null) { CurveLabel = shifted, MassAttribute = edge.MassAttribute }, Uv = null };

            HomogeneousBSplineCurve Scale(HomogeneousBSplineCurve spline) =>
                spline.TransformAffine(Transform3d.CreateUniformScale(oldCircle.Center, radius / oldCircle.Radius));
        }
        if (ExactCurveSplineForm.Read(edge.Curve, edge.Interval) is not { } spline)
            throw new NotSupportedException("The selected edge cannot be offset in the plane.");
        var tolerance = .1 * Tolerance;
        if (!(tolerance > 0))
            throw new ArithmeticException("A fitted offset requires a positive body tolerance.");
        var (offset, deviation) = spline.Spline.Trim(spline.Domain).CreateSimpleOffset(side, distance, tolerance, matchParameterization: false);
        if (!(deviation <= tolerance))
            throw new ArithmeticException("The fitted offset exceeds a tenth of the body tolerance.");
        return use with { Edge = new(offset, new(offset.DomainStart, offset.DomainEnd), null, null) { MassAttribute = edge.MassAttribute }, Uv = null };
    }

    private (Point3d Point, double Parameter) HitMovedLine(Point3d from, Vector3d ray, Vector3d outward, double distance, double reach)
    {
        var step = distance / ray.Dot(outward);
        if (step > Tolerance && step <= reach)
            return (from.Along(ray, step), 0);
        throw new NotSupportedException("A neighboring tangent does not meet the moved edge in its forward search range.");
    }

    private (Point3d Point, double Parameter) HitMovedCurve(Point3d from, Vector3d ray, Vector3d normal, PlanarTrimUse moved, double reach)
    {
        var edge = moved.Edge;
        if (ExactCurveSplineForm.Read(edge.Curve, edge.Interval) is not { KeepsSourceParameters: true } form)
            throw new NotSupportedException("The offset lacks a spline in its modeled parameters.");
        var section = new Plane3d(from, ray.Cross(normal));
        var nearest = double.PositiveInfinity;
        var best = default(CurvePlaneIntersection);
        foreach (var hit in form.Spline.IntersectPlane(section, form.Domain))
        {
            var step = hit.Point.OffsetFrom(from).Dot(ray);
            if (hit.IsRange || !(step > Tolerance && step <= reach && step < nearest))
                continue;
            nearest = step;
            best = hit;
        }
        if (!double.IsFinite(nearest))
            throw new NotSupportedException("A neighboring tangent does not meet the moved edge in its forward search range.");
        return (best.Point, best.Parameters.Min);
    }

    private static PlanarTrimUse TrimSegment(Point3d first, Point3d last, PlanarTrimUse? source,
        BrepVertexId? start = null, BrepVertexId? end = null) =>
        new(source?.Source, new(new LineSegment3d(first, last), new(0, 1), start, end) { MassAttribute = source?.Edge.MassAttribute }, false, null);

    private static Vector3d PlanarTrimDirection(Vector3d tangent) => tangent.TryNormalizeDirection(out var direction)
        ? direction : throw new NotSupportedException("The trim has no usable direction at its corner.");

    private readonly record struct PlanarTrimUse(BrepEdgeId? Source, BrepEdge Edge, bool Reversed, ICurve3d? Uv)
    {
        private bool AtMaximum(bool end) => end != Reversed;

        private CurveDerivatives3d Jet(bool end) => AtMaximum(end) ? Edge.Curve.EvaluateJet(Edge.Interval.Max, SplineKnotSide.Left)
            : Edge.Curve.EvaluateJet(Edge.Interval.Min, SplineKnotSide.Right);

        public Point3d Point(bool end) => AtMaximum(end) ? Edge.Curve.Evaluate(Edge.Interval.Max, SplineKnotSide.Left)
            : Edge.Curve.Evaluate(Edge.Interval.Min, SplineKnotSide.Right);

        public Vector3d Direction(bool end)
        {
            var tangent = Jet(end).FirstDerivative;
            return PlanarTrimDirection(Reversed ? tangent.Scale(-1) : tangent);
        }

        public BrepVertexId? Vertex(bool end) => AtMaximum(end) ? Edge.EndVertex : Edge.StartVertex;

        public PlanarTrimUse Restrict(double first, double last) => this with { Edge = Edge with { Interval = new(first, last) } };
    }
}
