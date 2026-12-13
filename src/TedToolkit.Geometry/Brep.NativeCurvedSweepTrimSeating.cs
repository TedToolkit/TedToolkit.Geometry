// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/face/p3.rs::create_uv_trim_curves and
// topology/face/p2.rs::fix_uv_trim_curves_notified, for regular HCR joints.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TrySeatNativeSweepGuideTrims(int firstNewVertex, CancellationToken cancellationToken)
    {
        var loops = (BrepLoop[])_loops.Clone();
        var edited = new HashSet<BrepEdgeId>();
        foreach (var face in _faces)
        {
            var surface = face.Surface;
            var domain = surface.ActiveSurfaceBounds;
            foreach (var id in face.Loops)
            {
                var loop = GetLoop(id);
                BrepTrim[]? trims = null;
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (ReadFaceVertexUse(loop, i, reversed: false) is not { } vertex || vertex.Index < firstNewVertex)
                        continue;
                    var previous = (i + loop.TrimCount - 1) % loop.TrimCount;
                    var outgoing = trims?[i] ?? loop.GetTrim(i);
                    var incoming = trims?[previous] ?? loop.GetTrim(previous);
                    if (outgoing.Edge is not { } outEdge || incoming.Edge is not { } inEdge || outEdge == inEdge)
                        return null;
                    var start = EvaluateParameterTrim(outgoing, 0);
                    var end = EvaluateParameterTrim(incoming, 1);
                    var uvGap = start.DistanceTo(end);

                    // CreateUVTrimCurves only asks to close a nonzero scaled joint gap.
                    const double effectiveZero = 1e-12;
                    if (uvGap <= effectiveZero * (1 + Math.Max(Math.Abs(start.X), Math.Abs(start.Y))) ||
                        uvGap > domain.MinimumLength / 20)
                        continue;
                    if (!TryProjectFaceVertexUse(face, loop, reversed: false, i, out var projection, cancellationToken) ||
                        !TrySeatNativeSweepTrimEnd(outgoing, surface, projection.Parameters, atStart: !outgoing.IsReversed,
                            out var seatedOutgoing) ||
                        !TrySeatNativeSweepTrimEnd(incoming, surface, projection.Parameters, atStart: incoming.IsReversed,
                            out var seatedIncoming))
                        return null;

                    trims ??= Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                    trims[i] = seatedOutgoing;
                    trims[previous] = seatedIncoming;
                    edited.Add(outEdge);
                    edited.Add(inEdge);
                }
                if (trims is not null)
                    loops[id.Index] = new(trims, loop.Vertex);
            }
        }

        if (edited.Count == 0)
            return this;
        var body = new Brep(_vertices, _edges, loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        // A retained edge already covering the edited trim does not spend any tolerance.
        foreach (var edge in edited)
        {
            var budget = Math.Max(Tolerance, GetEdge(edge).Tolerance);
            if (!body.TryBoundEdgeTrimGap(edge, budget, out _, cancellationToken, usePiecewiseSplineProof: true))
                return null;
        }
        return body;
    }

    private static bool TrySeatNativeSweepTrimEnd(BrepTrim trim, BSplineSurface surface, Point2d target, bool atStart,
        out BrepTrim result)
    {
        result = trim;
        var span = new ParameterInterval(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd);
        var spline = BrepCurveGeometry.ToBoundedSpline(trim.ParameterCurve, span, 0);
        if (!spline.IsClamped || spline.ControlPoints.Length < 2)
            return false;
        foreach (var weight in spline.Weights)
            if (weight != 1)
                return false;
        var domain = surface.ActiveSurfaceBounds;
        var points = spline.ControlPoints.ToArray();
        var index = atStart ? 0 : points.Length - 1;
        var nextIndex = atStart ? 1 : points.Length - 2;
        var point = new Point2d(points[index].X, points[index].Y);
        var next = new Point2d(points[nextIndex].X, points[nextIndex].Y);
        if (point == target)
            return true;

        // The pinned end move stops at the first control leg when it reaches
        // twenty times the gap, both in UV and on the lifted surface polygon.
        // A degree-one two-pole trim always stops at its other endpoint.
        if (points.Length > 2)
        {
            const double reach = 20;
            var lift = Lift(point);
            var surfaceLeg = Math.Sqrt(Lift(next).OffsetFrom(lift).LengthSquared);
            var surfaceGap = Math.Sqrt(Lift(target).OffsetFrom(lift).LengthSquared);
            if (!(next.DistanceTo(point) >= reach * target.DistanceTo(point) && surfaceLeg >= reach * surfaceGap))
                return false;
        }

        points[index] = new(target.X, target.Y, points[index].Z);
        result = trim with { ParameterCurve = new BSplineCurve(spline.Degree, points, spline.Knots, spline.Weights) };
        return true;

        Point3d Lift(Point2d uv)
        {
            uv = domain.Clamp(uv);
            return surface.Evaluate(uv.X, uv.Y);
        }
    }
}