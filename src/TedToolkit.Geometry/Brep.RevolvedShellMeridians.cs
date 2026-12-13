// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Prepares the regular revolved meridians of the pinned SolidCore #4567 shell.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

internal sealed record RevolvedShellMeridianPlan(Frame3d Frame, bool Clockwise, BrepEdgeId Mouth,
    RevolvedShellMeridian[] Meridians);

internal sealed record RevolvedShellMeridian(BrepFaceId Face, BrepEdgeId Seam, BrepEdgeId? LowerRim,
    BrepEdgeId UpperRim, BSplineCurve Source, BSplineCurve Inset, double FormDeviation);

public sealed partial class Brep
{
    private sealed record RevolvedShellSource(BrepFaceId Face, BrepEdgeId Seam, BrepEdgeId? LowerRim,
        BrepEdgeId UpperRim, BSplineCurve Curve, bool Clockwise);

    internal bool TryPrepareRevolvedShellMeridians(BrepFaceId cap, double wall, double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out RevolvedShellMeridianPlan? plan)
    {
        plan = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (!(wall > 0 && double.IsFinite(wall) && tolerance > 0 && double.IsFinite(tolerance)) ||
            (uint)cap.Index >= (uint)_faces.Length || _faces.Length is < 3 or > 17 ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return false;
        try
        {
            var capFace = GetFace(cap);
            if (capFace is not { Plane: { } plane, Loops: [var capLoop], ProceduralBlend: null,
                    ProceduralSweep: null, DraftedSurface: null } ||
                GetLoop(capLoop).Edges is not [var capTrim] || GetLoop(capLoop).TrimCount != 1)
                return false;
            var mouth = GetEdge(capTrim.Edge);
            if (mouth is not { CurveLabel: Circle3d circle, StartVertex: { } anchor } || mouth.EndVertex != anchor ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return false;

            var reach = Math.Min(tolerance / 8, 1e-8);
            var axis = plane.Normal.Scale(ReadOutwardFaceUse(cap).IsReversed ? -1 : 1);
            if (Math.Abs(axis.Dot(circle.Frame.ZAxis)) < 1 - CertifiedGeometry.Gamma(64) ||
                Math.Abs(circle.Frame.Origin.OffsetFrom(plane.Origin).Dot(axis)) > reach)
                return false;

            var pole = _vertices.MinBy(vertex => vertex.Point.GetSignedProjection(circle.Frame.Origin, axis)).Point;
            var height = circle.Frame.Origin.GetSignedProjection(pole, axis);
            var radial = GetVertex(anchor).Point.OffsetFrom(circle.Frame.Origin);
            if (!(height > wall) || Math.Abs(radial.Length - circle.Radius) > reach ||
                !Frame3d.TryCreateFromStep(pole, axis, radial, out var frame) ||
                circle.Frame.Origin.OffsetFrom(pole.Along(frame.ZAxis, height)).Length > reach)
                return false;

            var ordered = new RevolvedShellSource[_faces.Length - 1];
            var sources = new Dictionary<BrepEdgeId, RevolvedShellSource>();
            for (var i = 0; i < _faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var face = new BrepFaceId(i);
                if (face == cap)
                    continue;
                if (!TryReadRevolvedShellSource(face, frame, reach, cancellationToken, out var source) ||
                    !sources.TryAdd(source.UpperRim, source))
                    return false;
            }
            BrepEdgeId? key = capTrim.Edge;
            for (var i = ordered.Length - 1; i >= 0; i--)
            {
                if (key is not { } rim || !sources.Remove(rim, out var source))
                    return false;
                ordered[i] = source;
                key = source.LowerRim;
            }
            var first = ordered[0];
            var last = ordered[^1];
            if (key is not null || first.Curve.ControlPoints[0] != default ||
                last.Curve.ControlPoints[^1].OffsetFrom(new(circle.Radius, height, 0)).Length > reach)
                return false;

            var meridians = new RevolvedShellMeridian[ordered.Length];
            Point3d? prior = null;
            for (var i = 0; i < ordered.Length; i++)
            {
                var source = ordered[i];
                if (source.Clockwise != first.Clockwise)
                    return false;
                if (i > 0)
                {
                    var before = ordered[i - 1].Curve.EvaluateJet(1, SplineKnotSide.Left);
                    var after = source.Curve.EvaluateJet(0);
                    if (after.Position.OffsetFrom(before.Position).Length > reach ||
                        !before.FirstDerivative.TryNormalizeDirection(out var a) ||
                        !after.FirstDerivative.TryNormalizeDirection(out var b) || a.Subtract(b).Length > 1e-10)
                        return false;
                }
                if (!RevolvedMeridianOffset.TryFit(source.Curve, wall, tolerance / 2, prior, cancellationToken, out var inset, out var bound))
                    return false;
                meridians[i] = new(source.Face, source.Seam, source.LowerRim, source.UpperRim, source.Curve, inset, bound);
                prior = inset.ControlPoints[^1];
            }
            plan = new(frame, first.Clockwise, capTrim.Edge, meridians);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadRevolvedShellSource(BrepFaceId id, Frame3d frame, double reach, CancellationToken cancellationToken,
        [NotNullWhen(true)] out RevolvedShellSource? source)
    {
        source = null;
        var face = GetFace(id);
        if (face is not { Loops: [var faceLoop], SurfaceLabel: null, Plane: null, ProceduralBlend: null,
            ProceduralSweep: null, DraftedSurface: null } ||
            face.Surface is not { DegreeU: 3, DegreeV: 2, ControlPointCountU: 4, ControlPointCountV: 9,
                Weights.Length: 36 } form ||
            !form.KnotsU.SequenceEqual([0, 0, 0, 0, 1, 1, 1, 1]) ||
            !form.KnotsV.SequenceEqual([0, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1]) ||
            !TryReadMeridianBoundary(GetLoop(faceLoop), out var seam, out var low, out var high))
            return false;

        var top = frame.ToLocal(form.ControlPoints[27]);
        if (!(top.X > reach))
            return false;
        var clockwise = frame.ToLocal(form.ControlPoints[28]).Y < 0;
        var direction = clockwise ? -1 : 1;
        var controls = new Point3d[4];
        ReadOnlySpan<int> x = [1, 1, 0, -1, -1, -1, 0, 1, 1];
        ReadOnlySpan<int> y = [0, 1, 1, 1, 0, -1, -1, -1, 0];
        for (var row = 0; row < controls.Length; row++)
        {
            var center = frame.ToLocal(form.ControlPoints[row * 9]);
            if (center.X < 0 || center.Y != 0)
                return false;
            controls[row] = new(center.X, center.Z, 0);
            for (var orbit = 0; orbit < 9; orbit++)
            {
                var index = row * 9 + orbit;
                var expected = Place(new(center.X * x[orbit], center.X * y[orbit] * direction, center.Z));
                if (Math.Abs(form.Weights[index] - ((orbit & 1) == 0 ? 1 : Math.Sqrt(.5))) > 1e-14 ||
                    !CurveGapQueries.TryBoundPointDistance(form.ControlPoints[index], expected, out var error) || error > reach)
                    return false;
            }
        }
        if ((controls[0].X == 0) != (low is null) || controls[^1].X <= reach)
            return false;

        var wallUv = face.Surface.ActiveSurfaceBounds.Midpoint;
        var point = frame.ToLocal(form.Evaluate(wallUv.X, wallUv.Y));
        var radial = frame.XAxis.Scale(point.X).Add(frame.YAxis.Scale(point.Y));
        if (!radial.TryNormalizeDirection(out var outer) ||
            !TryGetFaceNormalAtUv(ReadOutwardFaceUse(id), wallUv, out var normal) ||
            normal.Direction.Dot(outer) <= normal.ErrorBound)
            return false;

        var curve = new BSplineCurve(3, controls, [0, 0, 0, 0, 1, 1, 1, 1]);
        var world = new BSplineCurve(3, Array.ConvertAll(controls, c => Place(new(c.X, 0, c.Y))), curve.Knots);
        var edge = GetEdge(seam);
        var reverse = edge.Curve.Evaluate(edge.Interval.Min).OffsetFrom(world.ControlPoints[^1]).Length <
            edge.Curve.Evaluate(edge.Interval.Min).OffsetFrom(world.ControlPoints[0]).Length;
        if (!world.TryBoundCorrespondenceGap(new(0, 1), edge.Curve, edge.Interval, out var gap, reverse, cancellationToken) ||
            gap > reach)
            return false;
        source = new(id, seam, low, high, curve, clockwise);
        return true;

        Point3d Place(Point3d p) =>
            frame.Origin.Along(frame.XAxis, p.X).Along(frame.YAxis, p.Y).Along(frame.ZAxis, p.Z);
    }

    private bool TryReadMeridianBoundary(BrepLoop loop, out BrepEdgeId seam, out BrepEdgeId? lower, out BrepEdgeId upper)
    {
        seam = default;
        lower = null;
        upper = default;
        if (loop.TrimCount is not (3 or 4))
            return false;
        Span<BrepEdgeId?> sides = stackalloc BrepEdgeId?[4];
        Span<bool> seen = stackalloc bool[4];
        sides.Clear();
        seen.Clear();
        ReadOnlySpan<Point3d> corners = [default, new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)];
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            var range = trim.Edge is { } edge ? GetEdge(edge).Interval :
                new ParameterInterval(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd);
            if (BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, range) is not
                { Degree: 1, ControlPoints: [var a, var b] } pcurve ||
                !(pcurve.Weights.IsEmpty || pcurve.Weights is [var first, var second] && first == second && first > 0))
                return false;
            for (var side = 0; side < 4; side++)
            {
                var c = corners[side];
                var d = corners[(side + 1) % 4];
                if (a.OffsetFrom(c).Length > 1e-12 || b.OffsetFrom(d).Length > 1e-12)
                {
                    if (a.OffsetFrom(d).Length > 1e-12 || b.OffsetFrom(c).Length > 1e-12)
                        continue;
                }
                if (seen[side] || trim.Edge is null && side != 3)
                    return false;
                seen[side] = true;
                sides[side] = trim.Edge;
                break;
            }
        }
        if (!seen[0] || !seen[1] || !seen[2] || (loop.TrimCount == 4 && !seen[3]) ||
            sides[0] is not { } paired || sides[2] != paired || sides[1] is not { } last ||
            last == paired || sides[3] == paired || sides[3] == last)
            return false;
        (seam, lower, upper) = (paired, sides[3], last);
        return true;
    }
}
