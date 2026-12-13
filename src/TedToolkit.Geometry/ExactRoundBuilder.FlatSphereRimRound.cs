// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the coaxial sphere/plane section and split rim insertion in SolidCore's blend/fillet_exact.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundFlatSphereRim(Brep body, BrepEdgeRound first, BrepEdgeRound last, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId firstFace, out BrepFaceId lastFace)
    {
        rounded = null;
        firstFace = lastFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (first.Edge == last.Edge || first.Radius != last.Radius || !(first.Radius > tolerance) ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Shells.Length) != (2, 3, 3, 2) ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            var sphereId = body.GetFace(new(0)).SurfaceLabel is SphereFaceLabel ? new BrepFaceId(0) : new BrepFaceId(1);
            BrepFaceId capId = new(1 - sphereId.Index);
            var sphere = body.GetFace(sphereId);
            var cap = body.GetFace(capId);
            if (sphere is not { SurfaceLabel: SphereFaceLabel label, Loops.Length: 1, ProceduralBlend: null, ProceduralSweep: null,
                    DraftedSurface: null, ModeledDomain: { } sphereBounds } ||
                cap is not { Plane: { } plane, Loops.Length: 1, SurfaceLabel: null, ProceduralBlend: null,
                    ProceduralSweep: null, DraftedSurface: null } ||
                !sphere.NurbsForm.LiesOnAnalyticSupport(new SphereSurface3d(label.Frame, label.Radius)) ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            var sphereLoop = body.GetLoop(sphere.Loops[0]);
            var capLoop = body.GetLoop(cap.Loops[0]);
            if (sphereLoop.Edges.Length != 4 || capLoop.TrimCount != 2 || sphereLoop.TrimCount is < 4 or > 5)
                return false;
            BrepEdgeId seamId = new(3 - first.Edge.Index - last.Edge.Index);
            var seam = body.GetEdge(seamId);
            if (seam.StartVertex is not { } pole || seam.EndVertex is not { } at || pole == at ||
                body.GetRadialEdgeUses(seamId) is not [var sa, var sb] || sa.Face != sphereId || sb.Face != sphereId ||
                sa.LoopIndex != 0 || sb.LoopIndex != 0 || sa.IsUpper == sb.IsUpper)
                return false;
            var swap = body.GetEdge(last.Edge).StartVertex == at;
            if (swap)
                (first, last) = (last, first);
            var a = body.GetEdge(first.Edge);
            var b = body.GetEdge(last.Edge);
            var pickup = body.GetVertex(at).Point;
            if (a.StartVertex != at || a.EndVertex is not { } opposite || opposite == at || opposite == pole ||
                b.StartVertex != opposite || b.EndVertex != at || a.MassAttribute is not null || b.MassAttribute is not null ||
                body.GetVertex(at).MassAttribute is not null || body.GetVertex(opposite).MassAttribute is not null ||
                !ReadFlatSphereRimGuide(body, first.Edge, sphereId, capId, sphereLoop, capLoop, sphereBounds, tolerance, cancellationToken, out var oldA) ||
                !ReadFlatSphereRimGuide(body, last.Edge, sphereId, capId, sphereLoop, capLoop, sphereBounds, tolerance, cancellationToken, out var oldB))
                return false;
            if (!plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
                return false;
            var sphereCenter = label.Frame.Origin;
            var height = plane.Origin.GetSignedProjection(sphereCenter, normal);
            if (height < 0)
            {
                normal = normal.Scale(-1);
                height = -height;
            }
            if (!(height > tolerance && height < label.Radius - tolerance) ||
                normal.Cross(label.Frame.ZAxis).Length * label.Radius > tolerance / 8 ||
                !SphereRimGuideIsOnCircle(oldA.Circle, oldB.Circle, sphereCenter.Along(normal, height), normal,
                    label.Radius, height, tolerance))
                return false;
            var oldCenter = sphereCenter.Along(normal, height);
            var south = sphereCenter.Along(normal, -label.Radius);
            if (body.GetVertex(pole).Point.OffsetFrom(south).Length > tolerance / 4 ||
                !pickup.OffsetFrom(oldCenter).TryNormalizeDirection(out var radial) ||
                !a.Curve.Evaluate(a.Interval.Midpoint).OffsetFrom(oldCenter).TryNormalizeDirection(out var firstDirection))
                return false;
            var handed = normal.Cross(radial).Dot(firstDirection);
            var cuttingPlane = new PlanarSurface3d(oldCenter, radial, normal.Cross(radial));
            if (!(Math.Abs(handed) >= 1 - AngularRoundoff) ||
                !TryCreateCircularRound(new(new SphereSurface3d(label.Frame, label.Radius), -first.Radius),
                    new(cuttingPlane, -first.Radius), pickup, Math.CopySign(Math.Tau, handed), out var ring, tolerance) ||
                !(ring.SecondRail.Circle.Radius > tolerance && ring.SecondRail.Circle.Radius < oldA.Circle.Radius - tolerance) ||
                !body.TryTraceRollingBallSpine(first.Edge, first.Radius, out var spine, tolerance / 8) ||
                !spine.TryEvaluate(a.Interval.Midpoint, out var witness))
                return false;
            var contact = spine.FirstFace == sphereId ? witness.FirstParameters : witness.SecondParameters;
            var latitude = SnapOpenParameter(contact.Y, sphereBounds.V, sphere.NurbsForm.KnotsV);
            if (!(sphereBounds.V.Min < latitude && latitude < sphereBounds.V.Max) ||
                !TryClipFlatSphereSeam(body, seamId, sphereLoop, sa, sb, sphereBounds, latitude, tolerance, out var shortened, out var seamA, out var seamB))
                return false;
            // Extract both halves from the same net so the two transverse sections share one geometric clock.
            var ringDomain = ring.Surface.ActiveSurfaceBounds;
            var partA = RingHalf(ringDomain.U.Min, ringDomain.U.Midpoint, a.Interval);
            var partB = RingHalf(ringDomain.U.Midpoint, ringDomain.U.Max, b.Interval);
            if (!TryAssembleFlatSphereRim(body, sphereId, capId, sphereBounds, latitude, pole, at, opposite, seamId, shortened,
                    sa.TrimIndex, sb.TrimIndex, seamA, seamB, oldA, oldB, partA, partB, ring, oldCenter, tolerance,
                    cancellationToken, out var candidate))
                return false;
            rounded = candidate;
            firstFace = new(swap ? 3 : 2);
            lastFace = new(swap ? 2 : 3);
            return true;

            BSplineSurface RingHalf(double lo, double hi, ParameterInterval clock) =>
                ring.Surface.Extract(new Bounds2d(new ParameterInterval(lo, hi), ringDomain.V))
                    .Reparameterize(new Bounds2d(clock, ringDomain.V));
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private sealed record FlatSphereGuide(BrepEdgeId Id, int SphereTrim, int CapTrim, BSplineCurve2d Latitude,
        HomogeneousBSplineCurve2d Planar, Circle3d Circle);

    private static bool ReadFlatSphereRimGuide(Brep body, BrepEdgeId id, BrepFaceId sphere, BrepFaceId cap, BrepLoop host,
        BrepLoop disk, Bounds2d bounds, double reach, CancellationToken token, [NotNullWhen(true)] out FlatSphereGuide? guide)
    {
        guide = null;
        var edge = body.GetEdge(id);
        if (body.GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face || a.LoopIndex != 0 || b.LoopIndex != 0)
            return false;
        if (a.Face == cap)
            (a, b) = (b, a);
        if (a.Face != sphere || b.Face != cap || edge.CurveLabel is not Circle3d ||
            !TryReadOpenCircle(edge, reach / 8, out var circle, out var sweep) || Math.Abs(sweep - Math.PI) > AngularRoundoff ||
            !body.TryBoundEdgeTrimGap(id, Math.Max(reach, edge.Tolerance / 2), out _, token) ||
            host.GetTrim(a.TrimIndex).ParameterCurve is not BSplineCurve2d { Degree: 1, ControlPoints: [var u, var v] } latitude ||
            disk.GetTrim(b.TrimIndex).ParameterCurve is not HomogeneousBSplineCurve2d planar ||
            !IsCompleteLinearTrim(latitude, edge.Interval) || u.Y != v.Y ||
            !bounds.U.Contains(u.X) || !bounds.U.Contains(v.X) ||
            Math.Abs(u.Y - bounds.V.Max) > AngularRoundoff * bounds.Height ||
            Math.Abs(Math.Abs(u.X - v.X) - bounds.Width / 2) > AngularRoundoff * bounds.Width ||
            planar.DomainStart != edge.Interval.Min || planar.DomainEnd != edge.Interval.Max)
            return false;
        foreach (var point in planar.ControlPoints)
            if (!(point.Weight > 0 && double.IsFinite(point.Weight)))
                return false;
        guide = new(id, a.TrimIndex, b.TrimIndex, latitude, planar, circle);
        return true;
    }

    private static bool SphereRimGuideIsOnCircle(Circle3d a, Circle3d b, Point3d center, Vector3d axis,
        double radius, double height, double tolerance)
    {
        var rim = CircularLineIntersection.HalfChordLength(radius, height);
        return Matches(a) && Matches(b);

        bool Matches(Circle3d circle) => Math.Abs(circle.Radius - rim) <= tolerance / 8 &&
            circle.Center.OffsetFrom(center).Length <= tolerance / 8 &&
            circle.Frame.ZAxis.Cross(axis).Length * rim <= tolerance / 8;
    }

    private static bool IsCompleteLinearTrim(BSplineCurve2d curve, ParameterInterval clock) =>
        curve.DomainStart == clock.Min && curve.DomainEnd == clock.Max &&
        curve.Knots is [var a, var b, var c, var d] && a == b && c == d;

    private static bool TryClipFlatSphereSeam(Brep body, BrepEdgeId id, BrepLoop loop, BrepEdgeUseReference a, BrepEdgeUseReference b,
        Bounds2d bounds, double latitude, double tolerance, out BrepEdge shortened,
        [NotNullWhen(true)] out BSplineCurve2d? trimA, [NotNullWhen(true)] out BSplineCurve2d? trimB)
    {
        var edge = body.GetEdge(id);
        shortened = default;
        trimA = trimB = null;
        if (!TryRead(a.TrimIndex, out var x, out var endA) || !TryRead(b.TrimIndex, out var y, out var endB) ||
            endA != endB || x.ControlPoints[0].X == y.ControlPoints[0].X ||
            !(edge.Interval.Min < endA && endA < edge.Interval.Max) ||
            !body.TryBoundEdgeTrimGap(id, Math.Max(tolerance, edge.Tolerance / 2), out _))
            return false;
        ParameterInterval clock = new(edge.Interval.Min, endA);
        shortened = edge with { Interval = clock };
        trimA = Keep(x);
        trimB = Keep(y);
        return true;

        bool TryRead(int index, [NotNullWhen(true)] out BSplineCurve2d? trim, out double end)
        {
            trim = null;
            end = 0;
            if (loop.GetTrim(index).ParameterCurve is not BSplineCurve2d { Degree: 1, ControlPoints: [var p, var q] } uv ||
                !IsCompleteLinearTrim(uv, edge.Interval) || p.X != q.X ||
                p.X != bounds.U.Min && p.X != bounds.U.Max || p.Y != bounds.V.Min ||
                Math.Abs(q.Y - bounds.V.Max) > AngularRoundoff * bounds.Height)
                return false;
            end = edge.Interval.Evaluate((latitude - p.Y) / (q.Y - p.Y));
            trim = uv;
            return true;
        }

        BSplineCurve2d Keep(BSplineCurve2d trim)
        {
            var form = BrepCurveGeometry.ReadExactAffineSpline(trim, clock)!;
            return BSplineCurve2d.FromPolynomialFit(form);
        }
    }

    private static bool TryAssembleFlatSphereRim(Brep source, BrepFaceId sphereId, BrepFaceId capId, Bounds2d sphereBounds,
        double latitude, BrepVertexId pole, BrepVertexId at, BrepVertexId opposite, BrepEdgeId seamId, BrepEdge shortened,
        int seamIndexA, int seamIndexB, BSplineCurve2d seamA, BSplineCurve2d seamB, FlatSphereGuide first, FlatSphereGuide last,
        BSplineSurface partA, BSplineSurface partB, CircularRoundPatch ring, Point3d oldCenter, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result, double junctionRoundoff = 0)
    {
        result = null;
        var sphere = source.GetFace(sphereId);
        var cap = source.GetFace(capId);
        var oldSphere = source.GetLoop(sphere.Loops[0]);
        var oldCap = source.GetLoop(cap.Loops[0]);
        var a = partA.ActiveSurfaceBounds;
        var b = partB.ActiveSurfaceBounds;
        if (a.V != b.V)
            return false;
        var v = a.V;
        var firstSphere = partA.CreateIsoCurveAtV(v.Min);
        var lastSphere = partB.CreateIsoCurveAtV(v.Min);
        var firstCap = partA.CreateIsoCurveAtV(v.Max);
        var lastCap = partB.CreateIsoCurveAtV(v.Max);
        var seamAt = partA.CreateIsoCurveAtU(a.U.Min);
        var seamOpposite = partA.CreateIsoCurveAtU(a.U.Max);
        if (!SameMeridian(seamAt, partB.CreateIsoCurveAtU(b.U.Max)) ||
            !SameMeridian(seamOpposite, partB.CreateIsoCurveAtU(b.U.Min)))
            return false;
        var center = cap.Plane!.GetParameters(oldCenter);
        var radius = ring.SecondRail.Circle.Radius;
        var capTrimA = ShrinkCapTrim(first.Planar, radius / first.Circle.Radius);
        var capTrimB = ShrinkCapTrim(last.Planar, radius / last.Circle.Radius);
        var sphereTrimA = MoveLatitude(first.Latitude);
        var sphereTrimB = MoveLatitude(last.Latitude);

        var vertices = source.Vertices.ToArray().ToList();
        vertices[at.Index] = vertices[at.Index] with { Point = seamAt.ControlPoints[0] };
        vertices[opposite.Index] = vertices[opposite.Index] with { Point = seamOpposite.ControlPoints[0] };
        BrepVertexId capAt = new(vertices.Count);
        BrepVertexId capOpposite = new(vertices.Count + 1);
        vertices.Add(new(seamAt.ControlPoints[^1]) { Tolerance = tolerance });
        vertices.Add(new(seamOpposite.ControlPoints[^1]) { Tolerance = tolerance });
        var edges = source.Edges.ToArray().ToList();
        var circleOnSphere = ring.FirstRail.Circle;
        var circleOnCap = ring.SecondRail.Circle;
        if (!FitsCircle(firstSphere, circleOnSphere) || !FitsCircle(lastSphere, circleOnSphere) ||
            !FitsCircle(firstCap, circleOnCap) || !FitsCircle(lastCap, circleOnCap))
            return false;
        edges[first.Id.Index] = edges[first.Id.Index] with { Curve = firstSphere, CurveLabel = circleOnSphere };
        edges[last.Id.Index] = edges[last.Id.Index] with { Curve = lastSphere, CurveLabel = circleOnSphere };
        edges[seamId.Index] = shortened;
        var capA = AppendEdge(firstCap, capAt, capOpposite, circleOnCap);
        var capB = AppendEdge(lastCap, capOpposite, capAt, circleOnCap);
        var joinAt = AppendEdge(seamAt, at, capAt);
        var joinOpposite = AppendEdge(seamOpposite, opposite, capOpposite);
        var sphereTrims = ReadLoop(oldSphere);
        foreach (var trim in sphereTrims)
            if (trim.Edge is null && trim.SingularVertex != pole)
                return false;
        sphereTrims[first.SphereTrim] = sphereTrims[first.SphereTrim] with { ParameterCurve = sphereTrimA };
        sphereTrims[last.SphereTrim] = sphereTrims[last.SphereTrim] with { ParameterCurve = sphereTrimB };
        sphereTrims[seamIndexA] = sphereTrims[seamIndexA] with { ParameterCurve = seamA };
        sphereTrims[seamIndexB] = sphereTrims[seamIndexB] with { ParameterCurve = seamB };
        var capTrims = ReadLoop(oldCap);
        capTrims[first.CapTrim] = capTrims[first.CapTrim] with { Edge = capA, ParameterCurve = capTrimA };
        capTrims[last.CapTrim] = capTrims[last.CapTrim] with { Edge = capB, ParameterCurve = capTrimB };
        var loops = source.Loops.ToArray().ToList();
        loops[sphere.Loops[0].Index] = new(sphereTrims);
        loops[cap.Loops[0].Index] = new(capTrims);
        BrepLoopId loopA = new(loops.Count);
        BrepLoopId loopB = new(loops.Count + 1);
        loops.Add(MakeBandLoop(a.U, first.Id, capA, joinAt, joinOpposite));
        loops.Add(MakeBandLoop(b.U, last.Id, capB, joinOpposite, joinAt));
        BrepFaceId faceA = new(2), faceB = new(3);
        var shells = new BrepShell[source.Shells.Length];
        bool? materialSide = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = source.Shells[i];
            if (shell.Faces.Length != 2 || shell.AuthoredFaces.Length != 2 || shell.Vertex is not null || !shell.WireEdges.IsEmpty)
                return false;
            var sides = shell.Faces.ToArray();
            var sphereUse = sides.Single(use => use.Face == sphereId);
            var capUse = sides.Single(use => use.Face == capId);
            var reverse = !(sphereUse.IsReversed ^ sphereTrims[first.SphereTrim].IsReversed);
            if ((sphereUse.IsReversed ^ sphereTrims[last.SphereTrim].IsReversed) == reverse ||
                (capUse.IsReversed ^ capTrims[first.CapTrim].IsReversed) != reverse ||
                (capUse.IsReversed ^ capTrims[last.CapTrim].IsReversed) != reverse)
                return false;
            if (!source.GetRegion(shell.Region).IsVoid)
                materialSide = reverse;
            shells[i] = new(shell.Region, [.. sides, new(faceA, reverse), new(faceB, reverse)]);
        }
        if (materialSide is not { } side)
            return false;
        var faces = source.Faces.ToArray().ToList();
        faces[sphereId.Index] = new BrepFace(sphere.NurbsForm, sphere.Loops.ToArray(), sphere.FirstSideIsReversed, sphere.MassAttribute,
            new Bounds2d(sphereBounds.U, new ParameterInterval(sphereBounds.V.Min, latitude)), sphere.SurfaceLabel).WithTolerance(sphere.Tolerance);
        faces.Add(new(partA, [loopA], side, surfaceLabel: ring.SurfaceLabel));
        faces.Add(new(partB, [loopB], side, surfaceLabel: ring.SurfaceLabel));
        var radial = new BrepEdgeUseReference[]?[edges.Count];
        radial[seamId.Index] = source.GetAuthoredRadialUses(seamId.Index);
        var candidate = BuildCandidate();
        for (var i = 0; i < edges.Count; i++)
        {
            token.ThrowIfCancellationRequested();
            var edge = edges[i];
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                edge.Curve.Evaluate(edge.Interval.Min).OffsetFrom(vertices[start.Index].Point).Length > tolerance ||
                edge.Curve.Evaluate(edge.Interval.Max).OffsetFrom(vertices[end.Index].Point).Length > tolerance ||
                !candidate.TryBoundEdgeTrimGap(new(i), i == seamId.Index ? Math.Max(tolerance, edge.Tolerance / 2) : tolerance, out _, token))
                return false;
        }
        var validation = candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token);
        if (!validation.IsValid)
        {
            if (!(junctionRoundoff > 0) || validation.ToleranceGaps is not { UnmeasuredGapCount: 0 } gaps || gaps.Issues.IsEmpty ||
                validation.Findings.Any(finding => finding.Severity != BrepValidationSeverity.Warning &&
                    (finding.Kind != BrepValidationKind.ToleranceGap || finding.Entity != BrepTopologyEntity.Vertex || finding.Index != at.Index)))
                return false;
            var largest = 0d;
            foreach (var issue in gaps.Issues)
            {
                if (issue.Vertex != at || !(issue.Distance <= junctionRoundoff))
                    return false;
                largest = Math.Max(largest, issue.Distance);
            }
            // Full validation compares the actual incident face lifts to half the vertex zone.
            var junction = vertices[at.Index];
            vertices[at.Index] = junction with { Tolerance = Math.Max(junction.Tolerance, Math.BitIncrement(2 * largest)) };
            candidate = BuildCandidate();
            if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid)
                return false;
        }
        result = candidate;
        return true;

        Brep BuildCandidate() => new(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells,
            source.Regions.ToArray(), radial, tolerance: source.Tolerance);

        bool SameMeridian(BSplineCurve left, BSplineCurve right) =>
            left.TryBoundCorrespondenceGap(v, right, v, out var gap, cancellationToken: token) && gap <= tolerance / 4;

        BrepEdgeId AppendEdge(BSplineCurve curve, BrepVertexId start, BrepVertexId end, Circle3d? label = null)
        {
            BrepEdgeId id = new(edges.Count);
            edges.Add(new(curve, new(curve.DomainStart, curve.DomainEnd), start, end) { CurveLabel = label, Tolerance = tolerance });
            return id;
        }

        BrepLoop MakeBandLoop(ParameterInterval u, BrepEdgeId low, BrepEdgeId high, BrepEdgeId start, BrepEdgeId end) =>
            new(new BrepEdgeUse[]
            {
                new(low, false, BrepPrimitives.RingIsoTrim(new(u.Min, v.Min, 0), new(u.Max, v.Min, 0), u)),
                new(end, false, BrepPrimitives.RingIsoTrim(new(u.Max, v.Min, 0), new(u.Max, v.Max, 0), v)),
                new(high, true, BrepPrimitives.RingIsoTrim(new(u.Min, v.Max, 0), new(u.Max, v.Max, 0), u)),
                new(start, true, BrepPrimitives.RingIsoTrim(new(u.Min, v.Min, 0), new(u.Min, v.Max, 0), v)),
            });

        BSplineCurve2d MoveLatitude(BSplineCurve2d trim) =>
            new(trim.Degree, [new(trim.ControlPoints[0].X, latitude), new(trim.ControlPoints[1].X, latitude)], trim.Knots);

        HomogeneousBSplineCurve2d ShrinkCapTrim(HomogeneousBSplineCurve2d trim, double scale)
        {
            var controls = trim.ControlPoints.ToArray();
            for (var i = 0; i < controls.Length; i++)
            {
                var point = controls[i];
                var x = center.X * point.Weight;
                var y = center.Y * point.Weight;
                controls[i] = new(new(Math.FusedMultiplyAdd(scale, point.Numerator.X - x, x),
                    Math.FusedMultiplyAdd(scale, point.Numerator.Y - y, y)), point.Weight);
            }
            return new(trim.Degree, controls, trim.Knots);
        }

        static BrepTrim[] ReadLoop(BrepLoop loop) => Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
        static bool FitsCircle(BSplineCurve curve, Circle3d circle) =>
            HomogeneousBSplineCurve.MatchesConic(curve, circle.Frame, circle.Radius, circle.Radius);
    }
}
