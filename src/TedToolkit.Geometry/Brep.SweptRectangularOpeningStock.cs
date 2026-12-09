// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Recognizes the three-span rectangular stock of SolidCore shell #566.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record SweptRectangularOpeningStock(Frame3d Frame, double HalfWidth, double HalfDepth, double Entry,
        double Radius, double Exit, BrepFaceId End, double BoundaryFit, BrepFaceId[] FaceByBandRole);

    private readonly record struct RectangularSweepPatch(BrepFaceId Face, BrepEdgeId Exit, BSplineSurface Form);

    private SweptRectangularOpeningStock? TryReadSweptRectangularOpening(BrepFaceId opening, double wall, double tolerance,
        CancellationToken cancellationToken)
    {
        if ((_faces.Length, _edges.Length, _vertices.Length) != (14, 28, 16) || !IsManifoldSolid ||
            GetMaterialCensus() != (1, 0) || !(wall > 0 && double.IsFinite(wall)))
            return null;
        try
        {
            return ReadStock();
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        SweptRectangularOpeningStock? ReadStock()
        {
            var planes = Enumerable.Range(0, _faces.Length).Select(i => new BrepFaceId(i))
                .Where(id => GetFace(id).Plane is not null).ToArray();
            if (planes.Length != 2 || !planes.Contains(opening))
                return null;
            var end = planes[0] == opening ? planes[1] : planes[0];
            var entering = GetFaceEdgeIds(opening);
            var leaving = GetFaceEdgeIds(end);
            if (entering.Length != 4 || leaving.Length != 4 || ReadRing(entering) is not { } first ||
                ReadRing(leaving) is not { } last)
                return null;

            var fit = Math.Min(tolerance, Tolerance);
            if (!(fit > 0 && fit < wall / 64) ||
                ReadRoundPlane(opening, first.Center, fit) is not { } startPlane ||
                ReadRoundPlane(end, first.Center, fit) is not { } endPlane)
                return null;
            var x = endPlane.Normal;
            var z = startPlane.Normal.Scale(-1);
            if (!(Math.Abs(x.Dot(z)) <= CertifiedGeometry.Gamma(256)) ||
                !Frame3d.TryReadOrthonormalAxes(first.Center, x, z.Cross(x), out var frame))
                return null;
            var scale = Math.Max(1, Math.Max(first.Center.MaximumMagnitude, last.Center.MaximumMagnitude));
            var resolution = ((RoundedInterval)scale).TightMultiply(CertifiedGeometry.Gamma(1024)).High;
            if (!(resolution > 0 && resolution <= fit / 16))
                return null;

            var visited = new HashSet<BrepFaceId> { opening, end };
            var firstBand = ReadBand(entering, visited, resolution, cancellationToken);
            if (firstBand is null)
                return null;
            var firstJointEdges = firstBand.Select(face => face.Exit).ToArray();
            var secondBand = ReadBand(firstJointEdges, visited, resolution, cancellationToken);
            if (secondBand is null)
                return null;
            var lastJointEdges = secondBand.Select(face => face.Exit).ToArray();
            var lastBand = ReadBand(lastJointEdges, visited, resolution, cancellationToken);
            if (lastBand is null || visited.Count != _faces.Length || !lastBand.Select(face => face.Exit).ToHashSet().SetEquals(leaving) ||
                ReadRing(firstJointEdges) is not { } firstJoint || ReadRing(lastJointEdges) is not { } lastJoint)
                return null;

            var startLocal = first.Corners.Select(point => frame.ToLocal(point)).ToArray();
            var lastLocal = frame.ToLocal(last.Center);
            var beginBend = frame.ToLocal(firstJoint.Center);
            var endBend = frame.ToLocal(lastJoint.Center);
            var halfWidth = startLocal.Max(point => Math.Abs(point.X));
            var halfDepth = startLocal.Max(point => Math.Abs(point.Y));
            var entry = beginBend.Z;
            var radius = endBend.X;
            var exit = lastLocal.X - radius;
            var roundEnd = entry + radius;
            var boundaryFit = wall / 16;
            if (!(halfWidth > 2 * wall && halfDepth > 2 * wall && radius > 2 * halfWidth &&
                    entry > 2 * halfWidth && exit > 2 * halfWidth &&
                    Math.Abs(beginBend.X) <= resolution && Math.Abs(beginBend.Y) <= resolution &&
                    Math.Abs(endBend.Y) <= resolution && Math.Abs(lastLocal.Y) <= resolution &&
                    Math.Abs(endBend.Z - roundEnd) <= resolution && Math.Abs(lastLocal.Z - roundEnd) <= resolution) ||
                !HasCorners(first.Corners, isEnd: false) || !HasCorners(last.Corners, isEnd: true))
                return null;

            var faceByBandRole = new BrepFaceId[12];
            if (!HasSeparatedBand(firstBand, 0) || !HasSeparatedBand(secondBand, 1) || !HasSeparatedBand(lastBand, 2))
                return null;
            // The four front-side slabs, four bent supports and four final-side slabs
            // exclude the open inset. A material witness fixes the retained side near the mouth.
            var witness = frame.ToWorld(new Point3d(0, 0, entry / 2));
            cancellationToken.ThrowIfCancellationRequested();
            var hit = ClassifyPoint(witness, includeBoundary: false);
            if (hit.Region is not { } region || GetRegion(region) is not { IsExterior: false, IsVoid: false } ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;
            return new(frame, halfWidth, halfDepth, entry, radius, exit, end, boundaryFit, faceByBandRole);

            bool HasCorners(Point3d[] corners, bool isEnd)
            {
                var occupied = 0;
                foreach (var corner in corners)
                {
                    var p = SweepOpeningLocal(frame, corner);
                    var horizontal = isEnd ? p.Z.TightSubtract(roundEnd) : p.X;
                    var normal = isEnd ? p.X.TightSubtract(lastLocal.X) : p.Z;
                    var xPositive = horizontal.Low > 0;
                    var yPositive = p.Y.Low > 0;
                    if (!(normal.Magnitude <= resolution &&
                        horizontal.TightSubtract(xPositive ? halfWidth : -halfWidth).Magnitude <= resolution &&
                        p.Y.TightSubtract(yPositive ? halfDepth : -halfDepth).Magnitude <= resolution))
                        return false;
                    occupied |= 1 << ((xPositive ? 1 : 0) | (yPositive ? 2 : 0));
                }
                return occupied == 15;
            }

            bool HasSeparatedBand(RectangularSweepPatch[] band, int stage)
            {
                var count = 0;
                foreach (var patch in band)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var coordinates = Array.ConvertAll(patch.Form.ControlPoints.ToArray(), point => SweepOpeningLocal(frame, point));
                    var role = ClassifyBand(coordinates, patch.Form, stage);
                    if (role == 0 || (count & role) != 0)
                        return false;
                    faceByBandRole[4 * stage + SweptRectangleRoleIndex(role)] = patch.Face;
                    count |= role;
                }
                return count == 15;
            }

            int ClassifyBand(RoundedVector3d[] controls, BSplineSurface form, int stage)
            {
                if (controls.All(point => point.Y.TightSubtract(halfDepth).Magnitude <= boundaryFit))
                    return 1;
                if (controls.All(point => point.Y.TightAdd(halfDepth).Magnitude <= boundaryFit))
                    return 2;
                // At either join, a straight side or a bent side may extend by the fitted
                // station drift. A point in that overlap changes the alternative radius
                // or straight coordinate by at most boundaryFit beyond its own side band.
                // Twice that margin is strictly less than the wall distance.
                if (stage == 0)
                {
                    if (controls.Any(point => point.Z.High > entry + boundaryFit))
                        return 0;
                    if (controls.All(point => point.X.TightSubtract(halfWidth).Magnitude <= boundaryFit))
                        return 4;
                    return controls.All(point => point.X.TightAdd(halfWidth).Magnitude <= boundaryFit) ? 8 : 0;
                }
                if (stage == 2)
                {
                    if (controls.Any(point => point.X.Low < radius - boundaryFit))
                        return 0;
                    if (controls.All(point => point.Z.TightSubtract(roundEnd - halfWidth).Magnitude <= boundaryFit))
                        return 4;
                    return controls.All(point => point.Z.TightSubtract(roundEnd + halfWidth).Magnitude <= boundaryFit) ? 8 : 0;
                }
                if (controls.Any(point => point.Z.Low < entry - boundaryFit || point.X.High > radius + boundaryFit))
                    return 0;
                var inner = HasRadialBand(controls, form, entry, radius, radius - halfWidth, boundaryFit, cancellationToken);
                if (inner)
                    return 4;
                return HasRadialBand(controls, form, entry, radius, radius + halfWidth, boundaryFit, cancellationToken) ? 8 : 0;
            }
        }
    }

    private static int SweptRectangleRoleIndex(int flag) => System.Numerics.BitOperations.TrailingZeroCount((uint)flag);

    private RectangularSweepPatch[]? ReadBand(BrepEdgeId[] entering, HashSet<BrepFaceId> visited, double budget,
        CancellationToken cancellationToken)
    {
        var band = new RectangularSweepPatch[4];
        for (var i = 0; i < band.Length; i++)
        {
            var source = entering[i];
            var uses = GetRadialEdgeUses(source);
            if (uses.Length != 2)
                return null;
            BrepFaceId? next = null;
            foreach (var use in uses)
                if (!visited.Contains(use.Face))
                {
                    if (next.HasValue)
                        return null;
                    next = use.Face;
                }
            if (next is not { } faceId || !visited.Add(faceId) ||
                ReadRectangularSweepPatch(faceId, source, budget, cancellationToken) is not { } patch)
                return null;
            band[i] = patch;
        }
        return band;
    }

    private RectangularSweepPatch? ReadRectangularSweepPatch(BrepFaceId id, BrepEdgeId entering, double budget,
        CancellationToken cancellationToken)
    {
        var face = GetFace(id);
        var form = face.NurbsForm;
        if (face.Plane is not null || face.SurfaceLabel is not null || face.ProceduralBlend is not null ||
            face.ProceduralSweep is not null || face.DraftedSurface is not null || face.OffsetDefinition is not null ||
            face.Loops.Length != 1 || GetLoop(face.Loops[0]) is not { TrimCount: 4 } loop ||
            form.DegreeU != 2 || form.DegreeV != 1 || form.ControlPointCountV != 2 || !form.Weights.IsEmpty ||
            form.ActiveSurfaceBounds != (face.ModeledDomain ?? form.ActiveSurfaceBounds) ||
            !ReferenceEquals(face.Surface, form) || form.KnotsV[..2].IndexOfAnyExcept(form.DomainV.Start) >= 0 ||
            form.KnotsV[^2..].IndexOfAnyExcept(form.DomainV.End) >= 0 ||
            form.KnotsU[..3].IndexOfAnyExcept(form.DomainU.Start) >= 0 ||
            form.KnotsU[^3..].IndexOfAnyExcept(form.DomainU.End) >= 0)
            return null;

        var used = 0;
        BrepEdgeId exit = default;
        for (var i = 0; i < loop.TrimCount; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } edgeId)
                return null;
            var edge = GetEdge(edgeId);
            if (edge.Curve is not BSplineCurve curve || !curve.Weights.IsEmpty ||
                edge.Interval.Min != curve.DomainStart || edge.Interval.Max != curve.DomainEnd ||
                trim.ParameterCurve.DomainStart > edge.Interval.Min || trim.ParameterCurve.DomainEnd < edge.Interval.Max ||
                BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, edge.Interval) is not
                    { Degree: 1, ControlPoints: [var a, var b] } affine || !IsAffineBooleanEdge(affine) || a.Z != 0 || b.Z != 0)
                return null;
            BSplineCurve row;
            int flag;
            if (a.X == b.X && (a.X == form.DomainU.Start || a.X == form.DomainU.End) &&
                Math.Min(a.Y, b.Y) == form.DomainV.Start && Math.Max(a.Y, b.Y) == form.DomainV.End)
            {
                flag = a.X == form.DomainU.Start ? 1 : 2;
                if (flag == 1 && edgeId != entering)
                    return null;
                if (flag == 2)
                    exit = edgeId;
                row = form.CreateIsoCurveAtU(a.X);
                if (a.Y > b.Y)
                    row = row.Reverse();
                if (row.DomainStart != edge.Interval.Min || row.DomainEnd != edge.Interval.Max)
                    row = row.Reparameterize(edge.Interval);
            }
            else if (a.Y == b.Y && (a.Y == form.DomainV.Start || a.Y == form.DomainV.End) &&
                a.X == form.DomainU.Start && b.X == form.DomainU.End &&
                a.X == edge.Interval.Min && b.X == edge.Interval.Max)
            {
                flag = a.Y == form.DomainV.Start ? 4 : 8;
                row = form.CreateIsoCurveAtV(a.Y);
            }
            else
                return null;
            if ((used & flag) != 0 || curve.Degree != row.Degree || !curve.Knots.SequenceEqual(row.Knots) ||
                curve.ControlPoints.Length != row.ControlPoints.Length)
                return null;
            for (var j = 0; j < curve.ControlPoints.Length; j++)
                if (!CurveGapQueries.TryBoundPointDistance(curve.ControlPoints[j], row.ControlPoints[j], out var gap) ||
                    !(gap <= budget))
                    return null;
            used |= flag;
        }
        return used == 15 ? new(id, exit, form) : null;
    }

    private (Point3d Center, Point3d[] Corners)? ReadRing(BrepEdgeId[] ring)
    {
        var ids = new HashSet<BrepVertexId>();
        foreach (var id in ring)
        {
            var edge = GetEdge(id);
            if (edge.StartVertex is not { } first || edge.EndVertex is not { } last || first == last ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { Degree: 1, ControlPoints.Length: 2 })
                return null;
            ids.Add(first);
            ids.Add(last);
        }
        if (ids.Count != 4)
            return null;
        var corners = ids.Select(id => GetVertex(id).Point).ToArray();
        var anchor = corners[0];
        var total = corners[1].OffsetFrom(anchor).Scale(.25).Add(corners[2].OffsetFrom(anchor).Scale(.25))
            .Add(corners[3].OffsetFrom(anchor).Scale(.25));
        return (anchor.Along(total, 1), corners);
    }

    private static RoundedVector3d SweepOpeningLocal(Frame3d frame, Point3d point)
    {
        var offset = new RoundedVector3d(point) - new RoundedVector3d(frame.Origin);
        return new(offset.Dot(new(frame.XAxis)), offset.Dot(new(frame.YAxis)), offset.Dot(new(frame.ZAxis)));
    }

    private static bool HasRadialBand(RoundedVector3d[] points, BSplineSurface form, double entry, double radius,
        double required, double within, CancellationToken cancellationToken)
    {
        var origin = new RoundedVector3d(new Point3d(radius, 0, entry));
        var min = ((RoundedInterval)required).TightSubtract(within).High;
        var max = ((RoundedInterval)required).TightAdd(within).Low;
        for (var station = form.DegreeU; station < form.ControlPointCountU; station++)
        {
            if (form.KnotsU[station] == form.KnotsU[station + 1])
                continue;
            cancellationToken.ThrowIfCancellationRequested();
            var start = (station - form.DegreeU) * 2;
            var center = points[start + 2] - origin;
            if (!new Vector3d(double.Lerp(center.X.Low, center.X.High, .5), 0, double.Lerp(center.Z.Low, center.Z.High, .5)).TryNormalizeDirection(out var axis))
                return false;
            // This halfspace lower bound is valid only for a direction of length at most
            // one. Reserve normalization roundoff instead of treating the represented axis as exact.
            var support = new RoundedVector3d(axis.Scale(1 - CertifiedGeometry.Gamma(32)));
            if (!(support.ScaledLength().High <= 1))
                return false;
            for (var i = start; i < start + 6; i++)
            {
                var offset = points[i] - origin;
                var radial = new RoundedVector3d(offset.X, 0, offset.Z);
                if (!(radial.Dot(support).Low >= min && radial.ScaledLength().High <= max))
                    return false;
            }
        }
        return true;
    }
}
