// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the transverse cylindrical end section in fork_4a58f3d_round_ending_on_a_cylinder.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryInsertSelectedPairedCylinderRound(Brep stock, BrepEdgeRound selection, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? body, out BrepFaceId face)
    {
        body = null;
        face = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (stock is not { Faces.Length: 6, Edges.Length: 12, Vertices.Length: 8 } ||
            stock.GetEdge(selection.Edge) is not { StartVertex: { } start, EndVertex: { } end,
                CurveLabel: null, IsNativeBareLine: null, MassAttribute: null } guide)
            return false;
        var origin = stock.GetVertex(start).Point;
        var finish = stock.GetVertex(end).Point;
        if (!finish.OffsetFrom(origin).TryNormalizeDirection(out var direction) ||
            !IsCoordinateAxis(direction) && !TryReadPairedCylinderGuideAxis(stock, selection.Edge, guide, origin, finish,
                tolerance / 16, cancellationToken, out direction))
            return false;

        if (!TryInsertStraightBlendAtCurvedEnds(stock, selection.Edge, start, end, direction, selection.Radius,
                chamfer: false, tolerance, out var made, requireRegularPair: true))
            return false;

        // The two support charts and surviving caps remain the authored faces. Keep the
        // original radial ordering as changed loop positions are assigned to those faces.
        for (var i = 0; i < stock.Faces.Length; i++)
            if (!ReferenceEquals(stock.Faces[i], made.Faces[i]))
                return false;
        for (var i = 0; i < stock.Vertices.Length; i++)
            if (stock.Vertices[i].Point != made.Vertices[i].Point &&
                stock.Vertices[i] is not { MassAttribute: null, Tolerance: 0 })
                return false;
        var radials = new BrepEdgeUseReference[]?[made.Edges.Length];
        for (var i = 0; i < stock.Edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (i == selection.Edge.Index)
                continue;
            var original = stock.Edges[i];
            var retained = made.Edges[i];
            if (!ReferenceEquals(original.Curve, retained.Curve) &&
                (original is not { CurveLabel: null, IsNativeBareLine: null, MassAttribute: null } ||
                    !retained.Interval.IsContainedBy(original.Interval) ||
                    !original.Curve.TryBoundCorrespondenceGap(retained.Interval, retained.Curve, retained.Interval,
                        out var gap, cancellationToken: cancellationToken) || !(gap <= tolerance)))
                return false;
            if (stock.GetAuthoredRadialUses(i) is not { } authored)
                continue;
            var current = made.GetRadialEdgeUses(new(i));
            if (authored.Length != 2 || current.Length != 2)
                return false;
            var sameOrder = current[0].Face == authored[0].Face && current[0].IsUpper == authored[0].IsUpper;
            var firstUse = current[sameOrder ? 0 : 1];
            var secondUse = current[sameOrder ? 1 : 0];
            if (firstUse.Face != authored[0].Face || firstUse.IsUpper != authored[0].IsUpper ||
                secondUse.Face != authored[1].Face || secondUse.IsUpper != authored[1].IsUpper)
                return false;
            radials[i] = [firstUse, secondUse];
        }

        var result = new Brep(made.Vertices.ToArray(), made.Edges.ToArray(), made.Loops.ToArray(), made.Faces.ToArray(),
            made.Shells.ToArray(), made.Regions.ToArray(), radials, tolerance: made.Tolerance);
        var inserted = new BrepFaceId(stock.Faces.Length);
        var validation = result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken);
        if (!validation.IsValid)
        {
            int[] contacts = [start.Index, end.Index, stock.Vertices.Length, stock.Vertices.Length + 1];
            if (!validation.GeometryChecked || validation.ToleranceGaps is not { UnmeasuredGapCount: 0 } gaps ||
                validation.Findings.Any(finding => finding.Severity != BrepValidationSeverity.Warning &&
                    (finding.Kind != BrepValidationKind.ToleranceGap || finding.Entity != BrepTopologyEntity.Vertex ||
                        !contacts.Contains(finding.Index))))
                return false;
            foreach (var issue in gaps.Issues)
                if (issue.Vertex is not { } vertex || !contacts.Contains(vertex.Index))
                    return false;
            var covered = result.WithCoveredSweepSewingVertexRoundoff(tolerance / 8);
            if (ReferenceEquals(result, covered) || !covered.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            result = covered;
        }
        if (!result.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            return false;
        foreach (var use in result.GetLoop(result.GetFace(inserted).Loops[0]).Edges)
            if (!result.TryBoundEdgeTrimGap(use.Edge, tolerance, out _, cancellationToken))
                return false;
        body = result;
        face = inserted;
        return true;
    }

    internal static bool TryInsertSelectedCylinderBossEndRound(Brep stock, BrepEdgeRound selection, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? body, out BrepFaceId face)
    {
        body = null;
        face = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (stock is not { Faces.Length: 7, Edges.Length: 15, Vertices.Length: 10 } ||
            stock.GetEdge(selection.Edge) is not { StartVertex: { } start, EndVertex: { } end,
                CurveLabel: null, MassAttribute: null, RayTraversalIsReversed: false } guide ||
            !stock.GetVertex(end).Point.OffsetFrom(stock.GetVertex(start).Point).TryNormalizeDirection(out var along) ||
            !IsCoordinateAxis(along) || !(selection.Radius > tolerance) ||
            !stock.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;
        foreach (var id in new[] { start, end })
        {
            var vertex = stock.GetVertex(id);
            if (vertex.MassAttribute is not null || vertex.Tolerance != 0 && vertex.Tolerance != stock.Tolerance)
                return false;
        }

        if (!TryInsertStraightBlendAtCurvedEnds(stock, selection.Edge, start, end, along, selection.Radius,
                chamfer: false, tolerance, out var made, requireLocalCylinderEnd: true))
            return false;
        for (var i = 0; i < stock.Faces.Length; i++)
            if (!ReferenceEquals(stock.Faces[i], made.Faces[i]))
                return false;

        var radials = new BrepEdgeUseReference[]?[made.Edges.Length];
        for (var i = 0; i < stock.Edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (i == selection.Edge.Index)
                continue;

            var edgeId = new BrepEdgeId(i);
            var original = stock.GetEdge(edgeId);
            var retained = made.GetEdge(edgeId);
            var shortened = original.Interval != retained.Interval;
            if (shortened &&
                (original.MassAttribute is not null || original.RayTraversalIsReversed ||
                    !retained.Interval.IsContainedBy(original.Interval) ||
                    original.CurveLabel != retained.CurveLabel || original.IsNativeBareLine != retained.IsNativeBareLine ||
                    original.NativeLineBasis != retained.NativeLineBasis || original.Tolerance != retained.Tolerance ||
                    !ReferenceEquals(original.Curve, retained.Curve) && (!original.Curve.TryBoundCorrespondenceGap(retained.Interval,
                        retained.Curve, retained.Interval, out var gap, cancellationToken: cancellationToken) || gap > tolerance)))
                return false;
            if (!shortened && (original != retained || original.Tolerance != retained.Tolerance ||
                    original.IsNativeBareLine != retained.IsNativeBareLine || original.NativeLineBasis != retained.NativeLineBasis ||
                    original.CurveLabel != retained.CurveLabel || original.MassAttribute != retained.MassAttribute ||
                    original.RayTraversalIsReversed != retained.RayTraversalIsReversed))
                return false;

            var authored = stock.GetRadialEdgeUses(edgeId);
            var placed = made.GetRadialEdgeUses(edgeId);
            if (authored.Length != 2 || placed.Length != 2)
                return false;
            var matching = new BrepEdgeUseReference[2];
            for (var j = 0; j < authored.Length; j++)
            {
                var originalUse = authored[j];
                var candidates = placed.ToArray().Where(use => use.Face == originalUse.Face &&
                    use.LoopIndex == originalUse.LoopIndex && use.IsUpper == originalUse.IsUpper).ToArray();
                if (candidates is not [var survivor] || j == 1 && survivor == matching[0] ||
                    !shortened && !ReferenceEquals(ReadTrim(stock, originalUse), ReadTrim(made, survivor)))
                    return false;
                matching[j] = survivor;
            }
            if (stock.GetAuthoredRadialUses(i) is not null)
                radials[i] = matching;
        }

        var result = new Brep(made.Vertices.ToArray(), made.Edges.ToArray(), made.Loops.ToArray(), made.Faces.ToArray(),
            made.Shells.ToArray(), made.Regions.ToArray(), radials, tolerance: made.Tolerance);
        var inserted = new BrepFaceId(stock.Faces.Length);
        var validation = result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken);
        if (!validation.IsValid)
        {
            int[] contacts = [start.Index, end.Index, stock.Vertices.Length, stock.Vertices.Length + 1];
            if (!validation.GeometryChecked || validation.ToleranceGaps is not { UnmeasuredGapCount: 0 } gaps ||
                validation.Findings.Any(finding => finding.Severity != BrepValidationSeverity.Warning &&
                    (finding.Kind != BrepValidationKind.ToleranceGap || finding.Entity != BrepTopologyEntity.Vertex ||
                        !contacts.Contains(finding.Index))))
                return false;
            foreach (var issue in gaps.Issues)
                if (issue.Vertex is not { } contact || !contacts.Contains(contact.Index))
                    return false;
            var covered = result.WithCoveredSweepSewingVertexRoundoff(tolerance / 8);
            if (ReferenceEquals(result, covered) || !covered.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            result = covered;
        }
        if (result.GetMaterialCensus() != (1, 0) || !result.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            return false;
        foreach (var use in result.GetLoop(result.GetFace(inserted).Loops[0]).Edges)
            if (!result.TryBoundEdgeTrimGap(use.Edge, tolerance, out _, cancellationToken))
                return false;

        cancellationToken.ThrowIfCancellationRequested();
        body = result;
        face = inserted;
        return true;

        static ICurve3d ReadTrim(Brep owner, BrepEdgeUseReference use) =>
            owner.GetLoop(owner.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
    }

    private static bool TryFitLocalTransverseCylinderEnd(Brep body, OpenCapSite cap, BrepVertexId vertex, Vector3d along,
        BSplineSurface round, double tolerance, [NotNullWhen(true)] out OpenRoundEnd? result)
    {
        result = null;
        var face = body.GetFace(cap.Id);
        if (face.SurfaceLabel is not CylinderFaceLabel label)
            return false;
        var support = new CylinderSurface3d(label.Frame, label.Radius);
        var surface = face.Surface;
        if (!surface.LiesOnAnalyticSupport(support) || !surface.IsClosed(SurfaceParameterAxis.U, distanceTolerance: tolerance))
            return false;

        var boundary = body.GetLoop(cap.Loop).Edges.ToArray();
        var seams = boundary.GroupBy(use => use.Edge).Where(uses => uses.Count() > 1).ToArray();
        if (seams is not [var seam] || seam.Count() != 2 ||
            body.GetRadialEdgeUses(seam.Key) is not [var one, var other] ||
            one.Face != cap.Id || other.Face != cap.Id || one.IsUpper == other.IsUpper)
            return false;
        var first = boundary.Single(use => use.Edge == cap.First);
        var second = boundary.Single(use => use.Edge == cap.Second);
        if (seam.Key == first.Edge || seam.Key == second.Edge ||
            !TryReadTangentCapWindow(body, vertex, surface, first, second, out var window) ||
            !TryFitRegularTransverseCylinderEnd(body, vertex, along, support, surface.Extract(window), round, first, second,
                tolerance, out var section))
            return false;

        var (curve, onRound, onCap) = (section.Curve, section.FirstParameters, section.SecondParameters);
        if (onRound.ControlPoints[0].Y > onRound.ControlPoints[^1].Y)
            (curve, onRound, onCap) = (curve.Reverse(), onRound.Reverse(), onCap.Reverse());
        var profile = round.ActiveSurfaceBounds.V;
        var slack = OpenChartRoundoff(profile);
        if (Math.Abs(onRound.ControlPoints[0].Y - profile.Min) > slack ||
            Math.Abs(onRound.ControlPoints[^1].Y - profile.Max) > slack)
            return false;
        var previous = onRound.ControlPoints[0].Y;
        foreach (var point in onRound.ControlPoints[1..])
        {
            if (point.Y < previous - slack)
                return false;
            previous = point.Y;
        }

        if (!ReadContact(first, curve.ControlPoints[0], out var a, out var uvA) ||
            !ReadContact(second, curve.ControlPoints[^1], out var b, out var uvB))
            return false;
        onCap = WithOpenTrimEnds(onCap, uvA, uvB);
        onRound = WithOpenTrimEnds(onRound, onRound.ControlPoints[0] with { Y = profile.Min },
            onRound.ControlPoints[^1] with { Y = profile.Max });
        var middle = onCap.Evaluate(double.Lerp(onCap.DomainStart, onCap.DomainEnd, .5));
        if (body.ClassifyFaceUv(cap.Id, new(middle.X, middle.Y), tolerance).Location != BrepFacePointLocation.Outside ||
            !FitsTangentCapBoundary(cap, window, boundary, onCap) ||
            !CheckCylindricalEndLift(surface, onCap, curve, tolerance) ||
            !CheckCylindricalEndLift(round, onRound, curve, tolerance))
            return false;

        result = new(cap.Id, cap.Loop, cap.First, cap.Second, curve, onRound, onCap, a, b, UsesHeldEndClocks: true);
        return true;

        bool ReadContact(BrepEdgeUse use, Point3d point, out OpenRoundShortening cut, out Point3d uv)
        {
            uv = default;
            if (!TryShortenSplineEndEdge(body, surface, use, vertex, point, tolerance, out cut, out _))
                return false;
            var fromStart = body.GetEdge(use.Edge).StartVertex == vertex;
            var parameter = fromStart ? cut.Edge.DomainStart : cut.Edge.DomainEnd;
            uv = use.ParameterCurve.Evaluate(parameter, fromStart ? SplineKnotSide.Right : SplineKnotSide.Left);
            var lifted = surface.Evaluate(uv.X, uv.Y);
            return CurveGapQueries.TryBoundPointDistance(lifted, point, out var gap) && gap <= tolerance / 8;
        }
    }

    private static bool StaysOnTransverseCylinderBranch(BSplineSurface round, CylinderFaceLabel cap, Point3d witness,
        Vector3d along, double tolerance)
    {
        var origin = new RoundedVector3d(cap.Frame.Origin);
        var axis = new RoundedVector3d(along);
        var station = (new RoundedVector3d(witness) - origin).Dot(axis);
        var sign = station.Low > 0 ? 1 : station.High < 0 ? -1 : 0;
        if (sign == 0)
            return false;
        foreach (var weight in round.Weights)
            if (!(weight > 0))
                return false;
        foreach (var point in round.ControlPoints)
        {
            var coordinate = (new RoundedVector3d(point) - origin).Dot(axis);
            if (!((sign > 0 ? coordinate.Low : -coordinate.High) > 32 * tolerance))
                return false;
        }
        return true;
    }

    private static bool TryKeepLocalCylinderClock(BrepEdge original, BrepVertexId contact, ICurve3d shortened, double reach,
        out BrepEdge kept, ParameterInterval? heldClock, bool preserveRayTraversal)
    {
        kept = default;
        var range = heldClock ?? new ParameterInterval(shortened.DomainStart, shortened.DomainEnd);
        var fromStart = original.StartVertex == contact;
        if (original.MassAttribute is not null || original.RayTraversalIsReversed && (!preserveRayTraversal || heldClock is null) ||
            !fromStart && original.EndVertex != contact || !(range.Length > 0 && range.Length < original.Interval.Length) ||
            !range.IsContainedBy(original.Interval) ||
            (fromStart ? range.Max != original.Interval.Max : range.Min != original.Interval.Min))
            return false;

        // An explicit subinterval of the identical spatial carrier preserves every parameter
        // and keeps the authored ray traversal flag.
        if (heldClock.HasValue)
        {
            if (!ReferenceEquals(original.Curve, shortened) ||
                range.Min < original.Curve.DomainStart || original.Curve.DomainEnd < range.Max)
                return false;
        }
        else if (!original.Curve.TryBoundCorrespondenceGap(range, shortened, range, out var gap) || !(gap <= reach))
            return false;
        kept = (original with { Interval = range }).WithNativeCarrier(original.IsNativeBareLine, original.NativeLineBasis);
        return true;
    }

    private static bool TryReadPairedCylinderGuideAxis(Brep stock, BrepEdgeId edge, BrepEdge guide,
        Point3d origin, Point3d finish, double reach, CancellationToken cancellationToken, out Vector3d direction)
    {
        direction = default;
        var radial = stock.GetRadialEdgeUses(edge);
        if (radial.Length != 2 || radial[0].Face == radial[1].Face ||
            !AffineSurfaceChart.TryCreate(stock.GetFace(radial[0].Face).Surface, out var first) ||
            !AffineSurfaceChart.TryCreate(stock.GetFace(radial[1].Face).Surface, out var second) ||
            !first.Frame.ZAxis.Cross(second.Frame.ZAxis).TryNormalizeDirection(out var along))
            return false;

        var largest = along.MaximumMagnitude;
        var (axis, projected) = Math.Abs(along.X) == largest ? (new Vector3d(1, 0, 0), origin with { X = finish.X }) :
            Math.Abs(along.Y) == largest ? (new Vector3d(0, 1, 0), origin with { Y = finish.Y }) :
                (new Vector3d(0, 0, 1), origin with { Z = finish.Z });
        var run = projected.OffsetFrom(origin).Dot(axis);
        var vertexGap = (new RoundedVector3d(finish) - new RoundedVector3d(projected)).ScaledLength().High;
        if (!(Math.Abs(run) > reach && vertexGap <= reach) ||
            !(new RoundedVector3d(along).Cross(new(axis)).ScaledLength().High <= AngularRoundoff) ||
            !FitsSupport(first.Frame) || !FitsSupport(second.Frame))
            return false;

        // Prove the entire held guide against the cardinal segment before using its direction.
        var cardinal = new LineSegment3d(origin, projected);
        if (!guide.Curve.TryBoundCorrespondenceGap(guide.Interval, cardinal, new(0, 1), out var guideGap,
                cancellationToken: cancellationToken) || !(((RoundedInterval)guideGap).TightAdd(vertexGap).High <= reach))
            return false;
        direction = run < 0 ? axis.Scale(-1) : axis;
        return true;

        bool FitsSupport(Frame3d plane)
        {
            var normal = new RoundedVector3d(plane.ZAxis);
            var planeOrigin = new RoundedVector3d(plane.Origin);
            return Math.Abs(axis.Dot(plane.ZAxis)) <= AngularRoundoff &&
                (new RoundedVector3d(origin) - planeOrigin).Dot(normal).Magnitude <= reach &&
                (new RoundedVector3d(projected) - planeOrigin).Dot(normal).Magnitude <= reach;
        }
    }

    private static bool IsCoordinateAxis(Vector3d direction) => direction is
        { X: 1 or -1, Y: 0, Z: 0 } or { X: 0, Y: 1 or -1, Z: 0 } or { X: 0, Y: 0, Z: 1 or -1 };

    private static bool TryFitRegularTransverseCylinderEnd(Brep body, BrepVertexId vertex, Vector3d along,
        CylinderSurface3d cylinder, BSplineSurface cap, BSplineSurface round, BrepEdgeUse first, BrepEdgeUse second,
        double tolerance, [NotNullWhen(true)] out SplineSurfaceIntersectionCurve? section)
    {
        section = null;
        if (!TryReadOpenIsoTrim(cap, first.ParameterCurve, out var a, out var b) ||
            !TryReadOpenIsoTrim(cap, second.ParameterCurve, out var c, out var d))
            return false;
        if (body.GetEdge(first.Edge).EndVertex == vertex)
            (a, b) = (b, a);
        if (body.GetEdge(second.Edge).EndVertex == vertex)
            (c, d) = (d, c);

        return TryFitRegularTransverseCylinderChartEnd(body.GetVertex(vertex).Point, along, cylinder, cap, round,
            a, b, c, d, tolerance, out section);
    }

    private static bool TryFitRegularTransverseCylinderChartEnd(Point3d corner, Vector3d along, CylinderSurface3d cylinder,
        BSplineSurface cap, BSplineSurface round, Point3d a, Point3d b, Point3d c, Point3d d, double tolerance,
        [NotNullWhen(true)] out SplineSurfaceIntersectionCurve? section, bool referenceAtChartStart = false)
    {
        section = null;
        var axis = cylinder.Frame.ZAxis;
        var origin = cylinder.Frame.Origin;
        var endDebit = tolerance / 16;
        if (!IsCoordinateAxis(axis) || !IsCoordinateAxis(along) || axis.Dot(along) != 0 ||
            !axis.Cross(along).TryNormalizeDirection(out var side))
            return false;

        var offsetAtCorner = corner.OffsetFrom(origin);
        var branch = Math.Sign(offsetAtCorner.Dot(along));
        if (branch == 0)
            return false;
        var rootOrigin = new RoundedVector3d(origin);
        var rootDirection = new RoundedVector3d(along);
        foreach (var weight in cap.Weights)
            if (!(weight > 0))
                return false;
        foreach (var control in cap.ControlPoints)
        {
            var root = (new RoundedVector3d(control) - rootOrigin).Dot(rootDirection);
            if (!((branch > 0 ? root.Low : -root.High) > 32 * tolerance))
                return false;
        }

        var firstIsLevel = Math.Abs(PointAt(b).OffsetFrom(PointAt(a)).Dot(axis)) <= endDebit;
        var secondIsLevel = Math.Abs(PointAt(d).OffsetFrom(PointAt(c)).Dot(axis)) <= endDebit;
        if (firstIsLevel == secondIsLevel)
            return false;
        var (rim, rimFar, seam, seamFar) = firstIsLevel ? (a, b, c, d) : (c, d, a, b);
        var basePoint = referenceAtChartStart ? PointAt(rim).OffsetFrom(origin) : offsetAtCorner;
        if (!basePoint.Subtract(axis.Scale(basePoint.Dot(axis))).TryNormalizeDirection(out var reference))
            return false;
        var around = axis.Cross(reference);
        var angularU = rim.Y == rimFar.Y;
        if (rim != seam || (angularU ? seam.X != seamFar.X : seam.Y != seamFar.Y))
            return false;
        var startAngle = angularU ? rim.X : rim.Y;
        var endAngle = angularU ? rimFar.X : rimFar.Y;
        var rimHeight = angularU ? rim.Y : rim.X;
        var farHeight = angularU ? seamFar.Y : seamFar.X;
        var ring = angularU ? cap.CreateIsoCurveAtV(rimHeight, new(startAngle, endAngle)) :
            cap.CreateIsoCurveAtU(rimHeight, new(startAngle, endAngle));
        if (!ring.TryReadOffsetCircle(endDebit, out _, out var sweep) || !(sweep > 0 && sweep < Math.PI))
            return false;
        var angularSign = Math.Sign(ring.EvaluateWithDerivative(startAngle).Derivative.Dot(around) * (endAngle - startAngle));
        var rimZ = PointAt(rim).OffsetFrom(origin).Dot(axis);
        var capScale = PointAt(seamFar).OffsetFrom(PointAt(seam)).Dot(axis) / (farHeight - rimHeight);
        if (angularSign == 0 || !double.IsFinite(capScale) || capScale == 0)
            return false;

        var roundDomain = round.ActiveSurfaceBounds;
        var capDomain = cap.ActiveSurfaceBounds;
        if (!roundDomain.U.Contains(0))
            return false;
        var profile = round.CreateIsoCurveAtU(0);
        if (profile is not { Degree: 2, ControlPoints.Length: 3, IsClamped: true } ||
            !profile.TryReadOffsetCircle(endDebit, out _, out var sectionSweep) || !(sectionSweep > 0 && sectionSweep <= Math.PI / 2 + AngularRoundoff))
            return false;
        foreach (var weight in profile.Weights)
            if (!(weight > 0))
                return false;

        // The relevant root has a constant sign and stays strictly separated from the other root.
        // Positive rational weights keep every lateral section coordinate in this control hull.
        var lateral = new RoundedVector3d(side);
        var capOrigin = new RoundedVector3d(origin);
        var extent = 0d;
        foreach (var control in profile.ControlPoints)
            extent = Math.Max(extent, (new RoundedVector3d(control) - capOrigin).Dot(lateral).Magnitude);
        var radius = cylinder.Radius;
        // The monotone fitter only bisects coordinates crossing interior chart knots.
        // The certified draft end chart has a single affine axial span.
        var singleDraftAxialSpan = referenceAtChartStart && (angularU ? cap.DegreeV == 1 && cap.ControlPointCountV == 2 :
            cap.DegreeU == 1 && cap.ControlPointCountU == 2);
        if (!(radius - extent > 32 * tolerance) || !MonotoneProfile(side) ||
            !singleDraftAxialSpan && !MonotoneProfile(axis))
            return false;

        try
        {
            section = SurfaceIntersections.FitMonotoneSplineSection(round, roundDomain, cap, capDomain, corner,
                roundDomain.V, Read, tolerance / 8, Derivative);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }

        bool MonotoneProfile(Vector3d direction)
        {
            var controls = profile.ControlPoints;
            var sign = Math.Sign(controls[^1].OffsetFrom(controls[0]).Dot(direction));
            if (sign == 0)
                return false;
            for (var i = 1; i < controls.Length; i++)
                if (sign * controls[i].OffsetFrom(controls[i - 1]).Dot(direction) < 0)
                    return false;
            return true;
        }

        (Point2d First, Point2d Second) Read(double parameter)
        {
            var (u, height, q, _, _, _) = Site(parameter);
            var uvA = new Point2d(u, parameter);
            var uvB = angularU ? new Point2d(q, height) : new Point2d(height, q);
            if (!roundDomain.Contains(uvA, endDebit) || !capDomain.Contains(uvB, endDebit))
                throw new ArithmeticException("The transverse cylindrical end leaves an authored chart.");
            return (roundDomain.Clamp(uvA), capDomain.Clamp(uvB));
        }

        (Vector2d First, Vector2d Second) Derivative(double parameter)
        {
            var (_, _, q, y, x, tangent) = Site(parameter);
            var change = -y * tangent.Dot(side) / x - tangent.Dot(along);
            var result = tangent.Add(along.Scale(change));
            var circumferential = ring.EvaluateWithDerivative(q).Derivative;
            var ds = result.Dot(circumferential) / circumferential.LengthSquared;
            var dz = result.Dot(axis) / capScale;
            if (!double.IsFinite(ds) || !double.IsFinite(dz))
                throw new ArithmeticException("The cylindrical end station has no finite chart derivative.");
            return (new(change, 1), angularU ? new(ds, dz) : new(dz, ds));
        }

        (double U, double Height, double Q, double Y, double X, Vector3d Tangent) Site(double parameter)
        {
            var (point, tangent) = profile.EvaluateWithDerivative(parameter);
            var delta = point.OffsetFrom(origin);
            var y = delta.Dot(side);
            var x = branch * Math.Sqrt((radius - y) * (radius + y));
            var u = x - delta.Dot(along);
            var target = point.Along(along, u).OffsetFrom(origin);
            var angular = Math.Atan2(angularSign * target.Dot(around), target.Dot(reference));
            var angleSlack = endDebit / radius;
            if (!(angular >= -angleSlack && angular <= sweep + angleSlack && double.IsFinite(x) && Math.Abs(x) > tolerance))
                throw new ArithmeticException("The transverse cylindrical end left its proved root or rim span.");
            var height = rimHeight + (delta.Dot(axis) - rimZ) / capScale;
            return (u, height, ReadAngle(Math.Clamp(angular, 0, sweep)), y, x, tangent);
        }

        double ReadAngle(double angle)
        {
            if (angle == 0)
                return startAngle;
            if (angle == sweep)
                return endAngle;
            var low = 0d;
            var high = 1d;
            for (var i = 0; i < 53; i++)
            {
                var middle = double.Lerp(low, high, .5);
                var p = ring.Evaluate(double.Lerp(startAngle, endAngle, middle)).OffsetFrom(origin);
                var a = Math.Atan2(angularSign * p.Dot(around), p.Dot(reference));
                if (a < angle)
                    low = middle;
                else
                    high = middle;
            }
            return double.Lerp(startAngle, endAngle, double.Lerp(low, high, .5));
        }

        Point3d PointAt(Point3d uv) => cap.Evaluate(uv.X, uv.Y);
    }
}
