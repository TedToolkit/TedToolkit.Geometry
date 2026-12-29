// Adapts the bounded end-face intersection and shared rib of SolidCore's
// blend/blend_corner and fork_4a58f3d_round_ending_on_a_cylinder regression. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record OpenCapSite(BrepFaceId Id, BrepLoopId Loop, BrepEdgeId First, BrepEdgeId Second,
        Point3d FirstEnd, Point3d SecondEnd);

    private static bool TryInsertStraightBlendAtCurvedEnds(Brep body, BrepEdgeId selected, BrepVertexId start, BrepVertexId end,
        Vector3d axis, double size, bool chamfer, double tolerance, [NotNullWhen(true)] out Brep? rounded,
        bool requireRegularPair = false, bool requireLocalCylinderEnd = false, bool requireTangentCylinderEnd = false)
    {
        rounded = null;
        var authoredBody = body;
        var source = body.GetEdge(selected);
        if (!body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0) || body.Shells.Length != 2 ||
            !FollowsBoxSegment(source, body.GetVertex(start).Point, body.GetVertex(end).Point, tolerance))
            return false;
        var material = body.Shells[body.GetRegion(body.Shells[0].Region).IsVoid ? 1 : 0];
        if (material.Faces.Length != body.Faces.Length || !material.WireEdges.IsEmpty ||
            body.Shells[0].Faces.Length != body.Shells[1].Faces.Length)
            return false;
        var radial = body.GetRadialEdgeUses(selected);
        if (radial.Length != 2 || radial[0].Face == radial[1].Face ||
            !TryReadOpenCap(body, radial[0].Face, radial[1].Face, selected, start, out var capStart) ||
            !TryReadOpenCap(body, radial[0].Face, radial[1].Face, selected, end, out var capEnd))
            return false;
        var neutral = default(BrepFaceId);
        var draftedChord = !chamfer && !requireRegularPair && !requireLocalCylinderEnd && !requireTangentCylinderEnd &&
            source.MassAttribute is null && body.GetVertex(start).MassAttribute is null && body.GetVertex(end).MassAttribute is null &&
            TryReadDraftedCylinderChord(body, radial[0].Face, radial[1].Face, capStart.Id, capEnd.Id, start, end,
                tolerance, out neutral);
        if ((capStart.Id == capEnd.Id && !draftedChord) ||
            requireTangentCylinderEnd && IsLabelledCylinder(capStart.Id) == IsLabelledCylinder(capEnd.Id) ||
            !TryChartOpenBlendPlanes(body, [radial[0].Face, radial[1].Face, capStart.Id, capEnd.Id], tolerance, out body) ||
            !ReadPlane(radial[0].Face, out var first) || !ReadPlane(radial[1].Face, out var second))
            return false;
        var origin = body.GetVertex(start).Point;
        var last = body.GetVertex(end).Point;
        if (draftedChord && (!ReferenceEquals(authoredBody, body) || !IsCoordinateAxis(axis) &&
            !TryReadPairedCylinderGuideAxis(body, selected, source, origin, last, tolerance / 16, default, out axis)))
            return false;
        var side = ReadSide(capStart, start, origin);
        if (side == 0 || (requireLocalCylinderEnd || draftedChord) && side != 1 ||
            side != ReadSide(capEnd, end, last) ||
            !TryBuildStraightBlendSection(first, second, origin, last, axis, side, size, chamfer, tolerance, out var section, out var label))
            return false;

        var domain = new ParameterInterval(0, last.OffsetFrom(origin).Dot(axis));
        foreach (var point in body.GetFace(capStart.Id).Surface.ControlPoints)
            domain = domain.Include(point.OffsetFrom(origin).Dot(axis));
        foreach (var point in body.GetFace(capEnd.Id).Surface.ControlPoints)
            domain = domain.Include(point.OffsetFrom(origin).Dot(axis));
        var surface = BSplineSurface.CreateParameterizedExtrusion(section, axis, new(domain.Min - tolerance, domain.Max + tolerance)).SwapUV();
        var regularPair = !chamfer && body.Faces.Length == 6 && IsCylinder(capStart.Id) && IsCylinder(capEnd.Id);
        if (!FitEnd(capStart, start, origin, beginning: true, regularPair, out var a, out var regularStart) ||
            !FitEnd(capEnd, end, last, beginning: false, regularPair, out var b, out var regularEnd))
            return false;
        if (requireRegularPair && (!regularStart || !regularEnd) ||
            requireLocalCylinderEnd && regularStart == regularEnd)
            return false;
        if (!requireLocalCylinderEnd && regularStart != regularEnd &&
            (!FitEnd(capStart, start, origin, beginning: true, preferRegular: false, out a, out regularStart) ||
                !FitEnd(capEnd, end, last, beginning: false, preferRegular: false, out b, out regularEnd)))
            return false;

        var aTrim = (BSplineCurve)a.RoundTrim;
        var bTrim = (BSplineCurve)b.RoundTrim;
        var left = ParameterInterval.Empty;
        var right = ParameterInterval.Empty;
        foreach (var point in aTrim.ControlPoints)
            left = left.Include(point.X);
        foreach (var point in bTrim.ControlPoints)
            right = right.Include(point.X);
        if (!(left.Max + tolerance < right.Min))
            return false;
        var v = surface.ActiveSurfaceBounds.V;
        surface = surface.Extract(new(new(left.Min, right.Max), v));
        var rail1 = surface.CreateIsoCurveAtV(v.Min, new(aTrim.ControlPoints[0].X, bTrim.ControlPoints[0].X));
        var rail2 = surface.CreateIsoCurveAtV(v.Max, new(aTrim.ControlPoints[^1].X, bTrim.ControlPoints[^1].X));
        if (!FitsOpenRail(body, first, rail1, capStart.First, capEnd.First, tolerance) ||
            !FitsOpenRail(body, second, rail2, capStart.Second, capEnd.Second, tolerance))
            return false;
        if (!ClearsOpenRoundFaces(body, first.Id, second.Id, a.Face, b.Face, surface, tolerance))
            return false;
        if (requireLocalCylinderEnd)
        {
            var (curved, contact) = regularStart ? (capStart, start) : (capEnd, end);
            if (body.GetFace(curved.Id).SurfaceLabel is not CylinderFaceLabel cylinder ||
                !StaysOnTransverseCylinderBranch(surface, cylinder, body.GetVertex(contact).Point, axis, tolerance))
                return false;
        }
        var tangentRound = !draftedChord && !requireLocalCylinderEnd && (a.UsesHeldEndClocks || b.UsesHeldEndClocks);
        if (requireTangentCylinderEnd && a.UsesHeldEndClocks == b.UsesHeldEndClocks)
            return false;
        if (tangentRound && (!ReferenceEquals(authoredBody, body) ||
            !TryHoldTangentCylinderEndClocks(body, a, start, tolerance, out a) ||
            !TryHoldTangentCylinderEndClocks(body, b, end, tolerance, out b)))
            return false;
        if (!TryAssembleOpenRound(body, selected, start, end, first, second, a, b, surface, label, out var candidate,
                contactReach: regularStart && regularEnd || requireLocalCylinderEnd || tangentRound ? tolerance / 8 : 0,
                preserveLocalEndClocks: draftedChord || requireLocalCylinderEnd || tangentRound,
                combineOpposedHeldCuts: draftedChord && a.Loop == b.Loop))
            return false;
        if (tangentRound)
            return TryCertifyTangentCylinderRound(body, candidate, selected, a, b, tolerance, out rounded);
        if (draftedChord)
        {
            var validation = candidate.CheckBrep(BrepValidationLevel.Full);
            if (!validation.IsValid)
            {
                BrepVertexId[] contacts = [start, end, new(body.Vertices.Length), new(body.Vertices.Length + 1)];
                if (!validation.GeometryChecked || validation.ToleranceGaps is not { UnmeasuredGapCount: 0 } gaps ||
                    validation.Findings.Any(finding => finding.Severity != BrepValidationSeverity.Warning &&
                        (finding.Kind != BrepValidationKind.ToleranceGap || finding.Entity != BrepTopologyEntity.Vertex ||
                            !contacts.Contains(new(finding.Index)))))
                    return false;
                foreach (var issue in gaps.Issues)
                    if (issue.Vertex is not { } vertex || !contacts.Contains(vertex))
                        return false;

                var covered = candidate.WithCoveredSweepSewingVertexRoundoff(tolerance / 8);
                if (ReferenceEquals(candidate, covered) || !covered.CheckBrep(BrepValidationLevel.Full).IsValid)
                    return false;
                candidate = covered;
            }
            if (!candidate.CheckOutwardSolid().IsOutward)
                return false;
        }
        rounded = candidate;
        return true;

        bool FitEnd(OpenCapSite cap, BrepVertexId vertex, Point3d point, bool beginning, bool preferRegular,
            [NotNullWhen(true)] out OpenRoundEnd? result, out bool regular)
        {
            result = null;
            regular = false;
            if (draftedChord)
            {
                if (!TryFitDraftedCylinderChordEnd(body, cap, vertex, neutral, axis, surface, tolerance, out result))
                    return false;
                regular = true;
                return true;
            }
            if (ReadPlane(cap.Id, out var plane))
            {
                var cosine = axis.Dot(plane.Inward);
                if (Math.Abs(cosine) <= AngularRoundoff || plane.Uses.Any(use => !FollowsOpenSegment(use.Edge)))
                    return false;
                var planar = new PlanarTaperCap(plane, cap.First, cap.Second, cap.FirstEnd, cap.SecondEnd);
                var cut = CutOpenRoundEnd(section, axis, planar, point);
                var orientation = beginning ? cosine : -cosine;
                var corner = side * orientation > 0 ? BrepFacePointLocation.Interior : BrepFacePointLocation.Outside;
                if (!FitsOpenRoundEnd(body, planar, point, cut, corner, tolerance))
                    return false;
                var trim = CreateExtrusionSectionTrim(section, control => point.OffsetFrom(control).Dot(plane.Inward) / cosine, swapped: true);
                result = MakePlanarOpenRoundEnd(body, planar, vertex, cut, trim);
                return true;
            }
            if (requireTangentCylinderEnd && !IsLabelledCylinder(cap.Id))
                return false;
            if (requireLocalCylinderEnd)
            {
                if (!TryFitLocalTransverseCylinderEnd(body, cap, vertex, axis, surface, tolerance, out result))
                    return false;
                regular = true;
                return true;
            }
            return TryFitRadialOpenEnd(body, cap, vertex, axis, surface, chamfer, preferRegular, tolerance, out result, out regular);
        }

        bool IsCylinder(BrepFaceId id) => body.GetFace(id) is { } cap &&
            (cap.SurfaceLabel is CylinderFaceLabel || cap.Surface.RecognizeAnalyticSupport(tolerance) is CylinderSurface3d);
        bool IsLabelledCylinder(BrepFaceId id) => body.GetFace(id).SurfaceLabel is CylinderFaceLabel;

        int ReadSide(OpenCapSite cap, BrepVertexId vertex, Point3d point)
        {
            if (!draftedChord)
                return ReadOpenRoundSide(first, second, cap.FirstEnd, cap.SecondEnd, point);

            // On the merged wall a single curved end edge can connect both chord corners.
            // Its far vertex lies on the chord, so test each edge's local departure instead.
            return DepartsInto(cap.First, vertex, second.Inward) && DepartsInto(cap.Second, vertex, first.Inward) ? 1 : 0;
        }

        bool DepartsInto(BrepEdgeId id, BrepVertexId vertex, Vector3d inward)
        {
            var edge = body.GetEdge(id);
            var atStart = edge.StartVertex == vertex;
            var tangent = (atStart ? edge.Curve.EvaluateJet(edge.Interval.Min, SplineKnotSide.Right).FirstDerivative :
                edge.Curve.EvaluateJet(edge.Interval.Max, SplineKnotSide.Left).FirstDerivative.Scale(-1));
            return tangent.TryNormalizeDirection(out var direction) && direction.Dot(inward) > AngularRoundoff;
        }

        bool ReadPlane(BrepFaceId id, [NotNullWhen(true)] out PlanarTaperFace? plane)
        {
            plane = null;
            if (body.GetFace(id).ProceduralBlend is not null)
                return false;
            foreach (var use in material.Faces)
                if (use.Face == id)
                    return TryReadPlanarRoundFace(body, use, tolerance, out plane, allowTwoTrimFace: draftedChord);
            return false;
        }

        bool FollowsOpenSegment(BrepEdgeId id)
        {
            var edge = body.GetEdge(id);
            return edge.StartVertex is { } a && edge.EndVertex is { } b &&
                FollowsBoxSegment(edge, body.GetVertex(a).Point, body.GetVertex(b).Point, tolerance);
        }
    }

    internal static bool ClearsOpenRoundFaces(Brep body, BrepFaceId first, BrepFaceId second,
        BrepFaceId start, BrepFaceId end, BSplineSurface surface, double tolerance, TorusFaceLabel? torus = null,
        ReadOnlySpan<BrepFaceId> continuedSides = default)
    {
        var hull = surface.GetControlNetBounds();
        var hasProjection = OpenBlendProjection.TryCreate(surface, out var projection);
        var projectedRound = hasProjection ? projection.OfSurface(surface) : default;
        for (var i = 0; i < body.Faces.Length; i++)
        {
            if (i == first.Index || i == second.Index || i == start.Index || i == end.Index || continuedSides.Contains(new(i)))
                continue;
            var face = body.Faces[i];
            var clearance = tolerance + (face.ProceduralBlend?.FormDeviationBound ?? 0);
            if (hull.MinimumDistanceTo(face.Surface.GetControlNetBounds()) > clearance)
                continue;
            if (torus is not null && OpenTorusClearsCylinder(torus, face, clearance))
                continue;
            if (hasProjection)
            {
                var bound = TryReadPlanarRoundFace(body, new(new(i), false), tolerance, out var planar) &&
                    planar.Uses.All(use => body.GetEdge(use.Edge).Curve is Line3d or LineSegment3d or BSplineCurve)
                    ? projection.OfBoundary(body, planar)
                    : projection.OfSurface(face.Surface);
                if (OpenBlendProjection.HasGap(projectedRound, bound, 2 * clearance))
                    continue;
            }
            if (!AffineSurfaceChart.TryCreate(face.Surface, out var plane))
                return false;
            var min = double.PositiveInfinity;
            var max = double.NegativeInfinity;
            foreach (var control in surface.ControlPoints)
            {
                var distance = plane.Frame.ToLocal(control).Z;
                min = Math.Min(min, distance);
                max = Math.Max(max, distance);
            }
            if (!(min > clearance || max < -clearance))
                return false;
        }
        return true;
    }

    private static bool OpenTorusClearsCylinder(TorusFaceLabel torus, BrepFace face, double tolerance)
    {
        if (face.ProceduralBlend is not null)
            return false;
        var cylinder = face.SurfaceLabel is CylinderFaceLabel label ? new CylinderSurface3d(label.Frame, label.Radius) :
            face.Surface.RecognizeAnalyticSupport(tolerance) as CylinderSurface3d;
        if (cylinder is null || !face.Surface.LiesOnAnalyticSupport(cylinder))
            return false;
        var axis = torus.Frame.ZAxis;
        var otherAxis = cylinder.Frame.ZAxis;
        var tilt = axis.Cross(otherAxis).Length;
        if (tilt > AngularRoundoff)
            return false;
        var offset = cylinder.Frame.Origin.OffsetFrom(torus.Frame.Origin).Cross(axis).Length;
        var reach = 0d;
        foreach (var point in face.Surface.ControlPoints)
            reach = Math.Max(reach, Math.Abs(point.GetSignedProjection(cylinder.Frame.Origin, otherAxis)));
        // Axis drift and the loss of radial projection both enlarge the cylinder's
        // possible radial interval. Use the entire torus annulus to bound the round.
        var allowance = (reach + cylinder.Radius) * tilt + offset + 2 * tolerance;
        var minimum = torus.MajorRadius - torus.MinorRadius;
        var maximum = torus.MajorRadius + torus.MinorRadius;
        return minimum - cylinder.Radius > allowance || cylinder.Radius - maximum > allowance;
    }

    private static bool TryReadOpenCap(Brep body, BrepFaceId a, BrepFaceId b, BrepEdgeId chosen,
        BrepVertexId vertex, [NotNullWhen(true)] out OpenCapSite? cap)
    {
        cap = null;
        if (!FindEnd(a, out var first, out var firstEnd, out var sideA) || !FindEnd(b, out var second, out var secondEnd, out var sideB) ||
            sideA != sideB || sideA == a || sideA == b ||
            body.Edges.ToArray().Count(edge => edge.StartVertex == vertex || edge.EndVertex == vertex) != 3)
            return false;
        var face = body.GetFace(sideA);
        if (face.Loops.Length != 1 || face.ProceduralBlend is not null)
            return false;
        var loop = body.GetLoop(face.Loops[0]);
        if (loop.Edges.Length != loop.TrimCount)
            return false;
        cap = new(sideA, face.Loops[0], first, second, firstEnd, secondEnd);
        return true;

        bool FindEnd(BrepFaceId id, out BrepEdgeId result, out Point3d far, out BrepFaceId otherFace)
        {
            result = default;
            far = default;
            otherFace = default;
            var face = body.GetFace(id);
            var selectedUses = body.GetRadialEdgeUses(chosen);
            if (selectedUses.Length != 2 || selectedUses[0].Face != id && selectedUses[1].Face != id)
                return false;
            var occurrence = selectedUses[0].Face == id ? selectedUses[0] : selectedUses[1];
            var loop = body.GetLoop(face.Loops[occurrence.LoopIndex]);
            if (loop.TrimCount != loop.Edges.Length)
                return false;
            foreach (var use in loop.Edges)
            {
                if (use.Edge == chosen)
                    continue;
                var edge = body.GetEdge(use.Edge);
                var other = edge.StartVertex == vertex ? edge.EndVertex : edge.EndVertex == vertex ? edge.StartVertex : null;
                if (other is not { } farVertex)
                    continue;
                var uses = body.GetRadialEdgeUses(use.Edge);
                if (uses.Length != 2 || uses[0].Face == uses[1].Face)
                    return false;
                otherFace = uses[0].Face == id ? uses[1].Face : uses[0].Face;
                result = use.Edge;
                far = body.GetVertex(farVertex).Point;
                return true;
            }
            return false;
        }
    }

    private static bool TryFitRadialOpenEnd(Brep body, OpenCapSite cap, BrepVertexId vertex, Vector3d axis, BSplineSurface round,
        bool chamfer, bool regularPair, double tolerance, [NotNullWhen(true)] out OpenRoundEnd? result, out bool regular)
    {
        result = null;
        regular = false;
        var face = body.GetFace(cap.Id);
        var surface = face.Surface;
        var support = face.SurfaceLabel switch
        {
            CylinderFaceLabel label => new CylinderSurface3d(label.Frame, label.Radius),
            ConeFaceLabel label => new ConeSurface3d(label.Frame, label.RadiusAtOrigin, label.HalfAngleRadians),
            _ => surface.RecognizeAnalyticSupport(tolerance),
        };
        if (support is not (CylinderSurface3d or ConeSurface3d) || !surface.LiesOnAnalyticSupport(support))
            return false;
        var roundDomain = round.ActiveSurfaceBounds;
        var faceDomain = surface.ActiveSurfaceBounds;
        var trimSlack = 256 * (Math.BitIncrement(1d) - 1) * Math.Max(roundDomain.Height, Math.Abs(roundDomain.V.Max));
        var boundary = body.GetLoop(cap.Loop).Edges.ToArray();
        var first = boundary.Single(use => use.Edge == cap.First);
        var second = boundary.Single(use => use.Edge == cap.Second);
        var frame = support is ConeSurface3d cone ? cone.Frame : ((CylinderSurface3d)support).Frame;
        var local = frame.ToLocal(body.GetVertex(vertex).Point);
        var radial = frame.XAxis.Scale(local.X).Add(frame.YAxis.Scale(local.Y));
        var tangent = Math.Abs(radial.Dot(axis)) <= tolerance / 8;
        if (support is ConeSurface3d && chamfer)
            return false;
        var transverseCone = support is ConeSurface3d && !tangent;
        var search = faceDomain;
        if (tangent && !TryReadTangentCapWindow(body, vertex, surface, first, second, out search))
            return false;
        BSplineCurve curve;
        BSplineCurve onRound;
        BSplineCurve onCap;
        var solvedTangentRound = false;
        if (tangent && support is ConeSurface3d drafted)
        {
            if (!TryFitTangentConicalRound(body, vertex, axis, drafted, surface, round, first, second, search,
                    tolerance, out var section))
                return false;
            (curve, onRound, onCap) = (section.Curve, section.FirstParameters, section.SecondParameters);
        }
        else if (tangent && chamfer)
        {
            if (!TryFitTangentCylindricalChamfer(body, vertex, (CylinderSurface3d)support, surface, round, first, second, tolerance, out var section))
                return false;
            (curve, onRound, onCap) = (section.Curve, section.PlaneParameters, section.CylinderParameters);
        }
        else if (regularPair && !tangent && support is CylinderSurface3d transverse &&
            TryFitRegularTransverseCylinderEnd(body, vertex, axis, transverse, surface, round, first, second,
                tolerance, out var regularSection))
        {
            regular = true;
            (curve, onRound, onCap) = (regularSection.Curve, regularSection.FirstParameters, regularSection.SecondParameters);
        }
        else
        {
            try
            {
                var section = SurfaceIntersections.IntersectSplines(round, roundDomain, surface, search, tolerance * .25);
                // A second intersection can also cut the retained side.
                if (section.Curves.Length != 1 || !section.Points.IsEmpty || !section.Overlaps.IsEmpty || !section.Junctions.IsEmpty)
                    return false;
                var piece = section.Curves[0];
                if (piece.Kind != SplineSectionKind.Crossing || !piece.FirstParameters.Weights.IsEmpty || !piece.SecondParameters.Weights.IsEmpty)
                    return false;
                (curve, onRound, onCap) = (piece.Curve, piece.FirstParameters, piece.SecondParameters);
            }
            catch (ArithmeticException) when (tangent && !chamfer && support is CylinderSurface3d cylinder)
            {
                if (!TryFitTangentCylindricalRound(body, vertex, axis, cylinder, surface, round, first, second, search, tolerance,
                        out var section))
                    return false;
                (curve, onRound, onCap) = (section.Curve, section.FirstParameters, section.SecondParameters);
                solvedTangentRound = true;
            }
        }
        if (onRound.ControlPoints[0].Y > onRound.ControlPoints[^1].Y)
            (onRound, onCap, curve) = (onRound.Reverse(), onCap.Reverse(), curve.Reverse());
        if (Math.Abs(onRound.ControlPoints[0].Y - roundDomain.V.Min) > trimSlack ||
            Math.Abs(onRound.ControlPoints[^1].Y - roundDomain.V.Max) > trimSlack || (!chamfer && !IsOrdered(onRound)))
            return false;
        if (!Shorten(first, 0, out var cutA, out var uvA) || !Shorten(second, onCap.ControlPoints.Length - 1, out var cutB, out var uvB))
            return false;

        onRound = WithOpenTrimEnds(onRound, onRound.ControlPoints[0] with { Y = roundDomain.V.Min },
            onRound.ControlPoints[^1] with { Y = roundDomain.V.Max });
        if (chamfer)
        {
            // The tangent cylinder gives the chamfer trim zero section speed at
            // one endpoint. A fitted control can step back there. Order those
            // controls and certify the resulting lift against the spatial cut.
            var points = onRound.ControlPoints.ToArray();
            var high = roundDomain.V.Max;
            for (var i = 1; i < points.Length - 1; i++)
                points[i] = points[i] with { Y = Math.Clamp(points[i].Y, points[i - 1].Y, high) };
            onRound = new(onRound.Degree, points, onRound.Knots, onRound.Weights);
        }
        onCap = WithOpenTrimEnds(onCap, uvA, uvB);
        if (transverseCone)
        {
            var region = new FaceUvRegion(body, face, trimRecoveryTolerance: tolerance);
            var clipped = region.ClipParameterIntervals(onCap, CancellationToken.None);
            // A near-tangent contact with a boundary can be classified outside
            // just before the endpoint. Prove each omitted end against its own edge.
            if (clipped.Count != 1 ||
                !OnBoundary(first.Edge, onCap.DomainStart, clipped[0].Min) ||
                !OnBoundary(second.Edge, clipped[0].Max, onCap.DomainEnd))
                return false;
        }
        if ((!transverseCone && !(tangent ? FitsTangentCapBoundary(cap, search, boundary, onCap) :
                FitsCylinderEndBoundary(body, cap.Id, faceDomain, boundary, onCap, tolerance))) ||
            !CheckCylindricalEndLift(round, onRound, curve, tolerance) || !CheckCylindricalEndLift(surface, onCap, curve, tolerance))
            return false;
        result = new(cap.Id, cap.Loop, cap.First, cap.Second, curve, onRound, onCap, cutA, cutB,
            UsesHeldEndClocks: solvedTangentRound);
        return true;

        bool OnBoundary(BrepEdgeId id, double start, double end)
        {
            if (start == end)
                return true;
            var edge = body.GetEdge(id);
            return CurveProximity.TryProveWithinDistance(curve, new(start, end), edge.Curve, edge.Interval, tolerance / 2);
        }

        bool Shorten(BrepEdgeUse use, int index, out OpenRoundShortening cut, out Point3d near)
        {
            var uv = onCap.ControlPoints[index];
            var point = index == 0 ? curve.ControlPoints[0] : curve.ControlPoints[^1];
            return TryShortenCurvedEndEdge(body, surface, use, vertex, uv, point, tolerance, out cut, out near) ||
                transverseCone && TryShortenSplineEndEdge(body, surface, use, vertex, point, tolerance, out cut, out near);
        }

        bool IsOrdered(BSplineCurve parameter)
        {
            var previous = parameter.ControlPoints[0].Y;
            foreach (var control in parameter.ControlPoints[1..])
            {
                if (control.Y < previous - trimSlack)
                    return false;
                previous = control.Y;
            }
            return true;
        }
    }

    private static BSplineCurve WithOpenTrimEnds(BSplineCurve curve, Point3d first, Point3d last)
    {
        var points = curve.ControlPoints.ToArray();
        points[0] = first;
        points[^1] = last;
        return new(curve.Degree, points, curve.Knots, curve.Weights);
    }

    private static bool CheckCylindricalEndLift(BSplineSurface surface, BSplineCurve trim, BSplineCurve curve, double tolerance)
    {
        ICurve2d uv;
        if (trim.Weights.IsEmpty)
            uv = new BSplineCurve2d(trim.Degree, Array.ConvertAll(trim.ControlPoints.ToArray(), p => new Point2d(p.X, p.Y)), trim.Knots);
        else
        {
            var controls = new HomogeneousPoint2d[trim.ControlPoints.Length];
            for (var i = 0; i < controls.Length; i++)
            {
                var point = trim.ControlPoints[i];
                var weight = trim.Weights[i];
                controls[i] = new(new(point.X * weight, point.Y * weight), weight);
            }
            uv = new HomogeneousBSplineCurve2d(trim.Degree, controls, trim.Knots);
        }
        return new OffsetSurface3d(surface, 0).TryCertifyLift(uv, curve, new(curve.DomainStart, curve.DomainEnd), tolerance, out _);
    }

    private static bool TryShortenCurvedEndEdge(Brep body, BSplineSurface cap, BrepEdgeUse use, BrepVertexId vertex,
        Point3d uv, Point3d contact, double tolerance, out OpenRoundShortening cut, out Point3d near)
    {
        cut = default;
        near = default;
        if (!TryReadOpenIsoTrim(cap, use.ParameterCurve, out var a, out var b))
            return false;
        var original = body.GetEdge(use.Edge);
        var fromStart = original.StartVertex == vertex;
        if (!(cap.Evaluate(a.X, a.Y).OffsetFrom(body.GetVertex(original.StartVertex!.Value).Point).Length <= tolerance) ||
            !(cap.Evaluate(b.X, b.Y).OffsetFrom(body.GetVertex(original.EndVertex!.Value).Point).Length <= tolerance))
            return false;
        var fixedU = a.X == b.X;
        if (!fixedU && a.Y != b.Y)
            return false;
        var originalRange = new ParameterInterval(fixedU ? a.Y : a.X, fixedU ? b.Y : b.X);
        var split = fixedU ? uv.Y : uv.X;
        if (!(split > originalRange.Min && split < originalRange.Max))
            return false;
        near = fixedU ? new(a.X, split, 0) : new(split, a.Y, 0);
        var point = cap.Evaluate(near.X, near.Y);
        if (point.OffsetFrom(contact).Length > tolerance / 2 || point.OffsetFrom(body.GetVertex(vertex).Point).Length <= tolerance)
            return false;
        var begin = fromStart ? near : a;
        var end = fromStart ? b : near;
        var t0 = fixedU ? begin.Y : begin.X;
        var t1 = fixedU ? end.Y : end.X;
        var range = new ParameterInterval(t0, t1);
        var curve = fixedU ? cap.CreateIsoCurveAtU(a.X, range) : cap.CreateIsoCurveAtV(a.Y, range);
        if (t0 > t1)
            curve = curve.Reverse();
        var other = original.StartVertex == vertex ? original.EndVertex!.Value : original.StartVertex!.Value;
        if (point.OffsetFrom(body.GetVertex(other).Point).Length <= tolerance)
            return false;
        cut = new(curve, new LineSegment3d(begin, end));
        return true;
    }

    private static bool TryShortenSplineEndEdge(Brep body, BSplineSurface cap, BrepEdgeUse use, BrepVertexId vertex,
        Point3d contact, double tolerance, out OpenRoundShortening cut, out Point3d near)
    {
        cut = default;
        near = default;
        var edge = body.GetEdge(use.Edge);
        var interval = edge.Interval;
        var trimDomain = new ParameterInterval(use.ParameterCurve.DomainStart, use.ParameterCurve.DomainEnd);
        if (!IsOpen(edge) || !Touches(edge, vertex) ||
            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, interval) is not { } spatial ||
            BrepCurveGeometry.ReadExactAffineSpline(use.ParameterCurve, trimDomain) is not { } authored)
            return false;
        var drop = spatial.DropPoint(contact, new(CurvePointQuery.Intersect, tolerance / 2), interval).Solution;
        if (drop is not { } hit || hit.Distance > tolerance / 2 || !(interval.Min < hit.Parameters.Min && hit.Parameters.Min < interval.Max))
            return false;

        var start = edge.StartVertex == vertex;
        var window = start ? new ParameterInterval(hit.Parameters.Min, interval.Max) : new(interval.Min, hit.Parameters.Min);
        var piece = spatial.Extract(window);
        var trim = authored.Reparameterize(interval).Extract(window);
        if (!CheckCylindricalEndLift(cap, trim, piece, tolerance))
        {
            if (!SurfaceParameterCurves.TryFit(cap, new(piece, window), out var uv, tolerance / 4, cap.ActiveSurfaceBounds) ||
                uv is not ICurve3d typed || BrepCurveGeometry.ReadExactAffineSpline(typed, new(typed.DomainStart, typed.DomainEnd)) is not { } fitted)
                return false;
            trim = fitted.Reparameterize(window);
            if (!CheckCylindricalEndLift(cap, trim, piece, tolerance))
                return false;
        }
        near = start ? trim.ControlPoints[0] : trim.ControlPoints[^1];
        if (cap.Evaluate(near.X, near.Y).OffsetFrom(contact).Length > tolerance / 2)
            return false;
        cut = new(piece, trim);
        return true;
    }

    private static bool FitsCylinderEndBoundary(Brep body, BrepFaceId face, Bounds2d domain, BrepEdgeUse[] boundary,
        BSplineCurve curve, double tolerance)
    {
        var corners = new Point2d[boundary.Length];
        for (var i = 0; i < corners.Length; i++)
        {
            var use = boundary[i];
            if (!ReadStraightOpenTrim(use.ParameterCurve, out var a, out var b))
                return false;
            corners[i] = Normalize(use.IsReversed ? b : a);
        }
        const double slack = 1e-12;
        for (var i = 0; i < corners.Length; i++)
        {
            var a = corners[i];
            var b = corners[(i + 1) % corners.Length];
            var dx = b.X - a.X;
            var dy = b.Y - a.Y;
            var length = double.Hypot(dx, dy);
            if (!(length > slack))
                return false;
            foreach (var point in corners)
                if (SignedDistance(point) < -slack)
                    return false;
            foreach (var point in curve.ControlPoints)
                if (SignedDistance(Normalize(point)) < -slack)
                    return false;

            double SignedDistance(Point2d point) => (dx * (point.Y - a.Y) - dy * (point.X - a.X)) / length;
        }
        var middle = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .5));
        return body.ClassifyFaceUv(face, new(middle.X, middle.Y), tolerance).Location == BrepFacePointLocation.Interior;

        Point2d Normalize(Point3d p) => new((p.X - domain.Min.X) / domain.Width, (p.Y - domain.Min.Y) / domain.Height);
    }

    private static bool ReadStraightOpenTrim(ICurve3d trim, out Point3d a, out Point3d b)
    {
        a = trim.Evaluate(trim.DomainStart);
        b = trim.Evaluate(trim.DomainEnd);
        return trim is LineSegment3d or BSplineCurve { Degree: 1, ControlPoints.Length: 2 };
    }
}
