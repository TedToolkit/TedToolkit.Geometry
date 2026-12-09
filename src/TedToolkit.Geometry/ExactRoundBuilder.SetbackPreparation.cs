// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts end-section gathering and pieces_hold in SolidCore's blend/blend_corner/setback.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

internal sealed record SetbackPreparation(SetbackFace[] Faces, BrepFaceId[] FaceIds, SetbackRound[] Rounds, IBrepFaceLabel?[] RoundLabels,
    SetbackDistances[] Distances, double[] Rooms, double[] Setbacks, SetbackCornerSide[] Cycle, SetbackSpring[] Springs, SetbackFill? CurvedFill);

public static partial class ExactRoundBuilder
{
    private readonly record struct SetbackGuide(BrepEdgeId Id, BrepEdge Edge, Point3d Far, Circle3d? Circle, double Sweep);
    private readonly record struct SetbackEdgeRun(Point3d Station, Vector3d Tangent, double Parameter, SetbackPieceObstacle Path, bool Reversed);
    private sealed record SetbackPlacement(SetbackRound[] Rounds, IBrepFaceLabel?[] Labels, SetbackEdgeRun[] Runs, SetbackCornerSide[] Cycle);

    internal static bool TryPrepareSetback(Brep body, BrepVertexId vertex, ReadOnlySpan<BrepEdgeRound> selected,
        double tolerance, [NotNullWhen(true)] out SetbackPreparation? preparation, ReadOnlySpan<double> setbacks = default,
        bool useSetbackRule = false, int order = 1, double? thumbweight = null, double easeLength = 0) =>
        TryPrepareSetback(body, vertex, selected, tolerance, out preparation, out _, setbacks, useSetbackRule, order, thumbweight, easeLength);

    private static bool TryPrepareSetback(Brep body, BrepVertexId vertex, ReadOnlySpan<BrepEdgeRound> selected,
        double tolerance, [NotNullWhen(true)] out SetbackPreparation? preparation, out CurvedSetbackLimit? limit,
        ReadOnlySpan<double> setbacks, bool useSetbackRule, int order = 1, double? thumbweight = null, double easeLength = 0,
        bool findCurvatureLimit = false, BrepEdgeRound? continuation = null, bool preferFarRailLimit = false,
        Func<Brep, CancellationToken, bool>? validateCurvatureCandidate = null, CancellationToken cancellationToken = default)
    {
        preparation = null;
        limit = null;
        if ((uint)vertex.Index >= body.Vertices.Length || selected.Length < 3 ||
            (!setbacks.IsEmpty && setbacks.Length != selected.Length) || !(tolerance > 0 && double.IsFinite(tolerance)))
            return false;
        var origin = body.GetVertex(vertex).Point;
        var ids = new HashSet<BrepEdgeId>();
        var faceIndices = new Dictionary<BrepFaceId, int>();
        var faceIds = new List<BrepFaceId>(selected.Length);
        var faces = new List<SetbackFace>(selected.Length);
        var edges = new SetbackEdge[selected.Length];
        var guides = new SetbackGuide[selected.Length];
        bool? isConcave = null;

        try
        {
            for (var i = 0; i < selected.Length; i++)
            {
                var (id, radius) = selected[i];
                if ((uint)id.Index >= body.Edges.Length || !ids.Add(id) || !(radius > tolerance && double.IsFinite(radius)))
                    return false;
                var edge = body.GetEdge(id);
                if (!IsOpen(edge) || !Touches(edge, vertex) || !TryReadLeaving(edge, vertex, out var away) ||
                    !TryReadSector(body, id, out var sector) || !sector.TryGetConcavity(body, out var concave) ||
                    (isConcave.HasValue && isConcave.Value != concave) ||
                    !sector.TryGetNormals(body, vertex, away, out var firstNormal, out var secondNormal))
                    return false;
                isConcave = concave;
                var start = body.GetVertex(edge.StartVertex!.Value).Point;
                var end = body.GetVertex(edge.EndVertex!.Value).Point;
                if (!TryAddFace(sector.First.Face, firstNormal, away, out var first) ||
                    !TryAddFace(sector.Second.Face, secondNormal, away, out var second))
                    return false;
                var far = vertex == edge.StartVertex ? end : start;
                if (FollowsBoxSegment(edge, start, end, tolerance))
                    guides[i] = new(id, edge, far, null, 0);
                else if (TryReadOpenCircle(edge, tolerance / 8, out var circle, out var sweep))
                    guides[i] = new(id, edge, far, circle, sweep);
                else
                    return false;
                edges[i] = new(away, radius, first, second);
            }
            for (var i = 0; i < body.Edges.Length; i++)
                if (Touches(body.Edges[i], vertex) && !ids.Contains(new(i)))
                    return false;

            var faceArray = faces.ToArray();
            var curved = faceArray.Any(face => face.Surface is not PlanarSurface3d);
            if (curved && (order != 1 || easeLength != 0))
                return false;
            var distances = curved
                ? SetbackCorner.ReadCurvedDistances(faceArray, edges, Array.ConvertAll(guides, guide => guide.Edge),
                    vertex, origin, convex: isConcave != true, tolerance)
                : SetbackCorner.GetDistances(faceArray, edges);
            if (distances is null)
                return false;
            var requested = !setbacks.IsEmpty;
            var rooms = Array.ConvertAll(guides, guide => ReadRoom(guide, reserveFarCorner: curved && !requested));
            var selectedStations = requested ? setbacks.ToArray() : Array.ConvertAll(distances, distance => distance.Default);
            if (curved && requested && (ReadSetbackGuideLimit(selected, guides, rooms, selectedStations, tolerance) ??
                    ReadSetbackCrossingLimit(selected, distances, selectedStations, tolerance)) is { } stationLimit)
            {
                limit = stationLimit;
                if (preferFarRailLimit && stationLimit is { Kind: CurvedSetbackLimitKind.PastGuide, Distance: > 0 } &&
                    double.IsFinite(stationLimit.Distance))
                {
                    // Native overlap_or_past_rails compares the proved remote cut with the original guide limit.
                    var overlapStations = new double[selectedStations.Length];
                    Array.Fill(overlapStations, stationLimit.Distance);
                    if (Place(overlapStations) is { } overlapPlacement &&
                        ReadSetbackMiterLimit(body, vertex, selected, overlapPlacement.Labels, faceArray, faceIds.ToArray(),
                            overlapStations, tolerance) is { } tighterRailLimit)
                        limit = tighterRailLimit;
                }
                return false;
            }
            var maximum = new double[edges.Length];
            if (useSetbackRule && !requested)
            {
                if (!curved && Array.Exists(guides, guide => guide.Circle.HasValue))
                    return false;
                for (var i = 0; i < edges.Length; i++)
                {
                    maximum[i] = rooms[i] - .25 * edges[i].Radius;
                    selectedStations[i] = Math.Min(selectedStations[i], maximum[i]);
                    var minimum = distances[i].Minimum;
                    if (curved ? selectedStations[i] < minimum : !(selectedStations[i] > minimum + tolerance))
                        return false;
                }
                if (order == 1 && !curved)
                {
                    var search = SetbackScale.Find(faceArray, edges, selectedStations, maximum);
                    if (search.Scale == 0)
                        return false;
                    selectedStations = SetbackScale.At(selectedStations, search.Scale, maximum);
                }
            }
            var placement = Place(selectedStations);
            var supportIds = faceIds.ToArray();
            if (curved && requested && placement is not null &&
                ReadSetbackMiterLimit(body, vertex, selected, placement.Labels, faceArray, supportIds, selectedStations, tolerance) is { } railLimit)
            {
                limit = railLimit;
                return false;
            }
            SetbackFill? curvedFill = null;
            if (curved && useSetbackRule && !requested)
            {
                curvedFill = Solve(placement, margin: false);
                if (curvedFill is null)
                {
                    var initial = selectedStations;
                    if (SetbackScale.FindSmallestGrowth(TryScale) is null)
                        return false;
                    curvedFill = Solve(placement, margin: false);
                    if (curvedFill is null)
                        return false;

                    bool TryScale(int step)
                    {
                        var trial = SetbackScale.At(initial, step / 1000d, maximum);
                        var candidate = Place(trial);
                        if (Solve(candidate, margin: true) is null)
                            return false;
                        selectedStations = trial;
                        placement = candidate;
                        return true;
                    }
                }
            }
            if (placement is null)
                return false;
            var cycle = placement.Cycle;
            var springs = SetbackCorner.ReadSprings(faceArray, placement.Rounds, cycle);
            var obstacles = ReadSetbackFaceObstacles(body, supportIds, vertex, tolerance);
            if (!CheckSetbackFaceClearance(placement, faceArray, supportIds, springs, obstacles, tolerance, out var obstruction))
            {
                if (curved && requested && obstruction is { } blocked &&
                    SetbackScale.FindLargestClear(selectedStations, distances, tolerance, ClearsTrial) is { } scale)
                    limit = blocked with { Distance = selectedStations[0] * scale };
                return false;
            }
            if (findCurvatureLimit)
            {
                List<BrepVertexId>? survivingSourceVertices = validateCurvatureCandidate is null ? null : [];
                if (curved && requested && TryReadCurvatureCandidate(selected.ToArray()) is { } candidate &&
                    ReadSetbackGuideLimit(selected, guides, rooms, candidate.Setbacks, tolerance) is null &&
                    TryBuildCurvedSetbackShell(body, vertex, selected, candidate, tolerance, out var shell, out var fill, out _,
                        continuation, survivingSourceVertices) &&
                    fill.TryClosePreparedShell(shell, out var retry, survivingSourceVertices, body.Tolerance) &&
                    (validateCurvatureCandidate is null || validateCurvatureCandidate(retry, cancellationToken)))
                    limit = new(CurvedSetbackLimitKind.ConcaveFill, null, candidate.Setbacks[0]);
                return false;
            }
            preparation = new(faceArray, supportIds, placement.Rounds, placement.Labels, distances, rooms, selectedStations, cycle, springs,
                curvedFill);
            return true;

            SetbackPreparation? TryReadCurvatureCandidate(BrepEdgeRound[] selection)
            {
                SetbackPlacement? grown = null;
                SetbackFill? fill = null;
                double[]? stations = null;
                if (SetbackScale.FindSmallestGrowth(Probe) is null)
                    return null;
                var grownSprings = SetbackCorner.ReadSprings(faceArray, grown!.Rounds, grown.Cycle);
                return CheckSetbackFaceClearance(grown, faceArray, supportIds, grownSprings, obstacles, tolerance, out _)
                    ? new(faceArray, supportIds, grown.Rounds, grown.Labels, distances, rooms, stations!, grown.Cycle, grownSprings, fill)
                    : null;

                bool Probe(int step)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var trial = SetbackScale.At(selectedStations, step / 1000d, maximum: null);
                    var placed = Place(trial);
                    if (placed is null || ReadSetbackMiterLimit(body, vertex, selection, placed.Labels, faceArray, supportIds,
                            trial, tolerance) is not null)
                        return false;
                    var solved = Solve(placed, margin: true);
                    if (solved is null)
                        return false;
                    grown = placed;
                    stations = trial;
                    fill = solved;
                    return true;
                }
            }

            bool ClearsTrial(double scale)
            {
                var stations = SetbackScale.At(selectedStations, scale, maximum: null);
                var candidate = Place(stations);
                if (candidate is null)
                    return false;
                try
                {
                    var trialSprings = SetbackCorner.ReadSprings(faceArray, candidate.Rounds, candidate.Cycle);
                    return CheckSetbackFaceClearance(candidate, faceArray, supportIds, trialSprings, obstacles, tolerance, out _);
                }
                catch (ArgumentException)
                {
                    return false;
                }
                catch (ArithmeticException)
                {
                    return false;
                }
            }

            SetbackPlacement? Place(double[] stations)
            {
                var rounds = new SetbackRound[edges.Length];
                var labels = new IBrepFaceLabel?[edges.Length];
                var runs = new SetbackEdgeRun[edges.Length];
                try
                {
                    for (var i = 0; i < edges.Length; i++)
                    {
                        var edge = edges[i];
                        var guide = guides[i];
                        var station = stations[i];
                        var minimum = distances[i].Minimum;
                        var inside = curved ? station >= minimum - tolerance : station > minimum + tolerance;
                        if (!inside || !(station + easeLength < rooms[i] - tolerance) ||
                            !TryReadSetbackEdgeRun(guide.Edge, vertex, origin, station, tolerance, out runs[i]))
                            return null;
                        var offset = isConcave == true ? edge.Radius : -edge.Radius;
                        var first = faceArray[edge.FirstFace];
                        var second = faceArray[edge.SecondFace];
                        if (!TryCreateSetbackRound(body, guide, runs[i], station, new(first.Surface, first.OrientOffset(offset)),
                                new(second.Surface, second.OrientOffset(offset)), tolerance, order, thumbweight, easeLength,
                                out var surface, out labels[i]))
                            return null;
                        rounds[i] = new(surface, SurfaceParameterAxis.U, surface.DomainU.Start, CornerAbove: false);
                    }
                    return new(rounds, labels, runs, SetbackCorner.ReadCycle(faceArray, rounds, order, tolerance));
                }
                catch (ArgumentException)
                {
                    return null;
                }
                catch (ArithmeticException)
                {
                    return null;
                }
            }

            SetbackFill? Solve(SetbackPlacement? candidate, bool margin)
            {
                if (candidate is null)
                    return null;
                try
                {
                    var boundary = SetbackCurvedBoundary.Create(faceArray, candidate.Rounds, tolerance);
                    return SetbackCurvedGraph.Create(boundary, tolerance, requireMargin: margin);
                }
                catch (ArgumentException)
                {
                    return null;
                }
                catch (ArithmeticException)
                {
                    return null;
                }
            }
        }
        catch (ArgumentException)
        {
            return false;
        }
        catch (ArithmeticException)
        {
            return false;
        }

        bool TryAddFace(BrepFaceId id, Vector3d inward, Vector3d along, out int index)
        {
            if (faceIndices.TryGetValue(id, out index))
                return faces[index].OutwardNormal.Add(inward).Length <= 1e-9;
            var normal = inward.Scale(-1);
            if (!TryReadSetbackFace(body.GetFace(id), origin, normal, along, tolerance, out var face))
                return false;
            index = faces.Count;
            faceIndices.Add(id, index);
            faceIds.Add(id);
            faces.Add(face);
            return true;
        }

        double ReadRoom(SetbackGuide guide, bool reserveFarCorner)
        {
            var length = guide.Circle is { } circle ? circle.Radius * guide.Sweep : guide.Far.OffsetFrom(origin).Length;
            if (!reserveFarCorner)
                return length;
            var far = (guide.Edge.StartVertex == vertex ? guide.Edge.EndVertex : guide.Edge.StartVertex)!.Value;
            var count = 0;
            for (var i = 0; i < body.Edges.Length; i++)
            {
                if (!Touches(body.Edges[i], far))
                    continue;
                if (!ids.Contains(new(i)))
                    return length;
                count++;
            }
            return count >= 3 ? .5 * length : length;
        }
    }

    private static bool TryReadSetbackFace(BrepFace face, Point3d origin, Vector3d normal, Vector3d along, double tolerance,
        [NotNullWhen(true)] out SetbackFace? support)
    {
        support = null;
        if (face.Surface.IsPlanar(tolerance))
        {
            if (!normal.Cross(along).TryNormalizeDirection(out var transverse))
                return false;
            support = new(new PlanarSurface3d(origin, along, transverse), normal);
            return true;
        }

        var surface = face.SurfaceLabel switch
        {
            CylinderFaceLabel cylinder => new CylinderSurface3d(cylinder.Frame, cylinder.Radius),
            ConeFaceLabel cone => new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            SphereFaceLabel sphere => new SphereSurface3d(sphere.Frame, sphere.Radius),
            _ => face.Surface.RecognizeAnalyticSupport(tolerance),
        };
        if (surface is not (CylinderSurface3d or ConeSurface3d or SphereSurface3d) || !face.Surface.LiesOnAnalyticSupport(surface))
            return false;
        var natural = new SetbackFace(surface, normal);
        var (distance, direction) = natural.GetSignedDistance(origin);
        var sign = normal.Dot(direction);
        if (!(Math.Abs(distance) <= tolerance && Math.Abs(sign) > 1 - 1e-9))
            return false;
        support = sign > 0 ? natural : new(surface, normal, materialInside: false);
        return true;
    }

    private static bool TryReadSetbackEdgeRun(BrepEdge edge, BrepVertexId vertex, Point3d origin, double distance,
        double tolerance, out SetbackEdgeRun run)
    {
        run = default;
        var reverse = edge.EndVertex == vertex;
        var start = reverse ? edge.Interval.Max : edge.Interval.Min;
        var signed = reverse ? -distance : distance;
        var cut = edge.Curve switch
        {
            BSplineCurve spline => spline.FindParameterAtArcLength(start, signed, 1e-12).Parameter,
            HomogeneousBSplineCurve homogeneous => homogeneous.FindParameterAtArcLength(start, signed, 1e-12).Parameter,
            LineSegment3d segment => start + signed / segment.End.OffsetFrom(segment.Start).Length,
            Line3d line => start + signed / line.Direction.Length,
            CircularArc3d arc => start + signed / arc.Circle.Radius,
            _ => double.NaN,
        };
        if (!(edge.Interval.Min < cut && cut < edge.Interval.Max) ||
            !SetbackPieceObstacle.TryCreate(edge with { Interval = new(start, cut) }, 0, out var path))
            return false;
        var at = edge.Curve.EvaluateJet(cut, reverse ? SplineKnotSide.Left : SplineKnotSide.Right);
        if (!at.FirstDerivative.TryNormalizeDirection(out var tangent))
            return false;
        var first = reverse ? path.Pieces[^1][^1] : path.Pieces[0][0];
        var last = reverse ? path.Pieces[0][0] : path.Pieces[^1][^1];
        if (!Matches(first, origin) || !Matches(last, at.Position))
            return false;
        run = new(at.Position, reverse ? tangent.Scale(-1) : tangent, cut, path, reverse);
        return true;

        bool Matches(RoundedSplineControl control, Point3d point) =>
            SetbackBoundaryClearance.TryProject([control], out var positions, out _) &&
            positions[0].Midpoint.AsPoint().OffsetFrom(point).Length <= tolerance + path.Gap;
    }

    private static bool TryCreateSetbackRound(Brep body, SetbackGuide guide, SetbackEdgeRun run, double distance, RollingBallSupport first,
        RollingBallSupport second, double tolerance, int order, double? thumbweight, double easeLength,
        [NotNullWhen(true)] out BSplineSurface? surface, out IBrepFaceLabel? label)
    {
        surface = null;
        label = null;
        if (order == 2)
        {
            if (guide.Circle.HasValue ||
                !TryCreateHighOrderPlanarRound(first, second, run.Station, guide.Far, order, out var high, thumbweight, tolerance))
                return false;
            if (easeLength == 0)
                surface = high.Surface;
            else
            {
                if (!TryCreateStraightRound(first, second, run.Station, guide.Far, out var circularRound, tolerance))
                    return false;
                var end = circularRound.Surface.DomainU.Start;
                var target = ReadPlanarEaseTarget(high.Surface);
                surface = CreateEasedRound(circularRound.Surface, target, SurfaceParameterAxis.U, [new(end + easeLength, end)]);
            }
            return true;
        }
        if (guide.Circle is not { } circle)
        {
            if (!TryCreateStraightRound(first, second, run.Station, guide.Far, out var straight, tolerance))
                return (first.Surface, second.Surface) is (PlanarSurface3d, ConeSurface3d) or (ConeSurface3d, PlanarSurface3d) &&
                    TryCreateConicalSetbackRound(body, guide, run, Math.Abs(first.SignedOffset), tolerance, out surface);
            surface = straight.Surface;
            label = new CylinderFaceLabel(straight.Cylinder.Frame, straight.Cylinder.Radius);
            return true;
        }

        if (!TryReadRevolvedSupport(first.Surface, out var a) || !TryReadRevolvedSupport(second.Surface, out var b) ||
            !TryReadCommonAxis(a, b, tolerance, out var axis))
            return false;
        var sense = Math.Sign(axis.Direction.Cross(run.Station.OffsetFrom(circle.Center)).Dot(run.Tangent));
        var sweep = guide.Sweep - distance / circle.Radius;
        if (sense == 0 || !(sweep > 0) ||
            !TryCreateCircularRound(first, second, run.Station, sense * sweep, out var circular, tolerance))
            return false;
        surface = circular.Surface;
        label = circular.SurfaceLabel;
        return true;
    }

    private static bool TryCreateConicalSetbackRound(Brep body, SetbackGuide guide, SetbackEdgeRun run, double radius,
        double tolerance, [NotNullWhen(true)] out BSplineSurface? surface)
    {
        surface = null;
        var retained = run.Reversed
            ? new ParameterInterval(guide.Edge.Interval.Min, run.Parameter)
            : new ParameterInterval(run.Parameter, guide.Edge.Interval.Max);
        // A straight generator on the sharp cone does not imply a straight offset spine.
        if (!body.TryTraceRollingBallSpine(guide.Id, radius, out var spine, tolerance / 1000) ||
            !spine.TryCreateCircularRoundSurface(out var definition, retained) ||
            !definition.TryCreateSplineForm(tolerance / 4, out var round))
            return false;
        surface = run.Reversed ? round.NurbsForm.ReverseU() : round.NurbsForm;
        return true;
    }
}
