// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded exterior WR-510 tangent box contact in SolidCore #20421.

using Interval = TedToolkit.Geometry.RoundedInterval;
using FaceRef = (TedToolkit.Geometry.Brep Body, TedToolkit.Geometry.BrepFaceId Face);

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private readonly record struct OutsideBoxEdit(PreparedFacePair Pair, int Index, PreparedFaceIntersection? Replacement,
        PreparedFaceIntersection? Remainder);

    private readonly record struct OutsideBoxCap(BrepFaceId Face, BrepVertexId Corner, BrepEdgeId PanelSide,
        SurfaceBoundarySides Boundary, Point3d Point, Point3d WallUv);

    private sealed record OutsideTangentStock(Brep Cylinder, Brep Box, BrepFaceId Wall, BrepFaceId Panel, BrepFaceId AxialSide,
        BrepEdgeId Generator, OutsideBoxCap Bottom, OutsideBoxCap Top,
        CylinderFaceLabel CylinderLabel, SurfaceIntersections.BoundedCylinderPlaneTangency Tangency, double Roundoff);

    private static bool TryPrepareOutsideTangentCylinderBox(List<PreparedFacePair> pairs, Brep first, Brep second,
        double tolerance, CancellationToken cancellationToken, out TangentBoxEndpointAuthority? endpoints)
    {
        try
        {
            return Prepare(out endpoints);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            endpoints = null;
            return false;
        }

        bool Prepare(out TangentBoxEndpointAuthority? preparedEndpoints)
        {
            preparedEndpoints = null;
            if (ReadOutsideTangentStock(first, second, tolerance, cancellationToken) is not { } stock)
                return false;
            var cylinder = stock.Cylinder;
            var box = stock.Box;
            var wall = stock.Wall;
            var bottom = stock.Bottom;
            var top = stock.Top;
            var roundoff = stock.Roundoff;
            var axis = stock.CylinderLabel.Frame.ZAxis;
            var rims = cylinder.GetFaceEdgeIds(wall).ToArray()
                .Where(id => IsBaseRim(cylinder.GetEdge(id), bottom.Point, axis, roundoff)).ToArray();
            if (rims is not [var rim] || cylinder.GetRadialEdgeUses(rim) is not [var left, var right] ||
                (left.Face == wall) == (right.Face == wall) ||
                !ReadCommonBoxEdge(bottom.Face, stock.AxialSide, bottom.Corner, out var diameter) ||
                !ReadCommonBoxEdge(top.Face, stock.AxialSide, top.Corner, out var topAxialEdge) ||
                !ReadCircle(bottom.Point, out var circle) || !ReadCircle(top.Point, out var topCircle))
                return false;
            var cap = left.Face == wall ? right.Face : left.Face;

            if (!FindArc(wall, bottom, circle, coincident: false, out var lowerPair, out var lowerIndex, out var lowerSlot) ||
                !FindArc(cap, bottom, circle, coincident: true, out var basePair, out var baseIndex, out var baseSlot) ||
                !FindArc(wall, top, topCircle, coincident: false, out var upperPair, out var upperIndex, out var upperSlot))
                return false;
            var lower = lowerPair.Sections[lowerIndex].Section.Pieces[lowerSlot];
            var baseArc = basePair.Sections[baseIndex].Section.Pieces[baseSlot];
            var upper = upperPair.Sections[upperIndex].Section.Pieces[upperSlot];
            var lowerForward = IsHead(lower.Interval, bottom, out _);
            var baseForward = IsHead(baseArc.Interval, bottom, out _);
            var upperForward = IsHead(upper.Interval, top, out _);
            var lowerRange = HeldRange(lower.Interval, bottom, lowerForward);
            var topRange = HeldRange(upper.Interval, top, upperForward);
            if (lowerRange != HeldRange(baseArc.Interval, bottom, baseForward) || lowerForward != baseForward ||
                !SameArc(lowerPair.Sections[lowerIndex].Section, lower.Interval, lowerRange, bottom) ||
                !SameArc(basePair.Sections[baseIndex].Section, baseArc.Interval, lowerRange, bottom) ||
                !SameArc(upperPair.Sections[upperIndex].Section, upper.Interval, topRange, top) ||
                PrepareOutsideTangentRimPair((cylinder, wall), (cylinder, cap), (box, bottom.Face), stock.Tangency,
                    rim, circle, diameter, bottom.Corner, bottom.Boundary, lowerRange, lowerForward, tolerance,
                    cancellationToken) is not { } arcs)
                return false;
            var topFace = box.GetFace(top.Face);
            var topAllowance = Zone(Zone(Zone(Math.Min(tolerance, box.Tolerance), topFace.Tolerance),
                box.GetEdge(top.PanelSide).Tolerance), box.GetVertex(top.Corner).Tolerance);
            if (PrepareTangentCylinderHorizontalArc((cylinder, wall), (box, top.Face), topCircle, top.WallUv.Y, topRange,
                    upperForward, top.Point, top.Corner, top.Boundary, tolerance / 4, topAllowance, tolerance,
                    cancellationToken) is not { } upperReplacement)
                return false;

            var diameterEdge = box.GetEdge(diameter);
            var farVertex = diameterEdge.StartVertex == bottom.Corner ? diameterEdge.EndVertex : diameterEdge.StartVertex;
            if (farVertex is not { } far)
                return false;
            var opposite = box.GetVertex(far).Point;
            var edits = new List<OutsideBoxEdit>();
            double? oldOppositeStation = null;
            if (!AddPiece(lowerPair, lowerIndex, lowerSlot, arcs.Wall) ||
                !AddPiece(basePair, baseIndex, baseSlot, arcs.CoincidentCap) ||
                !AddPiece(upperPair, upperIndex, upperSlot, upperReplacement.Section) ||
                !AddLine(cap, bottom.Face, diameter, bottom, opposite, coincident: true) ||
                !AddLine(cap, stock.AxialSide, diameter, bottom, opposite, coincident: false) ||
                !AddLine(wall, stock.AxialSide, stock.Generator, bottom, top.Point, coincident: false) ||
                !StageExactOpposite(far, opposite) ||
                edits.Select(edit => (edit.Pair, edit.Index)).Distinct().Count() != edits.Count)
                return false;

            // A third description must not reintroduce a split at either displaced
            // box station after the matched circle and line owners have been replaced.
            foreach (var pair in pairs)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (pair.Points.Any(HasObsoleteStation))
                    return false;
                for (var i = 0; i < pair.Sections.Count; i++)
                {
                    var replacement = edits.FindIndex(edit => ReferenceEquals(edit.Pair, pair) && edit.Index == i);
                    if (replacement < 0)
                    {
                        if (pair.Sections[i].Section.Contacts.Values.Any(contact => HasObsoleteStation(contact.Sources)))
                            return false;
                    }
                    else if (RetainsObsoleteStation(edits[replacement].Remainder) ||
                             RetainsObsoleteStation(edits[replacement].Replacement))
                        return false;
                }
            }

            // The outside generator retains the two proved box vertices. Its source
            // cylinder points are the bounded row endpoints, before proto averaging.
            var bottomPoint = box.GetVertex(bottom.Corner).Point;
            var topPoint = box.GetVertex(top.Corner).Point;
            var contact = Zone(Zone(Zone(Zone(tolerance, cylinder.Tolerance), box.Tolerance),
                cylinder.GetFace(wall).Tolerance), box.GetFace(stock.Panel).Tolerance);
            contact = Zone(Zone(contact, box.GetFace(stock.AxialSide).Tolerance), box.GetEdge(stock.Generator).Tolerance);
            var endpointAuthority = new TangentBoxEndpointAuthority(ReferenceEquals(first, cylinder),
                new(bottom.Corner, bottomPoint, bottom.Point), new(top.Corner, topPoint, top.Point), contact, roundoff);
            var canCoverEndpoints = MeetsOutside(bottomPoint, bottom.Point, endpointAuthority.ContactReach) &&
                MeetsOutside(topPoint, top.Point, endpointAuthority.ContactReach);

            foreach (var edit in edits)
            {
                var wasCoincident = edit.Pair.Sections[edit.Index].Coincident;
                if (edit.Replacement is { } replacement)
                    edit.Pair.Sections[edit.Index] = (replacement, wasCoincident);
                if (edit.Remainder is { } remainder)
                    edit.Pair.Sections.Add((remainder, wasCoincident));
            }
            foreach (var edit in edits.Where(edit => edit.Replacement is null).OrderByDescending(edit => edit.Index))
                edit.Pair.Sections.RemoveAt(edit.Index);
            if (canCoverEndpoints)
                preparedEndpoints = endpointAuthority;
            return true;

            bool FindArc(BrepFaceId support, OutsideBoxCap site, Circle3d circle, bool coincident,
                out PreparedFacePair pair, out int index, out int slot)
            {
                pair = FindPair(support, site.Face)!;
                index = slot = -1;
                if (pair is null)
                    return false;
                for (var i = 0; i < pair.Sections.Count; i++)
                {
                    var (section, isCoincident) = pair.Sections[i];
                    if (isCoincident != coincident ||
                        section.Curve is not BSplineCurve { Degree: 2, Weights.IsEmpty: false } spline ||
                        ConicSectionForm.FromSpline(circle, spline) is null)
                        continue;
                    for (var j = 0; j < section.Pieces.Count; j++)
                    {
                        var piece = section.Pieces[j];
                        var atStart = IsHead(piece.Interval, site, out var matches);
                        if (!matches)
                            continue;
                        var station = atStart ? piece.Start : piece.End;
                        var t = atStart ? piece.Interval.Min : piece.Interval.Max;
                        var point = section.Curve.Evaluate(t, atStart ? SplineKnotSide.Right : SplineKnotSide.Left);
                        var source = BoxSide(section.Contacts[station].Sources).Witness;
                        if (!MeetsOutside(point, site.Point, roundoff) ||
                            (source.Vertex != site.Corner && !IsBoundaryAt(site, source)))
                            continue;
                        if (index >= 0)
                            return false;
                        (index, slot) = (i, j);
                    }
                }
                return index >= 0;
            }

            bool IsHead(ParameterInterval range, OutsideBoxCap site, out bool matches)
            {
                var start = Math.Abs(range.Min - site.WallUv.X) <= roundoff;
                var end = Math.Abs(range.Max - site.WallUv.X) <= roundoff;
                matches = start != end;
                return start;
            }

            static ParameterInterval HeldRange(ParameterInterval raw, OutsideBoxCap site, bool forward) =>
                forward ? new(site.WallUv.X, raw.Max) : new(raw.Min, site.WallUv.X);

            bool SameArc(PreparedFaceIntersection old, ParameterInterval range, ParameterInterval held, OutsideBoxCap site)
            {
                if (old.Curve is not BSplineCurve circleCurve)
                    return false;
                var common = new ParameterInterval(Math.Max(range.Min, held.Min), Math.Min(range.Max, held.Max));
                if (!(common.Length > 0))
                    return false;
                var support = cylinder.GetFace(wall).Surface;
                var trueArc = support.CreateIsoCurveAtV(site.WallUv.Y, held);
                var endWidth = Math.Max(Math.Abs(range.Min - held.Min), Math.Abs(range.Max - held.Max));
                if (endWidth > roundoff || !CurveGapQueries.TryProveSplineCorrespondence(circleCurve, trueArc, common,
                        roundoff, cancellationToken, out var gap))
                    return false;
                if (range == held)
                    return gap <= roundoff;
                var atStart = range.Min != held.Min;
                var removed = atStart ? new ParameterInterval(Math.Min(range.Min, held.Min), common.Min) :
                    new ParameterInterval(common.Max, Math.Max(range.Max, held.Max));
                var owner = range.Contains(removed.Min) && range.Contains(removed.Max) ? circleCurve : trueArc;
                return owner.TryGetLengthBounds(removed, roundoff, out var extra, cancellationToken) &&
                    ((Interval)gap).TightAdd(extra.Upper).High <= roundoff;
            }

            bool AddLine(BrepFaceId support, BrepFaceId target, BrepEdgeId edge, OutsideBoxCap site, Point3d far,
                bool coincident)
            {
                if (FindPair(support, target) is not { } pair)
                    return false;
                var candidate = -1;
                for (var i = 0; i < pair.Sections.Count; i++)
                {
                    var (section, isCoincident) = pair.Sections[i];
                    if (isCoincident != coincident || section.Pieces is not [var piece] ||
                        !MeetsOutside(section.Curve.Evaluate(piece.Interval.Min), site.Point, roundoff) ||
                        !MeetsOutside(section.Curve.Evaluate(piece.Interval.Max, SplineKnotSide.Left), far, tolerance / 16) ||
                        SupportTrim(section) is not ICurve3d uv)
                        continue;
                    var carrier = section.Curve;
                    if (support == wall && target == stock.AxialSide && edge == stock.Generator)
                    {
                        // The generic SSI returns a high-degree fitted tangent generator. Use
                        // the recognized affine cylinder row only when both whole old traces
                        // already follow its original section clock within representational error.
                        var held = stock.Tangency.Section;
                        if (piece.Interval != new ParameterInterval(0, 1) ||
                            carrier is not BSplineCurve { Degree: <= 12, ControlPoints.Length: <= 128 } raw ||
                            BrepCurveGeometry.ReadExactAffineSpline(uv, piece.Interval) is not
                                { Degree: <= 12, ControlPoints.Length: <= 128 } rawUv ||
                            !CurveGapQueries.TryProveSplineCorrespondence(raw, held.Curve, piece.Interval, roundoff,
                                cancellationToken, out var spatialDebit) || !(spatialDebit <= roundoff) ||
                            !CurveGapQueries.TryProveSplineCorrespondence(rawUv, held.FirstParameters, piece.Interval,
                                roundoff, cancellationToken, out var uvDebit) || !(uvDebit <= roundoff))
                            continue;
                        carrier = held.Curve;
                        uv = held.FirstParameters;
                    }
                    if (PrepareOutsideTangentHeldBoxLine((cylinder, support), (box, target), carrier, uv, piece.Interval,
                            edge, site.Corner, tolerance, cancellationToken) is not { } replacement)
                        continue;
                    if (candidate >= 0 || !AddPiece(pair, i, 0, replacement))
                        return false;
                    candidate = i;
                }
                return candidate >= 0;
            }

            bool AddPiece(PreparedFacePair pair, int index, int slot, PreparedFaceIntersection? reconstruction)
            {
                var section = pair.Sections[index].Section;
                var removed = section.Pieces[slot];
                if (removed.RoundedSlabTolerance.HasValue)
                    return false;
                var remaining = section.Pieces.Where((_, i) => slot != i).ToList();
                var retained = remaining.SelectMany(piece => new[] { piece.Start, piece.End }).ToHashSet();
                var contacts = section.Contacts.Where(item => retained.Contains(item.Key) ||
                    item.Key != removed.Start && item.Key != removed.End).ToDictionary(item => item.Key, item => item.Value);
                foreach (var station in new[] { removed.Start, removed.End })
                    if (!retained.Contains(station) && section.Contacts.TryGetValue(station, out var old) &&
                        (old.RoundedSlabTolerance.HasValue || old.Sources.First.KeepImprintStation || old.Sources.Second.KeepImprintStation ||
                         old.Sources.First.RunsAlongSeam || old.Sources.Second.RunsAlongSeam))
                        return false;
                var anchored = reconstruction is null ? null : PreserveHeldBoxCorners(reconstruction);
                var replacement = anchored is null || ReferenceEquals(pair.First.Body, cylinder)
                    ? anchored : ReverseOutsideSources(anchored);
                edits.Add(new(pair, index, replacement,
                    remaining.Count != 0 || contacts.Count != 0 ? section with { Pieces = remaining, Contacts = contacts } : null));
                return true;
            }

            PreparedFaceIntersection PreserveHeldBoxCorners(PreparedFaceIntersection section)
            {
                var contacts = new Dictionary<FaceIntersectionStation, PreparedFaceContact>(section.Contacts);
                foreach (var piece in section.Pieces)
                {
                    Preserve(piece.Start);
                    Preserve(piece.End);
                }
                return section with { Contacts = contacts };

                void Preserve(FaceIntersectionStation station)
                {
                    if (!contacts.TryGetValue(station, out var contact) ||
                        !ReferenceEquals(contact.Sources.Second.Body, box) ||
                        contact.Sources.Second.Witness.Vertex is not { } vertex ||
                        vertex != bottom.Corner && vertex != top.Corner ||
                        contact.Sources.Second.Witness.SurfaceParameters is null)
                        return;

                    // The replacement proved this original box corner and its authored UV.
                    // A spatial projection of the tolerated generator can land on a different
                    // incident edge station when boundary sections are aligned downstream.
                    contacts[station] = contact with
                    {
                        Sources = new(contact.Sources.First, contact.Sources.Second with { KeepImprintStation = true }),
                    };
                }
            }

            bool RetainsObsoleteStation(PreparedFaceIntersection? section) =>
                section is not null && section.Contacts.Values.Any(contact => HasObsoleteStation(contact.Sources));

            bool HasObsoleteStation(ProtoEdgeSources sources)
            {
                var original = ReferenceEquals(sources.First.Body, cylinder) ? sources.First : sources.Second;
                return (oldOppositeStation is { } station && original.Witness.Edge == rim &&
                        original.Witness.EdgeParameter is { } u && Math.Abs(u - station) <= FaceUvRegion.ReadResolution(
                            cylinder.GetFace(wall).Surface.ActiveSurfaceBounds) / 8) || HasLosingOwner(sources);
            }

            bool StageExactOpposite(BrepVertexId corner, Point3d point)
            {
                var reach = tolerance / 16;
                var wallDomain = cylinder.GetFace(wall).Surface.ActiveSurfaceBounds;
                var uvReach = FaceUvRegion.ReadResolution(wallDomain) / 8;
                var rounded = new List<(int Index, int Slot, bool AtStart)>();
                for (var i = 0; i < lowerPair.Sections.Count; i++)
                {
                    var (section, coincident) = lowerPair.Sections[i];
                    if (coincident || section.Curve is not BSplineCurve source ||
                        ConicSectionForm.FromSpline(circle, source) is null)
                        continue;
                    for (var slot = 0; slot < section.Pieces.Count; slot++)
                    {
                        var piece = section.Pieces[slot];
                        var start = source.Evaluate(piece.Interval.Min);
                        var end = source.Evaluate(piece.Interval.Max, SplineKnotSide.Left);
                        var nearStart = MeetsOutside(start, point, reach) && !MeetsOutside(start, point, roundoff);
                        var nearEnd = MeetsOutside(end, point, reach) && !MeetsOutside(end, point, roundoff);
                        if (nearStart != nearEnd)
                            rounded.Add((i, slot, nearStart));
                    }
                }
                if (rounded.Count == 0)
                    return true;
                if (rounded is not [(var index, var slotId, var atStart)])
                    return false;
                var old = lowerPair.Sections[index].Section;
                var run = old.Pieces[slotId];
                var lost = old.Contacts[atStart ? run.Start : run.End];
                var lostBox = BoxSide(lost.Sources).Witness;
                var lostCylinder = ReferenceEquals(lost.Sources.First.Body, cylinder) ? lost.Sources.First : lost.Sources.Second;
                if ((lostBox.Vertex != corner && !(lostBox.Edge is { } side &&
                      (box.GetEdge(side).StartVertex == corner || box.GetEdge(side).EndVertex == corner))) ||
                    lostCylinder.Witness.Edge != rim || lostCylinder.Witness.EdgeParameter is not { } roundedU ||
                    Math.Abs(roundedU - (atStart ? run.Interval.Min : run.Interval.Max)) > uvReach)
                    return false;

                var matches = 0;
                foreach (var (section, coincident) in basePair.Sections)
                {
                    if (!coincident || section.Curve is not BSplineCurve exact || ConicSectionForm.FromSpline(circle, exact) is null)
                        continue;
                    foreach (var piece in section.Pieces)
                    {
                        var full = piece.Interval;
                        var common = run.Interval;
                        if (!piece.Sources.IsSameAs(run.Sources) ||
                            (atStart ? !(full.Min < common.Min - uvReach && full.Max == common.Max) :
                                !(full.Max > common.Max + uvReach && full.Min == common.Min)) ||
                            !MeetsOutside(exact.Evaluate(atStart ? full.Min : full.Max,
                                atStart ? SplineKnotSide.Right : SplineKnotSide.Left), point, roundoff))
                            continue;
                        var contact = section.Contacts[atStart ? piece.Start : piece.End];
                        var cyl = ReferenceEquals(contact.Sources.First.Body, cylinder) ? contact.Sources.First : contact.Sources.Second;
                        var edgeClock = atStart ? full.Min : full.Max;
                        var tailClock = atStart ? new ParameterInterval(full.Min, common.Min) : new(common.Max, full.Max);
                        if (BoxSide(contact.Sources).Witness.Vertex != corner || cyl.Witness.Edge != rim ||
                            cyl.Witness.EdgeParameter is not { } u || Math.Abs(u - edgeClock) > uvReach ||
                            old.Curve is not BSplineCurve roundedCurve ||
                            !CurveGapQueries.TryProveSplineCorrespondence(roundedCurve, exact, common, reach, cancellationToken, out var gap) ||
                            !exact.TryGetLengthBounds(tailClock, reach, out var tail, cancellationToken) ||
                            !(((Interval)gap).TightAdd(tail.Upper).High <= reach) || !HasOppositeGenerator(edgeClock))
                            return false;
                        matches++;
                    }
                }
                if (matches != 1 || !AddPiece(lowerPair, index, slotId, null))
                    return false;
                oldOppositeStation = roundedU;
                return true;

                bool HasOppositeGenerator(double clock)
                {
                    var lowV = bottom.WallUv.Y;
                    var highV = top.WallUv.Y;
                    if (!(lowV < highV) || !wallDomain.Contains(new Point2d(clock, lowV)) ||
                        !wallDomain.Contains(new Point2d(clock, highV)))
                        return false;
                    var topPoint = point.Along(axis, top.Point.OffsetFrom(bottom.Point).Dot(axis));
                    var cylinderRow = cylinder.GetFace(wall).Surface.CreateIsoCurveAtU(clock, new(lowV, highV));
                    foreach (var id in box.GetFaceEdgeIds(stock.AxialSide))
                    {
                        var edge = box.GetEdge(id);
                        var forwardAtCorner = edge.StartVertex == corner;
                        var end = forwardAtCorner ? edge.EndVertex : edge.EndVertex == corner ? edge.StartVertex : null;
                        if (end is not { } v || !MeetsOutside(box.GetVertex(v).Point, topPoint, roundoff) ||
                            BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not
                                { Degree: 1, ControlPoints.Length: 2, IsClamped: true } held ||
                            !held.Weights.IsEmpty &&
                                !(held.Weights is [var w0, var w1] && w0 == w1 && w0 > 0 && double.IsFinite(w0)))
                            continue;
                        var bottomToTop = forwardAtCorner ? held : held.Reverse();
                        if (!MeetsOutside(bottomToTop.ControlPoints[0], point, roundoff) ||
                            !MeetsOutside(bottomToTop.ControlPoints[1], topPoint, roundoff))
                            continue;
                        foreach (var use in box.GetRadialEdgeUses(id))
                        {
                            if (FindPair(wall, use.Face) is not { } pair)
                                continue;
                            foreach (var (section, coincident) in pair.Sections)
                            {
                                if (coincident || section.Pieces is not [var line] || BoxSide(line.Sources).Witness.Edge != id ||
                                    BrepCurveGeometry.ReadExactAffineSpline(section.Curve, line.Interval) is not
                                        { Degree: <= 12, ControlPoints.Length: <= 128 } rawSpline ||
                                    SupportTrim(section) is not ICurve3d sourceTrim ||
                                    BrepCurveGeometry.ReadExactAffineSpline(sourceTrim, line.Interval) is not
                                        { Degree: <= 12, ControlPoints.Length: <= 128 } rawUvSpline)
                                    continue;

                                var range = line.Interval;
                                var raw = rawSpline.DomainStart == range.Min && rawSpline.DomainEnd == range.Max
                                    ? rawSpline : rawSpline.Reparameterize(range);
                                var rawUv = rawUvSpline.DomainStart == range.Min && rawUvSpline.DomainEnd == range.Max
                                    ? rawUvSpline : rawUvSpline.Reparameterize(range);
                                var a = raw.Evaluate(range.Min);
                                var b = raw.Evaluate(range.Max, SplineKnotSide.Left);
                                var forward = MeetsOutside(a, point, roundoff) && MeetsOutside(b, topPoint, roundoff);
                                var backward = MeetsOutside(b, point, roundoff) && MeetsOutside(a, topPoint, roundoff);
                                if (forward == backward)
                                    continue;

                                // The generic SSI can fit this generator at a higher degree. The
                                // original box edge and cylinder row still cover its entire clock.
                                var boxLine = (forward ? bottomToTop : bottomToTop.Reverse()).Reparameterize(range);
                                var wallLine = (forward ? cylinderRow : cylinderRow.Reverse()).Reparameterize(range);
                                var wallTrim = new BSplineCurve(1,
                                    [new(clock, forward ? lowV : highV, 0), new(clock, forward ? highV : lowV, 0)],
                                    [range.Min, range.Min, range.Max, range.Max]);
                                if (CurveGapQueries.TryProveSplineCorrespondence(raw, boxLine, range, roundoff,
                                        cancellationToken, out var spatialDebit) && spatialDebit <= roundoff &&
                                    CurveGapQueries.TryProveSplineCorrespondence(wallLine, boxLine, range, roundoff,
                                        cancellationToken, out var ownerDebit) && ownerDebit <= roundoff &&
                                    CurveGapQueries.TryProveSplineCorrespondence(rawUv, wallTrim, range, uvReach,
                                        cancellationToken, out var uvDebit) && uvDebit <= uvReach)
                                    return true;
                            }
                        }
                    }
                    return false;
                }
            }

            bool HasLosingOwner(ProtoEdgeSources sources)
            {
                var local = BoxSide(sources);
                return ReferenceEquals(local.Body, box) && local.Witness.Edge is { } edge &&
                    local.Witness.Vertex is null && local.Witness.EdgeParameter is { } t &&
                    ((edge == diameter && NearWrongStation(local.Witness, bottom)) ||
                     (edge == topAxialEdge && NearWrongStation(local.Witness, top)) ||
                     (edge == stock.Generator && (NearWrongStation(local.Witness, bottom) || NearWrongStation(local.Witness, top)))) &&
                    box.GetEdge(edge).Interval.Min < t && t < box.GetEdge(edge).Interval.Max;
            }

            bool NearWrongStation(BrepClosestPoint witness, OutsideBoxCap site) =>
                MeetsOutside(witness.Point, site.Point, roundoff) &&
                !MeetsOutside(witness.Point, box.GetVertex(site.Corner).Point, roundoff);

            bool IsBoundaryAt(OutsideBoxCap site, BrepClosestPoint witness) =>
                witness.Edge is { } edge && box.GetFaceEdgeIds(site.Face).Contains(edge) &&
                (box.GetEdge(edge).StartVertex == site.Corner || box.GetEdge(edge).EndVertex == site.Corner);

            bool ReadCircle(Point3d point, out Circle3d circle)
            {
                circle = default;
                var source = stock.CylinderLabel.Frame;
                var center = source.Origin.Along(axis, point.OffsetFrom(source.Origin).Dot(axis));
                if (!Frame3d.TryReadOrthonormalAxes(center, source.XAxis, source.YAxis, out var frame))
                    return false;
                circle = new(frame, stock.CylinderLabel.Radius);
                return true;
            }

            bool ReadCommonBoxEdge(BrepFaceId a, BrepFaceId b, BrepVertexId corner, out BrepEdgeId edge)
            {
                edge = default;
                var common = box.GetFaceEdgeIds(a).ToArray().Intersect(box.GetFaceEdgeIds(b).ToArray()).ToArray();
                if (common is not [var e] || (box.GetEdge(e).StartVertex == corner) == (box.GetEdge(e).EndVertex == corner))
                    return false;
                edge = e;
                return true;
            }

            PreparedFacePair? FindPair(BrepFaceId a, BrepFaceId b) =>
                pairs.SingleOrDefault(pair => pair.First == (first, ReferenceEquals(first, cylinder) ? a : b) &&
                    pair.Second == (second, ReferenceEquals(first, cylinder) ? b : a));

            ProtoBoundaryContact BoxSide(ProtoEdgeSources source) =>
                ReferenceEquals(source.First.Body, box) ? source.First : source.Second;

            ICurve2d SupportTrim(PreparedFaceIntersection intersection) => ReferenceEquals(first, cylinder)
                ? intersection.FirstTrim : intersection.SecondTrim;
        }
    }

    private static PreparedFaceIntersection ReverseOutsideSources(PreparedFaceIntersection section) => section with
    {
        FirstTrim = section.SecondTrim,
        SecondTrim = section.FirstTrim,
        Contacts = section.Contacts.ToDictionary(item => item.Key, item =>
            item.Value with { Sources = new(item.Value.Sources.Second, item.Value.Sources.First) }),
        Pieces = section.Pieces.Select(piece => piece with { Sources = new(piece.Sources.Second, piece.Sources.First) }).ToList(),
    };

    private static bool MeetsOutside(Point3d a, Point3d b, double tolerance) =>
        CurveGapQueries.TryBoundPointDistance(a, b, out var gap) && gap <= tolerance;

    private static double Zone(double current, double stored) => stored > 0 ? Math.Min(current, stored) : current;

    private static OutsideTangentStock? ReadOutsideTangentStock(Brep first, Brep second, double tolerance,
        CancellationToken cancellationToken)
    {
        if (!CanTryOutsideTangentCylinderBox(first, second))
            return null;
        var cylinder = first.Faces.Length == 3 ? first : second;
        var box = ReferenceEquals(first, cylinder) ? second : first;
        if (!cylinder.IsManifoldSolid || !box.IsManifoldSolid || cylinder.GetMaterialCensus() != (1, 0) ||
            box.GetMaterialCensus() != (1, 0) || HasLocalAttributes(cylinder) || HasLocalAttributes(box) ||
            !ReadRectangularBoxForTangency(box))
            return null;
        var walls = Enumerable.Range(0, cylinder.Faces.Length).Select(i => new BrepFaceId(i))
            .Where(id => cylinder.GetFace(id).SurfaceLabel is CylinderFaceLabel).ToArray();
        if (walls is not [var wall] || cylinder.GetFace(wall) is not { SurfaceLabel: CylinderFaceLabel label } support ||
            support.Surface is not { DegreeU: 2, DegreeV: 1, ControlPointCountV: 2 } ||
            !support.Surface.IsPeriodic(SurfaceParameterAxis.U))
            return null;
        var axis = label.Frame.ZAxis;
        var wallDomain = new FaceUvRegion(cylinder, support).Domain;
        var roundoff = CertifiedGeometry.Gamma(512) *
            Math.Max(label.Radius, Math.Max(cylinder.GetBounds().MaximumMagnitude, box.GetBounds().MaximumMagnitude));
        if (!(double.IsFinite(roundoff) && roundoff > 0 && roundoff <= tolerance / 128))
            return null;

        SurfaceIntersections.BoundedCylinderPlaneTangency? match = null;
        BrepFaceId panel = default;
        for (var i = 0; i < box.Faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            BrepFaceId id = new(i);
            var face = box.GetFace(id);
            var bounded = SurfaceIntersections.ReadBoundedCylinderPlaneTangency(support, wallDomain,
                support.Tolerance > 0 ? support.Tolerance : cylinder.Tolerance, face, new FaceUvRegion(box, face).Domain,
                face.Tolerance > 0 ? face.Tolerance : box.Tolerance, tolerance, cylinderFirst: true, cancellationToken);
            if (bounded is not { } candidate || !(candidate.SignedInset.High < -roundoff))
                continue;
            if (match.HasValue)
                return null;
            (panel, match) = (id, candidate);
        }
        if (match is not { } tangent || box.GetFace(panel).Plane is not { } plane ||
            tangent.Section.FirstParameters.ControlPoints is not [var wallBottom, var wallTop] ||
            tangent.Section.SecondParameters.ControlPoints is not [var boxBottom, var boxTop] ||
            wallBottom.X != wallTop.X || wallBottom.Y != wallDomain.Min.Y || !(wallTop.Y < wallDomain.Max.Y))
            return null;
        var projectedBottom = plane.Evaluate(boxBottom.X, boxBottom.Y);
        var projectedTop = plane.Evaluate(boxTop.X, boxTop.Y);

        OutsideTangentStock? stock = null;
        foreach (var edgeId in box.GetFaceEdgeIds(panel))
        {
            var edge = box.GetEdge(edgeId);
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b ||
                BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not
                    { Degree: 1, ControlPoints.Length: 2 } line ||
                box.GetRadialEdgeUses(edgeId) is not [var firstUse, var lastUse] ||
                (firstUse.Face == panel) == (lastUse.Face == panel))
                continue;
            var forward = MeetsOutside(line.ControlPoints[0], projectedBottom, roundoff) &&
                MeetsOutside(line.ControlPoints[1], projectedTop, roundoff);
            var reverse = MeetsOutside(line.ControlPoints[1], projectedBottom, roundoff) &&
                MeetsOutside(line.ControlPoints[0], projectedTop, roundoff);
            if (forward == reverse)
                continue;
            var side = firstUse.Face == panel ? lastUse.Face : firstUse.Face;
            if (box.GetFace(side).Plane is not { } axial ||
                Math.Abs(axial.Normal.Dot(axis)) > CertifiedGeometry.Gamma(64) ||
                Math.Abs(label.Frame.Origin.GetSignedProjection(axial.Origin, axial.Normal)) > roundoff ||
                !ReadCap(forward ? a : b, tangent.Carrier.Start, wallBottom, out var bottom) ||
                !ReadCap(forward ? b : a, tangent.Carrier.End, wallTop, out var top) || bottom.Face == top.Face ||
                stock is not null)
                return null;
            stock = new(cylinder, box, wall, panel, side, edgeId, bottom, top, label, tangent, roundoff);
        }
        return stock;

        bool ReadCap(BrepVertexId corner, Point3d point, Point3d wallUv, out OutsideBoxCap station)
        {
            station = default;
            var caps = Enumerable.Range(0, box.Faces.Length).Select(i => new BrepFaceId(i))
                .Where(id => box.GetFace(id).Plane is { } capPlane &&
                    Math.Abs(capPlane.Normal.Dot(axis)) > 1 - CertifiedGeometry.Gamma(64) && box.HasVertexUse(id, corner)).ToArray();
            if (caps is not [var cap] || box.GetFace(cap).ModeledDomain is not { } domain)
                return false;
            var panelEdges = box.GetFaceEdgeIds(panel).ToArray().Intersect(box.GetFaceEdgeIds(cap).ToArray()).ToArray();
            if (panelEdges is not [var edge] || !ReadSingleFaceUse(box, cap, edge, out var use))
                return false;
            var face = box.GetFace(cap);
            var trim = box.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            if (ReadRectangleSide(domain, trim) is not { } boundary)
                return false;
            station = new(cap, corner, edge, boundary, point, wallUv);
            return true;
        }
    }

    internal static bool CanTryOutsideTangentCylinderBox(Brep first, Brep second) =>
        (first.Faces.Length, first.Edges.Length, first.Vertices.Length, second.Faces.Length, second.Edges.Length, second.Vertices.Length)
        is (3, 3, 2, 6, 12, 8) or (6, 12, 8, 3, 3, 2);
}
