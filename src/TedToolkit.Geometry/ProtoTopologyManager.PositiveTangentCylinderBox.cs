// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Coordinates the WR-510 wall and circular rim contacts for the bounded #20421 Union.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private readonly record struct TangentBoxStation(BrepFaceId Cap, BrepVertexId Corner, BrepEdgeId CapSide,
        SurfaceBoundarySides Side, Point3d Point, Point2d WallUv);
    private sealed record TangentBoxArc(PreparedFacePair Pair, int Index, ParameterInterval Range,
        bool AtStart, Circle3d Circle, PreparedFaceIntersection Replacement, BSplineCurve BoxParameters, double BoxLiftBound);
    private readonly record struct TangentBoxEdit(PreparedFacePair Pair, int Index, PreparedFaceIntersection? Replacement,
        PreparedFaceIntersection? Remaining = null);

    // Invoke after prepare, before any graph publications or generic strip cleanup.
    // The Boolean caller opts in only for Union.
    private static bool TryPreparePositiveTangentCylinderBox(List<PreparedFacePair> pairs, Brep first, Brep second,
        double tolerance, CancellationToken cancellationToken, out TangentBoxEndpointAuthority? endpoints)
    {
        endpoints = null;
        TangentBoxEndpointAuthority? preparedEndpoints = null;
        var cylinderFirst = (first.Faces.Length, second.Faces.Length) == (3, 6);
        if (!cylinderFirst && (first.Faces.Length, second.Faces.Length) != (6, 3))
            return false;
        var cylinder = cylinderFirst ? first : second;
        var box = cylinderFirst ? second : first;
        if ((cylinder.Edges.Length, cylinder.Vertices.Length, box.Edges.Length, box.Vertices.Length) != (3, 2, 12, 8) ||
            !cylinder.IsManifoldSolid || !box.IsManifoldSolid ||
            cylinder.GetMaterialCensus() != (1, 0) || box.GetMaterialCensus() != (1, 0) ||
            HasLocalAttributes(cylinder) || HasLocalAttributes(box))
            return false;

        try
        {
            var prepared = Prepare();
            endpoints = preparedEndpoints;
            return prepared;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }

        bool Prepare()
        {
            var walls = Enumerable.Range(0, cylinder.Faces.Length).Select(i => new BrepFaceId(i))
                .Where(id => cylinder.GetFace(id).SurfaceLabel is CylinderFaceLabel).ToArray();
            if (walls is not [var wallId] || cylinder.GetFace(wallId).SurfaceLabel is not CylinderFaceLabel label ||
                !ReadRectangularBoxForTangency(box))
                return false;
            var wall = cylinder.GetFace(wallId);
            var wallDomain = new FaceUvRegion(cylinder, wall).Domain;
            if (wall.Surface is not { DegreeU: 2, DegreeV: 1, ControlPointCountV: 2 } ||
                !wall.Surface.IsPeriodic(SurfaceParameterAxis.U))
                return false;
            var axis = label.Frame.ZAxis;
            var roundoff = Math.Min(tolerance / 64, CertifiedGeometry.Gamma(512) *
                Math.Max(label.Radius, Math.Max(cylinder.GetBounds().MaximumMagnitude, box.GetBounds().MaximumMagnitude)));
            if (!(roundoff > 0 && double.IsFinite(roundoff)))
                return false;

            SurfaceIntersections.BoundedCylinderPlaneTangency? tangent = null;
            BrepFaceId panelId = default;
            foreach (var i in Enumerable.Range(0, box.Faces.Length))
            {
                cancellationToken.ThrowIfCancellationRequested();
                BrepFaceId id = new(i);
                var panel = box.GetFace(id);
                var domain = new FaceUvRegion(box, panel).Domain;
                var probe = SurfaceIntersections.ReadBoundedCylinderPlaneTangency(wall, wallDomain, Zone(wall, cylinder),
                    panel, domain, Zone(panel, box), tolerance, cylinderFirst: true, cancellationToken);
                if (probe is not { } candidate || !(candidate.SignedInset.Low > roundoff))
                    continue;
                if (tangent.HasValue)
                    return false;
                tangent = candidate;
                panelId = id;
            }
            if (tangent is not { } held || box.GetFace(panelId).Plane is not { } panelPlane ||
                FindPair(wallId, panelId) is not { } verticalPair || verticalPair.Sections is not [(var oldVertical, false)] ||
                oldVertical.Pieces is not [var verticalPiece])
                return false;
            var vertical = held.Section;
            if (vertical.FirstParameters.ControlPoints is not [var wallBottom, var wallTop] ||
                vertical.SecondParameters.ControlPoints is not [var planeBottom, var planeTop] ||
                wallBottom.X != wallTop.X || wallBottom.Y != wallDomain.V.Min || !(wallTop.Y < wallDomain.V.Max))
                return false;
            var planeStart = panelPlane.Evaluate(planeBottom.X, planeBottom.Y);
            var planeEnd = panelPlane.Evaluate(planeTop.X, planeTop.Y);
            if (!ReadPanelCorners(panelId, planeStart, planeEnd, out var boxRail, out var bottomCorner, out var topCorner) ||
                !ReadCapStation(panelId, bottomCorner, vertical.Curve.ControlPoints[0], wallBottom, out var bottom) ||
                !ReadCapStation(panelId, topCorner, vertical.Curve.ControlPoints[^1], wallTop, out var top) ||
                !ReadUnmovedOppositeSide(panelId, label, vertical.Curve.ControlPoints[0], out var oppositePanel, out var oppositePoint))
                return false;

            // The previous section is the crossing on the material side of this panel's
            // boundary, with one end on each of the old horizontal boundary edges.
            var oldA = oldVertical.Curve.Evaluate(verticalPiece.Interval.Min);
            var oldB = oldVertical.Curve.Evaluate(verticalPiece.Interval.Max, SplineKnotSide.Left);
            var startsBelow = oldA.OffsetFrom(oldB).Dot(axis) < 0;
            var secantBottom = startsBelow ? oldA : oldB;
            var secantTop = startsBelow ? oldB : oldA;
            var lead = secantBottom.OffsetFrom(planeStart);
            var expectedLead = held.SignedInset.TightMultiply(((Interval)label.Radius).TightMultiply(2)
                .TightSubtract(held.SignedInset));
            // The original secant and held corner must have disjoint contact zones.
            if (!IsAxialSecant(oldVertical.Curve, verticalPiece.Interval, oldA, oldB) ||
                !CurveGapQueries.TryBoundPointDistance(secantTop, planeEnd.Along(lead, 1), out var alignment) ||
                !(alignment <= roundoff) || !(lead.Length > 2 * tolerance) ||
                !expectedLead.IsFinite || expectedLead.Low <= 0 ||
                Math.Abs(lead.Length - Math.Sqrt(double.Lerp(expectedLead.Low, expectedLead.High, .5))) > tolerance / 16)
                return false;

            var lower = ReadArc(bottom, secantBottom);
            var upper = ReadArc(top, secantTop);
            if (lower is null || upper is null || !ProvesTangentLens(lower, bottom, secantBottom, panelPlane, held.SignedInset.High) ||
                !ProvesTangentLens(upper, top, secantTop, panelPlane, held.SignedInset.High))
                return false;

            var verticalReplacement = PrepareProvedPositiveTangentFaceIntersection(vertical.Curve,
                Trace(cylinder, wallId, vertical.FirstParameters), Trace(box, panelId, vertical.SecondParameters),
                tolerance, vertical.FirstLiftDeviationBound, vertical.SecondLiftDeviationBound, cancellationToken);
            if (verticalReplacement.Pieces is not [var replacement] ||
                replacement.Interval != new ParameterInterval(0, 1) || replacement.Sources.Second.Witness.Edge != boxRail ||
                verticalReplacement.Contacts[replacement.Start].Sources.Second.Witness.Vertex != bottom.Corner ||
                verticalReplacement.Contacts[replacement.End].Sources.Second.Witness.Vertex != top.Corner)
                return false;

            if (!ReadBaseContact(lower, bottom, secantBottom, panelId, out var capArc, out var capLens, out var panelLens) ||
                !ReadCanonicalOppositeBase(lower, capArc, oppositePanel, oppositePoint, vertical.Curve.ControlPoints[0],
                    vertical.Curve.ControlPoints[^1], out var oppositeArc, out var heldRim, out var shiftedStation) ||
                !TryHoldTangentBaseDiameter(capArc, cylinder, box, heldRim, bottom, oppositePoint, held.SignedInset.High,
                    FaceUvRegion.ReadResolution(wallDomain) / 8, roundoff, tolerance, cancellationToken, pairs,
                    out var diameter, out var diameterSide))
                return false;
            List<TangentBoxEdit> edits =
            [
                new(verticalPair, 0, InPairOrder(verticalPair, verticalReplacement)),
                new(lower.Pair, lower.Index, InPairOrder(lower.Pair, lower.Replacement)),
                new(upper.Pair, upper.Index, InPairOrder(upper.Pair, upper.Replacement)),
                capArc, capLens, panelLens,
            ];
            if (oppositeArc is { } oppositeEdit)
                edits.Add(oppositeEdit);
            if (diameter is { } diameterEdit)
                edits.Add(diameterEdit);
            if (diameterSide is { } sideEdit)
                edits.Add(sideEdit);
            if (edits.Select(edit => (edit.Pair, edit.Index)).Distinct().Count() != edits.Count)
                return false;
            if (edits.Any(edit => Retains(edit.Remaining, IsOldStation) || Retains(edit.Remaining, IsShiftedStation) ||
                    Retains(edit.Replacement, IsShiftedStation)))
                return false;
            foreach (var pair in pairs)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (pair.Points.Any(IsOldStation) || pair.Points.Any(IsShiftedStation))
                    return false;
                for (var i = 0; i < pair.Sections.Count; i++)
                {
                    if (edits.Any(edit => ReferenceEquals(edit.Pair, pair) && edit.Index == i))
                        continue;
                    if (Retains(pair.Sections[i].Section, IsOldStation) || Retains(pair.Sections[i].Section, IsShiftedStation))
                        return false;
                }
            }

            // All checks read the original prepared traces. Do not publish part of a repair.
            foreach (var edit in edits)
                if (edit.Replacement is { } prepared)
                {
                    var coincident = edit.Pair.Sections[edit.Index].Coincident;
                    edit.Pair.Sections[edit.Index] = (prepared, coincident);
                    if (edit.Remaining is { } remaining)
                        edit.Pair.Sections.Add((remaining, coincident));
                }
            foreach (var edit in edits.Where(edit => edit.Replacement is null).OrderByDescending(edit => edit.Index))
                edit.Pair.Sections.RemoveAt(edit.Index);
            preparedEndpoints = new TangentBoxEndpointAuthority(cylinderFirst,
                new(bottom.Corner, box.GetVertex(bottom.Corner).Point, bottom.Point),
                new(top.Corner, box.GetVertex(top.Corner).Point, top.Point),
                Math.Min(tolerance, Math.Min(Zone(wall, cylinder), Zone(box.GetFace(panelId), box))), roundoff);
            return true;

            bool IsAxialSecant(ICurve3d curve, ParameterInterval range, Point3d start, Point3d end)
            {
                if (BrepCurveGeometry.ReadExactAffineSpline(curve, range) is not { } line ||
                    !end.OffsetFrom(start).TryGetLengthAndDirection(out var length, out var unit) ||
                    unit.Cross(axis).Length > CertifiedGeometry.Gamma(64))
                    return false;
                foreach (var weight in line.Weights)
                    if (!(weight > 0 && double.IsFinite(weight)))
                        return false;
                var previous = 0d;
                foreach (var control in line.ControlPoints)
                {
                    var displacement = control.OffsetFrom(start);
                    var along = displacement.Dot(unit);
                    if (along < previous - roundoff || along > length + roundoff ||
                        displacement.Cross(unit).Length > roundoff)
                        return false;
                    previous = along;
                }
                return true;
            }

            bool IsShiftedStation(ProtoEdgeSources sources)
            {
                var wanted = CylinderSide(sources);
                return oppositeArc.HasValue && ReferenceEquals(wanted.Body, cylinder) && wanted.Witness.Edge == heldRim &&
                    wanted.Witness.EdgeParameter is { } clock && Math.Abs(clock - shiftedStation) <= FaceUvRegion.ReadResolution(wallDomain) / 8;
            }

            static bool Retains(PreparedFaceIntersection? section, Func<ProtoEdgeSources, bool> check) =>
                section is not null && section.Contacts.Values.Any(contact => check(contact.Sources));

            ProtoBoundaryContact CylinderSide(ProtoEdgeSources sources) => cylinderFirst ? sources.First : sources.Second;
            ProtoBoundaryContact BoxSide(ProtoEdgeSources sources) => cylinderFirst ? sources.Second : sources.First;

            bool IsOldStation(ProtoEdgeSources sources) => IsOldEnd(sources.First.Witness.Point) || IsOldEnd(sources.Second.Witness.Point);
            bool IsOldEnd(Point3d point) => Meets(point, secantBottom, tolerance / 16) || Meets(point, secantTop, tolerance / 16);

            PreparedFacePair? FindPair(BrepFaceId cylinderId, BrepFaceId boxId)
            {
                var a = (cylinder, cylinderId);
                var b = (box, boxId);
                return pairs.SingleOrDefault(pair => pair.First == (cylinderFirst ? a : b) && pair.Second == (cylinderFirst ? b : a));
            }

            TangentBoxArc? ReadArc(TangentBoxStation station, Point3d secant)
            {
                if (FindPair(wallId, station.Cap) is not { } pair ||
                    !ReadCircle(station.Point, out var circle))
                    return null;
                var matches = Enumerable.Range(0, pair.Sections.Count)
                    .Where(i => !pair.Sections[i].Coincident && pair.Sections[i].Section.Conic is not null &&
                        Touches(pair.Sections[i].Section, secant, out _, out _)).ToArray();
                if (matches is not [var index])
                    return null;
                var old = pair.Sections[index].Section;
                if (!Touches(old, secant, out var previous, out var atStart))
                    return null;
                var wallTrim = cylinderFirst ? old.FirstTrim : old.SecondTrim;
                var at = wallTrim.Evaluate(atStart ? previous.Min : previous.Max, atStart ? SplineKnotSide.Right : SplineKnotSide.Left);
                var farClock = atStart ? previous.Max : previous.Min;
                var far = wallTrim.Evaluate(farClock, atStart ? SplineKnotSide.Left : SplineKnotSide.Right);
                if (Math.Abs(at.X - (atStart ? previous.Min : previous.Max)) > roundoff || Math.Abs(far.X - farClock) > roundoff ||
                    Math.Abs(at.Y - station.WallUv.Y) > roundoff || Math.Abs(far.Y - station.WallUv.Y) > roundoff ||
                    (atStart ? station.WallUv.X >= previous.Min : station.WallUv.X <= previous.Max))
                    return null;
                var range = new ParameterInterval(station.WallUv.X, farClock);
                var capZone = Math.Min(tolerance, Zone(box.GetFace(station.Cap), box));
                var capAllowance = CoincidenceTolerance.GetReach(capZone, 0, station.Point.MaximumMagnitude, 0);
                var arc = PrepareTangentCylinderHorizontalArc((cylinder, wallId), (box, station.Cap), circle,
                    station.WallUv.Y, range, atStart, station.Point, station.Corner, station.Side,
                    tolerance / 4, capAllowance, tolerance, cancellationToken, provedPositiveContact: true);
                if (arc is null || !Meets(arc.Section.Curve.Evaluate(farClock), old.Curve.Evaluate(farClock), roundoff))
                    return null;
                return new(pair, index, previous, atStart, circle, arc.Section, arc.CapParameters, arc.CapLiftBound);
            }

            bool ProvesTangentLens(TangentBoxArc arc, TangentBoxStation site, Point3d oldEnd,
                PlanarSurface3d plane, double inset)
            {
                var oldU = arc.AtStart ? arc.Range.Min : arc.Range.Max;
                var lens = wall.Surface.CreateIsoCurveAtV(site.WallUv.Y, new(site.WallUv.X, oldU));
                var normal = new RoundedVector3d(plane.Normal);
                if ((new RoundedVector3d(site.Point) - new RoundedVector3d(plane.Origin)).Dot(normal).High < 0)
                    normal *= (Interval)(-1);
                var panelOrigin = new RoundedVector3d(plane.Origin);
                var basePoint = box.GetVertex(site.Corner).Point;
                var direction = oldEnd.OffsetFrom(basePoint);
                var endSide = arc.AtStart ? SplineKnotSide.Right : SplineKnotSide.Left;
                if (!direction.TryNormalizeDirection(out var unit) ||
                    !CurveGapQueries.TryBoundPointDistance(lens.Evaluate(oldU, endSide), oldEnd, out var stationGap) ||
                    !(stationGap <= tolerance / 16))
                    return false;
                var limit = ((Interval)direction.Length).TightAdd(stationGap).TightAdd(roundoff).High;
                foreach (var weight in lens.Weights)
                    if (!(weight > 0 && double.IsFinite(weight)))
                        return false;
                foreach (var point in lens.ControlPoints)
                {
                    var delta = new RoundedVector3d(point) - panelOrigin;
                    var normalDistance = delta.Dot(normal);
                    var along = (new RoundedVector3d(point) - new RoundedVector3d(basePoint)).Dot(new(unit));
                    if (normalDistance.Low < -roundoff || normalDistance.High > inset + roundoff ||
                        along.Low < -roundoff || along.High > limit)
                        return false;
                }
                // Positive weights make the entire intervening arc stay in this shallow lens.
                return true;
            }

            bool ReadBaseContact(TangentBoxArc arc, TangentBoxStation site, Point3d oldEnd,
                BrepFaceId panel, out TangentBoxEdit baseArc, out TangentBoxEdit baseLens, out TangentBoxEdit panelLens)
            {
                baseArc = baseLens = panelLens = default;
                var bases = cylinder.GetFaceEdgeIds(wallId).ToArray().SelectMany(edge =>
                    cylinder.GetRadialEdgeUses(edge).ToArray()
                        .Where(use => use.Face != wallId).Select(use => (Edge: edge, Cap: use.Face)))
                    .Where(entry => IsBaseRim(cylinder.GetEdge(entry.Edge), site.Point, axis, roundoff))
                    .Distinct().ToArray();
                if (bases is not [(var rim, var capId)] ||
                    FindPair(capId, site.Cap) is not { } bothBases || FindPair(capId, panel) is not { } baseAndPanel ||
                    !FindOldBaseArc(bothBases, arc, oldEnd, rim, site.CapSide, out var arcIndex, out var remainingBase) ||
                    !FindShortLens(bothBases, site, oldEnd, coincident: true, out var baseLensIndex) ||
                    !FindShortLens(baseAndPanel, site, oldEnd, coincident: false, out var panelLensIndex))
                    return false;
                var capFace = cylinder.GetFace(capId);
                var capSurface = capFace.Plane ?? cylinder.TryReadBooleanCylinderCapPlane(capId, tolerance, cancellationToken);
                var capForm = capFace.Surface;
                var domain = capFace.ModeledDomain ?? capForm.ActiveSurfaceBounds;
                if (capSurface is null || !ReadSingleFaceUse(cylinder, capId, rim, out _) ||
                    capForm is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true } ||
                    domain != capForm.ActiveSurfaceBounds ||
                    capForm.KnotsU is not [var u0, var u1, var u2, var u3] || u0 != u1 || u2 != u3 ||
                    capForm.KnotsV is not [var v0, var v1, var v2, var v3] || v0 != v1 || v2 != v3)
                    return false;
                var newArc = arc.Replacement;
                var range = new ParameterInterval(newArc.FirstTrim.DomainStart, newArc.FirstTrim.DomainEnd);
                if (newArc.Curve is not BSplineCurve form || !range.HasSameBounds(arc.BoxParameters.DomainStart, arc.BoxParameters.DomainEnd) ||
                    !cylinder.GetEdge(rim).Interval.Contains(range.Min) || !cylinder.GetEdge(rim).Interval.Contains(range.Max))
                    return false;
                foreach (var weight in form.Weights)
                    if (!(weight > 0 && double.IsFinite(weight)))
                        return false;

                // The rim grazes the cap rectangle at the held generator. Project the
                // rebuilt arc in its own clock and certify the lift of its clamped controls.
                var origin = new RoundedVector3d(capSurface.Origin);
                var axisU = new RoundedVector3d(capSurface.AxisU);
                var axisV = new RoundedVector3d(capSurface.AxisV);
                var controls = new Point3d[form.ControlPoints.Length];
                var lift = 0d;
                for (var i = 0; i < controls.Length; i++)
                {
                    var spatial = form.ControlPoints[i];
                    var uv = capSurface.GetParameters(spatial);
                    var u = domain.U.Clamp(uv.X);
                    var v = domain.V.Clamp(uv.Y);
                    controls[i] = new(u, v, 0);
                    var difference = new RoundedVector3d(spatial) - (origin + axisU * u + axisV * v);
                    lift = Math.Max(lift, difference.ScaledLength().High);
                }
                // Matching positive spline bases bound the affine lift by the largest
                // control residual. The retained bilinear form contributes its corner debit.
                var capLift = ((Interval)lift).TightAdd(Brep.BoundEdgeTrimPlaneForm(capSurface, capForm)).High;
                if (!(capLift <= tolerance / 4))
                    return false;

                var capUv = new BSplineCurve(form.Degree, controls, form.Knots, form.Weights);
                // Reuse the exact box parameter form to which the horizontal lift proof applies.
                var prepared = PrepareProvedPositiveTangentFaceIntersection(form, Trace(cylinder, capId, capUv),
                    Trace(box, site.Cap, arc.BoxParameters), tolerance, capLift, arc.BoxLiftBound, cancellationToken, newArc.Conic);
                if (!Covers(prepared, range) || !HasCorner(prepared, arc.AtStart, site.Corner) ||
                    newArc.Pieces is not [var wallPiece] || wallPiece.Sources.First.Witness.Edge != rim)
                    return false;
                var contactKey = arc.AtStart ? prepared.Pieces[0].Start : prepared.Pieces[^1].End;
                var heldRim = prepared.Contacts[contactKey].Sources.First.Witness;
                if (heldRim.Edge != rim || heldRim.EdgeParameter is not { } station ||
                    Math.Abs(station - site.WallUv.X) > FaceUvRegion.ReadResolution(wallDomain) / 8 ||
                    !Meets(heldRim.Point, site.Point, roundoff))
                    return false;

                // A quarter knot can subdivide the projected cap trace while the wall
                // already publishes the entire original rim run. Only remove stations
                // that bind that same edge against the interior of this box cap.
                var common = prepared.Pieces[0].Sources;
                if (wallPiece.Interval != range || !common.Second.IsOnFace ||
                    !common.IsSameAs(wallPiece.Sources) || prepared.Pieces.Any(piece => !piece.Sources.IsSameAs(common)))
                    return false;
                var start = prepared.Pieces[0].Start;
                var end = prepared.Pieces[^1].End;
                var contacts = new Dictionary<FaceIntersectionStation, PreparedFaceContact>(prepared.Contacts);
                foreach (var piece in prepared.Pieces)
                {
                    if (!RemoveInternal(piece.Start) || !RemoveInternal(piece.End))
                        return false;
                }
                var coincident = prepared with { Pieces = [new(range, start, end, common)], Contacts = contacts };
                baseArc = new(bothBases, arcIndex, InPairOrder(bothBases, coincident), remainingBase);
                baseLens = new(bothBases, baseLensIndex, null);
                panelLens = new(baseAndPanel, panelLensIndex, null);
                return true;

                bool RemoveInternal(FaceIntersectionStation station)
                {
                    if (station == start || station == end)
                        return true;
                    var rimInterval = cylinder.GetEdge(rim).Interval;
                    if (!prepared.Contacts.TryGetValue(station, out var contact) || contact.RoundedSlabTolerance.HasValue ||
                        !contact.Sources.IsSameAs(common) || contact.Sources.First.Witness.EdgeParameter is not { } parameter ||
                        !(rimInterval.Min < parameter && parameter < rimInterval.Max) ||
                        contact.Sources.First.KeepImprintStation || contact.Sources.Second.KeepImprintStation ||
                        contact.Sources.First.RunsAlongSeam || contact.Sources.Second.RunsAlongSeam)
                        return false;
                    contacts.Remove(station);
                    return true;
                }
            }

            bool FindOldBaseArc(PreparedFacePair pair, TangentBoxArc arc, Point3d oldEnd, BrepEdgeId rim, BrepEdgeId boxSide, out int index,
                out PreparedFaceIntersection? remaining)
            {
                index = -1;
                remaining = null;
                var replacement = arc.Replacement;
                var remote = arc.AtStart
                    ? replacement.Curve.Evaluate(replacement.Pieces[^1].Interval.Max, SplineKnotSide.Left)
                    : replacement.Curve.Evaluate(replacement.Pieces[0].Interval.Min);
                for (var i = 0; i < pair.Sections.Count; i++)
                {
                    var (section, coincident) = pair.Sections[i];
                    if (!coincident || section.Curve is not BSplineCurve { Degree: 2, Weights.IsEmpty: false } spline ||
                        ConicSectionForm.FromSpline(arc.Circle, spline) is null)
                        continue;
                    for (var slot = 0; slot < section.Pieces.Count; slot++)
                    {
                        var piece = section.Pieces[slot];
                        var a = section.Curve.Evaluate(piece.Interval.Min);
                        var b = section.Curve.Evaluate(piece.Interval.Max, SplineKnotSide.Left);
                        var direction = Meets(a, oldEnd, tolerance / 16) ? 1 : Meets(b, oldEnd, tolerance / 16) ? -1 : 0;
                        if (direction == 0 || !FindRemotePiece(section, slot, direction, remote, out var otherSlot))
                            continue;
                        if (index >= 0)
                            return false;
                        index = i;
                        var low = Math.Min(slot, otherSlot);
                        var high = Math.Max(slot, otherSlot);
                        var rest = section.Pieces.Where((_, position) => position < low || position > high).ToList();
                        var secant = section.Contacts[direction > 0 ? piece.Start : piece.End].Sources;
                        if ((cylinderFirst ? secant.First : secant.Second).Witness.Edge != rim ||
                            (cylinderFirst ? secant.Second : secant.First).Witness.Edge != boxSide)
                            return false;
                        var replacedStations = section.Pieces.Skip(low).Take(high - low + 1)
                            .SelectMany(other => new[] { other.Start, other.End }).ToHashSet();
                        // The same circle/line crossing can also be an isolated contact
                        // from a discarded sliver of the old cap trace.
                        foreach (var (station, contact) in section.Contacts)
                            if (contact.Sources.IsSameAs(secant) && Meets(contact.Sources.First.Witness.Point, oldEnd, tolerance / 16) &&
                                Meets(contact.Sources.Second.Witness.Point, oldEnd, tolerance / 16))
                                replacedStations.Add(station);
                        foreach (var retained in rest)
                        {
                            replacedStations.Remove(retained.Start);
                            replacedStations.Remove(retained.End);
                        }
                        // Section contacts can exist on their own, outside their piece list.
                        var contacts = section.Contacts.Where(entry => !replacedStations.Contains(entry.Key))
                            .ToDictionary(entry => entry.Key, entry => entry.Value);
                        if (rest.Count != 0 || contacts.Count != 0)
                            remaining = section with { Pieces = rest, Contacts = contacts };
                    }
                }
                return index >= 0;
            }

            bool FindRemotePiece(PreparedFaceIntersection section, int start, int direction, Point3d remote, out int end)
            {
                for (end = start; (uint)end < (uint)section.Pieces.Count; end += direction)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var piece = section.Pieces[end];
                    var atEnd = direction > 0;
                    var boundary = atEnd ? piece.Interval.Max : piece.Interval.Min;
                    var side = atEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
                    var point = section.Curve.Evaluate(boundary, side);
                    if (Meets(point, remote, tolerance / 16))
                        return true;

                    var next = end + direction;
                    if ((uint)next >= (uint)section.Pieces.Count)
                        return false;
                    var interval = section.Pieces[next].Interval;
                    var adjacent = atEnd ? interval.Min : interval.Max;
                    var opposite = atEnd ? SplineKnotSide.Right : SplineKnotSide.Left;
                    if (boundary != adjacent || !Meets(point, section.Curve.Evaluate(adjacent, opposite), roundoff))
                        return false;
                }
                return false;
            }

            bool FindShortLens(PreparedFacePair pair, TangentBoxStation site, Point3d oldEnd, bool coincident, out int index)
            {
                index = -1;
                var corner = box.GetVertex(site.Corner).Point;
                var leg = oldEnd.OffsetFrom(corner);
                var boundary = box.GetEdge(site.CapSide);
                if (BrepCurveGeometry.ReadExactAffineSpline(boundary.Curve, boundary.Interval) is not
                    { Degree: 1, ControlPoints.Length: 2 } boxLine)
                    return false;
                var startAtCorner = boundary.StartVertex == site.Corner;
                if (startAtCorner == (boundary.EndVertex == site.Corner))
                    return false;
                var heldCorner = boxLine.ControlPoints[startAtCorner ? 0 : 1];
                var heldFar = boxLine.ControlPoints[startAtCorner ? 1 : 0];
                var edgeDirection = heldFar.OffsetFrom(heldCorner);
                if (!Meets(corner, heldCorner, roundoff) || !edgeDirection.TryGetLengthAndDirection(out var edgeLength, out var direction) ||
                    !(leg.Dot(direction) > tolerance && leg.Dot(direction) < edgeLength - tolerance) ||
                    leg.Cross(direction).Length > roundoff)
                    return false;
                for (var i = 0; i < pair.Sections.Count; i++)
                {
                    var (section, isCoincident) = pair.Sections[i];
                    if (isCoincident != coincident)
                        continue;
                    if (section.Pieces.Count == 0 && section.Contacts.Count == 1 &&
                        IsDiscardedLensCorner(section.Contacts.Values.Single()))
                    {
                        if (index >= 0)
                            return false;
                        index = i;
                        continue;
                    }
                    if (section.Pieces is not [var piece] ||
                        BrepCurveGeometry.ReadExactAffineSpline(section.Curve, piece.Interval) is not
                            { Degree: 1, ControlPoints.Length: 2 } spline)
                        continue;
                    var a = spline.ControlPoints[0];
                    var b = spline.ControlPoints[^1];
                    if (!((Meets(a, corner, tolerance / 16) && Meets(b, oldEnd, tolerance / 16)) ||
                          (Meets(b, corner, tolerance / 16) && Meets(a, oldEnd, tolerance / 16))))
                        continue;
                    var onBox = cylinderFirst ? piece.Sources.Second : piece.Sources.First;
                    if (onBox.Witness.Edge != site.CapSide || index >= 0 ||
                        !spline.Weights.IsEmpty && !(spline.Weights[0] > 0 && spline.Weights[0] == spline.Weights[1]))
                        return false;
                    index = i;
                }
                return index >= 0;

                bool IsDiscardedLensCorner(PreparedFaceContact contact)
                {
                    var capContact = CylinderSide(contact.Sources);
                    var boxContact = BoxSide(contact.Sources);
                    // Small lenses can leave only the original box corner against
                    // the interior of the cap. The rebuilt rim now owns that corner.
                    return capContact.IsOnFace && boxContact.Witness.Vertex == site.Corner &&
                        !contact.RoundedSlabTolerance.HasValue && !capContact.KeepImprintStation && !boxContact.KeepImprintStation &&
                        !capContact.RunsAlongSeam && !boxContact.RunsAlongSeam && Meets(contact.Guide, corner, roundoff) &&
                        Meets(capContact.Witness.Point, corner, roundoff);
                }
            }

            bool ReadCircle(Point3d point, out Circle3d circle)
            {
                circle = default;
                var origin = label.Frame.Origin;
                var center = origin.Along(axis, point.OffsetFrom(origin).Dot(axis));
                if (!Frame3d.TryReadOrthonormalAxes(center, label.Frame.XAxis, label.Frame.YAxis, out var frame))
                    return false;
                circle = new(frame, label.Radius);
                return true;
            }

            bool ReadPanelCorners(BrepFaceId panel, Point3d start, Point3d end, out BrepEdgeId rail,
                out BrepVertexId low, out BrepVertexId high)
            {
                rail = default;
                low = high = default;
                var found = false;
                foreach (var id in box.GetFaceEdgeIds(panel))
                {
                    var edge = box.GetEdge(id);
                    if (edge.StartVertex is not { } a || edge.EndVertex is not { } b ||
                        BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not
                            { Degree: 1, ControlPoints.Length: 2 } line)
                        continue;
                    var ab = Meets(line.ControlPoints[0], start, roundoff) && Meets(line.ControlPoints[1], end, roundoff);
                    var ba = Meets(line.ControlPoints[0], end, roundoff) && Meets(line.ControlPoints[1], start, roundoff);
                    if (ab == ba)
                        continue;
                    if (found || box.GetRadialEdgeUses(id) is not [var x, var y] ||
                        (x.Face == panel) == (y.Face == panel))
                        return false;
                    var neighbour = box.GetFace(x.Face == panel ? y.Face : x.Face).Plane!;
                    if (Math.Abs(neighbour.Normal.Dot(axis)) > CertifiedGeometry.Gamma(64) ||
                        Math.Abs(label.Frame.Origin.GetSignedProjection(neighbour.Origin, neighbour.Normal)) > roundoff)
                        return false;
                    (rail, low, high) = (id, ab ? a : b, ab ? b : a);
                    found = true;
                }
                return found;
            }

            bool ReadCapStation(BrepFaceId panel, BrepVertexId corner, Point3d point, Point3d wallUv, out TangentBoxStation station)
            {
                station = default;
                var caps = Enumerable.Range(0, box.Faces.Length).Select(i => new BrepFaceId(i))
                    .Where(id => Math.Abs(box.GetFace(id).Plane!.Normal.Dot(axis)) > 1 - CertifiedGeometry.Gamma(64) &&
                        box.HasVertexUse(id, corner)).ToArray();
                if (caps is not [var cap] || box.GetFace(cap).ModeledDomain is not { } domain)
                    return false;
                var sides = box.GetFaceEdgeIds(panel).ToArray().Intersect(box.GetFaceEdgeIds(cap).ToArray()).ToArray();
                if (sides is not [var side] || !ReadSingleFaceUse(box, cap, side, out var use))
                    return false;
                var face = box.GetFace(cap);
                var trim = box.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
                if (ReadRectangleSide(domain, trim) is not { } boundary)
                    return false;
                station = new(cap, corner, side, boundary, point, new(wallUv.X, wallUv.Y));
                return true;
            }

            bool ReadUnmovedOppositeSide(BrepFaceId panel, CylinderFaceLabel support, Point3d tangentPoint,
                out BrepFaceId opposite, out Point3d other)
            {
                opposite = default;
                var normal = box.GetFace(panel).Plane!.Normal;
                var centre = support.Frame.Origin.Along(axis, tangentPoint.OffsetFrom(support.Frame.Origin).Dot(axis));
                var heldRadial = tangentPoint.OffsetFrom(centre);
                var oppositePoint = centre.Along(heldRadial, -1);
                other = oppositePoint;
                var matches = Enumerable.Range(0, box.Faces.Length).Select(i => new BrepFaceId(i)).Where(id =>
                    id != panel && box.GetFace(id).Plane is { } plane &&
                    normal.Cross(plane.Normal).Length <= CertifiedGeometry.Gamma(64) &&
                    Math.Abs(oppositePoint.GetSignedProjection(plane.Origin, plane.Normal)) <= roundoff).ToArray();
                if (matches is not [var heldPanel])
                    return false;
                opposite = heldPanel;
                return true;
            }

            bool ReadCanonicalOppositeBase(TangentBoxArc lower, TangentBoxEdit capArc, BrepFaceId oppositePanel,
                Point3d opposite, Point3d nearBottom, Point3d nearTop, out TangentBoxEdit? edit,
                out BrepEdgeId rim, out double shiftedStation)
            {
                edit = default;
                rim = default;
                shiftedStation = 0;
                var reach = tolerance / 16;
                var uvReach = FaceUvRegion.ReadResolution(wallDomain) / 8;
                var oppositeTop = nearTop.Along(opposite.OffsetFrom(nearBottom), 1);
                if (capArc.Remaining is not { Curve: BSplineCurve exact, Pieces: [var canonical] } baseArc ||
                    ConicSectionForm.FromSpline(lower.Circle, exact) is null ||
                    CylinderSide(canonical.Sources).Witness.Edge is not { } originalRim ||
                    BoxSide(canonical.Sources) is not { IsOnFace: true } face || face.Witness.Face is not { } baseFace ||
                    FindPair(wallId, baseFace) is not { } wallBase || !ReferenceEquals(wallBase, lower.Pair) ||
                    !ReadPanelCorners(oppositePanel, opposite, oppositeTop, out var oppositeRuling, out var corner, out _) ||
                    !box.HasVertexUse(baseFace, corner) || !Meets(box.GetVertex(corner).Point, opposite, roundoff))
                    return false;

                var exactClock = canonical.Interval;
                var start = exact.Evaluate(exactClock.Min);
                var end = exact.Evaluate(exactClock.Max, SplineKnotSide.Left);
                var exactContact = baseArc.Contacts[canonical.End];
                var exactStart = baseArc.Contacts[canonical.Start];
                if (!Meets(end, opposite, roundoff) || BoxSide(exactContact.Sources).Witness.Vertex != corner ||
                    CylinderSide(exactContact.Sources).Witness is not { Edge: { } exactEdge, EdgeParameter: { } exactU } ||
                    exactEdge != originalRim || Math.Abs(exactU - exactClock.Max) > uvReach ||
                    !HasHeldOppositeGenerator(oppositeRuling, opposite, oppositeTop, exactU))
                    return false;

                var selected = -1;
                for (var i = 0; i < wallBase.Sections.Count; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var (section, coincident) = wallBase.Sections[i];
                    if (coincident || i == lower.Index || section.Curve is not BSplineCurve rounded ||
                        ConicSectionForm.FromSpline(lower.Circle, rounded) is null)
                        continue;
                    for (var slot = 0; slot < section.Pieces.Count; slot++)
                    {
                        var piece = section.Pieces[slot];
                        var range = piece.Interval;
                        var overrun = range.Max - exactClock.Max;
                        if (!piece.Sources.IsSameAs(canonical.Sources) || range.Min != exactClock.Min || overrun > uvReach ||
                            !Meets(rounded.Evaluate(range.Min), start, roundoff) ||
                            !Meets(rounded.Evaluate(range.Max, SplineKnotSide.Left), end, reach))
                            continue;
                        var endContact = section.Contacts[piece.End];
                        var sharedClock = overrun > 0 ? new ParameterInterval(range.Min, exactClock.Max) : range;
                        if (CylinderSide(endContact.Sources).Witness is not { Edge: { } edge, EdgeParameter: { } u } ||
                            edge != originalRim || Math.Abs(range.Max - u) > uvReach ||
                            !IsRoundedCornerContact(endContact) || selected >= 0 ||
                            !CurveGapQueries.TryProveSplineCorrespondence(rounded, exact, sharedClock, reach, cancellationToken, out var gap))
                            return false;
                        // Both sections can carry the same rim clock with a rounded last parameter.
                        // Prove the overlap and any extra arc before keeping their endpoint witnesses.
                        if (overrun > 0 &&
                            (!rounded.TryProveLengthAtMost(new(exactClock.Max, range.Max), roundoff, out var isRoundoff,
                                cancellationToken: cancellationToken) || !isRoundoff))
                            return false;
                        selected = i;
                        // When both descriptions already land on the held generator,
                        // preserve their contacts and leave this pair out of the edit.
                        if (Math.Abs(range.Max - exactClock.Max) <= uvReach && Math.Abs(u - exactU) <= uvReach &&
                            Meets(endContact.Guide, end, roundoff))
                            continue;
                        if (!(range.Max < exactClock.Max - uvReach) ||
                            !exact.TryGetLengthBounds(new(range.Max, exactClock.Max), reach, out var tail, cancellationToken) ||
                            !(((Interval)gap).TightAdd(tail.Upper).High <= reach))
                            return false;

                        // Remove this rounded description, not the coincident cap's full arc.
                        // Its old station cannot seed an alternate split of the original rim.
                        var pieces = section.Pieces.Where((_, position) => position != slot).ToList();
                        var heldContacts = pieces.SelectMany(other => new[] { other.Start, other.End }).ToHashSet();
                        var oldStart = section.Contacts[piece.Start].Sources;
                        if (!oldStart.IsSameAs(exactStart.Sources) || oldStart.First.KeepImprintStation ||
                            oldStart.Second.KeepImprintStation || oldStart.First.RunsAlongSeam || oldStart.Second.RunsAlongSeam)
                            heldContacts.Add(piece.Start);
                        var contacts = section.Contacts.Where(entry =>
                                entry.Key != piece.Start && entry.Key != piece.End || heldContacts.Contains(entry.Key))
                            .ToDictionary(entry => entry.Key, entry => entry.Value);
                        var remaining = pieces.Count == 0 && contacts.Count == 0 ? null : section with { Pieces = pieces, Contacts = contacts };
                        edit = new(wallBase, i, remaining);
                        shiftedStation = u;
                    }
                }
                rim = originalRim;
                return selected >= 0;

                bool IsRoundedCornerContact(PreparedFaceContact contact)
                {
                    var (a, b) = contact.Sources;
                    var foot = BoxSide(contact.Sources).Witness;
                    if (contact.RoundedSlabTolerance.HasValue || a.KeepImprintStation || b.KeepImprintStation ||
                        a.RunsAlongSeam || b.RunsAlongSeam || !Meets(foot.Point, opposite, reach))
                        return false;
                    if (foot.Vertex.HasValue)
                        return foot.Vertex == corner;
                    if (foot.Edge is not { } side || !box.GetFaceEdgeIds(baseFace).Contains(side))
                        return false;
                    var edge = box.GetEdge(side);
                    return edge.StartVertex == corner || edge.EndVertex == corner;
                }

                bool HasHeldOppositeGenerator(BrepEdgeId ruling, Point3d startPoint, Point3d endPoint, double wallU)
                {
                    foreach (var use in box.GetRadialEdgeUses(ruling))
                    {
                        if (FindPair(wallId, use.Face) is not { } pair)
                            continue;
                        foreach (var (section, coincident) in pair.Sections)
                        {
                            var pcurve = cylinderFirst ? section.FirstTrim : section.SecondTrim;
                            if (coincident || section.Pieces is not [var piece] || BoxSide(piece.Sources).Witness.Edge != ruling)
                                continue;
                            var a = section.Curve.Evaluate(piece.Interval.Min);
                            var b = section.Curve.Evaluate(piece.Interval.Max, SplineKnotSide.Left);
                            var uv0 = pcurve.Evaluate(piece.Interval.Min);
                            var uv1 = pcurve.Evaluate(piece.Interval.Max, SplineKnotSide.Left);
                            if (Math.Abs(uv0.X - wallU) <= uvReach && Math.Abs(uv1.X - wallU) <= uvReach &&
                                (Meets(a, startPoint, roundoff) && Meets(b, endPoint, roundoff) ||
                                 Meets(a, endPoint, roundoff) && Meets(b, startPoint, roundoff)) &&
                                IsAxialSecant(section.Curve, piece.Interval, a, b))
                                return true;
                        }
                    }
                    return false;
                }
            }
        }

        static bool Meets(Point3d a, Point3d b, double within) =>
            CurveGapQueries.TryBoundPointDistance(a, b, out var gap) && gap <= within;
        static double Zone(BrepFace face, Brep body) => face.Tolerance > 0 ? face.Tolerance : body.Tolerance;
        static ProtoFaceTrace Trace(Brep body, BrepFaceId id, BSplineCurve uv) =>
            new(body, id, new(body.GetFace(id).Surface, uv));
        static bool HasCorner(PreparedFaceIntersection section, bool atStart, BrepVertexId vertex) =>
            section.Contacts[atStart ? section.Pieces[0].Start : section.Pieces[^1].End].Sources.Second.Witness.Vertex == vertex;

        bool Touches(PreparedFaceIntersection section, Point3d point, out ParameterInterval range, out bool atStart)
        {
            range = default;
            atStart = false;
            if (section.Pieces.Count == 0)
                return false;
            range = new(section.Pieces[0].Interval.Min, section.Pieces[^1].Interval.Max);
            if (!Covers(section, range))
                return false;
            var low = Meets(section.Curve.Evaluate(range.Min), point, tolerance / 16);
            var high = Meets(section.Curve.Evaluate(range.Max, SplineKnotSide.Left), point, tolerance / 16);
            atStart = low;
            return low != high;
        }

        PreparedFaceIntersection InPairOrder(PreparedFacePair pair, PreparedFaceIntersection section)
        {
            if (ReferenceEquals(pair.First.Body, cylinder))
                return section;
            return section with
            {
                FirstTrim = section.SecondTrim,
                SecondTrim = section.FirstTrim,
                Contacts = section.Contacts.ToDictionary(item => item.Key, item =>
                    item.Value with { Sources = new(item.Value.Sources.Second, item.Value.Sources.First) }),
                Pieces = section.Pieces.Select(piece => piece with { Sources = new(piece.Sources.Second, piece.Sources.First) }).ToList(),
            };
        }
    }

    private static bool ReadSingleFaceUse(Brep body, BrepFaceId face, BrepEdgeId edge, out BrepEdgeUseReference occurrence)
    {
        occurrence = default;
        if (body.GetRadialEdgeUses(edge) is not [var first, var second] || (first.Face == face) == (second.Face == face))
            return false;
        occurrence = first.Face == face ? first : second;
        return true;
    }

    private static bool IsBaseRim(BrepEdge edge, Point3d point, Vector3d axis, double roundoff)
    {
        return edge.StartVertex.HasValue && edge.StartVertex == edge.EndVertex &&
            edge.Curve is BSplineCurve { Degree: 2, Weights.IsEmpty: false } circle &&
            circle.ControlPoints.ToArray().All(p => Math.Abs(p.OffsetFrom(point).Dot(axis)) <= roundoff);
    }

    private static bool Covers(PreparedFaceIntersection section, ParameterInterval range)
    {
        var next = range.Min;
        foreach (var piece in section.Pieces)
        {
            if (piece.Interval.Min != next)
                return false;
            next = piece.Interval.Max;
        }
        return section.Pieces.Count > 0 && next == range.Max;
    }

    private static bool HasLocalAttributes(Brep body) =>
        body.Vertices.ToArray().Any(vertex => vertex.MassAttribute is not null) ||
        body.Edges.ToArray().Any(edge => edge.MassAttribute is not null) ||
        body.Faces.ToArray().Any(face => face.MassAttribute is not null);

    private static bool ReadRectangularBoxForTangency(Brep box)
    {
        var normals = new List<Vector3d>(6);
        foreach (var face in box.Faces)
        {
            if (face.Plane is not { } plane || face.SurfaceLabel is not null || face.ProceduralBlend is not null ||
                face.ProceduralSweep is not null || face.DraftedSurface is not null || face.OffsetDefinition is not null ||
                face.ModeledDomain is not { } domain || face.Loops is not [var id] || box.GetLoop(id) is not { TrimCount: 4 } loop ||
                loop.Edges.Length != 4)
                return false;
            var seen = SurfaceBoundarySides.None;
            foreach (var use in loop.Edges)
            {
                var edge = box.GetEdge(use.Edge);
                if (ReadRectangleSide(domain, use.ParameterCurve) is not { } bound || (seen & bound) != 0 ||
                    BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not
                        { Degree: 1, ControlPoints.Length: 2 })
                    return false;
                seen |= bound;
            }
            normals.Add(plane.Normal);
        }
        var angular = CertifiedGeometry.Gamma(64);
        return normals.All(a => normals.Count(b => a.Cross(b).Length <= angular) == 2 &&
            normals.Count(b => Math.Abs(a.Dot(b)) <= angular) == 4);
    }

    private static SurfaceBoundarySides? ReadRectangleSide(Bounds2d domain, ICurve3d trim)
    {
        var range = new ParameterInterval(trim.DomainStart, trim.DomainEnd);
        if (BrepCurveGeometry.ReadExactAffineSpline(trim, range) is not
                { Degree: 1, ControlPoints: [var a, var b] } line ||
            !line.Weights.IsEmpty && !(line.Weights[0] > 0 && line.Weights[0] == line.Weights[1]))
            return null;
        if (a.X == b.X && Math.Min(a.Y, b.Y) == domain.Min.Y && Math.Max(a.Y, b.Y) == domain.Max.Y)
            return a.X == domain.Min.X ? SurfaceBoundarySides.MinimumU : a.X == domain.Max.X ? SurfaceBoundarySides.MaximumU : null;
        if (a.Y == b.Y && Math.Min(a.X, b.X) == domain.Min.X && Math.Max(a.X, b.X) == domain.Max.X)
            return a.Y == domain.Min.Y ? SurfaceBoundarySides.MinimumV : a.Y == domain.Max.Y ? SurfaceBoundarySides.MaximumV : null;
        return null;
    }
}
