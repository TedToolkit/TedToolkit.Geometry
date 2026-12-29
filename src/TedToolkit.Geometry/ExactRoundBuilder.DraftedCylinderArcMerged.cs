// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the below-rim merged cylindrical wall in solidcore-ops/src/offset/tests.rs
// and the circular blend insertion in blend/fillet_exact.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record MergedDraftArcRib(BSplineCurve Curve, BSplineCurve OnRound, BSplineCurve OnFlat,
        double AtCap, double AtWall, Point3d CapPoint, Point3d WallPoint);

    private static bool TryAssembleMergedDraftedCylinderArc(Brep stock, DraftedCylinderArcFit fit, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId[] roundFaces)
    {
        result = null;
        roundFaces = [];
        token.ThrowIfCancellationRequested();
        if (stock.Faces.Length != 5 || stock.Edges.Length != 9 || stock.Vertices.Length != 6 ||
            stock.Shells.Length != 2 || fit.First.Wall == fit.Last.Wall || fit.Form.Label is not TorusFaceLabel torus)
            return false;

        var low = Enumerable.Range(0, stock.Faces.Length).Select(index => new BrepFaceId(index))
            .Single(id => id != fit.Cap && id != fit.Flat && id != fit.First.Wall && id != fit.Last.Wall);
        var flat = stock.GetFace(fit.Flat);
        var cap = stock.GetFace(fit.Cap);
        var bottom = stock.GetFace(low);
        var firstWall = stock.GetFace(fit.First.Wall);
        var lastWall = stock.GetFace(fit.Last.Wall);
        if (!AffineSurfaceChart.TryCreate(flat.Surface, out var flatChart) ||
            !AffineSurfaceChart.TryCreate(cap.Surface, out var capChart) ||
            !AffineSurfaceChart.TryCreate(bottom.Surface, out var bottomChart) ||
            firstWall is not { ProceduralSweep: null, NativeScrewProvenance: null } ||
            lastWall is not { ProceduralSweep: null, NativeScrewProvenance: null } ||
            firstWall.MassAttribute != lastWall.MassAttribute)
            return false;

        var axis = torus.Frame.ZAxis;
        var radius = torus.MajorRadius + torus.MinorRadius;
        var height = torus.Frame.Origin.OffsetFrom(bottomChart.Frame.Origin).Dot(axis);
        var center = torus.Frame.Origin.Along(axis, -height);
        var shell = stock.Shells[stock.GetRegion(stock.Shells[0].Region).IsVoid ? 1 : 0];
        var outward = flatChart.Frame.ZAxis.Scale(shell.Faces.ToArray().Single(use => use.Face == fit.Flat).IsReversed ? 1 : -1);
        var radial = outward.Subtract(axis.Scale(outward.Dot(axis)));
        if (!(height > tolerance && bottomChart.Frame.ZAxis.Cross(axis).Length * radius <= tolerance / 8) ||
            !Frame3d.TryCreateFromStep(center, axis, radial, out var frame))
            return false;
        // The full cylinder chart restarts in the discarded section on both end planes.
        // The straight chart seam lies outside the wall's material at every intermediate height.
        if (new[] { center, torus.Frame.Origin }.Any(at =>
            at.Along(frame.XAxis, radius).OffsetFrom(flatChart.Frame.Origin).Dot(outward) <= tolerance))
            return false;

        var bottomEdges = stock.GetFaceEdgeIds(low);
        var chords = bottomEdges.Where(id => stock.GetRadialEdgeUses(id).ToArray().Any(use => use.Face == fit.Flat)).ToArray();
        if (bottomEdges.Length != 3 || chords is not [var originalBottomChord] ||
            stock.GetEdge(originalBottomChord) is not { StartVertex: { } start, EndVertex: { } end } oldChord || start == end ||
            !FollowsBoxSegment(oldChord, stock.GetVertex(start).Point, stock.GetVertex(end).Point, tolerance) ||
            OtherEnd(fit.First.Ellipse, fit.First.Corner) is not { } oldLowA ||
            OtherEnd(fit.Last.Ellipse, fit.Last.Corner) is not { } oldLowB ||
            OtherEnd(fit.Seam, fit.SeamVertex) is not { } discardedVertex || discardedVertex == oldLowA || discardedVertex == oldLowB ||
            stock.GetVertex(discardedVertex).MassAttribute is not null ||
            !(oldLowA == start && oldLowB == end || oldLowA == end && oldLowB == start))
            return false;

        var wall = SurfaceSplineForm.Create(new CylinderFaceLabel(frame, radius), new(0, 0, Math.Tau, height), tolerance);
        var bottomRing = new Circle3d(frame, radius);
        var atLowA = stock.GetVertex(oldLowA).Point;
        var atLowB = stock.GetVertex(oldLowB).Point;
        var loAngle = Angle(atLowA);
        var hiAngle = Angle(atLowB);
        if (!(loAngle > tolerance / radius && hiAngle < Math.Tau - tolerance / radius && hiAngle - loAngle > Math.PI) ||
            !RetainsBottomArcs(new(loAngle, hiAngle)))
            return false;
        var bottomClock = new ParameterInterval(WallClock(loAngle), WallClock(hiAngle));
        var (lowerRail, bottomOnWall) = wall.CreateIsoTrimAtV(wall.ModeledDomain.V.Min, bottomClock);
        if (!Near(lowerRail.ControlPoints[0], atLowA, tolerance / 8) || !Near(lowerRail.ControlPoints[^1], atLowB, tolerance / 8))
            return false;

        var roundDomain = fit.Form.ModeledDomain;
        var a = ReadMergedDraftArcRib(fit.FirstRib, roundDomain.V.Max);
        var b = ReadMergedDraftArcRib(fit.LastRib, roundDomain.V.Max);
        if (!(a.AtCap < b.AtCap && a.AtWall < b.AtWall))
            return false;
        var capClock = new ParameterInterval(a.AtCap, b.AtCap);
        var innerClock = new ParameterInterval(a.AtWall, b.AtWall);
        var (capRail, capOnRound) = fit.Form.CreateIsoTrimAtV(roundDomain.V.Max, capClock);
        var (wallRail, wallOnRound) = fit.Form.CreateIsoTrimAtV(roundDomain.V.Min, innerClock);
        if (!Near(capRail.ControlPoints[0], a.CapPoint, tolerance / 8) || !Near(capRail.ControlPoints[^1], b.CapPoint, tolerance / 8) ||
            !Near(wallRail.ControlPoints[0], a.WallPoint, tolerance / 8) || !Near(wallRail.ControlPoints[^1], b.WallPoint, tolerance / 8) ||
            !TryProjectMergedDraftArcCap(cap, capChart, capRail, tolerance / 8, out var roundedCap, out var onCap) ||
            !TryProjectStraightCliffTrim(lowerRail, bottomChart, tolerance / 8, out var onBottom))
            return false;

        BrepVertexId lowA = new(0), lowB = new(1), capA = new(2), capB = new(3), wallA = new(4), wallB = new(5);
        BrepVertex[] vertices =
        [
            stock.GetVertex(oldLowA), stock.GetVertex(oldLowB),
            stock.GetVertex(fit.First.Corner) with { Point = a.CapPoint }, stock.GetVertex(fit.Last.Corner) with { Point = b.CapPoint },
            new(a.WallPoint), new(b.WallPoint),
        ];
        if (!ClipMergedDraftArcEdge(stock, fit.Chord, [(fit.First.Corner, capA), (fit.Last.Corner, capB)], vertices, tolerance, out var chord) ||
            !ClipMergedDraftArcEdge(stock, fit.First.Ellipse, [(fit.First.Corner, wallA), (oldLowA, lowA)], vertices, tolerance, out var leftEllipse,
                unchanged: oldLowA) ||
            !ClipMergedDraftArcEdge(stock, fit.Last.Ellipse, [(fit.Last.Corner, wallB), (oldLowB, lowB)], vertices, tolerance, out var rightEllipse,
                unchanged: oldLowB))
            return false;

        BrepEdgeId bottomChordId = new(0), bottomArcId = new(1), capArcId = new(2), chordId = new(3);
        BrepEdgeId ribA = new(4), ellipseA = new(5), ellipseB = new(6), ribB = new(7), wallArcId = new(8);
        var topRing = new Circle3d(torus.Frame.Translate(axis.Scale(torus.MinorRadius)), torus.MajorRadius);
        BrepEdge[] edges =
        [
            (oldChord with { StartVertex = start == oldLowA ? lowA : lowB, EndVertex = end == oldLowA ? lowA : lowB })
                .WithNativeCarrier(oldChord.IsNativeBareLine, oldChord.NativeLineBasis),
            new BrepEdge(lowerRail, bottomClock, lowA, lowB) { CurveLabel = bottomRing },
            new BrepEdge(capRail, capClock, capA, capB) { CurveLabel = topRing },
            chord,
            new(a.Curve, new(a.Curve.DomainStart, a.Curve.DomainEnd), capA, wallA),
            leftEllipse, rightEllipse,
            new(b.Curve, new(b.Curve.DomainStart, b.Curve.DomainEnd), capB, wallB),
            new BrepEdge(wallRail, innerClock, wallA, wallB) { CurveLabel = new Circle3d(torus.Frame, radius) },
        ];
        var wallRailClock = new ParameterInterval(WallClock(Angle(a.WallPoint)), WallClock(Angle(b.WallPoint)));
        if (!TryMapMergedDraftArcRail(wall, fit.Form, edges[wallArcId.Index], wallRailClock, tolerance, token, out var onWall) ||
            !TryMoveEllipseTrim(fit.First, leftEllipse, out var onWallA) ||
            !TryMoveEllipseTrim(fit.Last, rightEllipse, out var onWallB))
            return false;

        if (!ReadClippedPlaneUse(bottom, originalBottomChord, bottomChordId, out var bottomUse) ||
            !ReadClippedPlaneUse(cap, fit.Chord, chordId, out var capUse) ||
            !RewriteFlat(out var flatLoop))
            return false;
        var bottomBack = new BrepEdgeUse(bottomArcId, Tail(bottomUse) != lowA, onBottom);
        var capBack = new BrepEdgeUse(capArcId, Tail(capUse) != capA, onCap);
        BrepLoop[] loops =
        [
            new(new[] { bottomUse, bottomBack }),
            new(new[] { capUse, capBack }),
            flatLoop,
            new(new BrepEdgeUse[]
            {
                new(bottomArcId, false, bottomOnWall),
                new(ellipseB, edges[ellipseB.Index].StartVertex != lowB, onWallB),
                new(wallArcId, true, onWall),
                new(ellipseA, edges[ellipseA.Index].StartVertex != wallA, onWallA),
            }),
            new(new BrepEdgeUse[]
            {
                new(ribA, false, a.OnRound),
                new(wallArcId, false, wallOnRound),
                new(ribB, true, b.OnRound),
                new(capArcId, true, capOnRound),
            }),
        ];

        const int newBottom = 0, newCap = 1, newFlat = 2, newWall = 3, newRound = 4;
        var oldShells = stock.Shells.ToArray();
        var shells = new BrepShell[oldShells.Length];
        bool? firstWallSide = null, firstRoundSide = null;
        for (var i = 0; i < oldShells.Length; i++)
        {
            var old = oldShells[i];
            var lowSide = old.Faces.ToArray().Single(use => use.Face == low).IsReversed;
            var capSide = old.Faces.ToArray().Single(use => use.Face == fit.Cap).IsReversed;
            var flatSide = old.Faces.ToArray().Single(use => use.Face == fit.Flat).IsReversed;
            var wallSide = (lowSide ^ bottomBack.IsReversed) == OnLoop(newWall, bottomArcId);
            var roundSide = (capSide ^ capBack.IsReversed) == OnLoop(newRound, capArcId);
            if ((wallSide ^ OnLoop(newWall, wallArcId)) == (roundSide ^ OnLoop(newRound, wallArcId)) ||
                !OppositeFlat(ellipseA, newWall, wallSide) || !OppositeFlat(ellipseB, newWall, wallSide) ||
                !OppositeFlat(ribA, newRound, roundSide) || !OppositeFlat(ribB, newRound, roundSide))
                return false;
            if (!stock.GetRegion(old.Region).IsVoid)
                (firstWallSide, firstRoundSide) = (wallSide, roundSide);
            shells[i] = new(old.Region, [new(new(newBottom), lowSide), new(new(newCap), capSide), new(new(newFlat), flatSide),
                new(new(newWall), wallSide), new(new(newRound), roundSide)]);

            bool OppositeFlat(BrepEdgeId id, int other, bool otherSide) =>
                (flatSide ^ OnLoop(newFlat, id)) != (otherSide ^ OnLoop(other, id));
        }
        if (firstWallSide is not { } wallOrientation || firstRoundSide is not { } roundOrientation)
            return false;
        BrepFace[] faces =
        [
            bottom.WithLoops([new(newBottom)]), roundedCap.WithLoops([new(newCap)]), flat.WithLoops([new(newFlat)]),
            new(wall.Spline, [new(newWall)], wallOrientation, firstWall.MassAttribute, wall.ModeledDomain, wall.Label),
            new(fit.Form.Spline, [new(newRound)], roundOrientation, surfaceLabel: torus, modeledDomain: roundDomain),
        ];
        var candidate = new Brep(vertices, edges, loops, faces, shells, stock.Regions.ToArray(), tolerance: stock.Tolerance);
        if (!candidate.IsManifoldSolid || candidate.CheckTopology(token).Length != 0)
            return false;
        for (var i = 0; i < edges.Length; i++)
        {
            BrepEdgeId edge = new(i);
            if (candidate.GetRadialEdgeUses(edge) is not [var first, var last] || first.Face == last.Face ||
                !TryCertifyDraftedArcTrims(candidate, edge, tolerance, token))
                return false;
        }
        if (!TryCoverDraftedArcContactRoundoff(candidate, [capA, capB, wallA, wallB],
                torus.MajorRadius + torus.MinorRadius, tolerance, token, out var covered) ||
            !covered.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !covered.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return false;
        result = covered;
        roundFaces = [new(newRound)];
        return true;

        double Angle(Point3d point)
        {
            var p = frame.ToLocal(point.OffsetFrom(frame.Origin));
            var angle = Math.Atan2(p.Y, p.X);
            return angle < 0 ? angle + Math.Tau : angle;
        }

        double WallClock(double angle) => wall.ToSplineParameters(new(angle, 0)).X;

        bool TryMoveEllipseTrim(DraftedCylinderArcSide side, BrepEdge edge, [NotNullWhen(true)] out BSplineCurve? trim)
        {
            trim = null;
            token.ThrowIfCancellationRequested();
            var sourceWall = stock.GetFace(side.Wall);
            if (sourceWall.SurfaceLabel is not CylinderFaceLabel label || sourceWall.Loops.Length != 1 ||
                stock.GetLoop(sourceWall.Loops[0]).Edges.ToArray().Where(use => use.Edge == side.Ellipse).ToArray() is not [var use] ||
                BrepCurveGeometry.ReadExactAffineSpline(use.ParameterCurve, edge.Interval) is not { } authored ||
                !edge.Interval.HasSameBounds(authored.DomainStart, authored.DomainEnd) || !PositiveMergedArcTrimWeights(authored))
                return false;

            // The split draft stock uses four quarter arcs on an arc-length-scaled domain.
            // A rotation by a quarter turn changes the chart origin, leaving every local rational clock intact.
            var quarter = Math.PI / 2;
            var oldAngle = Angle(center.Along(label.Frame.XAxis, radius));
            var shift = Math.Round(oldAngle / quarter);
            if (Math.Abs(oldAngle - shift * quarter) * radius > tolerance / 16 ||
                Math.Abs(label.Radius - radius) > tolerance / 16 ||
                label.Frame.ZAxis.Cross(axis).Length * radius > tolerance / 16)
                return false;
            var direction = Math.CopySign(1, label.Frame.ZAxis.Dot(axis));
            var oldQuarter = label.Radius * quarter;
            var vOrigin = label.Frame.Origin.OffsetFrom(center).Dot(axis);
            var domain = wall.ModeledDomain;
            var uSlack = OpenChartRoundoff(domain.U);
            var vSlack = OpenChartRoundoff(domain.V);
            var middle = direction * authored.Evaluate(edge.Interval.Midpoint).X / oldQuarter + shift;
            var wrap = Math.Floor((middle - domain.U.Min) / domain.U.Length) * domain.U.Length;
            var controls = authored.ControlPoints.ToArray();
            for (var i = 0; i < controls.Length; i++)
            {
                var point = controls[i];
                var u = direction * point.X / oldQuarter + shift - wrap;
                var v = direction * point.Y + vOrigin;
                if (!domain.U.Contains(u, uSlack) || !domain.V.Contains(v, vSlack))
                    return false;
                controls[i] = new(Math.Clamp(u, domain.U.Min, domain.U.Max), Math.Clamp(v, domain.V.Min, domain.V.Max), 0);
            }

            trim = new(authored.Degree, controls, authored.Knots, authored.Weights);
            // The full lift is certified on both owners after assembly.
            return true;
        }

        bool RetainsBottomArcs(ParameterInterval desired)
        {
            var arcs = new List<ParameterInterval>(2);
            var remaining = new HashSet<BrepFaceId> { fit.First.Wall, fit.Last.Wall };
            foreach (var id in bottomEdges.Where(edge => edge != originalBottomChord))
            {
                token.ThrowIfCancellationRequested();
                var edge = stock.GetEdge(id);
                var sides = stock.GetRadialEdgeUses(id);
                if (edge.MassAttribute is not null || sides is not [var x, var y] || x.Face != low && y.Face != low ||
                    !remaining.Remove(x.Face == low ? y.Face : x.Face) ||
                    ConicSectionForm.FromSpline(bottomRing, BrepCurveGeometry.ToBoundedSpline(edge, 0)) is not { } conic)
                    return false;
                arcs.Add(conic.Angles.Translate(Math.Tau * Math.Round((desired.Midpoint - conic.Angles.Midpoint) / Math.Tau)));
            }
            arcs.Sort((x, y) => x.Min.CompareTo(y.Min));
            var reach = tolerance / radius;
            return arcs is [var first, var second] &&
                Math.Abs(first.Min - desired.Min) <= reach && Math.Abs(first.Max - second.Min) <= reach &&
                Math.Abs(second.Max - desired.Max) <= reach;
        }

        BrepVertexId? OtherEnd(BrepEdgeId id, BrepVertexId at) => stock.GetEdge(id) switch
        {
            { StartVertex: { } edgeStart, EndVertex: { } edgeEnd } when edgeStart == at => edgeEnd,
            { StartVertex: { } edgeStart, EndVertex: { } edgeEnd } when edgeEnd == at => edgeStart,
            _ => null,
        };

        bool ReadClippedPlaneUse(BrepFace face, BrepEdgeId original, BrepEdgeId replacement, out BrepEdgeUse result)
        {
            result = default;
            var uses = stock.GetLoop(face.Loops[0]).Edges.ToArray().Where(use => use.Edge == original).ToArray();
            if (uses is not [var use] || !stock.GetEdge(original).Interval.HasSameBounds(use.ParameterCurve.DomainStart,
                    use.ParameterCurve.DomainEnd))
                return false;
            var interval = edges[replacement.Index].Interval;
            var curve = use.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : use.ParameterCurve;
            result = new(replacement, use.IsReversed, new BoundedUvCurve(curve, interval));
            return true;
        }

        bool RewriteFlat([NotNullWhen(true)] out BrepLoop? loop)
        {
            loop = null;
            var uses = stock.GetLoop(flat.Loops[0]).Edges.ToArray();
            if (uses.Length != 4)
                return false;
            var rewritten = new BrepEdgeUse[uses.Length];
            for (var i = 0; i < uses.Length; i++)
            {
                var old = uses[i].Edge;
                var id = old == originalBottomChord ? bottomChordId : old == fit.Chord ? chordId :
                    old == fit.First.Ellipse ? ellipseA : ellipseB;
                if (id == ellipseB && old != fit.Last.Ellipse || !ReadClippedPlaneUse(flat, old, id, out rewritten[i]))
                    return false;
            }
            var boundary = new List<BrepEdgeUse>(6);
            for (var i = 0; i < rewritten.Length; i++)
            {
                var use = rewritten[i];
                boundary.Add(use);
                var tail = Tail(use);
                var head = Head(rewritten[(i + 1) % rewritten.Length]);
                if (tail == head)
                    continue;
                if (!Join(ribA, a.OnFlat) && !Join(ribB, b.OnFlat))
                    return false;

                bool Join(BrepEdgeId id, ICurve3d uv)
                {
                    var edge = edges[id.Index];
                    var reverse = tail == edge.EndVertex && head == edge.StartVertex;
                    if ((!reverse && (tail != edge.StartVertex || head != edge.EndVertex)) || boundary.Any(existing => existing.Edge == id))
                        return false;
                    boundary.Add(new(id, reverse, uv));
                    return true;
                }
            }
            if (boundary.Count != 6)
                return false;
            loop = new(boundary.ToArray());
            return true;
        }

        BrepVertexId? Tail(BrepEdgeUse use) => use.IsReversed ? edges[use.Edge.Index].StartVertex : edges[use.Edge.Index].EndVertex;
        BrepVertexId? Head(BrepEdgeUse use) => use.IsReversed ? edges[use.Edge.Index].EndVertex : edges[use.Edge.Index].StartVertex;
        bool OnLoop(int loop, BrepEdgeId id) => loops[loop].Edges.ToArray().Single(use => use.Edge == id).IsReversed;
    }

    private static bool TryProjectMergedDraftArcCap(BrepFace cap, AffineSurfaceChart chart, BSplineCurve rail,
        double reach, out BrepFace roundedCap, [NotNullWhen(true)] out ICurve3d? trim)
    {
        roundedCap = cap;
        if (TryProjectStraightCliffTrim(rail, chart, reach, out trim))
            return true;
        if (cap is not { SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null,
                ScrewSweepDefinition: null, NativeScrewProvenance: null })
            return false;

        // The exact round stays in the original cap plane. Some positive-weight poles of its
        // long rational arc lie outside the old spline rectangle, so extend only its chart.
        var plane = cap.Plane ?? OpenBlendPlane(chart);
        var original = new Bounds2d(chart.U, chart.V);
        var expanded = original;
        foreach (var control in rail.ControlPoints)
        {
            var uv = chart.ParametersOf(control);
            if (!double.IsFinite(uv.X) || !double.IsFinite(uv.Y) || !Near(plane.Evaluate(uv.X, uv.Y), control, reach))
                return false;
            expanded = expanded.Include(uv);
        }
        if (expanded == original)
            return false;

        // The same coordinates must lift to the same plane on the whole old affine chart.
        foreach (var uv in new[] { original.Min, original.Max, new Point2d(original.Min.X, original.Max.Y),
                     new Point2d(original.Max.X, original.Min.Y) })
            if (!Near(plane.Evaluate(uv.X, uv.Y), cap.Surface.Evaluate(uv.X, uv.Y), reach))
                return false;

        var extended = cap.Plane is not null
            ? new BrepFace(plane, expanded, cap.Loops.ToArray(), cap.FirstSideIsReversed, cap.MassAttribute)
            : new BrepFace(plane.CreatePatch(expanded), cap.Loops.ToArray(), cap.FirstSideIsReversed, cap.MassAttribute, expanded);
        if (!AffineSurfaceChart.TryCreate(extended.Surface, out var extendedChart) ||
            !TryProjectStraightCliffTrim(rail, extendedChart, reach, out trim))
            return false;
        roundedCap = extended.WithTolerance(cap.Tolerance);
        return true;
    }

    private static MergedDraftArcRib ReadMergedDraftArcRib(TorusPlaneIntersectionCurve input, double capV)
    {
        var capFirst = input.TorusParameters.ControlPoints[0].Y == capV;
        var curve = capFirst ? input.Curve : input.Curve.Reverse();
        var onRound = capFirst ? input.TorusParameters : input.TorusParameters.Reverse();
        var onFlat = capFirst ? input.PlaneParameters : input.PlaneParameters.Reverse();
        return new(curve, onRound, onFlat, onRound.ControlPoints[0].X, onRound.ControlPoints[^1].X,
            curve.ControlPoints[0], curve.ControlPoints[^1]);
    }

    private static bool ClipMergedDraftArcEdge(Brep source, BrepEdgeId id,
        (BrepVertexId Old, BrepVertexId New)[] ends, BrepVertex[] vertices, double tolerance, out BrepEdge result,
        BrepVertexId? unchanged = null)
    {
        var edge = source.GetEdge(id);
        result = default;
        if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end || edge.MassAttribute is not null ||
            ends[0].Old == ends[1].Old || !ends.Any(pair => pair.Old == start) || !ends.Any(pair => pair.Old == end))
            return false;
        var first = ends.Single(pair => pair.Old == start).New;
        var last = ends.Single(pair => pair.Old == end).New;
        if (!Read(start, first, edge.Interval.Min, out var a) || !Read(end, last, edge.Interval.Max, out var b) || !(a < b))
            return false;
        result = (edge with { StartVertex = first, EndVertex = last, Interval = new(a, b) })
            .WithNativeCarrier(edge.IsNativeBareLine, edge.NativeLineBasis);
        return true;

        bool Read(BrepVertexId old, BrepVertexId next, double held, out double parameter)
        {
            parameter = held;
            if (old == unchanged)
                return true;
            if (source.ClosestPointOnEdge(id, vertices[next.Index].Point, tolerance / 8) is not
                { EdgeParameter: { } at, Distance: var gap } || gap > tolerance / 8 || !(edge.Interval.Min < at && at < edge.Interval.Max))
                return false;
            parameter = at;
            return true;
        }
    }

    private static bool TryMapMergedDraftArcRail(SurfaceSplineForm wall, SurfaceSplineForm round, BrepEdge edge, ParameterInterval wallClock,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out ICurve3d? result)
    {
        result = null;
        if (edge.Curve is not BSplineCurve { Degree: 2 } spatial || wall.Label is not CylinderFaceLabel cylinder ||
            round.Label is not TorusFaceLabel torus)
            return false;
        var clock = edge.Interval;
        var top = wall.ModeledDomain.V.Max;
        var iso = wall.Spline.CreateIsoCurveAtV(top);
        if (!Near(iso.Evaluate(wallClock.Min), spatial.ControlPoints[0], tolerance / 16) ||
            !Near(iso.Evaluate(wallClock.Max), spatial.ControlPoints[^1], tolerance / 16))
            return false;

        var stations = new SortedDictionary<double, double> { [clock.Min] = wallClock.Min, [clock.Max] = wallClock.Max };
        var slack = OpenChartRoundoff(clock);
        foreach (var knot in iso.Knots)
        {
            token.ThrowIfCancellationRequested();
            if (!(wallClock.Min < knot && knot < wallClock.Max))
                continue;
            var point = iso.Evaluate(knot);
            var time = ReadStation(round, torus.Frame, point);
            if (!(clock.Min < time && time < clock.Max) || !Near(spatial.Evaluate(time), point, tolerance / 16))
                return false;
            stations[time] = knot;
        }
        foreach (var knot in spatial.Knots)
        {
            token.ThrowIfCancellationRequested();
            if (!(clock.Min < knot && knot < clock.Max) || stations.Keys.Any(time => Math.Abs(time - knot) <= slack))
                continue;
            var point = spatial.Evaluate(knot);
            var station = ReadStation(wall, cylinder.Frame, point);
            if (!wallClock.Contains(station) || !Near(iso.Evaluate(station), point, tolerance / 16))
                return false;
            stations.Add(knot, station);
        }

        // Each pair of degree-two circle spans is related by a fractional linear map. Capture
        // both knot sequences so that endpoints and one middle station determine each segment.
        var times = stations.Keys.ToList();
        var values = stations.Values.ToArray();
        var controls = new HomogeneousPoint2d[times.Count];
        var weight = 1d;
        controls[0] = new(new(values[0], top), weight);
        for (var i = 1; i < times.Count; i++)
        {
            token.ThrowIfCancellationRequested();
            var begin = values[i - 1];
            var end = values[i];
            var point = spatial.Evaluate(new ParameterInterval(times[i - 1], times[i]).Midpoint);
            var middle = ReadStation(wall, cylinder.Frame, point);
            if (!(begin < middle && middle < end) || !wallClock.Contains(end) ||
                !Near(iso.Evaluate(middle), point, tolerance / 16))
                return false;
            weight *= (middle - begin) / (end - middle);
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
            controls[i] = new(new(end * weight, top * weight), weight);
        }
        result = new HomogeneousBSplineCurve2d(1, controls, SurfaceIntersections.ClampedKnots(times, 1));
        // The full lift is certified on both owners after assembly.
        return true;

        static double ReadStation(SurfaceSplineForm form, Frame3d frame, Point3d point)
        {
            var local = frame.ToLocal(point);
            var angle = Math.Atan2(local.Y, local.X);
            return form.ToSplineParameters(new(angle < 0 ? angle + Math.Tau : angle, 0)).X;
        }
    }

    private static bool PositiveMergedArcTrimWeights(BSplineCurve uv)
    {
        foreach (var weight in uv.Weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
        return true;
    }
}
