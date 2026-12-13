// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Stages the closed operands of round_end_past_side_edge.rs::ring_with_wedge.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct RevolvedWedgeSplitRim(BrepEdgeId Low, BrepEdgeId High);

    internal static Brep? TryStageRevolvedWedgeStock(Brep first, Brep second, double tolerance,
        CancellationToken cancellationToken)
    {
        // The open sector has two more edges than the full annular operand.
        var (ring, wedge) = first._edges.Length < second._edges.Length ? (first, second) : (second, first);
        try
        {
            return ring.TryReadRevolvedWedgeContact(wedge, tolerance, cancellationToken, out var contact) &&
                contact is not null && ring.HasSeparateRevolvedWedgeMeridians(wedge, contact, tolerance, cancellationToken)
                ? ring.BuildRevolvedWedgeBoundary(wedge, contact, tolerance, cancellationToken) : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private bool HasSeparateRevolvedWedgeMeridians(Brep wedge, RevolvedWedgeContact contact, double tolerance,
        CancellationToken cancellationToken)
    {
        var scale = Math.Max(1, Math.Max(_vertices.Max(vertex => vertex.Point.MaximumMagnitude),
            wedge._vertices.Max(vertex => vertex.Point.MaximumMagnitude)));
        var reach = Math.Min(tolerance / 128, Math.BitIncrement(CertifiedGeometry.Gamma(1024) * scale));
        if (!(reach > 0 && double.IsFinite(reach)) ||
            !ReadAngularClock(contact.RingTangentRim, fullTurn: true, out var ringOrbit, out var ringCircle) ||
            !ReadAngularClock(contact.WedgeGuide, fullTurn: false, out var wedgeOrbit, out var wedgeCircle))
            return false;

        var origin = ringCircle.Center;
        var axis = ringCircle.Frame.ZAxis;
        var shift = wedgeCircle.Center.OffsetFrom(origin);
        if (!(shift.Dot(axis) > 16 * reach) || shift.Cross(axis).Length > reach ||
            !(axis.Dot(wedgeCircle.Frame.ZAxis) > 0) || axis.Cross(wedgeCircle.Frame.ZAxis).Length * scale > reach)
            return false;

        var cone = contact.Cone.Ring.Face;
        var torus = contact.PreviousRound.Ring.Face;
        var inner = contact.RingCylinderRim.Second.Use.Face;
        var exterior = Enumerable.Range(0, _faces.Length).Select(index => new BrepFaceId(index))
            .Where(id => id != cone && id != torus && id != inner).ToArray();
        var outer = exterior.Where(id => _faces[id.Index].Surface.RecognizeAnalyticSupport(tolerance) is CylinderSurface3d).ToArray();
        if (outer is not [var jacket] ||
            !TryReadRevolvedWedgeRectangle(cone, periodic: true, out var coneBounds) ||
            !TryReadRevolvedWedgeRectangle(inner, periodic: true, out var innerBounds) ||
            !TryReadRevolvedWedgeRectangle(jacket, periodic: true, out var jacketBounds) ||
            ReadMeridian(this, cone, ringOrbit, ringCircle) is not [var top, var t] ||
            ReadMeridian(this, torus, ringOrbit, ringCircle) is not [var oldT, var arc, var e] ||
            ReadMeridian(this, inner, ringOrbit, ringCircle) is not [var oldE, var low] ||
            ReadMeridian(this, jacket, ringOrbit, ringCircle) is not [var jacketStart, var jacketEnd] ||
            !Near(t, oldT) || !Near(e, oldE) || Math.Abs(low.Y - e.Y) > reach ||
            Math.Abs(jacketStart.Y - jacketEnd.Y) > reach)
            return false;

        var outerLow = jacketStart.X < jacketEnd.X ? jacketStart : jacketEnd;
        var outerTop = jacketStart.X < jacketEnd.X ? jacketEnd : jacketStart;
        var outerLowRim = jacketStart.X < jacketEnd.X ? jacketBounds.MinV : jacketBounds.MaxV;
        var outerTopRim = jacketStart.X < jacketEnd.X ? jacketBounds.MaxV : jacketBounds.MinV;
        var caps = exterior.Where(id => id != jacket).ToArray();
        var clear = 16 * reach;
        if (caps is not [_, _] ||
            !caps.Any(cap => RingCap(cap, innerBounds.MaxV, outerLowRim, low.X)) ||
            !caps.Any(cap => RingCap(cap, coneBounds.MinV, outerTopRim, top.X)) ||
            Math.Abs(outerLow.X - low.X) > reach || Math.Abs(outerTop.X - top.X) > reach ||
            !(low.X + clear < e.X && e.X + clear < t.X && t.X + clear < top.X && e.Y > clear &&
              e.Y + clear < t.Y && t.Y + clear < top.Y && top.Y + clear < outerTop.Y) ||
            !(e.X - reach <= arc.X && arc.X + clear < t.X &&
              e.Y + clear < arc.Y && arc.Y + clear < t.Y &&
              ChordSide(e, t, arc).Low > 0))
            return false;

        var lead = contact.WedgeGuide.Second.Use.Face;
        var baseFace = contact.WedgeCylinderRim.Second.Use.Face;
        if (!wedge.TryReadRevolvedWedgeRectangle(lead, periodic: false, out var leadBounds) ||
            !wedge.TryReadRevolvedWedgeRectangle(baseFace, periodic: false, out var baseBounds) ||
            leadBounds.MinV != contact.WedgeGuide.Id || baseBounds.MaxV != contact.WedgeCylinderRim.Id ||
            leadBounds.MaxV != baseBounds.MinV ||
            ReadMeridian(wedge, contact.Cone.Wedge.Face, wedgeOrbit, wedgeCircle) is not [var wedgeT, var p] ||
            ReadMeridian(wedge, contact.PreviousRound.Wedge.Face, wedgeOrbit, wedgeCircle) is not [var wedgeE, var wedgeArc, var wedgeRoundT] ||
            ReadMeridian(wedge, lead, wedgeOrbit, wedgeCircle) is not [var leadP, var r] ||
            ReadMeridian(wedge, baseFace, wedgeOrbit, wedgeCircle) is not [var baseR, var baseE] ||
            !Near(wedgeT, t) || !Near(wedgeE, e) || !Near(wedgeRoundT, t) || !Near(wedgeArc, arc) ||
            !Near(leadP, p) || !Near(baseR, r) || !Near(baseE, e) ||
            !RadialCap(contact.FirstCap, leadBounds.MinU, baseBounds.MinU) ||
            !RadialCap(contact.LastCap, leadBounds.MaxU, baseBounds.MaxU))
            return false;

        // The ring's aperture is the lower cylinder, the monotone old arc and the cone.
        // The arc lies above its endpoint chord by the positive-weight control hull.
        // The wedge's remaining meridian E–R–P is linear on both segments. Compare
        // its ordinates at T and R, the only interior stations of the piecewise test.
        var atP = ChordSide(t, top, p);
        return r.Y > clear && t.X + clear < r.X && r.X + clear < p.X && p.X + clear < top.X &&
            atP.Low <= 0 && 0 <= atP.High && ChordSide(e, r, t).Low > 0 && ChordSide(t, top, r).High < 0;

        bool ReadAngularClock(RevolvedWedgeEdgeClock edge, bool fullTurn, out BSplineCurve orbit, out Circle3d circle)
        {
            orbit = null!;
            circle = default;
            if (edge.Edge.Curve is not BSplineCurve { Degree: 2, Weights.IsEmpty: false } curve ||
                !curve.TryReadOffsetCircle(reach, out circle, out var sweep) ||
                (fullTurn ? sweep != Math.Tau : !(0 < sweep && sweep < Math.PI / 2)))
                return false;
            var exact = new CircularArc3d(circle, 0, sweep).ToBSplineCurve();
            if (!curve.Knots.SequenceEqual(exact.Knots) || curve.ControlPoints.Length != exact.ControlPoints.Length)
                return false;
            for (var i = 0; i < curve.ControlPoints.Length; i++)
                if (!CurveGapQueries.TryBoundPointDistance(curve.ControlPoints[i], exact.ControlPoints[i], out var gap) ||
                    gap > reach || !SameWeight(curve.Weights[i] / curve.Weights[0], exact.Weights[i]))
                    return false;
            orbit = curve;
            return true;
        }

        Point2d[]? ReadMeridian(Brep operand, BrepFaceId face, BSplineCurve clock, Circle3d circle)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var form = operand._faces[face.Index].Surface;
            var width = form.ControlPointCountV;
            if (form.DegreeU != 2 || form.Weights.IsEmpty || !form.KnotsU.SequenceEqual(clock.Knots) ||
                form.ControlPointCountU != clock.ControlPoints.Length || width is not (2 or 3) ||
                form.DegreeV != width - 1 ||
                !form.KnotsV.SequenceEqual(width == 2 ? [0, 0, 1, 1] : new double[] { 0, 0, 0, 1, 1, 1 }))
                return null;
            var profile = new Point2d[width];
            for (var j = 0; j < width; j++)
            {
                var first = form.ControlPoints[j];
                var height = first.OffsetFrom(origin).Dot(axis);
                var center = origin.Along(axis, height);
                var radius = first.OffsetFrom(center).Dot(circle.Frame.XAxis);
                if (!(radius > reach))
                    return null;
                profile[j] = new(height, radius);
                for (var i = 0; i < form.ControlPointCountU; i++)
                {
                    var index = i * width + j;
                    var fromAxis = clock.ControlPoints[i].OffsetFrom(circle.Center);
                    var onOrbit = center.Along(fromAxis, radius / circle.Radius);
                    var weight = form.Weights[j] * (clock.Weights[i] / clock.Weights[0]);
                    if (!SameWeight(form.Weights[index], weight) ||
                        !CurveGapQueries.TryBoundPointDistance(form.ControlPoints[index], onOrbit, out var gap) || gap > reach)
                        return null;
                }
            }
            return profile;
        }

        bool RingCap(BrepFaceId id, BrepEdgeId aperture, BrepEdgeId exteriorRim, double height)
        {
            var face = _faces[id.Index];
            return face.Loops.Length == 2 && GetFaceEdgeIds(id).ToHashSet().SetEquals([aperture, exteriorRim]) &&
                AffineSurfaceChart.TryCreate(face.Surface, out var cap) &&
                cap.Frame.ZAxis.Cross(axis).Length * scale <= reach &&
                Math.Abs(cap.Frame.Origin.OffsetFrom(origin).Dot(axis) - height) <= reach;
        }

        bool RadialCap(RevolvedWedgeCap site, BrepEdgeId leadSide, BrepEdgeId baseSide)
        {
            var face = wedge._faces[site.Face.Index];
            return face.Loops is [var loop] && wedge._loops[loop.Index].TrimCount == 4 &&
                wedge.GetFaceEdgeIds(site.Face).ToHashSet().SetEquals([site.ConeSide.Id, site.ToroidalSide.Id, leadSide, baseSide]) &&
                AffineSurfaceChart.TryCreate(face.Surface, out var cap) &&
                Math.Abs(cap.Frame.ZAxis.Dot(axis)) * scale <= reach &&
                Math.Abs(cap.Frame.Origin.OffsetFrom(origin).Dot(cap.Frame.ZAxis)) <= reach;
        }

        bool Near(Point2d x, Point2d y) => double.Hypot(x.X - y.X, x.Y - y.Y) <= reach;

        RoundedInterval ChordSide(Point2d a, Point2d b, Point2d point)
        {
            var uncertainty = new RoundedInterval(-reach, reach);
            var ax = uncertainty.TightAdd(a.X);
            var ay = uncertainty.TightAdd(a.Y);
            var dx = uncertainty.TightAdd(b.X).TightSubtract(ax);
            var dy = uncertainty.TightAdd(b.Y).TightSubtract(ay);
            var px = uncertainty.TightAdd(point.X).TightSubtract(ax);
            var py = uncertainty.TightAdd(point.Y).TightSubtract(ay);
            return dx.TightMultiply(py).TightSubtract(dy.TightMultiply(px));
        }

        static bool SameWeight(double actual, double expected) =>
            expected > 0 && double.IsFinite(expected) &&
            Math.Abs(actual - expected) <= CertifiedGeometry.Gamma(256) * expected;
    }

    private Brep? BuildRevolvedWedgeBoundary(Brep wedge, RevolvedWedgeContact contact, double tolerance,
        CancellationToken cancellationToken)
    {
        var cone = contact.Cone.Ring.Face;
        var torus = contact.PreviousRound.Ring.Face;
        var cylinder = contact.RingCylinderRim.Second.Use.Face;
        var coveredCone = contact.Cone.Wedge.Face;
        var coveredTorus = contact.PreviousRound.Wedge.Face;
        if (!HasTwoCompleteShells(this) || !HasTwoCompleteShells(wedge) ||
            _faces[cone.Index].MassAttribute is not null || _faces[torus.Index].MassAttribute is not null ||
            wedge._faces[coveredCone.Index].MassAttribute is not null || wedge._faces[coveredTorus.Index].MassAttribute is not null ||
            contact.RingTangentRim.Edge.MassAttribute is not null || contact.RingCylinderRim.Edge.MassAttribute is not null ||
            contact.WedgeTangentRim.Edge.MassAttribute is not null ||
            !TryReadRevolvedWedgeRectangle(torus, periodic: true, out var torusBoundary))
            return null;

        var vertices = new List<BrepVertex>([.. _vertices, .. wedge._vertices]);
        var edges = new List<BrepEdge>(_edges);
        var loops = new List<BrepLoop>(_loops);
        var faces = new List<BrepFace>(_faces);
        var wedgeEdges = new Dictionary<BrepEdgeId, BrepEdgeId>();
        var wedgeFaces = new Dictionary<BrepFaceId, BrepFaceId>();
        var changed = new HashSet<BrepEdgeId>();
        var window = contact.Cone.Map.TargetDomain.U;
        if (SplitRim(contact.RingTangentRim, contact.WedgeTangentRim) is not { } t ||
            SplitRim(contact.RingCylinderRim, contact.WedgeCylinderRim) is not { } e)
            return null;

        for (var index = 0; index < wedge._edges.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(index);
            if (id == contact.WedgeTangentRim.Id)
                continue;
            var edge = wedge._edges[index];
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                return null;
            wedgeEdges.Add(id, new(edges.Count));
            edges.Add(edge with { StartVertex = Relocate(start), EndVertex = Relocate(end) });
        }

        var highCone = CreateSide(contact.LastCap.ConeSide, contact.Cone, window.Max, reversed: false);
        var lowCone = CreateSide(contact.FirstCap.ConeSide, contact.Cone, window.Min, reversed: true);
        var highTorus = CreateSide(contact.LastCap.ToroidalSide, contact.PreviousRound, window.Max, reversed: false);
        var lowTorus = CreateSide(contact.FirstCap.ToroidalSide, contact.PreviousRound, window.Min, reversed: true);
        var p = ReadRetime(contact.WedgeGuide, cone, reversed: true);
        var innerRim = ReadRetime(contact.WedgeCylinderRim, cylinder, reversed: false);
        var coneRim = contact.RingTangentRim.First;
        var cylRim = contact.RingCylinderRim.Second;
        var oldRoundT = contact.RingTangentRim.Second;
        var oldRoundE = contact.RingCylinderRim.First;
        var torusLoopId = _faces[torus.Index].Loops[0];
        var torusLoop = _loops[torusLoopId.Index];
        var periodic = Enumerable.Range(0, torusLoop.TrimCount).Select(torusLoop.GetTrim)
            .Where(trim => trim.Edge == torusBoundary.MinU).ToArray();
        if (highCone is not { } coneLast || lowCone is not { } coneFirst ||
            highTorus is not { } torusLast || lowTorus is not { } torusFirst ||
            p is not { } guide || innerRim is not { } cylinderRim ||
            periodic is not [_, _] || periodic[0].IsReversed == periodic[1].IsReversed ||
            !coneRim.Trim.IsReversed || cylRim.Trim.IsReversed || oldRoundT.Trim.IsReversed || !oldRoundE.Trim.IsReversed)
            return null;

        Replace(coneRim, [Clip(coneRim, t.High), coneLast, guide, coneFirst, Clip(coneRim, t.Low)]);
        Replace(cylRim, [Clip(cylRim, e.Low), cylinderRim, Clip(cylRim, e.High)]);
        var periodicForward = periodic[0].IsReversed ? periodic[1] : periodic[0];
        var periodicReverse = periodic[0].IsReversed ? periodic[0] : periodic[1];
        changed.Add(torusBoundary.MinU);
        loops[torusLoopId.Index] = new([Clip(oldRoundT, t.Low), torusFirst, Clip(oldRoundE, e.Low), periodicReverse]);
        var torusHigh = new BrepFaceId(faces.Count);
        faces.Add(_faces[torus.Index].WithLoops([new(loops.Count)]));
        loops.Add(new([Clip(oldRoundT, t.High), periodicForward, Clip(oldRoundE, e.High), torusLast]));

        for (var index = 0; index < wedge._faces.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(index);
            if (id == coveredCone || id == coveredTorus)
                continue;
            var face = wedge._faces[index];
            if (face.Loops is not [var from])
                return null;
            var sourceLoop = wedge._loops[from.Index];
            var trims = new BrepTrim[sourceLoop.TrimCount];
            for (var slot = 0; slot < trims.Length; slot++)
            {
                var trim = sourceLoop.GetTrim(slot);
                if (trim.Edge is not { } source || !wedgeEdges.TryGetValue(source, out var target) || trim.ParameterCurve is null)
                    return null;
                trims[slot] = trim with { Edge = target };
            }
            wedgeFaces.Add(id, new(faces.Count));
            faces.Add(face.WithLoops([new(loops.Count)]));
            loops.Add(new(trims));
        }

        var shells = new BrepShell[_shells.Length];
        for (var index = 0; index < shells.Length; index++)
        {
            var into = _shells[index];
            var from = wedge._shells.Single(shell => wedge._regions[shell.Region.Index].IsVoid == _regions[into.Region.Index].IsVoid);
            var oldRoundUse = into.Faces.ToArray().Single(use => use.Face == torus);
            var added = from.Faces.ToArray().Where(use => wedgeFaces.ContainsKey(use.Face))
                .Select(use => use with { Face = wedgeFaces[use.Face] });
            shells[index] = new(into.Region, [.. into.Faces, oldRoundUse with { Face = torusHigh }, .. added]);
        }

        BrepEdgeUseReference[]?[]? radial = null;
        if (_authoredRadialUses is not null || wedge._authoredRadialUses is not null)
        {
            radial = new BrepEdgeUseReference[]?[edges.Count];
            for (var index = 0; index < _edges.Length; index++)
                CopyHeldRadial(this, new(index), new(index));
            foreach (var (prior, current) in wedgeEdges)
                CopyHeldRadial(wedge, prior, current);
        }
        var body = new Brep([.. vertices], [.. edges], [.. loops], [.. faces], shells, _regions, radial, tolerance: tolerance)
            .ReanchorAuthoredRadialUses(cancellationToken);
        foreach (var edge in changed)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (body.GetRadialEdgeUses(edge).Length != 2 || !body.TryBoundEdgeTrimGap(edge, tolerance, out _, cancellationToken))
                return null;
        }
        var reach = Math.Min(tolerance / 128, Math.BitIncrement(CertifiedGeometry.Gamma(512) *
            Math.Max(1, vertices.Max(vertex => vertex.Point.MaximumMagnitude))));
        var covered = body.RunToleranceGapPass(update: true, BrepToleranceScope.Body, cancellationToken, edgesToMeasure: changed);
        if (!(reach > 0) || covered.Report.UnmeasuredGapCount != 0 ||
            !(Math.Max(covered.Report.MaximumVertexFaceGap, covered.Report.MaximumVertexEdgeGap) <= reach))
            return null;
        // Keep the original points. Only the six sector endpoints acquiring a new owner
        // may need local tolerances for differences between the original evaluation clocks.
        foreach (var source in new[] { contact.WedgeTangentRim, contact.WedgeGuide, contact.WedgeCylinderRim })
        {
            var from = Relocate(source.Edge.StartVertex!.Value);
            var to = Relocate(source.Edge.EndVertex!.Value);
            vertices[from.Index] = covered.Body._vertices[from.Index];
            vertices[to.Index] = covered.Body._vertices[to.Index];
        }
        body = new([.. vertices], [.. edges], [.. loops], [.. faces], shells, _regions, body._authoredRadialUses, tolerance: tolerance);
        return body.IsManifoldSolid && body.GetMaterialCensus() == (1, 0) &&
            body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
            body.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward ? body : null;

        BrepVertexId Relocate(BrepVertexId id) => new(id.Index + _vertices.Length);

        void CopyHeldRadial(Brep operand, BrepEdgeId sourceEdge, BrepEdgeId targetEdge)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (changed.Contains(targetEdge) || operand.GetAuthoredRadialUses(sourceEdge.Index) is not { } previous)
                return;
            radial![targetEdge.Index] = Array.ConvertAll(previous, use =>
            {
                var target = ReferenceEquals(operand, this) ? use.Face : wedgeFaces[use.Face];
                var oldLoop = operand.GetLoop(operand.GetFace(use.Face).Loops[use.LoopIndex]);
                var parameters = oldLoop.GetTrim(use.TrimIndex).ParameterCurve;
                var current = loops[faces[target.Index].Loops[use.LoopIndex].Index];
                var slot = Enumerable.Range(0, current.TrimCount).Single(index =>
                {
                    var trim = current.GetTrim(index);
                    return trim.Edge == targetEdge && trim.IsReversed == use.IsUpper && ReferenceEquals(trim.ParameterCurve, parameters);
                });
                return use with { Face = target, TrimIndex = slot };
            });
        }

        RevolvedWedgeSplitRim? SplitRim(RevolvedWedgeEdgeClock full, RevolvedWedgeEdgeClock partial)
        {
            if (partial.Edge.StartVertex is not { } from || partial.Edge.EndVertex is not { } to ||
                !(full.Edge.Interval.Min < window.Min && window.Max < full.Edge.Interval.Max))
                return null;
            var first = Relocate(from);
            var last = Relocate(to);
            if (!FitSplitVertex(full.Edge, first, window.Min) || !FitSplitVertex(full.Edge, last, window.Max))
                return null;
            var high = new BrepEdgeId(edges.Count);
            edges[full.Id.Index] = full.Edge with { EndVertex = first, Interval = new(full.Edge.Interval.Min, window.Min) };
            edges.Add(full.Edge with { StartVertex = last, Interval = new(window.Max, full.Edge.Interval.Max) });
            changed.Add(full.Id);
            changed.Add(high);
            return new(full.Id, high);
        }

        bool FitSplitVertex(BrepEdge edge, BrepVertexId target, double time)
        {
            var vertex = vertices[target.Index];
            if (!CurveGapQueries.TryBoundPointDistance(edge.Curve.Evaluate(time), vertex.Point, out var gap) || gap > tolerance / 128)
                return false;
            vertices[target.Index] = vertex with { Tolerance = Math.Max(gap, vertex.Tolerance) };
            return true;
        }

        BrepTrim Clip(RevolvedWedgeOccurrence source, BrepEdgeId child) =>
            source.Trim with { Edge = child, ParameterCurve = new BoundedUvCurve(source.Trim.ParameterCurve, edges[child.Index].Interval) };

        void Replace(RevolvedWedgeOccurrence source, BrepTrim[] replacement)
        {
            var loopId = _faces[source.Use.Face.Index].Loops[source.Use.LoopIndex];
            var trims = new List<BrepTrim>();
            var loop = _loops[loopId.Index];
            for (var index = 0; index < loop.TrimCount; index++)
                if (index == source.Use.TrimIndex)
                    trims.AddRange(replacement);
                else
                    trims.Add(loop.GetTrim(index));
            loops[loopId.Index] = new([.. trims]);
        }

        BrepTrim? ReadRetime(RevolvedWedgeEdgeClock source, BrepFaceId face, bool reversed)
        {
            var prepared = contact.RingTrims.SingleOrDefault(trim => trim.WedgeEdge == source.Id && trim.RingFace == face);
            if (prepared is null || !wedgeEdges.TryGetValue(source.Id, out var id))
                return null;
            changed.Add(id);
            return new(id, null, reversed, prepared.Parameters);
        }

        BrepTrim? CreateSide(RevolvedWedgeEdgeClock source, RevolvedWedgeBand band, double u, bool reversed)
        {
            if (!wedgeEdges.TryGetValue(source.Id, out var id) ||
                source.First.Trim.ParameterCurve is not LineSegment3d authored ||
                authored.Start.Y != band.Map.SourceDomain.Min.Y || authored.End.Y != band.Map.SourceDomain.Max.Y)
                return null;
            var range = source.Edge.Interval;
            var span = band.Map.TargetDomain.V;
            var weights = band.Map.ProjectiveRateV is { } rate ? new[] { rate, 1d } : [];
            var parameters = new BSplineCurve(1, [new(u, span.Max, 0), new(u, span.Min, 0)],
                [range.Min, range.Min, range.Max, range.Max], weights);
            changed.Add(id);
            return new(id, null, reversed, parameters);
        }

        static bool HasTwoCompleteShells(Brep body) => body._regions.Length == 2 && body._shells.Length == 2 &&
            body._shells.All(shell => shell.Faces.Length == body._faces.Length && shell.WireEdges.IsEmpty && shell.Vertex is null) &&
            body._regions.All(region => region.Shells.Length == 1);
    }
}
