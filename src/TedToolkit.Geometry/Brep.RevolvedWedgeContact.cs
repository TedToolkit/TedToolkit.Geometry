// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Qualifies the two contact bands in round_end_past_side_edge.rs::ring_with_wedge.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal readonly record struct RevolvedWedgeOccurrence(BrepEdgeUseReference Use, BrepTrim Trim);

    internal sealed record RevolvedWedgeEdgeClock(BrepEdgeId Id, BrepEdge Edge,
        RevolvedWedgeOccurrence First, RevolvedWedgeOccurrence Second, double LiftGap);

    internal sealed record RevolvedWedgeBand(BrepFaceUse Ring, BrepFaceUse Wedge, SurfaceCoverMap Map, double Gap,
        ParameterInterval RingNormalAngles, ParameterInterval WedgeNormalAngles);

    internal sealed record RevolvedWedgeRetime(BrepEdgeId WedgeEdge, BrepFaceId RingFace, BSplineCurve Parameters, double Gap);

    internal sealed record RevolvedWedgeCap(BrepFaceId Face, RevolvedWedgeEdgeClock ConeSide, RevolvedWedgeEdgeClock ToroidalSide);

    internal sealed record RevolvedWedgeContact(RevolvedWedgeBand Cone, RevolvedWedgeBand PreviousRound,
        RevolvedWedgeEdgeClock RingTangentRim, RevolvedWedgeEdgeClock RingCylinderRim,
        RevolvedWedgeEdgeClock WedgeTangentRim, RevolvedWedgeEdgeClock WedgeGuide, RevolvedWedgeEdgeClock WedgeCylinderRim,
        RevolvedWedgeCap FirstCap, RevolvedWedgeCap LastCap, RevolvedWedgeRetime[] RingTrims);

    private readonly record struct RevolvedWedgeRectangle(BrepEdgeId MinU, BrepEdgeId MaxU, BrepEdgeId MinV, BrepEdgeId MaxV);

    internal bool TryReadRevolvedWedgeContact(Brep wedge, double tolerance, CancellationToken cancellationToken,
        out RevolvedWedgeContact? contact)
    {
        cancellationToken.ThrowIfCancellationRequested();
        contact = null;
        if (!(tolerance > 0 && double.IsFinite(tolerance)) || !CanReadRevolvedWedgeSource(this, 10, 6, 8) ||
            !CanReadRevolvedWedgeSource(wedge, 12, 8, 6))
            return false;

        try
        {
            var scale = Math.Max(ReadScale(this), ReadScale(wedge));
            var proof = Math.Min(tolerance / 128, Math.BitIncrement(CertifiedGeometry.Gamma(256) * scale));
            if (!(proof > 0 && double.IsFinite(proof)) ||
                !TryReadWedgeSupports(this, tolerance, cancellationToken, out var ringRound, out var ringCones) ||
                !TryReadWedgeSupports(wedge, tolerance, cancellationToken, out var wedgeRound, out var wedgeCones) ||
                ringCones is not [var ringCone] ||
                !TryReadRevolvedWedgeRectangle(ringRound, periodic: true, out var ringRoundBounds) ||
                !TryReadRevolvedWedgeRectangle(ringCone, periodic: true, out var ringConeBounds) ||
                !wedge.TryReadRevolvedWedgeRectangle(wedgeRound, periodic: false, out var wedgeRoundBounds) ||
                ringRoundBounds.MinV != ringConeBounds.MaxV ||
                ReadTwoSeamFaces(ringRoundBounds.MaxV) is not { } ringCylinderUses)
                return false;

            var ringCylinder = ringCylinderUses.First == ringRound ? ringCylinderUses.Second : ringCylinderUses.First;
            if (_faces[ringCylinder.Index].Surface.RecognizeAnalyticSupport(tolerance) is not CylinderSurface3d ||
                !TryReadRevolvedWedgeRectangle(ringCylinder, periodic: true, out var ringCylinderBounds) ||
                ringCylinderBounds.MinV != ringRoundBounds.MaxV)
                return false;

            RevolvedWedgeContact? proved = null;
            foreach (var wedgeCone in wedgeCones)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!wedge.TryReadRevolvedWedgeRectangle(wedgeCone, periodic: false, out var wedgeConeBounds) ||
                    wedgeConeBounds.MinV != wedgeRoundBounds.MaxV ||
                    TryReadRevolvedWedgePlan(wedge, ringCone, ringRound, ringCylinder, wedgeCone, wedgeRound, ringConeBounds,
                        ringRoundBounds, wedgeConeBounds, wedgeRoundBounds, proof, tolerance, cancellationToken) is not { } plan)
                    continue;
                if (proved is not null)
                    return false;
                proved = plan;
            }

            if (proved is null || !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !wedge.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward ||
                !wedge.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return false;
            contact = proved;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }

        static double ReadScale(Brep body)
        {
            var scale = 1d;
            foreach (var vertex in body._vertices)
                scale = Math.Max(scale, vertex.Point.MaximumMagnitude);
            return scale;
        }
    }

    private static bool CanReadRevolvedWedgeSource(Brep body, int edges, int vertices, int loops) =>
        body._faces.Length == 6 && body._edges.Length == edges && body._vertices.Length == vertices && body._loops.Length == loops &&
        body.GetMaterialCensus() == (1, 0) &&
        body._faces.All(face => face is
        {
            SurfaceLabel: null, Plane: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null,
            OffsetDefinition: null, ScrewSweepDefinition: null,
        });

    private static bool TryReadWedgeSupports(Brep body, double tolerance, CancellationToken cancellationToken,
        out BrepFaceId round, out BrepFaceId[] cones)
    {
        BrepFaceId? found = null;
        var supports = new List<BrepFaceId>();
        round = default;
        cones = [];
        for (var index = 0; index < body._faces.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepFaceId(index);
            switch (body._faces[index].Surface.RecognizeAnalyticSupport(tolerance))
            {
                case TorusSurface3d when found is null:
                    found = id;
                    break;
                case TorusSurface3d:
                    return false;
                case ConeSurface3d:
                    supports.Add(id);
                    break;
            }
        }
        if (found is not { } unique)
            return false;
        round = unique;
        cones = [.. supports];
        return true;
    }

    private RevolvedWedgeContact? TryReadRevolvedWedgePlan(Brep wedge, BrepFaceId ringCone, BrepFaceId ringRound,
        BrepFaceId ringCylinder, BrepFaceId wedgeCone, BrepFaceId wedgeRound, RevolvedWedgeRectangle ringConeBounds,
        RevolvedWedgeRectangle ringRoundBounds, RevolvedWedgeRectangle wedgeConeBounds, RevolvedWedgeRectangle wedgeRoundBounds,
        double proof, double tolerance, CancellationToken cancellationToken)
    {
        var cone = ReadRevolvedWedgeBand(wedge, ringCone, wedgeCone, proof, cancellationToken);
        var round = ReadRevolvedWedgeBand(wedge, ringRound, wedgeRound, proof, cancellationToken, requireFullMeridian: true);
        if (cone is null || round is null ||
            cone.Map.TargetDomain.Max.Y != _faces[ringCone.Index].Surface.ActiveSurfaceBounds.Max.Y ||
            cone.Map.TargetDomain.Min.Y <= _faces[ringCone.Index].Surface.ActiveSurfaceBounds.Min.Y ||
            ReadRevolvedWedgeClock(ringConeBounds.MaxV, ringCone, ringRound, closed: true, tolerance, cancellationToken) is not { } ringT ||
            ReadRevolvedWedgeClock(ringRoundBounds.MaxV, ringRound, ringCylinder, closed: true, tolerance, cancellationToken) is not { } ringE ||
            wedge.ReadRevolvedWedgeClock(wedgeConeBounds.MinV, wedgeCone, wedgeRound, closed: false, tolerance, cancellationToken) is not { } wedgeT ||
            wedge.ReadRevolvedWedgeClock(wedgeConeBounds.MaxV, wedgeCone, null, closed: false, tolerance, cancellationToken) is not { } guide ||
            wedge.ReadRevolvedWedgeClock(wedgeRoundBounds.MinV, wedgeRound, null, closed: false, tolerance, cancellationToken) is not { } wedgeE ||
            wedge.ReadRevolvedWedgeCap(wedgeConeBounds.MinU, wedgeRoundBounds.MinU, wedgeCone, wedgeRound, tolerance, cancellationToken) is not { } start ||
            wedge.ReadRevolvedWedgeCap(wedgeConeBounds.MaxU, wedgeRoundBounds.MaxU, wedgeCone, wedgeRound, tolerance, cancellationToken) is not { } end ||
            start.Face == end.Face ||
            new[] { wedgeCone, wedgeRound, guide.Second.Use.Face, wedgeE.Second.Use.Face, start.Face, end.Face }.Distinct().Count() != 6 ||
            wedge._faces[guide.Second.Use.Face.Index].Surface.RecognizeAnalyticSupport(tolerance) is not ConeSurface3d ||
            wedge._faces[wedgeE.Second.Use.Face.Index].Surface.RecognizeAnalyticSupport(tolerance) is not ConeSurface3d)
            return null;

        // Both periodic ring charts derive their angular clock from the original T orbit.
        // Write that clock once and prove each lift on the actual retained owner as well.
        var retimed = new[]
        {
            ReadRetime(wedgeT, ringCone, cone.Map.TargetDomain.Max.Y),
            ReadRetime(wedgeT, ringRound, round.Map.TargetDomain.Min.Y),
            ReadRetime(guide, ringCone, cone.Map.TargetDomain.Min.Y),
            ReadRetime(wedgeE, ringRound, round.Map.TargetDomain.Max.Y),
            ReadRetime(wedgeE, ringCylinder, _faces[ringCylinder.Index].Surface.ActiveSurfaceBounds.Min.Y),
        };
        if (retimed.Any(item => item is null))
            return null;
        return new(cone, round, ringT, ringE, wedgeT, guide, wedgeE, start, end,
            Array.ConvertAll(retimed, item => item!));

        RevolvedWedgeRetime? ReadRetime(RevolvedWedgeEdgeClock source, BrepFaceId owner, double v)
        {
            var interval = source.Edge.Interval;
            var angular = cone.Map.TargetDomain.U;
            var rate = cone.Map.ProjectiveRateU!.Value;
            var original = _faces[owner.Index].Surface;
            if (source.Edge.Curve is not BSplineCurve { Degree: 2, ControlPoints.Length: 3 } curve ||
                source.First.Trim.ParameterCurve is not LineSegment3d angularTrim ||
                angularTrim.Start.X != cone.Map.SourceDomain.Min.X || angularTrim.End.X != cone.Map.SourceDomain.Max.X ||
                angular.Min <= original.ActiveSurfaceBounds.Min.X || angular.Max >= original.ActiveSurfaceBounds.Max.X)
                return null;
            var parameters = new BSplineCurve(1, [new(angular.Min, v, 0), new(angular.Max, v, 0)],
                [interval.Min, interval.Min, interval.Max, interval.Max], [1, rate]);
            return curve.TryBoundLiftGap(parameters, original, out var bound, interval,
                    resolution: tolerance / 8, sufficientBound: tolerance, cancellationToken: cancellationToken) && bound <= tolerance
                ? new(source.Id, owner, parameters, bound)
                : null;
        }
    }

    private RevolvedWedgeBand? ReadRevolvedWedgeBand(Brep wedge, BrepFaceId ringId, BrepFaceId wedgeId, double proof,
        CancellationToken cancellationToken, bool requireFullMeridian = false)
    {
        var ring = _faces[ringId.Index].Surface;
        var source = wedge._faces[wedgeId.Index].Surface;
        var cover = ring.CoverCoincidentSurface(source, proof, allowWrappedSeams: false, cancellationToken: cancellationToken);
        if (cover is not
            {
                Status: CoincidentSurfaceCoverStatus.Covered, OtherMap: { } map,
                MaximumGap: { } gap, CrossedSeams: SurfaceSeamDirections.None, HasRoundedPeriodEndpoints: false,
            } ||
            !ReferenceEquals(cover.Surface, ring) || map.SourceDomain != source.ActiveSurfaceBounds ||
            map is not { SwapAxes: false, ReverseU: false, ReverseV: true, ProjectiveRateU: { } rate } ||
            !(rate > 0 && rate != 1 && double.IsFinite(rate)) ||
            !(ring.ActiveSurfaceBounds.Min.X < map.TargetDomain.Min.X && map.TargetDomain.Max.X < ring.ActiveSurfaceBounds.Max.X))
            return null;

        var meridian = ring.ActiveSurfaceBounds.V;
        if (requireFullMeridian && map.TargetDomain.V != meridian)
        {
            // A projected endpoint can land a few ulps inside its boundary. Verify the
            // full meridian with the same model-space proof before using its exact rim.
            var roundoff = CertifiedGeometry.Gamma(256) * Math.Max(meridian.Length, meridian.MaximumMagnitude);
            if (!(Math.Abs(map.TargetDomain.Min.Y - meridian.Min) <= roundoff &&
                Math.Abs(map.TargetDomain.Max.Y - meridian.Max) <= roundoff))
                return null;

            map = map with { TargetDomain = new(map.TargetDomain.U, meridian) };
            var checkedCover = ring.CheckCoincidentCoverMap(source, map, proof, cancellationToken);
            if (checkedCover.Status != CoincidentSurfaceCoverStatus.Covered ||
                !ReferenceEquals(checkedCover.Surface, ring) || checkedCover.OtherMap != map ||
                checkedCover.MaximumGap is not { } fullGap)
                return null;
            gap = fullGap;
        }

        var ringUse = ReadOutwardFaceUse(ringId);
        var wedgeUse = wedge.ReadOutwardFaceUse(wedgeId);
        var middle = map.SourceDomain.Midpoint;
        if (ringUse.IsReversed != wedgeUse.IsReversed ||
            !TryGetFaceNormalAtUv(ringUse, map.Map(middle), out var ringNormal))
            return null;
        var direction = new RoundedVector3d(ringNormal.Direction);
        // Enclose both outward normal fields over the matched rectangles. In particular,
        // a folded or reversed part of either chart cannot inherit the center's sign.
        if (ring.EncloseNetNormalAngles(map.TargetDomain, direction, ringUse.IsReversed, cancellationToken) is not { } ringAngles ||
            source.EncloseNetNormalAngles(map.SourceDomain, direction, wedgeUse.IsReversed, cancellationToken) is not { } wedgeAngles ||
            !(ringAngles.Max < Math.PI / 2 && wedgeAngles.Min > Math.PI / 2))
            return null;
        return new(ringUse, wedgeUse, map, gap, ringAngles, wedgeAngles);
    }

    private bool TryReadRevolvedWedgeRectangle(BrepFaceId id, bool periodic, out RevolvedWedgeRectangle result)
    {
        result = default;
        var face = _faces[id.Index];
        if (face.Loops is not [var loopId] || GetLoop(loopId) is not { TrimCount: 4 } loop ||
            face.Surface.IsPeriodic(SurfaceParameterAxis.U) != periodic)
            return false;
        var bounds = face.Surface.ActiveSurfaceBounds;
        Span<BrepEdgeId> sides = stackalloc BrepEdgeId[4];
        var found = 0;
        for (var slot = 0; slot < loop.TrimCount; slot++)
        {
            if (loop.GetTrim(slot) is not { Edge: { } edge, ParameterCurve: LineSegment3d line } ||
                _edges[edge.Index].Interval != new ParameterInterval(0, 1) || line.Start.Z != 0 || line.End.Z != 0)
                return false;
            var side = (line.Start, line.End) switch
            {
                (var a, var b) when a.X == b.X && SpanEquals(a.Y, b.Y, bounds.V) && a.X == bounds.Min.X => 0,
                (var a, var b) when a.X == b.X && SpanEquals(a.Y, b.Y, bounds.V) && a.X == bounds.Max.X => 1,
                (var a, var b) when a.Y == b.Y && SpanEquals(a.X, b.X, bounds.U) && a.Y == bounds.Min.Y => 2,
                (var a, var b) when a.Y == b.Y && SpanEquals(a.X, b.X, bounds.U) && a.Y == bounds.Max.Y => 3,
                _ => -1,
            };
            if (side < 0 || (found & (1 << side)) != 0)
                return false;
            found |= 1 << side;
            sides[side] = edge;
        }

        if ((sides[0] == sides[1]) != periodic || sides[2] == sides[3] ||
            sides[2] == sides[0] || sides[2] == sides[1] || sides[3] == sides[0] || sides[3] == sides[1])
            return false;
        result = new(sides[0], sides[1], sides[2], sides[3]);
        return true;

        static bool SpanEquals(double first, double last, ParameterInterval range) =>
            (first == range.Min && last == range.Max) || (first == range.Max && last == range.Min);
    }

    private RevolvedWedgeEdgeClock? ReadRevolvedWedgeClock(BrepEdgeId id, BrepFaceId first, BrepFaceId? other, bool closed,
        double tolerance, CancellationToken cancellationToken)
    {
        var edge = _edges[id.Index];
        if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || (start == end) != closed ||
            GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face)
            return null;
        if (a.Face != first)
            (a, b) = (b, a);
        if (a.Face != first || other is { } expected && b.Face != expected ||
            ReadUse(a) is not { } firstUse || ReadUse(b) is not { } otherUse ||
            !TryBoundEdgeTrimGap(id, tolerance, out var gap, cancellationToken))
            return null;
        return new(id, edge, firstUse, otherUse, gap);

        RevolvedWedgeOccurrence? ReadUse(BrepEdgeUseReference use)
        {
            var trim = GetLoop(_faces[use.Face.Index].Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            return trim.Edge == id && trim.ParameterCurve is { } uv && uv.DomainStart == edge.Interval.Min &&
                uv.DomainEnd == edge.Interval.Max ? new(use, trim) : null;
        }
    }

    private RevolvedWedgeCap? ReadRevolvedWedgeCap(BrepEdgeId coneSide, BrepEdgeId roundSide, BrepFaceId cone, BrepFaceId round,
        double tolerance, CancellationToken cancellationToken)
    {
        if (ReadRevolvedWedgeClock(coneSide, cone, null, closed: false, tolerance, cancellationToken) is not { } conical ||
            ReadRevolvedWedgeClock(roundSide, round, conical.Second.Use.Face, closed: false, tolerance, cancellationToken) is not { } toroidal ||
            conical.Edge.StartVertex != toroidal.Edge.EndVertex ||
            !AffineSurfaceChart.TryCreate(_faces[conical.Second.Use.Face.Index].Surface, out _))
            return null;
        return new(conical.Second.Use.Face, conical, toroidal);
    }
}
