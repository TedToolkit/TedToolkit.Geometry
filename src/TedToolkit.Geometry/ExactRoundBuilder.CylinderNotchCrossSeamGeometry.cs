// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the split end on the original cylinder in solidcore-ops/tests/blend.rs (#21416).

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record CylinderNotchSection(BSplineCurve Curve, BSplineCurve BlendTrim, BSplineCurve CylinderTrim);

    internal sealed record CylinderNotchCrossSeamGeometry(BrepFaceId Cylinder, BrepLoopId CylinderLoop, BrepFaceId Floor,
        BrepFaceId Wall, BrepEdgeId Seam, BrepVertexId SeamVertex, ParameterInterval SeamClock, BrepEdgeId ConsumedRim,
        BrepEdgeId HeldRim, ParameterInterval HeldRimClock, BrepEdgeId CrossedGenerator, ParameterInterval CrossedGeneratorClock,
        BrepEdgeId OtherGenerator, ParameterInterval OtherGeneratorClock, bool CrossesAtStart, CylinderNotchSection FloorToSeam,
        CylinderNotchSection SeamToWall, CylinderNotchSection OtherEnd, BSplineSurface Blend, CylinderFaceLabel? Label);

    private sealed record CrossedNotchSeam(BrepEdgeId Id, BrepVertexId Vertex, LineSegment3d Curve, ParameterInterval Clock,
        LineSegment3d AtMinimum, LineSegment3d AtMaximum);

    internal static bool TryPrepareCrossedCylinderNotchBlend(Brep body, BrepEdgeId guide, double size, bool chamfer,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out CylinderNotchCrossSeamGeometry? geometry)
    {
        geometry = null;
        token.ThrowIfCancellationRequested();
        if (body is not { Faces.Length: 5, Edges.Length: 9, Vertices.Length: 6, Loops.Length: 5, Shells.Length: 2 } ||
            (uint)guide.Index >= (uint)body.Edges.Length || !(size > tolerance && tolerance > 0 && double.IsFinite(size)) ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            var edge = body.GetEdge(guide);
            if (edge is not { Curve: LineSegment3d, MassAttribute: null, CurveLabel: null, IsNativeBareLine: null,
                    StartVertex: { } start, EndVertex: { } end } || start == end ||
                body.GetVertex(start) is not { Point: var from, MassAttribute: null } ||
                body.GetVertex(end) is not { Point: var to, MassAttribute: null } ||
                body.GetRadialEdgeUses(guide) is not [var a, var b] || a.Face == b.Face ||
                !TryReadPairedCylinderGuideAxis(body, guide, edge, from, to, tolerance / 8, token, out var along) ||
                !TryReadOpenCap(body, a.Face, b.Face, guide, start, out var near) ||
                !TryReadOpenCap(body, a.Face, b.Face, guide, end, out var far) || near.Id != far.Id || near.Loop != far.Loop ||
                new[] { near.First, near.Second, far.First, far.Second }.Distinct().Count() != 4 ||
                !body.TryReadRadialFaceSides(a.Face, b.Face, out var faceA, out var faceB, requireMaterial: true) ||
                !TryReadPlanarRoundFace(body, faceA, tolerance, out var floor) ||
                !TryReadPlanarRoundFace(body, faceB, tolerance, out var wall) ||
                Math.Abs(floor.Inward.Dot(wall.Inward)) > AngularRoundoff ||
                ReadOpenRoundSide(floor, wall, near.FirstEnd, near.SecondEnd, from) != -1 ||
                ReadOpenRoundSide(floor, wall, far.FirstEnd, far.SecondEnd, to) != -1)
                return false;

            var owner = body.GetFace(near.Id);
            if (owner is not { SurfaceLabel: CylinderFaceLabel cylinder, ProceduralBlend: null, ProceduralSweep: null,
                    NativeScrewProvenance: null, DraftedSurface: null, ScrewSweepDefinition: null } ||
                !IsCoordinateAxis(cylinder.Frame.ZAxis) || cylinder.Frame.ZAxis.Dot(along) != 0)
                return false;
            if (Math.Abs(wall.Inward.Dot(cylinder.Frame.ZAxis)) >= 1 - AngularRoundoff)
            {
                (floor, wall) = (wall, floor);
                near = SwapEnds(near);
                far = SwapEnds(far);
            }
            if (Math.Abs(floor.Inward.Dot(cylinder.Frame.ZAxis)) < 1 - AngularRoundoff ||
                Math.Abs(wall.Inward.Dot(cylinder.Frame.ZAxis)) > AngularRoundoff)
                return false;
            var roundoff = Math.Min(tolerance / 64, Math.BitIncrement(CertifiedGeometry.Gamma(1024) *
                Math.Max(1, owner.Surface.GetControlNetBounds().Size.Length)));
            if (!(roundoff > 0) || !ProveNotchCylinderChart(owner, cylinder, roundoff) ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !body.CheckOutwardSolid(cancellationToken: token).IsOutward ||
                !TryReadCrossedNotchSeam(body, near, roundoff, out var seam) ||
                !TryBuildStraightBlendSection(floor, wall, from, to, along, -1, size, chamfer, tolerance, out var profile, out var label))
                return false;

            foreach (var id in new[] { guide, near.Second, far.Second })
                if (!HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: true, token))
                    return false;
            foreach (var id in new[] { near.First, far.First })
                if (!HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: true, token) &&
                    !ProveNotchRimTrims(body, id, floor.Id, near.Id, tolerance, roundoff, token) &&
                    !ProveCrossedNotchRimTrims(body, id, floor.Id, near.Id, tolerance, roundoff, token))
                    return false;

            // Each authored floor rim ends at the seam. Determine which selected end passes it from the signed physical root.
            var axis = cylinder.Frame.ZAxis;
            var center = cylinder.Frame.Origin;
            var across = axis.Cross(along);
            var tip = seam.Curve.Evaluate(seam.Clock.Max);
            var axialTip = tip.OffsetFrom(center).Dot(along);
            if (Math.Abs(axialTip) <= roundoff ||
                (body.GetEdge(near.First).StartVertex != seam.Vertex && body.GetEdge(near.First).EndVertex != seam.Vertex) ||
                (body.GetEdge(far.First).StartVertex != seam.Vertex && body.GetEdge(far.First).EndVertex != seam.Vertex))
                return false;
            var sign = Math.Sign(axialTip);
            var crossesAtStart = Math.Sign(from.OffsetFrom(center).Dot(along)) == sign;
            if ((Math.Sign(to.OffsetFrom(center).Dot(along)) == sign) == crossesAtStart)
                return false;
            var crossed = crossesAtStart ? near : far;
            var other = crossesAtStart ? far : near;
            var atCrossing = crossesAtStart ? start : end;
            var atOther = crossesAtStart ? end : start;

            var reach = new ParameterInterval(0, to.OffsetFrom(from).Dot(along));
            foreach (var point in owner.Surface.ControlPoints)
                reach = reach.Include(point.OffsetFrom(from).Dot(along));
            var full = BSplineSurface.CreateParameterizedExtrusion(profile, along,
                new(reach.Min - tolerance, reach.Max + tolerance)).SwapUV();
            if (!TryFitNotchRib(body, other, atOther, along, owner, cylinder, full, tolerance, roundoff, token, out var ordinary) ||
                !TryFitCrossedNotchRib(body, crossed, other, atCrossing, seam, owner, cylinder, along, across, profile, full, tolerance,
                    roundoff, token, out var first, out var last, out var seamClock, out var heldClock, out var generatorClock))
                return false;

            var heldRim = body.GetEdge(other.First);
            var held = heldRim.StartVertex == seam.Vertex ? new ParameterInterval(heldClock, ordinary.FirstClock.Max) :
                new(ordinary.FirstClock.Min, heldClock);
            if (!(held.Length > 0) || !held.IsContainedBy(heldRim.Interval))
                return false;
            var middle = first.BlendTrim.ControlPoints[0].X;
            var crossedRange = new ParameterInterval(middle, middle);
            foreach (var point in first.BlendTrim.ControlPoints)
                crossedRange = crossedRange.Include(point.X);
            foreach (var point in last.BlendTrim.ControlPoints)
                crossedRange = crossedRange.Include(point.X);
            var ordinaryRange = ParameterInterval.Empty;
            foreach (var point in ordinary.BlendTrim.ControlPoints)
                ordinaryRange = ordinaryRange.Include(point.X);
            var (left, right) = crossesAtStart ? (crossedRange, ordinaryRange) : (ordinaryRange, crossedRange);
            if (!(left.Max + tolerance < right.Min))
                return false;
            var blend = full.Extract(new(new(left.Min, right.Max), full.ActiveSurfaceBounds.V));
            if (!ClearsOpenRoundFaces(body, floor.Id, wall.Id, near.Id, far.Id, blend, tolerance))
                return false;
            geometry = new(near.Id, near.Loop, floor.Id, wall.Id, seam.Id, seam.Vertex, new(seam.Clock.Min, seamClock), crossed.First,
                other.First, held, crossed.Second, generatorClock, other.Second, ordinary.SecondClock, crossesAtStart, first, last,
                new(ordinary.Curve, ordinary.BlendTrim, ordinary.CylinderTrim), blend, label);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }

        static OpenCapSite SwapEnds(OpenCapSite site) => site with
        {
            First = site.Second,
            Second = site.First,
            FirstEnd = site.SecondEnd,
            SecondEnd = site.FirstEnd,
        };
    }

    private static bool ProveCrossedNotchRimTrims(Brep body, BrepEdgeId id, BrepFaceId floor, BrepFaceId cylinder,
        double tolerance, double roundoff, CancellationToken token)
    {
        var edge = body.GetEdge(id);
        if (edge.Curve is not BSplineCurve spatial || !edge.Interval.HasSameBounds(spatial.DomainStart, spatial.DomainEnd) ||
            body.GetRadialEdgeUses(id) is not [var a, var b] ||
            (a.Face, b.Face) != (floor, cylinder) && (a.Face, b.Face) != (cylinder, floor))
            return false;
        foreach (var use in body.GetRadialEdgeUses(id))
        {
            token.ThrowIfCancellationRequested();
            var owner = body.GetFace(use.Face);
            var trim = body.GetLoop(owner.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (trim.Edge != id || trim.IsReversed != use.IsUpper || trim.ParameterCurve is not { } active ||
                !edge.Interval.HasSameBounds(active.DomainStart, active.DomainEnd))
                return false;
            var parameters = active is BoundedUvCurve held ? held.Source : active;
            var domain = owner.ModeledDomain ?? owner.Surface.ActiveSurfaceBounds;
            if (use.Face == cylinder)
            {
                if (!CurveGapQueries.TryBoundLiftGapInDomain(spatial, parameters, owner.Surface, domain, edge.Interval,
                        tolerance, token, out var bound, allowPolynomialTaylor: true, usePolynomialPieces: true) || !(bound <= tolerance))
                    return false;
            }
            else if (!ProveCrossedNotchFloorRim(spatial, parameters, owner, domain, tolerance, roundoff))
                return false;
        }
        return true;
    }

    private static bool ProveCrossedNotchFloorRim(BSplineCurve spatial, ICurve3d parameters, BrepFace owner,
        Bounds2d domain, double tolerance, double roundoff)
    {
        if (owner.Plane is not { } plane || owner.Surface is not
                { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true } ||
            !domain.IsValid || parameters is not HomogeneousBSplineCurve2d { Degree: 2, ControlPoints.Length: 5 or 7 or 9 } uv ||
            spatial is not { Degree: 2, IsClamped: true } || spatial.Weights.Length != uv.ControlPoints.Length ||
            !spatial.Knots.SequenceEqual(uv.Knots))
            return false;
        var origin = new RoundedVector3d(plane.Origin);
        var axisU = new RoundedVector3d(plane.AxisU);
        var axisV = new RoundedVector3d(plane.AxisV);
        var lengthU = axisU.ScaledLength();
        var lengthV = axisV.ScaledLength();
        var numerator = new RoundedVector3d[uv.ControlPoints.Length];
        var residual = 0d;
        for (var i = 0; i < uv.ControlPoints.Length; i++)
        {
            var control = uv.ControlPoints[i];
            if (!(control.Weight > 0 && control.Weight == spatial.Weights[i]))
                return false;
            numerator[i] = new(control.Numerator.X, control.Numerator.Y, control.Weight);
            var u = numerator[i].X.TightDivide(control.Weight);
            var v = numerator[i].Y.TightDivide(control.Weight);
            // The space and unconstrained planar lift have the same positive rational basis.
            residual = Math.Max(residual,
                (new RoundedVector3d(spatial.ControlPoints[i]) - origin - axisU * u - axisV * v).ScaledLength().High);
        }

        var clamp = 0d;
        var previous = uv.DomainStart;
        var knots = uv.Knots;
        for (var i = 0; i + 2 < numerator.Length; i += 2)
        {
            var end = knots[i + 3];
            if (!(end > previous && end == knots[i + 4]))
                return false;
            previous = end;
            var a = numerator[i];
            var b = numerator[i + 1];
            var c = numerator[i + 2];
            // A circular control can overshoot the rectangle although its curve stays inside.
            // Subdivide each exact quadratic knot cell in homogeneous coordinates before testing its hull.
            var ab = Midpoint(a, b);
            var bc = Midpoint(b, c);
            var middle = Midpoint(ab, bc);
            clamp = Math.Max(clamp, Math.Max(Math.Max(Excess(a), Excess(ab)),
                Math.Max(Excess(middle), Math.Max(Excess(bc), Excess(c)))));
        }
        return clamp <= roundoff && ((RoundedInterval)residual).TightAdd(clamp)
            .TightAdd(Brep.BoundEdgeTrimPlaneForm(plane, owner.Surface)).High <= tolerance;

        double Excess(RoundedVector3d control) => lengthU.TightMultiply(Outside(control.X.TightDivide(control.Z), domain.U))
            .TightAdd(lengthV.TightMultiply(Outside(control.Y.TightDivide(control.Z), domain.V))).High;

        static double Outside(RoundedInterval coordinate, ParameterInterval window) => Math.Max(0,
            Math.Max(((RoundedInterval)window.Min).TightSubtract(coordinate).High, coordinate.TightSubtract(window.Max).High));

        static RoundedVector3d Midpoint(RoundedVector3d a, RoundedVector3d b) => new(
            a.X.TightAdd(b.X).TightMultiply(.5), a.Y.TightAdd(b.Y).TightMultiply(.5), a.Z.TightAdd(b.Z).TightMultiply(.5));
    }

    private static bool TryReadCrossedNotchSeam(Brep body, OpenCapSite cap, double roundoff,
        [NotNullWhen(true)] out CrossedNotchSeam? seam)
    {
        seam = null;
        var owner = body.GetFace(cap.Id);
        var domain = owner.Surface.ActiveSurfaceBounds;
        foreach (var id in body.GetFaceEdgeIds(cap.Id))
        {
            if (body.GetRadialEdgeUses(id) is not [var a, var b] || a.Face != cap.Id || b.Face != cap.Id)
                continue;
            var edge = body.GetEdge(id);
            if (seam is not null || a.IsUpper == b.IsUpper || edge is not
                    { Curve: LineSegment3d line, MassAttribute: null, EndVertex: { } tip, StartVertex: { } foot } ||
                foot == tip || edge.Interval.Min != 0 || !(edge.Interval.Max > 0 && edge.Interval.Max < 1) ||
                body.GetVertex(tip).MassAttribute is not null ||
                !Read(a, out var first) || !Read(b, out var second) || first.Start.Y == second.Start.Y ||
                first.Start.X != second.Start.X || first.End.X != second.End.X)
                return false;
            seam = first.Start.Y == domain.V.Min ? new(id, tip, line, edge.Interval, first, second) :
                new(id, tip, line, edge.Interval, second, first);

            bool Read(BrepEdgeUseReference use, out LineSegment3d curve)
            {
                curve = default;
                if (owner.Loops[use.LoopIndex] != cap.Loop || body.GetLoop(cap.Loop).GetTrim(use.TrimIndex) is not
                        { Edge: { } trimId, ParameterCurve: BoundedUvCurve bound } || trimId != id ||
                    !edge.Interval.HasSameBounds(bound.DomainStart, bound.DomainEnd) ||
                    bound.Source is not LineSegment3d raw || raw.Start.Z != 0 || raw.End.Z != 0 ||
                    raw.Start.Y != raw.End.Y || raw.Start.Y != domain.V.Min && raw.Start.Y != domain.V.Max ||
                    !domain.Contains(new Point2d(raw.Start.X, raw.Start.Y)) || !domain.Contains(new Point2d(raw.End.X, raw.End.Y)) ||
                    !CurveGapQueries.TryBoundPointDistance(line.Start, owner.Surface.Evaluate(raw.Start.X, raw.Start.Y), out var firstGap) ||
                    !CurveGapQueries.TryBoundPointDistance(line.End, owner.Surface.Evaluate(raw.End.X, raw.End.Y), out var lastGap) ||
                    !(Math.Max(firstGap, lastGap) <= roundoff))
                    return false;
                curve = raw;
                return true;
            }
        }
        return seam is not null;
    }

    private static bool TryFitCrossedNotchRib(Brep body, OpenCapSite crossed, OpenCapSite ordinary, BrepVertexId vertex,
        CrossedNotchSeam seam, BrepFace owner, CylinderFaceLabel cylinder, Vector3d along, Vector3d across,
        BSplineCurve profile, BSplineSurface blend, double tolerance, double roundoff, CancellationToken token,
        [NotNullWhen(true)] out CylinderNotchSection? floorToSeam, [NotNullWhen(true)] out CylinderNotchSection? seamToWall,
        out double seamClock, out double heldClock, out ParameterInterval generatorClock)
    {
        floorToSeam = seamToWall = null;
        seamClock = heldClock = default;
        generatorClock = default;
        var cap = owner.Surface;
        var domain = cap.ActiveSurfaceBounds;
        var blendDomain = blend.ActiveSurfaceBounds;
        var uses = body.GetLoop(crossed.Loop).Edges.ToArray();
        var consumed = uses.Single(use => use.Edge == crossed.First);
        var held = uses.Single(use => use.Edge == ordinary.First);
        var generator = uses.Single(use => use.Edge == crossed.Second);
        var consumedAtSeam = TrimEnd(consumed, seam.Vertex);
        var heldAtSeam = TrimEnd(held, seam.Vertex);
        var consumedAtCorner = TrimEnd(consumed, vertex);
        var generatorAtCorner = TrimEnd(generator, vertex);
        if (consumedAtSeam.Y == heldAtSeam.Y ||
            consumedAtSeam.Y != domain.V.Min && consumedAtSeam.Y != domain.V.Max ||
            heldAtSeam.Y != domain.V.Min && heldAtSeam.Y != domain.V.Max ||
            Math.Abs(consumedAtSeam.X - seam.AtMinimum.Evaluate(seam.Clock.Max).X) > OpenChartRoundoff(domain.U) ||
            Math.Abs(heldAtSeam.X - consumedAtSeam.X) > OpenChartRoundoff(domain.U) ||
            Math.Abs(consumedAtCorner.X - generatorAtCorner.X) > OpenChartRoundoff(domain.U) ||
            Math.Abs(consumedAtCorner.Y - generatorAtCorner.Y) > OpenChartRoundoff(domain.V))
            return false;
        var oppositeKnot = heldAtSeam.Y == domain.V.Min ? cap.KnotsV[3] : cap.KnotsV[^4];
        var floorWindow = new ParameterInterval(Math.Min(heldAtSeam.Y, oppositeKnot), Math.Max(heldAtSeam.Y, oppositeKnot));
        var wallWindow = new ParameterInterval(Math.Min(consumedAtSeam.Y, consumedAtCorner.Y),
            Math.Max(consumedAtSeam.Y, consumedAtCorner.Y));
        if (!(floorWindow.Length > 0 && wallWindow.Length > 0 && floorWindow.IsContainedBy(domain.V) &&
              wallWindow.IsContainedBy(domain.V)) || !IsOriginalConsumedRim())
            return false;

        var axis = cylinder.Frame.ZAxis;
        var center = cylinder.Frame.Origin;
        var originalTip = seam.Curve.Evaluate(seam.Clock.Max);
        var relative = originalTip.OffsetFrom(center);
        var branch = Math.Sign(relative.Dot(along));
        if (branch == 0 || !relative.Subtract(axis.Scale(relative.Dot(axis))).TryNormalizeDirection(out var reference))
            return false;
        var increasing = axis.Cross(reference);
        // Keep exact repeated coordinates of the prepared section at the tangent ends.
        // Each result still has its full lift certified against the actual extruded surface.
        var t = blendDomain.V;
        if (!t.HasSameBounds(profile.DomainStart, profile.DomainEnd) || !ProveMonotone(across) || !ProveMonotone(axis))
            return false;
        var lateral = ParameterInterval.Empty;
        foreach (var point in profile.ControlPoints)
            lateral = lateral.Include(point.OffsetFrom(center).Dot(across));
        var seamLateral = relative.Dot(across);
        if (!(cylinder.Radius - lateral.MaximumMagnitude > 32 * tolerance) ||
            !(lateral.Min > roundoff || lateral.Max < -roundoff) ||
            !(lateral.Min + roundoff < seamLateral && seamLateral < lateral.Max - roundoff))
            return false;

        var split = InvertMonotone(t, seamLateral, Side);
        if (!(t.Min < split && split < t.Max) || Math.Abs(Side(split) - seamLateral) > roundoff)
            return false;
        var seamTarget = Root(split).Point;
        if (!FindStation(seam.Curve, new(0, 1), seamTarget, out seamClock) || seamClock <= seam.Clock.Max)
            return false;
        var shared = seam.Curve.Evaluate(seamClock);
        var before = heldAtSeam.Y == domain.V.Min ? seam.AtMinimum : seam.AtMaximum;
        var after = consumedAtSeam.Y == domain.V.Min ? seam.AtMinimum : seam.AtMaximum;
        var sharedBefore = before.Evaluate(seamClock);
        var sharedAfter = after.Evaluate(seamClock);
        var sharedBlend = BlendEndpoint(shared, split);
        var lowerTarget = Root(t.Min).Point;
        var upperTarget = Root(t.Max).Point;
        var heldEdge = body.GetEdge(held.Edge);
        var generatorEdge = body.GetEdge(generator.Edge);
        if (!FindStation(heldEdge.Curve, heldEdge.Interval, lowerTarget, out heldClock) ||
            !FindStation(generatorEdge.Curve, generatorEdge.Interval, upperTarget, out var wallClock))
            return false;
        generatorClock = generatorEdge.StartVertex == vertex ? new(wallClock, generatorEdge.Interval.Max) :
            new(generatorEdge.Interval.Min, wallClock);
        var lowerPoint = heldEdge.Curve.Evaluate(heldClock);
        var upperPoint = generatorEdge.Curve.Evaluate(wallClock);
        var lowerUv = held.ParameterCurve.Evaluate(heldClock);
        var upperUv = generator.ParameterCurve.Evaluate(wallClock);
        if (!MatchesCap(lowerPoint, lowerUv) || !MatchesCap(upperPoint, upperUv) ||
            Math.Abs(upperUv.Y - consumedAtCorner.Y) > OpenChartRoundoff(domain.V))
            return false;
        // The two original trim occurrences can encode the shared angular level a few ulps apart.
        // Keep the exact generator UV at the new clock and enclose both authored values.
        wallWindow = wallWindow.Include(upperUv.Y);
        var axialStart = cap.Evaluate(domain.U.Min, heldAtSeam.Y).OffsetFrom(center).Dot(axis);
        var axialEnd = cap.Evaluate(domain.U.Max, heldAtSeam.Y).OffsetFrom(center).Dot(axis);
        var axialScale = (axialEnd - axialStart) / domain.Width;
        if (!(axialScale > 0 && double.IsFinite(axialScale)) ||
            !Fit(new(t.Min, split), floorWindow, lowerPoint, shared, lowerUv, sharedBefore, BlendEndpoint(lowerPoint, t.Min),
                sharedBlend, out floorToSeam) ||
            !Fit(new(split, t.Max), wallWindow, shared, upperPoint, sharedAfter, upperUv, sharedBlend,
                BlendEndpoint(upperPoint, t.Max), out seamToWall))
            return false;
        return true;

        bool Fit(ParameterInterval clock, ParameterInterval window, Point3d start, Point3d end,
            Point3d uv0, Point3d uv1, Point3d blend0, Point3d blend1, [NotNullWhen(true)] out CylinderNotchSection? section)
        {
            section = null;
            var referenceU = domain.U.Midpoint;
            var low = Angle(cap.Evaluate(referenceU, window.Min));
            var high = Angle(cap.Evaluate(referenceU, window.Max));
            if (!(Math.Abs(high - low) > AngularRoundoff && Math.Abs(high - low) < Math.PI - AngularRoundoff))
                return false;
            var fitted = SurfaceIntersections.FitMonotoneSplineSection(blend, blendDomain, cap, domain, originalTip, clock,
                Read, tolerance / 8, Derivative);
            // The fitter gives its spline cells unit durations. Put all three
            // curves on the same requested piece interval before checking the lifts.
            var spatial = WithOpenTrimEnds(fitted.Curve.Reparameterize(clock), start, end);
            var onBlend = WithOpenTrimEnds(fitted.FirstParameters.Reparameterize(clock), blend0, blend1);
            var onCap = WithOpenTrimEnds(fitted.SecondParameters.Reparameterize(clock), uv0, uv1);
            if (!IsWithin(onBlend, blendDomain) || !IsWithin(onCap, new Bounds2d(domain.U, window)) ||
                !Lift(spatial, onBlend, blend, blendDomain, clock) || !Lift(spatial, onCap, cap, domain, clock))
                return false;
            var membership = body.ClassifyFaceCurve(crossed.Id, new CurveOnSurface(cap, onCap, domain), tolerance, token).Intervals;
            if (membership.IsEmpty || membership[0].Start.Parameter != clock.Min || membership[^1].End.Parameter != clock.Max)
                return false;
            foreach (var part in membership)
                if (part.Midpoint.Classification.Location != BrepFacePointLocation.Outside)
                    return false;
            section = new(spatial, onBlend, onCap);
            return true;

            (Point2d First, Point2d Second) Read(double station)
            {
                token.ThrowIfCancellationRequested();
                var (point, u, _, _) = Root(station);
                var phi = Angle(point);
                var envelope = roundoff / cylinder.Radius;
                var height = domain.U.Min + (point.OffsetFrom(center).Dot(axis) - axialStart) / axialScale;
                if (!(phi + envelope >= Math.Min(low, high) && phi - envelope <= Math.Max(low, high)) ||
                    !domain.U.Contains(height, roundoff) || !blendDomain.U.Contains(u))
                    throw new ArithmeticException("The split rib leaves its authored chart.");
                var angular = InvertMonotone(window, phi, v => Angle(cap.Evaluate(referenceU, v)));
                return (new(u, station), new(domain.U.Clamp(height), angular));
            }

            (Vector2d First, Vector2d Second) Derivative(double station)
            {
                var (_, uv) = Read(station);
                var (_, _, x, y) = Root(station);
                var (_, tangent) = profile.EvaluateWithDerivative(station);
                var du = -y * tangent.Dot(across) / x - tangent.Dot(along);
                var spatial = tangent.Add(along.Scale(du));
                var (_, _, ring) = cap.EvaluateWithDerivatives(uv.X, uv.Y);
                return (new(du, 1), new(spatial.Dot(axis) / axialScale, spatial.Dot(ring) / ring.LengthSquared));
            }
        }

        Point3d TrimEnd(BrepEdgeUse use, BrepVertexId at)
        {
            var edge = body.GetEdge(use.Edge);
            if (edge.StartVertex == at)
                return use.ParameterCurve.Evaluate(edge.Interval.Min);
            if (edge.EndVertex == at)
                return use.ParameterCurve.Evaluate(edge.Interval.Max);
            throw new ArgumentException("The authored trim does not meet the requested vertex.");
        }

        bool IsOriginalConsumedRim()
        {
            var edge = body.GetEdge(consumed.Edge);
            if (edge.MassAttribute is not null ||
                BrepCurveGeometry.ReadExactAffineSpline(consumed.ParameterCurve, edge.Interval) is not { } rim)
                return false;
            var sense = Math.Sign(rim.ControlPoints[^1].Y - rim.ControlPoints[0].Y);
            var previous = rim.ControlPoints[0].Y;
            if (sense == 0)
                return false;
            foreach (var weight in rim.Weights)
                if (!(weight > 0))
                    return false;
            foreach (var point in rim.ControlPoints)
            {
                if (point.Z != 0 || Math.Abs(point.X - consumedAtSeam.X) > OpenChartRoundoff(domain.U) ||
                    !wallWindow.Contains(point.Y, OpenChartRoundoff(domain.V)) || sense * (point.Y - previous) < 0)
                    return false;
                previous = point.Y;
            }
            return true;
        }

        bool ProveMonotone(Vector3d direction)
        {
            if (profile is not { IsClamped: true, ControlPoints.Length: 2 or 3 })
                return false;
            var points = profile.ControlPoints;
            var sign = Math.Sign(points[^1].OffsetFrom(points[0]).Dot(direction));
            if (sign == 0)
                return false;
            foreach (var weight in profile.Weights)
                if (!(weight > 0))
                    return false;
            for (var i = 1; i < points.Length; i++)
                if (sign * points[i].OffsetFrom(points[i - 1]).Dot(direction) < 0)
                    return false;
            return true;
        }

        bool FindStation(ICurve3d curve, ParameterInterval interval, Point3d target, out double station)
        {
            station = default;
            var sites = curve.SolvePoint(target, new(CurvePointQuery.Intersect, roundoff), interval);
            if (sites is not [var hit] || hit.Parameters.Length != 0 ||
                !(interval.Min < hit.Parameters.Min && hit.Parameters.Min < interval.Max))
                return false;
            station = hit.Parameters.Min;
            return CurveGapQueries.TryBoundPointDistance(curve.Evaluate(station), target, out var gap) && gap <= roundoff;
        }

        bool MatchesCap(Point3d point, Point3d uv) => uv.IsFinite && uv.Z == 0 && domain.Contains(new Point2d(uv.X, uv.Y)) &&
            CurveGapQueries.TryBoundPointDistance(point, cap.Evaluate(uv.X, uv.Y), out var gap) && gap <= roundoff;

        bool Lift(BSplineCurve curve, BSplineCurve trim, BSplineSurface surface, Bounds2d chart, ParameterInterval clock) =>
            CurveGapQueries.TryBoundLiftGapInDomain(curve, trim, surface, chart, clock, tolerance / 2, token, out var bound,
                allowPolynomialTaylor: true, usePolynomialPieces: true) && bound <= tolerance / 2;

        Point3d BlendEndpoint(Point3d point, double station) => new(point.OffsetFrom(profile.Evaluate(station)).Dot(along), station, 0);

        double Side(double station) => profile.Evaluate(station).OffsetFrom(center).Dot(across);

        double Angle(Point3d point)
        {
            var direction = point.OffsetFrom(center);
            return Math.Atan2(direction.Dot(increasing), direction.Dot(reference));
        }

        (Point3d Point, double U, double X, double Y) Root(double station)
        {
            var point = profile.Evaluate(station);
            var offset = point.OffsetFrom(center);
            var y = offset.Dot(across);
            var x = branch * Math.Sqrt((cylinder.Radius - y) * (cylinder.Radius + y));
            var u = x - offset.Dot(along);
            return (point.Along(along, u), u, x, y);
        }

        static bool IsWithin(BSplineCurve trim, Bounds2d bounds) => trim.Weights.IsEmpty &&
            trim.ControlPoints.ToArray().All(point => bounds.Contains(new Point2d(point.X, point.Y)));

        static double InvertMonotone(ParameterInterval interval, double target, Func<double, double> evaluate)
        {
            var low = interval.Min;
            var high = interval.Max;
            var increasing = evaluate(high) > evaluate(low);
            for (var i = 0; i < 53; i++)
            {
                var middle = double.Lerp(low, high, .5);
                if ((evaluate(middle) < target) == increasing)
                    low = middle;
                else
                    high = middle;
            }
            return double.Lerp(low, high, .5);
        }
    }
}
