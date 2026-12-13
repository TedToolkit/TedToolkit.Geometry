// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the trim and continuation of SolidCore's topology/proto_topology/p2/imprint_ends.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private PreparedSection PrepareSection(ProtoEdge section, ProtoEdgeSources sources, SectionImprintPreparation preparation,
        CancellationToken cancellationToken)
    {
        if (section.Start is not { } start || section.End is not { } end)
            return new(section, default, default);
        var firstBody = preparation.Materialize(sources.First.Body);
        var secondBody = preparation.Materialize(sources.Second.Body);
        var from = ReadPair(start, atStart: true);
        var to = ReadPair(end, atStart: false);
        if (start != end && section.Definition is { FirstTrim: not null, SecondTrim: not null } definition &&
            sources.First.IsOnFace && sources.Second.IsOnFace && section.Curve is BSplineCurve or LineSegment3d or Line3d)
        {
            var first = ResolveSectionFitTarget(start, from, sources, definition.Tolerance, firstBody, secondBody);
            var last = ResolveSectionFitTarget(end, to, sources, definition.Tolerance, firstBody, secondBody);
            section = FitKnownSectionEnds(section, first?.Position, last?.Position, cancellationToken,
                first?.PoleTolerance ?? 0, last?.PoleTolerance ?? 0);
        }
        return new(section, from, to);

        SectionVertexPair ReadPair(ProtoVertexId id, bool atStart) =>
            new(ReadOwner(id, atStart, sources.First, isSecond: false, firstBody),
                ReadOwner(id, atStart, sources.Second, isSecond: true, secondBody));

        BrepVertexId? ReadOwner(ProtoVertexId id, bool atStart, ProtoBoundaryContact source, bool isSecond, ProtoVertexImprint? imprint)
        {
            var parameter = atStart ? section.Interval.Min : section.Interval.Max;
            if (section.Definition?.HeldTangentBaseRim is not { } held || parameter != held.SectionParameter ||
                !ReferenceEquals(source.Body, held.RimContact.Body) || source.Witness.Face != held.RimContact.Witness.Face)
                return SelectSectionVertex(id, section.Guide, atStart, source, isSecond, imprint);
            return ReadHeldTangentBaseRimOwner(id, held, isSecond, imprint);
        }
    }

    private BrepVertexId? ReadHeldTangentBaseRimOwner(ProtoVertexId vertex, HeldTangentBaseRimEndpoint held, bool isSecond,
        ProtoVertexImprint? imprint)
    {
        var source = held.RimContact;
        if (imprint is null || source.Witness.Face is not { } cap ||
            source.Witness.Edge is not { } rim || source.Witness.EdgeParameter is not { } clock)
            return null;

        // This diameter's spatial curve stays on the box, so nearest-world placement can prefer another
        // definition's cap-interior copy. Use the original rim span at the clock proved for this endpoint.
        var body = imprint.Body;
        var rimPieces = imprint.EdgePieces.TryGetValue(rim, out var pieces) ? pieces : [rim];
        var definitions = GetDefinitions(vertex);
        BrepVertexId? owner = null;
        for (var i = 0; i < definitions.Length; i++)
        {
            var definition = definitions[i];
            var candidate = isSecond ? definition.Second : definition.First;
            if (candidate is not { } contact || !ReferenceEquals(contact.Body, source.Body) ||
                contact.Witness.Edge != rim || contact.Witness.EdgeParameter is not { } at ||
                Math.Abs(at - clock) > held.RimClockReach ||
                ReadMaterializedVertex(vertex, i, contact, source.Body, isSecond, imprint) is not { } placed ||
                !body.HasVertexUse(cap, placed) ||
                !CurveGapQueries.TryBoundPointDistance(body.GetVertex(placed).Point, source.Witness.Point, out var gap) ||
                gap > held.Roundoff ||
                !Array.Exists(rimPieces, id =>
                {
                    var piece = body.GetEdge(id);
                    return piece.StartVertex == placed && piece.Interval.Min == at ||
                        piece.EndVertex == placed && piece.Interval.Max == at;
                }))
                continue;
            if (owner is { } prior && prior != placed)
                return null;
            owner = placed;
        }
        return owner;
    }

    internal (Point3d Position, double PoleTolerance)? ResolveSectionFitTarget(ProtoVertexId id, SectionVertexPair chosen,
        ProtoEdgeSources sources, double tolerance, ProtoVertexImprint? firstImprint = null, ProtoVertexImprint? secondImprint = null)
    {
        if (chosen is not { First: { } first, Second: { } second })
            return null;
        var definitions = GetDefinitions(id);
        var shared = true;
        for (var i = 0; i < definitions.Length; i++)
        {
            var definition = definitions[i];
            if (ReadMaterializedVertex(id, i, definition.First, sources.First.Body, false, firstImprint) != first ||
                ReadMaterializedVertex(id, i, definition.Second, sources.Second.Body, true, secondImprint) != second)
            {
                shared = false;
                break;
            }
        }
        if (shared)
        {
            var vertex = GetVertex(id);
            return (vertex.Position, vertex.Tolerance);
        }

        var p = (firstImprint?.Body ?? sources.First.Body).GetVertex(first).Point;
        var q = (secondImprint?.Body ?? sources.Second.Body).GetVertex(second).Point;
        return p.OffsetFrom(q).Length <= tolerance ? (p, 0) : null;
    }

    internal static ProtoEdge FitKnownSectionEnds(ProtoEdge section, Point3d? start, Point3d? end,
        CancellationToken cancellationToken, double startPoleTolerance = 0, double endPoleTolerance = 0)
    {
        if ((!start.HasValue && !end.HasValue) || section.Definition is not { Sources: { } sources } definition ||
            !sources.First.IsOnFace || !sources.Second.IsOnFace ||
            ReadTrimSpline(definition.FirstTrim) is not { } u || ReadTrimSpline(definition.SecondTrim) is not { } v)
            return section;
        var first = sources.First.Body.GetFace(sources.First.Witness.Face!.Value).Surface;
        var second = sources.Second.Body.GetFace(sources.Second.Witness.Face!.Value).Surface;
        var interval = section.Interval;
        if (!Covers(u, interval) || !Covers(v, interval))
            return section;

        var spatial = section.Curve as BSplineCurve;
        if (spatial is null)
        {
            if (section.Curve is not (LineSegment3d or Line3d) || !(interval.Length > 0))
                return section;
            spatial = BrepCurveGeometry.ReadExactAffineSpline(section.Curve, interval)!.Reparameterize(interval);
            startPoleTolerance = 0;
            endPoleTolerance = 0;
        }
        var geometry = new SectionSplines(spatial, u, v, interval, definition.Conic);
        var original = geometry;
        if (start is { } p)
            geometry = FitEnd(geometry, p, atEnd: false, first, second, definition.Tolerance, startPoleTolerance, cancellationToken);
        if (end is { } q)
            geometry = FitEnd(geometry, q, atEnd: true, first, second, definition.Tolerance, endPoleTolerance, cancellationToken);
        if (geometry == original)
            return section;

        return section with
        {
            Curve = geometry.Spatial,
            Interval = geometry.Interval,
            PrimaryGeometry = null,
            Definition = definition with { FirstTrim = ToUv(geometry.First), SecondTrim = ToUv(geometry.Second), Conic = geometry.Conic },
        };

        static bool Covers(BSplineCurve curve, ParameterInterval range) =>
            curve.DomainStart <= range.Min && range.Max <= curve.DomainEnd;
    }

    private static SectionSplines FitEnd(SectionSplines input, Point3d target, bool atEnd,
        BSplineSurface first, BSplineSurface second, double tolerance, double poleTolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var curve = input.Spatial;
        var range = input.Interval;
        var parameter = atEnd ? range.Max : range.Min;
        var side = atEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
        var jet = curve.EvaluateJet(parameter, side);
        var delta = target.OffsetFrom(jet.Position);
        var gap = delta.Length;
        if (!(gap > 1e-12 * (1 + jet.Position.MaximumMagnitude)))
            return input;
        if (input.Conic is null && gap <= poleTolerance && TryMoveEndToPole() is { } repaired)
            return repaired;
        var search = new CurvePointSearchOptions(CurvePointQuery.Closest, tolerance, SingleResult: true);

        if (TryExtend() is { } extended)
            return extended;

        try
        {
            if (curve.SolvePoint(target, search, range) is [var hit] && hit.Distance < gap && hit.Distance <= tolerance)
            {
                var p = hit.Parameters.Min;
                var trimmed = atEnd ? new ParameterInterval(range.Min, p) : new(p, range.Max);
                if (range.Contains(p, -1e-12) && trimmed.Length > 1e-12 * (1 + Math.Abs(p)))
                    return new(curve, input.First.Extract(trimmed), input.Second.Extract(trimmed), trimmed, input.Conic);
            }
        }
        catch (ArithmeticException)
        {
            // The current edge remains usable when its endpoint cannot be represented more accurately.
        }
        return TryInterpolateEnd() ?? input;

        SectionSplines? TryInterpolateEnd()
        {
            if (input.Conic is not null || curve.Degree != 3 || gap > tolerance ||
                !HasNaturalEnd(curve) || !HasNaturalEnd(input.First) || !HasNaturalEnd(input.Second))
                return null;

            try
            {
                var a = new CurveOnSurface(first, input.First);
                var b = new CurveOnSurface(second, input.Second);
                var projectionTolerance = Math.Max(tolerance / 2000, 32 * CertifiedGeometry.Gamma(1) * (1 + target.MaximumMagnitude));
                if (!ReadSupport(a, out var uvA, out var normalA) || !ReadSupport(b, out var uvB, out var normalB))
                    return null;
                var direction = normalA.Cross(normalB);
                const double tangentSineSquared = 1e-10;
                const double minimumAlignment = .9986295347545738; // cos(3 degrees)
                if (direction.LengthSquared <= tangentSineSquared ||
                    !direction.TryNormalizeDirection(out var tangent) ||
                    !jet.FirstDerivative.TryNormalizeDirection(out var previous) ||
                    Math.Abs(tangent.Dot(previous)) < minimumAlignment)
                    return null;
                if (tangent.Dot(previous) < 0)
                    tangent = tangent.Scale(-1);

                if (!SurfaceIntersections.TrySetSplineSectionThroughPoint(curve, a, b, new(target, uvA, uvB),
                    parameter, out var fitted, tangent, tolerance) || fitted.Parameter != parameter)
                    return null;
                var neighbor = curve.Knots[atEnd ? curve.ControlPoints.Length - 1 : curve.Degree + 1];
                var span = new ParameterInterval(neighbor, parameter);
                var proof = new ParameterInterval(range.Clamp(neighbor), parameter);
                // Match the spatial derivatives in the same parameter before bounding the lift.
                // An independent UV handle length can change the speed on a curved chart.
                return WithMatchedSpeed(fitted.Curve, fitted.FirstTrace, span) is { } u &&
                    WithMatchedSpeed(fitted.Curve, fitted.SecondTrace, span) is { } v &&
                    KeepsLift(fitted.Curve, u, first, proof) && KeepsLift(fitted.Curve, v, second, proof)
                    ? new(fitted.Curve, u, v, range, null) : null;

                BSplineCurve? WithMatchedSpeed(BSplineCurve spatial, CurveOnSurface trace, ParameterInterval span)
                {
                    var trim = trace.ParameterCurve;
                    var offset = atEnd ? trim.ControlPoints.Length - 4 : 0;
                    var start = trace.EvaluateUv(span.Min, SplineKnotSide.Right);
                    var end = trace.EvaluateUv(span.Max, SplineKnotSide.Left);
                    if (!ReadHandle(span.Min, start, SplineKnotSide.Right, out var from) ||
                        !ReadHandle(span.Max, end, SplineKnotSide.Left, out var to))
                        return null;
                    return trim.WithControlPoint(offset + 1, from).WithControlPoint(offset + 2, to);

                    bool ReadHandle(double t, Point2d uv, SplineKnotSide side, out Point3d control)
                    {
                        control = default;
                        if (!trace.SurfaceDomain.Contains(uv))
                            return false;
                        var (_, du, dv) = trace.Surface.EvaluateWithDerivatives(uv.X, uv.Y);
                        var derivative = spatial.EvaluateJet(t, side).FirstDerivative;
                        if (!PlanarGeometry.TryDecomposeVector(du, dv, derivative, out var rate))
                            return false;
                        var distance = (side == SplineKnotSide.Left ? -1 : 1) * span.Length / 3;
                        control = new Point3d(uv.X, uv.Y, 0).Along(new(rate.X, rate.Y, 0), distance);
                        return control.IsFinite;
                    }
                }

                bool ReadSupport(CurveOnSurface trace, out Point2d uv, out Vector3d normal)
                {
                    var surface = trace.Surface;
                    uv = trace.SurfaceDomain.Clamp(trace.EvaluateUv(parameter, side));
                    normal = default;
                    if (!surface.TryDropPointFromSeed(target, trace.SurfaceDomain, uv, out var foot) ||
                        foot.Distance > projectionTolerance)
                        return false;
                    uv = foot.Parameters;
                    var (_, du, dv) = surface.EvaluateWithDerivatives(uv.X, uv.Y);
                    return du.TryNormalizeDirection(out var unitU) && dv.TryNormalizeDirection(out var unitV) &&
                        unitU.Cross(unitV).TryNormalizeDirection(out normal);
                }
            }
            catch (ArithmeticException)
            {
                return null;
            }
        }

        SectionSplines? TryMoveEndToPole()
        {
            if (!HasNaturalEnd(curve) || !HasNaturalEnd(input.First) || !HasNaturalEnd(input.Second))
                return null;
            try
            {
                var a = ReadPoleFoot(first, input.First, parameter, side, target, poleTolerance);
                var b = ReadPoleFoot(second, input.Second, parameter, side, target, poleTolerance);
                if (a is null || b is null || (!a.Value.AtPole && !b.Value.AtPole))
                    return null;
                var spatial = MoveControl(curve, target);
                var u = MoveControl(input.First, new(a.Value.Uv.X, a.Value.Uv.Y, 0));
                var v = MoveControl(input.Second, new(b.Value.Uv.X, b.Value.Uv.Y, 0));
                return KeepsLift(spatial, u, first, range) && KeepsLift(spatial, v, second, range)
                    ? new(spatial, u, v, range, null) : null;
            }
            catch (ArithmeticException)
            {
                return null;
            }
        }

        BSplineCurve MoveControl(BSplineCurve spline, Point3d point) =>
            spline.WithControlPoint(atEnd ? spline.ControlPoints.Length - 1 : 0, point);

        SectionSplines? TryExtend()
        {
            if (!HasNaturalEnd(curve) || !HasNaturalEnd(input.First) || !HasNaturalEnd(input.Second))
                return null;
            var tangent = jet.FirstDerivative;
            var speed2 = tangent.LengthSquared;
            var ahead = delta.Dot(tangent) / (atEnd ? speed2 : -speed2);
            if (!(ahead > 1e-12 * (1 + Math.Abs(parameter)) && ahead <= .05 * range.Length))
                return null;

            var far = atEnd ? parameter + 2 * ahead : parameter - 2 * ahead;
            try
            {
                if (Extend(far, out _) is not { } continued ||
                    continued.SolvePoint(target, search, new(parameter, far)) is not [var hit] ||
                    !(hit.Distance < gap && hit.Distance <= tolerance))
                    return null;
                var p = hit.Parameters.Min;
                if (!(atEnd ? p > parameter : p < parameter))
                    return null;
                if (Extend(p, out var conic) is not { } spatial)
                    return null;
                var a = ExtendTrim(input.First, first, p, out var firstProof);
                var b = ExtendTrim(input.Second, second, p, out var secondProof);
                if (!KeepsLift(spatial, a, first, firstProof) || !KeepsLift(spatial, b, second, secondProof))
                    return null;
                return new(spatial, a, b, atEnd ? new(range.Min, p) : new(p, range.Max), conic);
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentOutOfRangeException)
            {
                return null;
            }
        }

        BSplineCurve ExtendTrim(BSplineCurve trim, BSplineSurface surface, double end, out ParameterInterval proof)
        {
            var extended = trim.ExtendToParameter(end);
            proof = new(parameter, end);
            var control = extended.ControlPoints[atEnd ? extended.ControlPoints.Length - 1 : 0];
            var uv = new Point2d(control.X, control.Y);
            var domain = surface.ActiveSurfaceBounds;
            var boundary = domain.Clamp(uv);
            if (boundary == uv || boundary.DistanceTo(uv) > FaceUvRegion.ReadResolution(domain))
                return extended;

            // Rounding can place the fitted UV end just outside an open support. A clamped end-control edit
            // affects only the adjacent span, so certify that whole span after snapping.
            var neighbor = extended.Knots[atEnd ? extended.ControlPoints.Length - 1 : extended.Degree + 1];
            proof = new(range.Clamp(neighbor), end);
            return MoveControl(extended, new(boundary.X, boundary.Y, 0));
        }

        BSplineCurve? Extend(double end, out ConicSectionForm? conic)
        {
            conic = null;
            if (input.Conic is not { } label)
                return curve.ExtendToParameter(end);
            var extended = label.Continue(curve, atEnd, end, out var continued);
            conic = continued;
            return extended;
        }

        bool HasNaturalEnd(BSplineCurve spline) =>
            spline.IsClamped && parameter == (atEnd ? spline.DomainEnd : spline.DomainStart);

        bool KeepsLift(BSplineCurve spatial, BSplineCurve uv, BSplineSurface surface, ParameterInterval span) =>
            spatial.TryBoundLiftGap(uv, surface, out var bound, span, sufficientBound: tolerance,
                cancellationToken: cancellationToken) && bound <= tolerance;
    }

    private static (Point2d Uv, bool AtPole)? ReadPoleFoot(BSplineSurface surface, BSplineCurve trim,
        double parameter, SplineKnotSide side, Point3d target, double tolerance)
    {
        var atEnd = trim.Evaluate(parameter, side);
        var seed = new Point2d(atEnd.X, atEnd.Y);
        var domain = surface.ActiveSurfaceBounds;
        var poles = surface.FindSingularities();
        var zero = 1e-12 * (1 + target.MaximumMagnitude);
        if (OnPole(SurfaceBoundarySides.MinimumU, new(domain.Min.X, seed.Y)) is { } uMin)
            return (uMin, true);
        if (OnPole(SurfaceBoundarySides.MaximumU, new(domain.Max.X, seed.Y)) is { } uMax)
            return (uMax, true);
        if (OnPole(SurfaceBoundarySides.MinimumV, new(seed.X, domain.Min.Y)) is { } vMin)
            return (vMin, true);
        if (OnPole(SurfaceBoundarySides.MaximumV, new(seed.X, domain.Max.Y)) is { } vMax)
            return (vMax, true);

        return surface.TryDropPointFromSeed(target, domain, seed, out var foot) && foot.Distance <= tolerance
            ? (foot.Parameters, false) : null;

        Point2d? OnPole(SurfaceBoundarySides boundary, Point2d uv) =>
            (poles & boundary) != 0 && domain.Contains(uv) && surface.Evaluate(uv.X, uv.Y).OffsetFrom(target).Length <= zero
                ? uv : null;
    }

    private static BSplineCurve? ReadTrimSpline(ICurve2d? curve)
    {
        if (curve is BSplineCurve2d { Degree: > 0 } polynomial)
        {
            var points = new Point3d[polynomial.ControlPoints.Length];
            for (var i = 0; i < points.Length; i++)
                points[i] = new(polynomial.ControlPoints[i].X, polynomial.ControlPoints[i].Y, 0);
            return BSplineCurve.FromControlNet(polynomial.Degree, points, polynomial.Knots);
        }
        return curve is HomogeneousBSplineCurve2d rational && rational.EmbeddedCurve.TryToBSplineCurve(out var result) ? result : null;
    }

    private static ICurve2d ToUv(BSplineCurve spline)
    {
        if (spline.Weights.IsEmpty)
            return BSplineCurve2d.FromPolynomialFit(spline);
        var homogeneous = spline.ToHomogeneousCurve();
        var controls = new HomogeneousPoint2d[homogeneous.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var control = homogeneous.ControlPoints[i];
            controls[i] = new(new(control.Numerator.X, control.Numerator.Y), control.Weight);
        }
        return new HomogeneousBSplineCurve2d(homogeneous.Degree, controls, homogeneous.Knots);
    }

    private readonly record struct SectionSplines(BSplineCurve Spatial, BSplineCurve First, BSplineCurve Second,
        ParameterInterval Interval, ConicSectionForm? Conic);
}
