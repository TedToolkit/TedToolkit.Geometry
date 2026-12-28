// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the retained-support continuation and lift checks in SolidCore's blend/fillet_removal/chain_edit.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryContinueHemisphereChain(Brep body, HemisphereChainSection section, double tolerance,
        [NotNullWhen(true)] out Brep? result, out bool firstBandStartsAtSeam, out RoundChainRailTrimRefusal? trimRefusal)
    {
        result = null;
        firstBandStartsAtSeam = false;
        trimRefusal = null;
        var sourceDome = body.GetFace(section.Dome);
        var sourceCap = body.GetFace(section.Cap);
        var oldSeam = body.GetEdge(section.Seam);
        var old = sourceDome.NurbsForm;
        var oldDomain = old.ActiveSurfaceBounds;
        var capBase = sourceCap.NurbsForm;
        if (sourceCap.Surface.ActiveSurfaceBounds != capBase.ActiveSurfaceBounds ||
            capBase is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2 } ||
            sourceDome.Surface.ActiveSurfaceBounds != oldDomain || old is not { DegreeU: 2, DegreeV: 2 } ||
            old.Weights.IsEmpty || !Clamped(old.KnotsU) || !Clamped(old.KnotsV) || oldSeam.Interval != oldDomain.V ||
            oldSeam.StartVertex is not { } oldAnchor || oldSeam.EndVertex != section.Pole || oldSeam.CurveLabel is not null ||
            BrepCurveGeometry.ReadExactAffineSpline(oldSeam.Curve, oldSeam.Interval) is not { } oldMeridian)
            return false;
        if (!TryReadHemisphereContinuationClocks(body, section, oldDomain, out var leftRail, out var rightRail,
                out var poleTrim, out firstBandStartsAtSeam))
            return false;
        var oldColumn = ReadHemisphereMeridian(old, 0);
        var seamBudget = Math.Min(tolerance, oldSeam.Tolerance > 0 ? oldSeam.Tolerance : body.Tolerance);
        if (!oldColumn.TryBoundCorrespondenceGap(oldDomain.V, oldMeridian, oldSeam.Interval, out var oldGap) || oldGap > seamBudget ||
            oldColumn.ControlPoints[0].OffsetFrom(body.GetVertex(oldAnchor).Point).Length > tolerance ||
            !CurveGapQueries.TryBoundPointDistance(oldColumn.ControlPoints[^1], body.GetVertex(section.Pole).Point, out var poleGap) || poleGap > seamBudget)
            return false;

        var frame = section.Frame;
        var radius = section.Radius;
        var oldStation = frame.ToLocal(oldColumn.ControlPoints[0]);
        if (!(oldStation.X > tolerance && Math.Abs(oldStation.Y) <= tolerance / 8 &&
            Math.Abs(oldStation.Z - section.DomeHeight) <= tolerance / 8) ||
            !Frame3d.TryCreate(frame.Origin, frame.XAxis, frame.ZAxis, out var meridianFrame))
            return false;
        var oppositeDome = old.Evaluate(leftRail.Longitude.Max, oldDomain.V.Min);
        var oppositeLocal = frame.ToLocal(oppositeDome);
        if (!(oppositeLocal.X < -tolerance && Math.Abs(oppositeLocal.Y) <= tolerance / 8) ||
            !CurveGapQueries.TryBoundPointDistance(oppositeDome, body.GetVertex(section.OppositeDomeVertex).Point, out var junctionGap) ||
            junctionGap > tolerance / 8)
            return false;
        var bottomAngle = Math.Asin(section.Level / radius);
        var topAngle = Math.Asin(section.DomeHeight / radius);
        var arc = new CircularArc3d(new Circle3d(meridianFrame, radius), bottomAngle, topAngle).ToBSplineCurve();
        var oldSpeed = oldColumn.EvaluateJet(oldDomain.V.Min).FirstDerivative.Length;
        var endSpeed = arc.EvaluateJet(arc.DomainEnd, SplineKnotSide.Left).FirstDerivative.Length;
        var extend = (arc.DomainEnd - arc.DomainStart) * (endSpeed / oldSpeed);
        var bottom = oldDomain.V.Min - extend;
        if (!(double.IsFinite(bottom) && bottom < oldDomain.V.Min) || arc is not { Degree: 2, ControlPoints.Length: 3 })
            return false;
        arc = arc.Reparameterize(new(bottom, oldDomain.V.Min));
        var lower = ExtendHemisphereRows(old, arc, section.Frame, oldStation.X);
        var joined = BSplineSurface.JoinSweepPatches([lower.SwapUV(), old.SwapUV()], preserveParameters: true).SwapUV();
        var sphere = new SphereSurface3d(frame, radius);
        if (!joined.LiesOnAnalyticSupport(sphere))
            return false;

        var rim = ReadHemisphereCrest(joined);
        var domeDomain = joined.ActiveSurfaceBounds;
        var capPlane = ReadSurface(sourceCap, section.CapChart);
        var capDomain = sourceCap.Surface.ActiveSurfaceBounds;
        var rimCenter = frame.Origin.Along(frame.ZAxis, section.Level);
        var rimRadius = CircularLineIntersection.HalfChordLength(radius, section.Level);
        var rimLabel = new Circle3d(frame.Translate(frame.ZAxis.Scale(section.Level)), rimRadius);
        if (!HomogeneousBSplineCurve.MatchesConic(rim, rimLabel.Frame, rimRadius, rimRadius) ||
            rim.Evaluate(domeDomain.U.Evaluate(.25)).OffsetFrom(rimCenter).Dot(frame.YAxis) <= tolerance)
            return false;
        var rimA = rim.Extract(leftRail.Longitude).Reparameterize(leftRail.Clock);
        var rimB = rim.Extract(rightRail.Longitude).Reparameterize(rightRail.Clock);
        if (!FitsSupports(leftRail, rimA) || !FitsSupports(rightRail, rimB))
            return false;

        bool FitsSupports(HemisphereRailClock rail, BSplineCurve crest) =>
            CertifyFilletRemovalCrest(crest, sphere, capPlane,
                body.GetEdge(rail.Pair.Dome).Tolerance, body.GetEdge(rail.Pair.Cap).Tolerance);

        var capA = ProjectCrest(rimA);
        var capB = ProjectCrest(rimB);
        var capForm = capPlane.CreatePatch(capDomain);
        var capSizeRatio = rimRadius / section.CapCircle.Radius;
        if (!CheckCapCrest(leftRail, rimA, capA, out trimRefusal) || !CheckCapCrest(rightRail, rimB, capB, out trimRefusal))
            return false;

        BrepVertexId crestVertex = new(0), oppositeVertex = new(1), poleVertex = new(2);
        BrepEdgeId crestA = new(0), crestB = new(1), seamId = new(2);
        var vertices = new BrepVertex[] { new(rimA.ControlPoints[0]), new(rimA.ControlPoints[^1]), body.GetVertex(section.Pole) };
        var seam = ReadHemisphereMeridian(joined, 0);
        var right = ReadHemisphereMeridian(joined, joined.ControlPointCountU - 1);
        if (!seam.TryBoundCorrespondenceGap(domeDomain.V, right, domeDomain.V, out var seamGap) || seamGap > seamBudget ||
            rimB.ControlPoints[0] != vertices[1].Point || rimB.ControlPoints[^1] != vertices[0].Point)
            return false;
        BrepEdge[] edges =
        [
            new(rimA, leftRail.Clock, crestVertex, oppositeVertex) { CurveLabel = rimLabel, Tolerance = leftRail.Pair.Tolerance },
            new(rimB, rightRail.Clock, oppositeVertex, crestVertex) { CurveLabel = rimLabel, Tolerance = rightRail.Pair.Tolerance },
            oldSeam with { Curve = seam, Interval = domeDomain.V, StartVertex = crestVertex, EndVertex = poleVertex, CurveLabel = null },
        ];
        var u = domeDomain.U;
        var v = domeDomain.V;
        Point3d a = new(u.Min, v.Min, 0), b = new(u.Max, v.Min, 0), c = new(u.Max, v.Max, 0), d = new(u.Min, v.Max, 0);
        Point3d junction = new(leftRail.Longitude.Max, v.Min, 0);
        // The clamped V-min row and its two trims are restricted to the two proved source longitude intervals.
        BrepLoop domeLoop = new(new BrepTrim[]
        {
            new(crestA, null, false, TrimLine(a, junction, leftRail.Clock)),
            new(crestB, null, false, TrimLine(junction, b, rightRail.Clock)), new(seamId, null, false, TrimLine(b, c, v)),
            poleTrim with { SingularVertex = poleVertex }, new(seamId, null, true, TrimLine(a, d, v)),
        });
        var reverseCap = capPlane.AxisU.Cross(capPlane.AxisV).Dot(frame.ZAxis) < 0;
        BrepTrim capTrimA = new(crestA, null, reverseCap, capA), capTrimB = new(crestB, null, reverseCap, capB);
        BrepLoop capLoop = new(reverseCap ? new[] { capTrimB, capTrimA } : new[] { capTrimA, capTrimB });
        var dome = new BrepFace(joined, [new(0)], sourceDome.FirstSideIsReversed,
            modeledDomain: sourceDome.ModeledDomain.HasValue ? domeDomain : null, surfaceLabel: sourceDome.SurfaceLabel);
        var cap = sourceCap.Plane is null
            ? new BrepFace(capForm, [new(1)], sourceCap.FirstSideIsReversed,
                modeledDomain: sourceCap.ModeledDomain.HasValue ? capDomain : null)
            : new BrepFace(capPlane, capDomain, [new(1)], sourceCap.FirstSideIsReversed);
        var shells = Array.ConvertAll(body.Shells.ToArray(), shell => new BrepShell(shell.Region,
            shell.Faces.ToArray().Where(use => use.Face == section.Dome || use.Face == section.Cap)
                .Select(use => use with { Face = new(use.Face == section.Dome ? 0 : 1) }).ToArray()));
        result = new(vertices, edges, [domeLoop, capLoop],
            [dome.WithTolerance(sourceDome.Tolerance), cap.WithTolerance(sourceCap.Tolerance)], shells, body.Regions.ToArray(),
            tolerance: body.Tolerance);
        return true;

        BSplineCurve ProjectCrest(BSplineCurve crest)
        {
            var uv = new Point3d[crest.ControlPoints.Length];
            for (var i = 0; i < uv.Length; i++)
            {
                var parameters = section.CapChart.ParametersOf(crest.ControlPoints[i]);
                capDomain = capDomain.Include(parameters);
                uv[i] = new(parameters.X, parameters.Y, 0);
            }
            return new(crest.Degree, uv, crest.Knots, crest.Weights);
        }

        bool CheckCapCrest(HemisphereRailClock rail, BSplineCurve crest, BSplineCurve trim, out RoundChainRailTrimRefusal? refusal)
        {
            refusal = null;
            var budget = Math.Min(tolerance, rail.Pair.Tolerance);
            if (!CertifyHemisphereCrestOnPlane(crest, trim.ControlPoints, capPlane, capBase, capForm, budget))
            {
                // SolidCore names this failed lift certificate RailTrimOutsideTolerance.
                refusal = new(rail.Pair.Cap, rail.Pair.Dome, budget);
                return false;
            }
            var heldControls = new Point3d[rail.CapTrim.ControlPoints.Length];
            for (var i = 0; i < heldControls.Length; i++)
            {
                var uv = rail.CapTrim.ControlPoints[i];
                var point = capPlane.Evaluate(uv.X, uv.Y);
                heldControls[i] = rimCenter.Along(point.OffsetFrom(section.CapCircle.Center), capSizeRatio);
            }
            var held = new BSplineCurve(rail.CapTrim.Degree, heldControls, rail.CapTrim.Knots, rail.CapTrim.Weights);
            return BoundsHemisphereClock(crest, held, rail.Clock, budget);
        }

        static bool Clamped(ReadOnlySpan<double> knots) =>
            knots[0] == knots[2] && knots[^1] == knots[^3];

        static BSplineCurve TrimLine(Point3d from, Point3d to, ParameterInterval clock) =>
            new LineSegment3d(from, to).ToBSplineCurve().Reparameterize(clock);
    }

    private readonly record struct HemisphereRailClock(HemisphereRailPair Pair, ParameterInterval Longitude,
        ParameterInterval Clock, BSplineCurve CapTrim);

    private static bool TryReadHemisphereContinuationClocks(Brep body, HemisphereChainSection section, Bounds2d oldDomain,
        out HemisphereRailClock left, out HemisphereRailClock right, out BrepTrim pole, out bool firstBandStartsAtSeam)
    {
        left = right = default;
        pole = default;
        firstBandStartsAtSeam = false;
        var dome = body.GetFace(section.Dome);
        var cap = body.GetFace(section.Cap);
        var domeLoop = body.GetLoop(dome.Loops[0]);
        var capLoop = body.GetLoop(cap.Loops[0]);
        if (domeLoop.TrimCount != 5 || capLoop.TrimCount != 2 ||
            !TryReadRailClock(section.First, out left) || !TryReadRailClock(section.Second, out right))
            return false;
        firstBandStartsAtSeam = left.Longitude.Min == oldDomain.U.Min;
        if (!firstBandStartsAtSeam)
            (left, right) = (right, left);
        if (left.Longitude.Min != oldDomain.U.Min || right.Longitude.Max != oldDomain.U.Max ||
            left.Longitude.Max != right.Longitude.Min)
            return false;

        var leftSeam = false;
        var rightSeam = false;
        var hasPole = false;
        var u = oldDomain.U;
        var v = oldDomain.V;
        for (var i = 0; i < domeLoop.TrimCount; i++)
        {
            var trim = domeLoop.GetTrim(i);
            if (trim.Edge == section.Seam)
            {
                if (!TryReadClockLine(trim.ParameterCurve, v, out var a, out var b) || a.Y != v.Min || b.Y != v.Max || a.X != b.X)
                    return false;
                if (a.X == u.Min && trim.IsReversed && !leftSeam)
                    leftSeam = true;
                else if (a.X == u.Max && !trim.IsReversed && !rightSeam)
                    rightSeam = true;
                else
                    return false;
            }
            else if (trim.Edge is null)
            {
                if (hasPole || trim.SingularVertex != section.Pole || !TryReadClockLine(trim.ParameterCurve, u, out var a, out var b))
                    return false;
                if (trim.IsReversed)
                    (a, b) = (b, a);
                if (a != new Point3d(u.Max, v.Max, 0) || b != new Point3d(u.Min, v.Max, 0))
                    return false;
                pole = trim;
                hasPole = true;
            }
        }
        return leftSeam && rightSeam && hasPole;

        bool TryReadRailClock(HemisphereRailPair pair, out HemisphereRailClock rail)
        {
            rail = default;
            var clock = body.GetEdge(pair.Dome).Interval;
            if (body.GetEdge(pair.Cap).Interval != clock)
                return false;
            var onDome = body.GetRadialEdgeUses(pair.Dome).ToArray().Single(use => use.Face == section.Dome);
            var onCap = body.GetRadialEdgeUses(pair.Cap).ToArray().Single(use => use.Face == section.Cap);
            var domeTrim = domeLoop.GetTrim(onDome.TrimIndex);
            var capTrim = capLoop.GetTrim(onCap.TrimIndex);
            if (domeTrim.IsReversed || !TryReadClockLine(domeTrim.ParameterCurve, clock, out var a, out var b) ||
                a.Y != oldDomain.V.Min || b.Y != oldDomain.V.Min ||
                !(oldDomain.U.Min <= a.X && a.X < b.X && b.X <= oldDomain.U.Max) ||
                capTrim.ParameterCurve is not { } capCurve || capCurve.DomainStart != clock.Min || capCurve.DomainEnd != clock.Max ||
                BrepCurveGeometry.ReadExactAffineSpline(capCurve, clock) is not { } capTrace)
                return false;
            rail = new(pair, new(a.X, b.X), clock, capTrace);
            return true;
        }
    }

    private static bool TryReadClockLine(ICurve3d curve, ParameterInterval clock, out Point3d start, out Point3d end)
    {
        start = end = default;
        if (curve is null || curve.DomainStart != clock.Min || curve.DomainEnd != clock.Max ||
            BrepCurveGeometry.ReadExactAffineSpline(curve, clock) is not { Degree: 1, ControlPoints: [var a, var b] } line ||
            a.Z != 0 || b.Z != 0 || !line.Weights.IsEmpty && line.Weights[0] != line.Weights[1])
            return false;
        start = a;
        end = b;
        return true;
    }

    private static bool BoundsHemisphereClock(BSplineCurve crest, BSplineCurve held, ParameterInterval clock, double budget)
    {
        if (CurveGapQueries.TryBoundAlignedSplineControls(crest, held, out var gap) && gap <= budget)
            return true;
        var sites = crest.Knots.ToArray().Concat(held.Knots.ToArray()).Where(knot => clock.Min < knot && knot < clock.Max)
            .Append(clock.Min).Append(clock.Max).Distinct().Order().ToArray();
        for (var i = 1; i < sites.Length; i++)
        {
            var span = new ParameterInterval(sites[i - 1], sites[i]);
            if (!crest.TryBoundCorrespondenceGap(span, held, span, out gap) || gap > budget)
                return false;
        }
        return true;
    }

    private static BSplineSurface ExtendHemisphereRows(BSplineSurface old, BSplineCurve section, Frame3d frame, double oldRadius)
    {
        const int across = 3;
        var controls = new Point3d[old.ControlPointCountU * across];
        var weights = new double[controls.Length];
        for (var u = 0; u < old.ControlPointCountU; u++)
        {
            var anchorIndex = u * old.ControlPointCountV;
            var anchor = old.ControlPoints[anchorIndex];
            var anchorWeight = old.Weights[anchorIndex];
            var offset = anchor.OffsetFrom(frame.Origin);
            var radial = offset.Subtract(frame.ZAxis.Scale(offset.Dot(frame.ZAxis)));
            for (var v = 0; v < across - 1; v++)
            {
                var local = frame.ToLocal(section.ControlPoints[v]);
                controls[u * across + v] = frame.Origin.Along(frame.ZAxis, local.Z).Along(radial, local.X / oldRadius);
                weights[u * across + v] = anchorWeight * section.Weights[v];
            }
            // The old lower row remains the join control row, with its original angular denominator.
            controls[u * across + 2] = anchor;
            weights[u * across + 2] = anchorWeight;
        }
        return new(old.DegreeU, section.Degree, controls, old.KnotsU, section.Knots, weights);
    }

    private static BSplineCurve ReadHemisphereMeridian(BSplineSurface form, int u)
    {
        var first = u * form.ControlPointCountV;
        return new(form.DegreeV, form.ControlPoints.Slice(first, form.ControlPointCountV), form.KnotsV,
            form.Weights.Slice(first, form.ControlPointCountV));
    }

    private static BSplineCurve ReadHemisphereCrest(BSplineSurface form)
    {
        var points = new Point3d[form.ControlPointCountU];
        var weights = new double[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            points[i] = form.ControlPoints[i * form.ControlPointCountV];
            weights[i] = form.Weights[i * form.ControlPointCountV];
        }
        return new(form.DegreeU, points, form.KnotsU, weights);
    }

    private static bool CertifyHemisphereCrestOnPlane(BSplineCurve spatial, ReadOnlySpan<Point3d> uv, PlanarSurface3d plane,
        BSplineSurface source, BSplineSurface extended, double budget)
    {
        var origin = new RoundedVector3d(plane.Origin);
        var u = new RoundedVector3d(plane.AxisU);
        var v = new RoundedVector3d(plane.AxisV);
        var affineDebit = Math.Max(Brep.BoundEdgeTrimPlaneForm(plane, source), Brep.BoundEdgeTrimPlaneForm(plane, extended));
        for (var i = 0; i < uv.Length; i++)
        {
            // The trim and spatial crest use the same positive rational basis over the complete interval.
            var lifted = origin + u * (RoundedInterval)uv[i].X + v * (RoundedInterval)uv[i].Y;
            var residual = (new RoundedVector3d(spatial.ControlPoints[i]) - lifted).ScaledLength().High;
            if (!(((RoundedInterval)residual).TightAdd(affineDebit).High <= budget))
                return false;
        }
        return true;
    }
}
