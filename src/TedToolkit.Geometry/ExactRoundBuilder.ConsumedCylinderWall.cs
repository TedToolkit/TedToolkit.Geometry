// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts closed rim continuation from blend/fillet_solver/p2.rs and the #190 gallery cases.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundConsumedCylinderWall(Brep body, BrepEdgeId selected, double radius, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace)
    {
        rounded = null;
        roundFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (body is not { Faces.Length: 3, Loops.Length: 3, Edges.Length: 3, Vertices.Length: 2, Shells.Length: 2 } ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            var reach = Math.Min(tolerance / 8, 1e-9);
            if (!TryReadConsumedCylinder(body, selected, reach, out var wall, out var lower, out var upper) ||
                !(radius > 32 * tolerance && wall.Label.Radius - radius > radius) ||
                !TryResolveConsumedWall(wall, lower, upper, radius, reach, out var stations, out var atHeight) ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                body.GetCertifiedVolumeSign() != BrepVolumeSign.Positive)
                return false;

            var topSelected = selected == upper.Rim;
            var frame = wall.Label.Frame;
            var height = stations.Length;
            var centerHeight = topSelected ? stations.Max - radius : stations.Min + radius;
            var clipAngle = Math.Asin((radius - height) / radius);
            var phase = topSelected ? clipAngle : -Math.PI / 2;
            var major = wall.Label.Radius - radius;
            var label = new TorusFaceLabel(frame.Translate(frame.ZAxis.Scale(centerHeight)), major, radius, phase);
            var form = SurfaceSplineForm.CreateOnOwnArcs(label, new(0, 0, Math.Tau, Math.PI / 2 - clipAngle)).Spline;
            if (form.ControlPointCountU != wall.Face.Surface.ControlPointCountU)
                return false;

            // Keep every knot of the authored U clock and the cylindrical seam's phase.
            var surface = new BSplineSurface(form.DegreeU, form.DegreeV, form.ControlPoints,
                wall.Face.Surface.KnotsU, form.KnotsV, form.Weights);
            if (!surface.LiesOnAnalyticSupport(new ToroidalSurface3d(label.Frame, major, radius)))
                return false;

            var edges = body.Edges.ToArray();
            var vertices = body.Vertices.ToArray();
            var loops = body.Loops.ToArray();
            var vLow = surface.DomainV.Start;
            var vHigh = surface.DomainV.End;
            var clipRadius = major + radius * Math.Cos(clipAngle);
            if (!ReplaceRim(lower, vLow, stations.Min, topSelected ? clipRadius : major, atHeight && topSelected) ||
                !ReplaceRim(upper, vHigh, stations.Max, topSelected ? major : clipRadius, atHeight && !topSelected))
                return false;

            var axial = edges[wall.Seam.Index];
            var seam = surface.CreateIsoCurveAtU(wall.Domain.U.Min);
            if (axial.StartVertex == upper.Vertex)
                seam = seam.Reverse();
            edges[wall.Seam.Index] = axial with { Curve = seam.Reparameterize(axial.Interval), CurveLabel = null };

            // The wall and both caps keep their IDs, loop ordering and traversal. The consumed axial
            // edge slot now holds the round's meridian, shared by its opposite UV seam trims.
            var oldLoop = body.GetLoop(wall.Loop);
            var torusTrims = new BrepTrim[oldLoop.TrimCount];
            for (var index = 0; index < torusTrims.Length; index++)
            {
                var old = oldLoop.GetTrim(index);
                var edge = edges[old.Edge!.Value.Index];
                var start = old.ParameterCurve.Evaluate(edge.Interval.Min);
                var end = old.ParameterCurve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
                torusTrims[index] = old with
                {
                    ParameterCurve = BrepPrimitives.RingIsoTrim(
                        new(start.X, start.Y == wall.Domain.V.Min ? vLow : vHigh, 0),
                        new(end.X, end.Y == wall.Domain.V.Min ? vLow : vHigh, 0), edge.Interval),
                };
            }

            loops[wall.Loop.Index] = new(torusTrims);
            var faces = body.Faces.ToArray();
            faces[wall.Id.Index] = new BrepFace(surface, [wall.Loop], wall.Face.FirstSideIsReversed,
                modeledDomain: surface.ActiveSurfaceBounds, surfaceLabel: label).WithTolerance(wall.Face.Tolerance);
            var result = new Brep(vertices, edges, loops, faces, body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);
            if (!result.IsManifoldSolid || result.GetMaterialCensus() != (1, 0) ||
                !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            for (var index = 0; index < edges.Length; index++)
                if (!result.TryBoundEdgeTrimGap(new(index), tolerance, out _, cancellationToken))
                    return false;

            rounded = result;
            roundFace = wall.Id;
            return true;

            bool ReplaceRim(ConsumedWallCap cap, double parameter, double station, double ringRadius, bool retain)
            {
                var edge = edges[cap.Rim.Index];
                var rail = surface.CreateIsoCurveAtV(parameter);
                if (retain)
                    return HasSameConsumedWallRim(BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval), rail, reach);

                var points = new Point3d[rail.ControlPoints.Length];
                for (var index = 0; index < points.Length; index++)
                {
                    var uv = cap.Chart.ParametersOf(rail.ControlPoints[index]);
                    if (!cap.Chart.U.Contains(uv.X) || !cap.Chart.V.Contains(uv.Y))
                        return false;
                    points[index] = new(uv.X, uv.Y, 0);
                }
                var capTrim = new BSplineCurve(rail.Degree, points, rail.Knots, rail.Weights);
                loops[cap.Loop.Index] = new([cap.Trim with { ParameterCurve = capTrim }], vertex: null);
                edges[cap.Rim.Index] = edge with
                {
                    Curve = rail,
                    CurveLabel = new Circle3d(frame.Translate(frame.ZAxis.Scale(station)), ringRadius),
                };
                vertices[cap.Vertex.Index] = vertices[cap.Vertex.Index] with { Point = rail.ControlPoints[0] };
                return true;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryReadConsumedCylinder(Brep body, BrepEdgeId selected, double reach,
        [NotNullWhen(true)] out ConsumedCylinderWall? wall,
        [NotNullWhen(true)] out ConsumedWallCap? lower, [NotNullWhen(true)] out ConsumedWallCap? upper,
        bool allowDiscCapClockRoundoff = false, bool boundAffineCapRoundoff = false)
    {
        wall = null;
        lower = upper = null;
        var radial = body.GetRadialEdgeUses(selected);
        if (radial is not [var first, var second] || first.Face == second.Face || first.IsUpper == second.IsUpper)
            return false;
        var wallId = body.GetFace(first.Face).SurfaceLabel is CylinderFaceLabel ? first.Face : second.Face;
        var face = body.GetFace(wallId);
        if (face is not { SurfaceLabel: CylinderFaceLabel label, MassAttribute: null, ProceduralBlend: null,
                ProceduralSweep: null, DraftedSurface: null, ScrewSweepDefinition: null, Loops: [var loopId] } ||
            !(label.Radius > 0 && label.Frame.CheckAxes() == FrameAxisIssues.None) ||
            body.GetLoop(loopId) is not { Vertex: null, TrimCount: 4 } loop)
            return false;

        var surface = face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        if (surface is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2 } ||
            !surface.KnotsV.SequenceEqual([domain.V.Min, domain.V.Min, domain.V.Max, domain.V.Max]) ||
            !domain.U.HasSameBounds(surface.DomainU.Start, surface.DomainU.End) ||
            !HasConsumedWallClock(surface.KnotsU, domain.U))
            return false;
        var stock = SurfaceSplineForm.Create(label, new(0, domain.V.Min, Math.Tau, domain.V.Max)).Spline;
        if (!surface.Weights.SequenceEqual(stock.Weights))
            return false;
        for (var index = 0; index < surface.ControlPoints.Length; index++)
            if (!ConsumedWallPointsAgree(surface.ControlPoints[index], stock.ControlPoints[index], reach))
                return false;

        Point3d[] corners = [new(domain.U.Min, domain.V.Min, 0), new(domain.U.Max, domain.V.Min, 0),
            new(domain.U.Max, domain.V.Max, 0), new(domain.U.Min, domain.V.Max, 0)];
        Span<BrepEdgeId> sideEdges = stackalloc BrepEdgeId[4];
        var rotation = -1;
        for (var index = 0; index < loop.TrimCount; index++)
        {
            var trim = loop.GetTrim(index);
            if (trim.Edge is not { } id || trim.SingularVertex is not null)
                return false;
            var clock = body.GetEdge(id).Interval;
            if (!clock.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd) ||
                BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, clock) is not
                    { Degree: 1, ControlPoints: [var a, var b] } uvLine ||
                !uvLine.Weights.IsEmpty && uvLine.Weights[0] != uvLine.Weights[1])
                return false;
            if (trim.IsReversed)
                (a, b) = (b, a);
            if (index == 0)
                rotation = Array.IndexOf(corners, a);
            var side = (rotation + index) % 4;
            if (rotation < 0 || a != corners[side] || b != corners[(side + 1) % 4])
                return false;
            sideEdges[side] = id;
        }

        var bottom = sideEdges[0];
        var top = sideEdges[2];
        var seam = sideEdges[1];
        if (bottom == top || seam == bottom || seam == top || sideEdges[3] != seam ||
            selected != bottom && selected != top ||
            !TryReadConsumedWallCap(body, wallId, bottom, surface.CreateIsoCurveAtV(domain.V.Min), reach, out var bottomCap,
                allowDiscCapClockRoundoff, boundAffineCapRoundoff) ||
            !TryReadConsumedWallCap(body, wallId, top, surface.CreateIsoCurveAtV(domain.V.Max), reach, out var topCap,
                allowDiscCapClockRoundoff, boundAffineCapRoundoff) ||
            bottomCap.Id == topCap.Id || bottomCap.Vertex == topCap.Vertex)
            return false;

        var axial = body.GetEdge(seam);
        var uses = body.GetRadialEdgeUses(seam);
        if (uses is not [var aUse, var bUse] || aUse.Face != wallId || bUse.Face != wallId || aUse.IsUpper == bUse.IsUpper ||
            axial.MassAttribute is not null || axial.RayTraversalIsReversed ||
            BrepCurveGeometry.ReadExactAffineSpline(axial.Curve, axial.Interval) is not
                { Degree: 1, ControlPoints: [var start, var end] } axialLine ||
            !axialLine.Weights.IsEmpty && axialLine.Weights[0] != axialLine.Weights[1] ||
            axial.StartVertex != (axial.EndVertex == topCap.Vertex ? bottomCap.Vertex : topCap.Vertex) ||
            axial.EndVertex != (axial.StartVertex == bottomCap.Vertex ? topCap.Vertex : bottomCap.Vertex) ||
            !ConsumedWallPointsAgree(start, body.GetVertex(axial.StartVertex!.Value).Point, reach) ||
            !ConsumedWallPointsAgree(end, body.GetVertex(axial.EndVertex!.Value).Point, reach))
            return false;

        wall = new(wallId, face, loopId, seam, label, domain);
        lower = bottomCap;
        upper = topCap;
        return true;
    }

    private static bool TryReadConsumedWallCap(Brep body, BrepFaceId wall, BrepEdgeId rim, BSplineCurve iso, double reach,
        [NotNullWhen(true)] out ConsumedWallCap? cap, bool allowDiscCapClockRoundoff, bool boundAffineCapRoundoff)
    {
        cap = null;
        var edge = body.GetEdge(rim);
        var uses = body.GetRadialEdgeUses(rim);
        if (edge is not { StartVertex: { } vertex, MassAttribute: null, RayTraversalIsReversed: false } ||
            edge.EndVertex != vertex || body.GetVertex(vertex).MassAttribute is not null ||
            uses is not [var first, var second] || first.Face == second.Face || first.IsUpper == second.IsUpper ||
            first.Face != wall && second.Face != wall ||
            !HasSameConsumedWallRim(BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval), iso, reach) ||
            !ConsumedWallPointsAgree(iso.ControlPoints[0], body.GetVertex(vertex).Point, reach))
            return false;

        var id = first.Face == wall ? second.Face : first.Face;
        var face = body.GetFace(id);
        if (face is not { SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null,
                ScrewSweepDefinition: null, Loops: [var loopId], Surface: { DegreeU: 1, DegreeV: 1,
                    ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true } } ||
            !AffineSurfaceChart.TryCreate(face.Surface, out var chart) ||
            body.GetLoop(loopId) is not { Vertex: null, TrimCount: 1 } loop ||
            loop.GetTrim(0) is not { Edge: { } edgeId, SingularVertex: null } trim || edgeId != rim ||
            !edge.Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
            return false;
        var guide = BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, edge.Interval);
        if (guide is null || guide.Degree != iso.Degree || !guide.Weights.SequenceEqual(iso.Weights))
            return false;
        var controlReach = reach;
        if (!guide.Knots.SequenceEqual(iso.Knots) &&
            (!allowDiscCapClockRoundoff || !TryBoundDiscCapClock(guide, iso, edge.Interval, reach, out controlReach)))
            return false;
        var storedGuide = allowDiscCapClockRoundoff ? trim.ParameterCurve as HomogeneousBSplineCurve2d : null;
        if (storedGuide is not null && storedGuide.ControlPoints.Length != guide.ControlPoints.Length)
            return false;
        if (boundAffineCapRoundoff && face.Plane is null)
        {
            if (!BoundChamferApexAffineCap(face.Surface, guide, storedGuide, iso, controlReach))
                return false;
            cap = new(id, face, loopId, rim, vertex, trim, chart);
            return true;
        }
        for (var index = 0; index < guide.ControlPoints.Length; index++)
        {
            var uv = guide.ControlPoints[index];
            if (uv.Z != 0 || !chart.U.Contains(uv.X, reach) || !chart.V.Contains(uv.Y, reach))
                return false;
            var target = iso.ControlPoints[index];
            var agrees = storedGuide is not null && face.Plane is { } plane
                ? (EncloseDiscCapLift(plane, storedGuide.ControlPoints[index]) - new RoundedVector3d(target)).ScaledLength().High <= controlReach
                : ConsumedWallPointsAgree(((ISurface3d?)face.Plane ?? face.Surface).Evaluate(uv.X, uv.Y), target, controlReach);
            if (!agrees)
                return false;
        }
        cap = new(id, face, loopId, rim, vertex, trim, chart);
        return true;
    }

    private static bool TryResolveConsumedWall(ConsumedCylinderWall wall, ConsumedWallCap lower, ConsumedWallCap upper,
        double radius, double reach, out ParameterInterval stations, out bool atHeight)
    {
        stations = default;
        atHeight = false;
        var frame = wall.Label.Frame;
        var axis = frame.ZAxis;
        if (!TryReadConsumedCapOrigin(lower.Face, axis, out var lowerOrigin) ||
            !TryReadConsumedCapOrigin(upper.Face, axis, out var upperOrigin))
            return false;

        // Both complete caps are perpendicular to the wall axis. Use exact coordinate differences
        // when the orientation allows them, including for the height equality that retains the far rim.
        var coordinate = axis switch
        {
            { X: 1 or -1, Y: 0, Z: 0 } => 0,
            { X: 0, Y: 1 or -1, Z: 0 } => 1,
            { X: 0, Y: 0, Z: 1 or -1 } => 2,
            _ => -1,
        };
        if (coordinate >= 0)
        {
            var origin = Coordinate(frame.Origin);
            var sign = axis.X + axis.Y + axis.Z;
            var low = FloatingPointExpansion.AddWithResidual(Coordinate(lowerOrigin), -origin);
            var high = FloatingPointExpansion.AddWithResidual(Coordinate(upperOrigin), -origin);
            if (low.Residual == 0 && high.Residual == 0)
            {
                var lo = sign * low.Sum;
                var hi = sign * high.Sum;
                var height = FloatingPointExpansion.AddWithResidual(hi, -lo);
                if (height.Residual == 0)
                {
                    if (!(height.Sum > 32 * reach && radius >= height.Sum) ||
                        ((Interval)lo).TightSubtract(wall.Domain.V.Min).Magnitude > reach ||
                        ((Interval)hi).TightSubtract(wall.Domain.V.Max).Magnitude > reach)
                        return false;
                    stations = new(lo, hi);
                    atHeight = radius == height.Sum;
                    return true;
                }
            }
        }

        // The cap is a constant station across its entire support. Bound the actual signed
        // separation before admitting overflow, then use those stations to locate the clip.
        var axisNet = new RoundedVector3d(axis);
        var axisSquare = axisNet.Dot(axisNet);
        var sourceOrigin = new RoundedVector3d(frame.Origin);
        var lowerStation = (new RoundedVector3d(lowerOrigin) - sourceOrigin).Dot(axisNet).TightDivide(axisSquare);
        var upperStation = (new RoundedVector3d(upperOrigin) - sourceOrigin).Dot(axisNet).TightDivide(axisSquare);
        var span = upperStation.TightSubtract(lowerStation);
        if (!(span.Low > 32 * reach && radius > span.High) ||
            lowerStation.TightSubtract(wall.Domain.V.Min).Magnitude > reach ||
            upperStation.TightSubtract(wall.Domain.V.Max).Magnitude > reach)
            return false;
        stations = new(double.Lerp(lowerStation.Low, lowerStation.High, .5),
            double.Lerp(upperStation.Low, upperStation.High, .5));
        return radius > stations.Length;

        double Coordinate(Point3d point) => coordinate switch
        {
            0 => point.X,
            1 => point.Y,
            _ => point.Z,
        };
    }

    private static bool TryReadConsumedCapOrigin(BrepFace cap, Vector3d axis, out Point3d origin)
    {
        if (cap.Plane is { } plane)
        {
            origin = plane.Origin;
            return FloatingPointExpansion.TryDot(plane.AxisU, axis, out var u) && FloatingPointExpansion.IsZero(u) &&
                FloatingPointExpansion.TryDot(plane.AxisV, axis, out var v) && FloatingPointExpansion.IsZero(v);
        }

        // The admitted bilinear patch is unweighted. Every control must have the same exact
        // axial coordinate, so its complete affine parameterization lies in a perpendicular plane.
        var points = cap.Surface.ControlPoints;
        origin = points[0];
        if (!FloatingPointExpansion.TryDot(origin.OffsetFrom(default), axis, out var station))
            return false;
        foreach (var point in points[1..])
            if (!FloatingPointExpansion.TryDot(point.OffsetFrom(default), axis, out var other) ||
                !FloatingPointExpansion.IsZero(FloatingPointExpansion.Subtract(other, station)))
                return false;
        return true;
    }

    private static bool HasConsumedWallClock(ReadOnlySpan<double> knots, ParameterInterval range)
    {
        if (knots is not [var low, var a, var b, var q, var qq, var m, var mm, var t, var tt, var c, var d, var high] ||
            low != range.Min || high != range.Max || a != low || b != low || c != high || d != high ||
            q != qq || m != mm || t != tt || !(low < q && q < m && m < t && t < high))
            return false;
        var allowance = 8 * (Math.BitIncrement(range.Length) - range.Length);
        return Math.Abs(q - range.Evaluate(.25)) <= allowance &&
            Math.Abs(m - range.Evaluate(.5)) <= allowance && Math.Abs(t - range.Evaluate(.75)) <= allowance;
    }

    private static bool HasSameConsumedWallRim(BSplineCurve? held, BSplineCurve iso, double reach)
    {
        if (held is not { Degree: 2 } || !held.Knots.SequenceEqual(iso.Knots) || !held.Weights.SequenceEqual(iso.Weights))
            return false;
        for (var index = 0; index < iso.ControlPoints.Length; index++)
            if (!ConsumedWallPointsAgree(held.ControlPoints[index], iso.ControlPoints[index], reach))
                return false;
        return true;
    }

    private static bool ConsumedWallPointsAgree(Point3d a, Point3d b, double reach) =>
        (new RoundedVector3d(a) - new RoundedVector3d(b)).ScaledLength().High <= reach;

    private sealed record ConsumedCylinderWall(BrepFaceId Id, BrepFace Face, BrepLoopId Loop, BrepEdgeId Seam,
        CylinderFaceLabel Label, Bounds2d Domain);

    private sealed record ConsumedWallCap(BrepFaceId Id, BrepFace Face, BrepLoopId Loop, BrepEdgeId Rim,
        BrepVertexId Vertex, BrepTrim Trim, AffineSurfaceChart Chart);
}
