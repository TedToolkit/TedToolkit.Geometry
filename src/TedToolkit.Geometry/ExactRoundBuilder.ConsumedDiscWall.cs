// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the whole coincident rail connection in fillet_geom/p1.rs to SolidCore #854.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundConsumedDiscWall(Brep body, BrepEdgeRound first, BrepEdgeRound second, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId lowerFace, out BrepFaceId upperFace)
    {
        rounded = null;
        lowerFace = default;
        upperFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        var radius = first.Radius;
        if (!(radius > 32 * tolerance && double.IsFinite(radius + radius)) || radius != second.Radius ||
            first.Edge == second.Edge ||
            body is not { Faces.Length: 3, Loops.Length: 3, Edges.Length: 3, Vertices.Length: 2, Shells.Length: 2 } ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            var reach = Math.Min(tolerance / 8, 1e-9);
            if (!TryReadConsumedCylinder(body, first.Edge, reach, out var wall, out var lower, out var upper,
                    allowDiscCapClockRoundoff: true) ||
                second.Edge != (first.Edge == lower.Rim ? upper.Rim : lower.Rim) ||
                !TryResolveConsumedDiscStations(body, wall, lower, upper, radius + radius, reach, out var stations) ||
                !(wall.Label.Radius - radius > radius) ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !body.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return false;

            var station = FloatingPointExpansion.AddWithResidual(stations.Min, radius);
            var setback = FloatingPointExpansion.AddWithResidual(wall.Label.Radius, -radius);
            if (station.Residual != 0 || setback.Residual != 0)
                return false;
            var major = setback.Sum;
            var axis = wall.Label.Frame.ZAxis;
            var frame = wall.Label.Frame.Translate(axis.Scale(station.Sum));
            var lowLabel = new TorusFaceLabel(frame, major, radius, -Math.PI / 2);
            var highLabel = new TorusFaceLabel(frame, major, radius, 0);
            if (!TryBuildDiscQuarter(lowLabel, wall, out var low) || !TryBuildDiscQuarter(highLabel, wall, out var high) ||
                !TryAssembleConsumedDisc(body, wall, lower, upper, low, high, lowLabel, highLabel, stations, reach,
                    cancellationToken, out rounded))
                return false;

            lowerFace = wall.Id;
            upperFace = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryBoundDiscCapClock(BSplineCurve trim, BSplineCurve wall, ParameterInterval clock, double reach,
        out double controlReach)
    {
        controlReach = 0;
        if (trim.Knots.Length != wall.Knots.Length ||
            !clock.HasSameBounds(trim.DomainStart, trim.DomainEnd) || !clock.HasSameBounds(wall.DomainStart, wall.DomainEnd))
            return false;
        var shift = 0d;
        for (var i = 1; i < wall.Knots.Length; i++)
        {
            if ((trim.Knots[i] == trim.Knots[i - 1]) != (wall.Knots[i] == wall.Knots[i - 1]))
                return false;
            shift = Math.Max(shift, ((RoundedInterval)trim.Knots[i]).TightSubtract(wall.Knots[i]).Magnitude);
        }
        // Matching Bézier break multiplicities let corresponding normalized spans share the
        // positive weights. Their parameter map moves by at most the largest knot shift.
        if (!wall.TryGetDerivativeBounds(clock, out var speed, out _))
            return false;
        controlReach = ((RoundedInterval)reach).TightSubtract(((RoundedInterval)shift).TightMultiply(speed)).Low;
        return controlReach > 0;
    }

    private static bool TryResolveConsumedDiscStations(Brep body, ConsumedCylinderWall wall, ConsumedWallCap lower,
        ConsumedWallCap upper, double width, double reach, out ParameterInterval stations)
    {
        stations = wall.Domain.V;
        var height = FloatingPointExpansion.AddWithResidual(stations.Max, -stations.Min);
        if (height.Residual != 0 || height.Sum != width || !(width > 32 * reach))
            return false;
        var frame = wall.Label.Frame;
        var axis = frame.ZAxis;
        var coordinate = axis switch
        {
            { X: 1 or -1, Y: 0, Z: 0 } => 0,
            { X: 0, Y: 1 or -1, Z: 0 } => 1,
            { X: 0, Y: 0, Z: 1 or -1 } => 2,
            _ => -1,
        };
        return coordinate >= 0 && HasStation(lower, stations.Min) && HasStation(upper, stations.Max);

        bool HasStation(ConsumedWallCap cap, double station)
        {
            if (body.GetEdge(cap.Rim).CurveLabel is not Circle3d circle || circle.Radius != wall.Label.Radius ||
                circle.Frame.ZAxis != axis && circle.Frame.ZAxis != axis.Scale(-1) ||
                !IsExactStation(circle.Center, station) ||
                !ConsumedWallPointsAgree(circle.Center, frame.Origin.Along(axis, station), reach))
                return false;
            if (TryReadConsumedCapOrigin(cap.Face, axis, out var capOrigin) && IsExactStation(capOrigin, station))
                return true;
            if (cap.Face.Plane is not { } plane ||
                cap.Trim.ParameterCurve is not HomogeneousBSplineCurve2d guide)
                return false;

            // A planar disk lies inside its boundary's convex control hull. The axial departure
            // is affine on that disk, so the full positive trim net bounds the retained lap.
            var center = new RoundedVector3d(circle.Center);
            var direction = new RoundedVector3d(axis);
            foreach (var control in guide.ControlPoints)
                if (!(control.Weight > 0) ||
                    !((EncloseDiscCapLift(plane, control) - center).Dot(direction).Magnitude <= reach))
                    return false;
            return true;
        }

        bool IsExactStation(Point3d point, double station)
        {
            var difference = FloatingPointExpansion.AddWithResidual(AxisCoordinate(point), -AxisCoordinate(frame.Origin));
            return difference.Residual == 0 && difference.Sum * (axis.X + axis.Y + axis.Z) == station;
        }

        double AxisCoordinate(Point3d point) => coordinate switch
        {
            0 => point.X,
            1 => point.Y,
            _ => point.Z,
        };
    }

    private static RoundedVector3d EncloseDiscCapLift(PlanarSurface3d plane, HomogeneousPoint2d control)
    {
        var u = ((RoundedInterval)control.Numerator.X).TightDivide(control.Weight);
        var v = ((RoundedInterval)control.Numerator.Y).TightDivide(control.Weight);
        return new RoundedVector3d(plane.Origin) + new RoundedVector3d(plane.AxisU) * u + new RoundedVector3d(plane.AxisV) * v;
    }

    private static bool TryBuildDiscQuarter(TorusFaceLabel label, ConsumedCylinderWall wall,
        [NotNullWhen(true)] out BSplineSurface? quarter)
    {
        quarter = null;
        var form = SurfaceSplineForm.CreateOnOwnArcs(label, new(0, 0, Math.Tau, Math.PI / 2)).Spline;
        if (form is not { DegreeU: 2, DegreeV: 2, ControlPointCountU: 9, ControlPointCountV: 3 })
            return false;
        var surface = new BSplineSurface(form.DegreeU, form.DegreeV, form.ControlPoints,
            wall.Face.Surface.KnotsU, form.KnotsV, form.Weights);
        if (!surface.LiesOnAnalyticSupport(new ToroidalSurface3d(label.Frame, label.MajorRadius, label.MinorRadius)))
            return false;
        quarter = surface;
        return true;
    }

    private static bool TryAssembleConsumedDisc(Brep body, ConsumedCylinderWall wall, ConsumedWallCap lower, ConsumedWallCap upper,
        BSplineSurface low, BSplineSurface high, TorusFaceLabel lowLabel, TorusFaceLabel highLabel, ParameterInterval stations,
        double reach, CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var lowV = low.ActiveSurfaceBounds.V;
        var highV = high.ActiveSurfaceBounds.V;
        var shared = low.CreateIsoCurveAtV(lowV.Max);
        var other = high.CreateIsoCurveAtV(highV.Min);
        // Both quarters share the original ring clock and the same equator coefficients.
        if (!shared.Knots.SequenceEqual(other.Knots) || !shared.Weights.SequenceEqual(other.Weights) ||
            !shared.ControlPoints.SequenceEqual(other.ControlPoints))
            return false;

        var equator = new BrepEdgeId(body.Edges.Length);
        var highSeam = new BrepEdgeId(equator.Index + 1);
        var highFace = new BrepFaceId(body.Faces.Length);
        var highLoop = new BrepLoopId(body.Loops.Length);
        var middle = new BrepVertexId(body.Vertices.Length);
        BrepVertex[] vertices = [.. body.Vertices, new(shared.ControlPoints[0]) { Tolerance = body.Tolerance }];
        var edges = new BrepEdge[body.Edges.Length + 2];
        body.Edges.CopyTo(edges);
        var u = wall.Domain.U;
        var seam = body.GetEdge(wall.Seam);
        var rising = seam.StartVertex == lower.Vertex;
        var seamMid = seam.Interval.Midpoint;
        if (!(seam.Interval.Min < seamMid && seamMid < seam.Interval.Max))
            return false;
        var a = new ParameterInterval(seam.Interval.Min, seamMid);
        var b = new ParameterInterval(seamMid, seam.Interval.Max);
        edges[wall.Seam.Index] = MakeSeam(low, rising ? a : b, lower.Vertex, middle);
        edges[highSeam.Index] = MakeSeam(high, rising ? b : a, middle, upper.Vertex);
        edges[equator.Index] = new(shared, u, middle, middle)
        {
            CurveLabel = new Circle3d(lowLabel.Frame, wall.Label.Radius),
            Tolerance = Math.Min(body.GetEdge(lower.Rim).Tolerance, body.GetEdge(upper.Rim).Tolerance),
        };

        var loops = new BrepLoop[body.Loops.Length + 1];
        body.Loops.CopyTo(loops);
        if (!InstallCap(lower, low.CreateIsoCurveAtV(lowV.Min), stations.Min) ||
            !InstallCap(upper, high.CreateIsoCurveAtV(highV.Max), stations.Max) ||
            !TryMakeRoundLoop(lower.Rim, equator, wall.Seam, low, out var lowRoundLoop) ||
            !TryMakeRoundLoop(equator, upper.Rim, highSeam, high, out var highRoundLoop))
            return false;
        loops[wall.Loop.Index] = lowRoundLoop;
        loops[highLoop.Index] = highRoundLoop;

        BrepFace[] faces = [.. body.Faces, MakeFace(high, highLoop, highLabel)];
        faces[wall.Id.Index] = MakeFace(low, wall.Loop, lowLabel);
        var shells = Array.ConvertAll(body.Shells.ToArray(), shell =>
        {
            var prior = shell.Faces.ToArray().Single(use => use.Face == wall.Id);
            return new BrepShell(shell.Region, [.. shell.Faces, new(highFace, prior.IsReversed)]);
        });
        var result = new Brep(vertices, edges, loops, faces, shells, body.Regions.ToArray(), tolerance: body.Tolerance);
        if (!result.IsManifoldSolid || !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !result.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            return false;
        if (lower.Face.Plane is null && !result.TryBoundEdgeTrimGap(lower.Rim, reach, out _, cancellationToken) ||
            upper.Face.Plane is null && !result.TryBoundEdgeTrimGap(upper.Rim, reach, out _, cancellationToken))
            return false;
        rounded = result;
        return true;

        BrepEdge MakeSeam(BSplineSurface surface, ParameterInterval clock, BrepVertexId first, BrepVertexId last)
        {
            var curve = surface.CreateIsoCurveAtU(u.Min);
            if (!rising)
                curve = curve.Reverse();
            return new(curve.Reparameterize(clock), clock, rising ? first : last, rising ? last : first)
            {
                Tolerance = seam.Tolerance,
            };
        }

        bool InstallCap(ConsumedWallCap cap, BSplineCurve curve, double station)
        {
            var controls = new HomogeneousPoint2d[curve.ControlPoints.Length];
            for (var i = 0; i < controls.Length; i++)
            {
                var point = curve.ControlPoints[i];
                var uv = cap.Face.Plane?.GetParameters(point) ?? cap.Chart.ParametersOf(point);
                if (!cap.Chart.U.Contains(uv.X) || !cap.Chart.V.Contains(uv.Y) || !(curve.Weights[i] > 0))
                    return false;
                var weight = curve.Weights[i];
                controls[i] = new(new Vector2d(uv.X * weight, uv.Y * weight), weight);
                // Both curves use the same positive rational basis. Bound the difference
                // between actual stored cap lifts and the torus rim through every control.
                if (cap.Face.Plane is { } plane &&
                    !((EncloseDiscCapLift(plane, controls[i]) - new RoundedVector3d(point)).ScaledLength().High <= reach))
                    return false;
            }
            var previous = body.GetEdge(cap.Rim);
            edges[cap.Rim.Index] = previous with
            {
                Curve = curve,
                CurveLabel = new Circle3d(wall.Label.Frame.Translate(wall.Label.Frame.ZAxis.Scale(station)), lowLabel.MajorRadius),
            };
            loops[cap.Loop.Index] = new([cap.Trim with
            {
                ParameterCurve = new HomogeneousBSplineCurve2d(curve.Degree, controls, curve.Knots),
            }], vertex: null);
            vertices[cap.Vertex.Index] = vertices[cap.Vertex.Index] with { Point = curve.ControlPoints[0] };
            return true;
        }

        bool TryMakeRoundLoop(BrepEdgeId bottom, BrepEdgeId top, BrepEdgeId axial, BSplineSurface surface,
            [NotNullWhen(true)] out BrepLoop? roundLoop)
        {
            roundLoop = null;
            var v = surface.ActiveSurfaceBounds.V;
            var old = body.GetLoop(wall.Loop);
            var trims = new BrepTrim[old.TrimCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var trim = old.GetTrim(i);
                var source = trim.Edge!.Value;
                var target = source == wall.Seam ? axial : source == lower.Rim ? bottom : top;
                var from = trim.ParameterCurve.Evaluate(body.GetEdge(source).Interval.Min);
                var to = trim.ParameterCurve.Evaluate(body.GetEdge(source).Interval.Max, SplineKnotSide.Left);
                var a = new Point3d(from.X, from.Y == wall.Domain.V.Min ? v.Min : v.Max, 0);
                var b = new Point3d(to.X, to.Y == wall.Domain.V.Min ? v.Min : v.Max, 0);
                var edge = edges[target.Index];
                // These emitted affine UV trims are complete isoparametric sides, so their
                // exact lift has the isocurve's spline clock (or its reversal).
                var isSeam = source == wall.Seam;
                if (isSeam ? a.X != b.X || !Spans(a.Y, b.Y, v) : a.Y != b.Y || !Spans(a.X, b.X, u))
                    return false;
                var iso = isSeam ? surface.CreateIsoCurveAtU(a.X) : surface.CreateIsoCurveAtV(a.Y);
                var reverse = isSeam ? a.Y > b.Y : a.X > b.X;
                var expected = (reverse ? iso.Reverse() : iso).Reparameterize(edge.Interval);
                if (!CurveGapQueries.TryBoundAlignedSplineControls(edge.Curve, expected, out var gap) || gap > reach)
                    return false;
                trims[i] = trim with { Edge = target, ParameterCurve = BrepPrimitives.RingIsoTrim(a, b, edge.Interval) };
            }
            roundLoop = new(trims);
            return true;

            static bool Spans(double start, double end, ParameterInterval range) =>
                Math.Min(start, end) == range.Min && Math.Max(start, end) == range.Max;
        }

        BrepFace MakeFace(BSplineSurface surface, BrepLoopId loop, TorusFaceLabel label) =>
            new BrepFace(surface, [loop], wall.Face.FirstSideIsReversed,
                modeledDomain: surface.ActiveSurfaceBounds, surfaceLabel: label).WithTolerance(wall.Face.Tolerance);
    }
}
