namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private double? CertifyPrismWall(BrepFace wall, Frame3d frame, double lower, double upper,
        Dictionary<BrepEdgeId, PlanarProfileSegment[]> top, Dictionary<BrepEdgeId, PlanarProfileSegment[]> bottom,
        PlanarProfileEdgeReader reader, double tolerance, ref int controls, ref int pairWork)
    {
        var height = upper - lower;
        var spanTolerance = 8 * tolerance;
        if (GetPrismFaceHeights(wall, frame) is not { } heights ||
            !CoversPrismLevels(heights.Min, heights.Max, lower, upper, spanTolerance))
            return null;

        double variation;
        Frame3d? wallPlane = null;
        var wallPlaneError = 0d;
        var supports = new List<PrismWallTrace>(2);
        if (TryGetPrismPlane(wall, out var plane, out var resolution))
        {
            wallPlane = plane;
            wallPlaneError = resolution;
            var n = plane.ZAxis;
            var d = frame.ZAxis;
            var roundoff = 1024 * PrismRoundoff * (1 + Math.Abs(n.X * d.X) + Math.Abs(n.Y * d.Y) + Math.Abs(n.Z * d.Z));
            variation = 2 * height * (Math.Abs(n.Dot(d)) + roundoff) + 2 * resolution;
        }
        else
        {
            var surface = wall.Surface;
            var count = surface.ControlPoints.Length;
            if (count > 16_384 || !ChargePrismWork(ref controls, 4L * count))
                return null;
            foreach (var axialU in new[] { false, true })
            {
                if (ReadPrismWallTrace(wall, frame, lower, upper, tolerance, axialU, reader) is { } trace)
                    supports.Add(trace);
            }
            if (supports.Count == 0)
                return null;
            variation = supports.Min(trace => trace.Variation);
        }
        if (!(variation <= spanTolerance))
            return null;

        var upperEdges = 0;
        var lowerEdges = 0;
        var corridor = tolerance * 16 + variation;
        foreach (var loop in wall.Loops)
        foreach (var use in GetLoop(loop).Edges)
        {
            var edge = GetEdge(use.Edge);
            if (GetPrismEndpoints(edge) is not { } points)
                return null;
            var onTop = top.TryGetValue(use.Edge, out var cap);
            if (onTop || bottom.TryGetValue(use.Edge, out cap))
            {
                var matched = false;
                if (wallPlane is { } planar)
                {
                    matched = cap!.All(segment => segment is ProfileLine &&
                        OnWallPlane(segment.Start, points.Start) && OnWallPlane(segment.End, points.Start));

                    bool OnWallPlane(Point2d q, Point3d anchor)
                    {
                        var point = frame.ToWorld(new Point3d(q.X, q.Y, frame.ToLocal(anchor).Z));
                        var bound = wallPlaneError + 1024 * PrismRoundoff * (1 + Length(point) + Length(planar.Origin));
                        return Math.Abs(point.OffsetFrom(planar.Origin).Dot(planar.ZAxis)) + bound <= spanTolerance;
                    }
                }
                else
                {
                    foreach (var support in supports)
                    {
                        if (support.Variation > spanTolerance)
                            continue;
                        if (support.Circle is { } circle && cap!.All(segment => segment is ProfileArc arc &&
                            arc.Center.DistanceTo(circle.Center) + Math.Abs(arc.Radius - circle.Radius) <= spanTolerance))
                        {
                            matched = true;
                            break;
                        }
                        if (MatchPrismSegments(cap, support.Segments, spanTolerance, ref pairWork) == true)
                        {
                            matched = true;
                            break;
                        }
                    }
                }
                if (!matched)
                    return null;
                if (onTop)
                    upperEdges++;
                else
                    lowerEdges++;
            }
            else if (!IsPrismRail(edge, points, frame.ZAxis, height, tolerance, corridor))
                return null;
        }
        return upperEdges > 0 && upperEdges == lowerEdges ? variation : null;
    }

    private static PrismWallTrace? ReadPrismWallTrace(BrepFace wall, Frame3d frame, double lower, double upper,
        double tolerance, bool axialU, PlanarProfileEdgeReader reader)
    {
        var net = wall.Surface;
        if (axialU ? net.DegreeU != 1 || net.ControlPointCountU != 2 : net.DegreeV != 1 || net.ControlPointCountV != 2)
            return null;
        var count = axialU ? net.ControlPointCountV : net.ControlPointCountU;
        var knots = axialU ? net.KnotsV : net.KnotsU;
        var degree = axialU ? net.DegreeV : net.DegreeU;
        var sweepKnots = axialU ? net.KnotsU : net.KnotsV;
        if (count is < 2 or > 4096 || knots.Length > 8192 ||
            sweepKnots[0] != sweepKnots[1] || sweepKnots[2] != sweepKnots[3] || !(sweepKnots[1] < sweepKnots[2]))
            return null;
        var scale = 1d;
        if (!net.Weights.IsEmpty)
        {
            scale = 0;
            foreach (var w in net.Weights)
                scale = Math.Max(scale, w);
        }
        var direction = frame.ZAxis;
        var local = new Point3d[count];
        var weights = new double[count];
        var minimumWeight = 1d;
        var magnitude = 1d;
        var transverse = 0d;
        var weightRankError = 0d;
        var firstWeights = (Start: WeightAt(0), End: WeightAt(axialU ? count : 1));
        var increasing = false;
        var spanTolerance = 8 * tolerance;
        for (var i = 0; i < count; i++)
        {
            var aIndex = axialU ? i : 2 * i;
            var bIndex = aIndex + (axialU ? count : 1);
            var a = net.ControlPoints[aIndex];
            var b = net.ControlPoints[bIndex];
            var aLocal = frame.ToLocal(a);
            var bLocal = frame.ToLocal(b);
            if (!CoversPrismLevels(aLocal.Z, bLocal.Z, lower, upper, spanTolerance) ||
                i != 0 && increasing != (bLocal.Z > aLocal.Z))
                return null;
            increasing = bLocal.Z > aLocal.Z;
            var aw = WeightAt(aIndex);
            var bw = WeightAt(bIndex);
            magnitude = Math.Max(magnitude, Math.Max(Length(a), Length(b)));
            transverse = Math.Max(transverse, b.OffsetFrom(a).Cross(direction).Length);
            minimumWeight = Math.Min(minimumWeight, Math.Min(aw, bw));
            weightRankError = Math.Max(weightRankError, Math.Abs(bw * firstWeights.Start - aw * firstWeights.End));
            local[i] = frame.ToWorld(new Point3d(aLocal.X, aLocal.Y, lower));
            weights[i] = aw;
        }
        if (!(minimumWeight >= 1e-6))
            return null;
        var leastSquared = minimumWeight * minimumWeight;
        var variation = 2 * transverse + (8 * magnitude * weightRankError + 2048 * PrismRoundoff * magnitude) / leastSquared;
        if (!(variation <= spanTolerance))
            return null;

        var generator = BSplineCurve.CreateUnclamped(degree, local, knots, weights);
        var domain = new ParameterInterval(generator.DomainStart, generator.DomainEnd);
        ICurve3d? circleProposal = wall.SurfaceLabel is CylinderFaceLabel { Radius: > 0 } cylinder
            ? new Circle3d(cylinder.Frame, cylinder.Radius) : null;
        var edge = new BrepEdge(generator, domain, null, null) { CurveLabel = circleProposal };
        PlanarProfileSegment[] segments;
        try
        {
            segments = reader.Read(edge, false, generator.Evaluate(domain.Min), generator.Evaluate(domain.Max), tolerance,
                splitFreeFormSpans: false);
        }
        catch (NotSupportedException)
        {
            return null;
        }
        if (segments.Any(segment => segment is not (ProfileLine or ProfileArc)))
            return null;
        return new(segments, variation, PrismCircle(segments, spanTolerance));

        double WeightAt(int index) => net.Weights.IsEmpty ? 1 : net.Weights[index] / scale;
    }

    private static bool CoversPrismLevels(double a, double b, double lower, double upper, double tolerance) =>
        double.IsFinite(a) && double.IsFinite(b) && Math.Min(a, b) <= lower + tolerance && Math.Max(a, b) >= upper - tolerance;

    private static bool IsPrismRail(BrepEdge edge, (Point3d Start, Point3d End) points, Vector3d direction,
        double height, double tolerance, double corridor)
    {
        // Linear edges in the managed topology can also be stored as two-control rational splines.
        if (edge.Curve is not (Line3d or LineSegment3d) &&
            (edge.Curve is not BSplineCurve { Degree: 1 } spline || spline.ControlPoints.Length != 2))
            return false;
        var a = edge.Curve.Evaluate(edge.Interval.Min);
        var b = edge.Curve.Evaluate(edge.Interval.Max);
        var delta = b.OffsetFrom(a);
        return a.OffsetFrom(points.Start).Length <= tolerance && b.OffsetFrom(points.End).Length <= tolerance &&
            delta.Cross(direction).Length <= corridor && Math.Abs(delta.Dot(direction)) >= height - 8 * tolerance;
    }

    private sealed record PrismWallTrace(PlanarProfileSegment[] Segments, double Variation, (Point2d Center, double Radius)? Circle);
}
