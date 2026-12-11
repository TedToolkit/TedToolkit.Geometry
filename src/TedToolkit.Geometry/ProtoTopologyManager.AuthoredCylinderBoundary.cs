// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the region-boundary spatial curve and self-classification in topology/face/p3.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private static PreparedFaceIntersection? TryPrepareAuthoredCylinderBoundary(FacePairOperand source, FacePairOperand target,
        BrepEdgeId id, CoincidentSplineTrimPair transfer, bool reverse, CancellationToken token)
    {
        if (source.Face.SurfaceLabel is not CylinderFaceLabel || target.Face.SurfaceLabel is not CylinderFaceLabel ||
            source.Body == target.Body && source.Id == target.Id ||
            source.Face.Loops.Length != 1 || target.Face.Loops.Length != 1 || source.Body.IsFaceOnBothSidesOfEdge(source.Id, id))
            return null;
        var edge = source.Body.GetEdge(id);
        var range = edge.Interval;
        if (edge.Curve is not BSplineCurve spatial || spatial.Degree != 3 || edge.StartVertex is null || edge.EndVertex is null ||
            edge.StartVertex == edge.EndVertex || !range.HasSameBounds(transfer.Source.DomainStart, transfer.Source.DomainEnd) ||
            !range.HasSameBounds(transfer.Target.DomainStart, transfer.Target.DomainEnd) || !range.HasSameBounds(spatial.DomainStart, spatial.DomainEnd))
            return null;
        var guide = edge.RayTraversalIsReversed ? spatial.Reverse() : spatial;
        if (!HasMonotoneCylinderCoordinate(guide))
            return null;
        var zone = Math.Max(source.Face.Tolerance > 0 ? source.Face.Tolerance : source.Body.Tolerance,
            target.Face.Tolerance > 0 ? target.Face.Tolerance : target.Body.Tolerance);
        if (!(zone > 0 && double.IsFinite(zone)) ||
            !Fits(transfer.Source, source.Face.Surface) || !Fits(transfer.Target, target.Face.Surface))
            return null;
        var boundaries = new List<(Bounds3d Bounds, double Tolerance)>();
        if (!ReadCylinderBoundaries(source, id, boundaries) || !ReadCylinderBoundaries(target, null, boundaries))
            return null;
        var own = source.Trace(transfer.Source);
        var peer = target.Trace(transfer.Target);
        PreparedFaceIntersection section;
        try
        {
            section = PrepareFaceIntersection(guide, reverse ? peer : own, reverse ? own : peer, zone, token, refineTangencies: false);
        }
        catch (ArithmeticException)
        {
            // The authored foot must also register on every classified edge or vertex.
            return null;
        }
        var original = section.Pieces;
        if (original.Count < 2 || original[0].Interval.Min != range.Min || original[^1].Interval.Max != range.Max ||
            original.Any(piece => !IsOnHeldEdge(piece.Sources)))
            return null;
        var starts = original.Select(piece => piece.Interval.Min).ToHashSet();
        for (var i = guide.Degree + 1; i < guide.ControlPoints.Length; i++)
        {
            var knot = guide.Knots[i];
            if (!starts.Contains(knot) || guide.Knots[i - guide.Degree] == knot)
                return null;
        }
        var pieces = new List<PreparedFaceEdge> { original[0] };
        var contacts = new Dictionary<FaceIntersectionStation, PreparedFaceContact>(section.Contacts);
        for (var i = 1; i < original.Count; i++)
        {
            token.ThrowIfCancellationRequested();
            var left = original[i - 1];
            var right = original[i];
            if (left.End != right.Start)
                return null;
            var joint = left.End;
            // The two half-intervals overlap at the station. Their certified spatial hull
            // must avoid every other edge and every vertex of both faces, including the
            // ends of the held edge. Retain seams, contact stations and all spatial knots.
            var neighborhood = new ParameterInterval(left.Interval.Midpoint, right.Interval.Midpoint);
            if (guide.Knots.BinarySearch(joint.Parameter) >= 0 || transfer.Source.Knots.BinarySearch(joint.Parameter) < 0 ||
                !IsOnHeldEdge(section.Contacts[joint].Sources) || !guide.TryGetCertifiedPieceBounds(neighborhood, out var hull) ||
                boundaries.Any(other => !hull.IsDisjointFrom(other.Bounds, other.Tolerance)))
            {
                pieces.Add(right);
                continue;
            }
            var run = pieces[^1];
            pieces[^1] = run with { Interval = new(run.Interval.Min, right.Interval.Max), End = right.End };
            contacts.Remove(joint);
        }
        return section with { Contacts = contacts, Pieces = pieces };

        bool Fits(BSplineCurve uv, BSplineSurface surface) =>
            guide.TryBoundLiftGap(uv, surface, out var bound, range, zone / 8, zone, token) && bound <= zone;

        bool IsOnHeldEdge(ProtoEdgeSources sources)
        {
            var held = reverse ? sources.Second : sources.First;
            var other = reverse ? sources.First : sources.Second;
            return held.Witness.Edge == id && held.Witness.Vertex is null && !held.RunsAlongSeam &&
                other.IsOnFace && !other.RunsAlongSeam;
        }

        bool ReadCylinderBoundaries(FacePairOperand operand, BrepEdgeId? held, List<(Bounds3d, double)> obstacles)
        {
            var loop = operand.Body.GetLoop(operand.Face.Loops[0]);
            if (loop.Vertex.HasValue || loop.TrimCount != 4 || loop.Edges.Length != 4)
                return false;
            var seen = new HashSet<BrepEdgeId>();
            foreach (var use in loop.Edges)
            {
                token.ThrowIfCancellationRequested();
                if (!seen.Add(use.Edge))
                    return false;
                var boundary = operand.Body.GetEdge(use.Edge);
                if (boundary.StartVertex is not { } a || boundary.EndVertex is not { } b || a == b)
                    return false;
                AddVertex(operand.Body.GetVertex(a));
                AddVertex(operand.Body.GetVertex(b));
                if (use.Edge == held)
                    continue;
                Bounds3d box;
                if (boundary.Curve is BSplineCurve c)
                {
                    if (!c.TryGetCertifiedPieceBounds(boundary.Interval, out box))
                        return false;
                }
                else if (boundary.Curve is Line3d line)
                {
                    var span = new RoundedInterval(boundary.Interval.Min, boundary.Interval.Max);
                    RoundedInterval Component(double origin, double dir) => ((RoundedInterval)origin).TightAdd(span.TightMultiply(dir));
                    var x = Component(line.Origin.X, line.Direction.X);
                    var y = Component(line.Origin.Y, line.Direction.Y);
                    var z = Component(line.Origin.Z, line.Direction.Z);
                    if (!x.IsFinite || !y.IsFinite || !z.IsFinite)
                        return false;
                    box = new(x.Low, y.Low, z.Low, x.High, y.High, z.High);
                }
                else
                    return false;
                obstacles.Add((box, Clearance(boundary.Tolerance)));
            }
            return true;

            void AddVertex(BrepVertex vertex) => obstacles.Add((new Bounds3d(vertex.Point, vertex.Point), Clearance(vertex.Tolerance)));
            double Clearance(double incident) => Math.BitIncrement(4 * Math.Max(zone, Math.Max(edge.Tolerance, incident)));
        }
    }

    // A strictly monotone coordinate of a positive, equal-weight control polygon rules
    // out a second parameter of the spatial edge at an interior trim station.
    private static bool HasMonotoneCylinderCoordinate(BSplineCurve curve)
    {
        var weights = curve.Weights;
        for (var i = 0; i < weights.Length; i++)
            if (!(weights[0] > 0) || weights[i] != weights[0])
                return false;
        var points = curve.ControlPoints;
        for (var axis = 0; axis < 3; axis++)
        {
            double Coordinate(Point3d p) => axis == 0 ? p.X : axis == 1 ? p.Y : p.Z;
            var sign = Coordinate(points[^1]).CompareTo(Coordinate(points[0]));
            if (sign == 0)
                continue;
            var i = 1;
            while (i < points.Length && Coordinate(points[i]).CompareTo(Coordinate(points[i - 1])) == sign)
                i++;
            if (i == points.Length)
                return true;
        }
        return false;
    }
}
