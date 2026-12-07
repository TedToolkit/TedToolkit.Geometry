// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the convex boundary and support certificate in SolidCraft's crates/sketch/src/offset_topology.rs.

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private readonly record struct ConvexSupport(OffsetSpan Span, Vector2d FirstTangent, Vector2d LastTangent, int CenterIndex,
        double ArcStart, double Sweep)
    {
        public bool IsArc => CenterIndex >= 0;

        public bool ContainsAngle(double angle) => SketchAngles2d.Positive(angle - ArcStart) <= Sweep + 1e-12;

        public double MaxProjection(Vector2d normal)
        {
            var value = Math.Max(UnitAt(ArcStart).Dot(normal), UnitAt(ArcStart + Sweep).Dot(normal));
            return ContainsAngle(Angle(normal)) ? Math.Max(value, normal.Length) : value;
        }
    }

    internal static bool TryBuildConvexOffset(SketchSolveRequest2d request, ReadOnlySpan<SketchOffsetSource2d> sources,
        double distance, CancellationToken cancellationToken, out ConvexOffsetNode[] nodes)
    {
        cancellationToken.ThrowIfCancellationRequested();
        nodes = [];
        if (!(Math.Abs(distance) > ResidualTolerance && Math.Abs(distance) < MaximumCoordinate))
            throw new ArgumentOutOfRangeException(nameof(distance), "The signed convex offset distance is outside the sketch range.");
        var boundary = new ConvexSupport[sources.Length];
        for (var index = 0; index < sources.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var source = sources[index];
            if (!ContainsCurve(request, source.Curve))
                throw new ArgumentOutOfRangeException(nameof(request), "A convex offset source is missing.");
            var binding = OffsetGeometry.Binding(request, source.Curve);
            var a = Position(request.Points, binding.Start);
            var b = Position(request.Points, binding.End);
            var start = source.Forward ? a : b;
            var end = source.Forward ? b : a;
            var direction = end.OffsetFrom(start);
            if (direction.Length <= ResidualTolerance || !direction.TryUnitize(out var tangent))
                return false;

            if (binding.Center < 0)
            {
                boundary[index] = new(new(start, end), tangent, tangent, -1, 0, 0);
                continue;
            }

            var center = Position(request.Points, binding.Center);
            var radialA = a.OffsetFrom(center);
            var radialB = b.OffsetFrom(center);
            var radius = radialA.Length;
            var sweep = SketchArc2d.CounterclockwiseSweep(radialA, radialB);
            if (!(radius > ResidualTolerance && sweep > ResidualTolerance) || Math.Abs(radialB.Length - radius) > 1e-6 ||
                !radialA.TryUnitize(out var u) || !radialB.TryUnitize(out var v))
                return false;
            var first = SketchAngles2d.Perpendicular(source.Forward ? u : -v);
            var last = SketchAngles2d.Perpendicular(source.Forward ? v : -u);
            boundary[index] = new(new(start, end, center, radius, source.Forward), first, last, binding.Center, Angle(radialA), sweep);
        }

        var origin = boundary[0].Span.Start;
        var scale = 1d;
        foreach (var part in boundary)
            scale = Math.Max(scale, Math.Max(part.Span.Start.DistanceTo(origin), part.Span.End.DistanceTo(origin)));
        var pad = 1e-7 + 256 * (Math.BitIncrement(1) - 1) * scale;
        if (!(pad < 0.002))
            return false;

        var twiceArea = 0d;
        var turn = 0d;
        var lines = 0;
        for (var index = 0; index < boundary.Length; index++)
        {
            var part = boundary[index];
            var span = part.Span;
            var next = boundary[(index + 1) % boundary.Length];
            if (span.End.DistanceTo(next.Span.Start) > pad || part.LastTangent.Dot(next.FirstTangent) < 1 - 1e-8 ||
                Math.Abs(part.LastTangent.Cross(next.FirstTangent)) > 1e-6)
                return false;
            if (part.IsArc)
            {
                turn += part.Sweep;
                var sweep = span.Forward ? part.Sweep : -part.Sweep;
                twiceArea += span.Center.OffsetFrom(origin).Cross(span.Direction) + span.Radius * span.Radius * sweep;
            }
            else
            {
                lines++;
                twiceArea += span.Start.OffsetFrom(origin).Cross(span.End.OffsetFrom(origin));
            }
        }

        if (lines < 3 || Math.Abs(turn - Math.Tau) > 1e-6 || !(Math.Abs(twiceArea) > 2 * pad * scale))
            return false;
        var ccw = twiceArea > 0;
        var orientation = ccw ? 1d : -1d;
        var inset = distance * orientation;
        var candidates = new OffsetSpan[boundary.Length];
        var retired = new bool[boundary.Length];
        var active = new List<int>(boundary.Length);
        for (var index = 0; index < boundary.Length; index++)
        {
            var part = boundary[index];
            var span = part.Span;
            if (!part.IsArc)
            {
                var normal = SketchAngles2d.Perpendicular(part.FirstTangent);
                candidates[index] = new(new Line2d(span.Start, normal).Evaluate(distance), new Line2d(span.End, normal).Evaluate(distance));
            }
            else
            {
                if (span.Forward != ccw)
                    return false;
                var radius = span.Radius - inset;
                if (radius <= ResidualTolerance)
                {
                    retired[index] = true;
                    continue;
                }

                var aDirection = span.Start.OffsetFrom(span.Center);
                var a = new Line2d(span.Center, aDirection).Evaluate(radius / aDirection.Length);
                var bDirection = span.End.OffsetFrom(span.Center);
                var b = new Line2d(span.Center, bDirection).Evaluate(radius / bDirection.Length);
                candidates[index] = new(a, b, span.Center, radius, span.Forward);
            }
            active.Add(index);
        }

        if (active.Count < 3)
            return false;
        Span<Point2d> hit = stackalloc Point2d[2];
        for (var position = 0; position < active.Count; position++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var index = active[position];
            var following = active[(position + 1) % active.Count];
            var next = (index + 1) % boundary.Length;
            var a = candidates[index];
            var b = candidates[following];
            var joint = a.End;
            if (next == following)
            {
                if (joint.DistanceTo(b.Start) > pad)
                    return false;
            }
            else
            {
                if ((next + 1) % boundary.Length != following || !retired[next] || boundary[index].IsArc || boundary[following].IsArc ||
                    boundary[next].Sweep >= Math.PI - 1e-8 || Math.Abs(boundary[index].LastTangent.Cross(boundary[following].FirstTangent)) <= 1e-10 ||
                    OffsetGeometry.FindOffsetCrossings(a, b, hit) != 1)
                    return false;
                joint = hit[0];
                if (!(Math.Abs(joint.X) < MaximumCoordinate && Math.Abs(joint.Y) < MaximumCoordinate))
                    return false;
                candidates[next] = new(joint, joint);
            }
            candidates[index] = a with { End = joint };
            candidates[following] = b with { Start = joint };
        }

        foreach (var index in active)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var output = candidates[index];
            var support = boundary[index];
            if (output.Direction.Length <= pad || (!support.IsArc && output.Direction.Dot(support.FirstTangent) <= pad))
                return false;

            foreach (var original in boundary)
            {
                var maximum = MaximumAgainst(output, support, original, orientation);
                var limit = original.IsArc ? original.Span.Radius - inset : -inset;
                if (!(maximum <= limit + pad))
                    return false;
            }
        }

        var result = new ConvexOffsetNode[boundary.Length];
        for (var index = 0; index < result.Length; index++)
        {
            var point = candidates[index].Start;
            if (!IsCoordinateValid(point.X) || !IsCoordinateValid(point.Y))
                return false;
            result[index] = new(point, boundary[index].CenterIndex, retired[index]);
        }
        nodes = result;
        return true;
    }

    private static double MaximumAgainst(OffsetSpan output, ConvexSupport outputSupport, ConvexSupport original, double orientation)
    {
        if (!original.IsArc)
        {
            var normal = SketchAngles2d.Perpendicular(original.FirstTangent) * -orientation;
            var start = original.Span.Start;
            return outputSupport.IsArc
                ? output.Center.OffsetFrom(start).Dot(normal) + output.Radius * outputSupport.MaxProjection(normal)
                : Math.Max(output.Start.OffsetFrom(start).Dot(normal), output.End.OffsetFrom(start).Dot(normal));
        }

        if (!outputSupport.IsArc)
            return Math.Max(original.MaxProjection(output.Start.OffsetFrom(original.Span.Center)),
                original.MaxProjection(output.End.OffsetFrom(original.Span.Center)));

        var delta = output.Center.OffsetFrom(original.Span.Center);
        var startAngle = outputSupport.ArcStart;
        var endAngle = startAngle + outputSupport.Sweep;
        Span<double> angles = [startAngle, endAngle, Angle(delta), Angle(delta + UnitAt(startAngle) * output.Radius),
            Angle(delta + UnitAt(endAngle) * output.Radius)];
        var maximum = Math.Max(Projection(original.ArcStart), Projection(original.ArcStart + original.Sweep));
        foreach (var angle in angles)
            if (original.ContainsAngle(angle))
                maximum = Math.Max(maximum, Projection(angle));
        return maximum;

        double Projection(double angle)
        {
            var normal = UnitAt(angle);
            return delta.Dot(normal) + output.Radius * outputSupport.MaxProjection(normal);
        }
    }

    private static Point2d Position(ReadOnlySpan<SketchPoint2d> points, int index)
    {
        var point = points[index].Position;
        if (!IsCoordinateValid(point.X) || !IsCoordinateValid(point.Y))
            throw new ArgumentOutOfRangeException(nameof(points), "A convex offset source point is outside the sketch range.");
        return point;
    }

    private static double Angle(Vector2d direction) => Math.Atan2(direction.Y, direction.X);

    private static Vector2d UnitAt(double angle)
    {
        var (sin, cos) = Math.SinCos(angle);
        return new(cos, sin);
    }

    internal static SketchSolveResult2d SolveConvexOffsetAttachments(SketchSolveRequest2d request,
        ReadOnlySpan<SketchConvexOffsetRole2d> roles, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var sourcePoints = new bool[request.Points.Length];
        var offsetArcs = new bool[request.Arcs.Length];
        var radii = new bool[request.Circles.Length];
        foreach (var role in roles)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var binding = OffsetGeometry.Binding(request, role.Source);
            sourcePoints[binding.Start] = sourcePoints[binding.End] = true;
            if (binding.Center >= 0)
                sourcePoints[binding.Center] = true;
            if (role.Output is { Kind: SketchCurveKind2d.Arc } arc)
                offsetArcs[arc.Index] = true;
        }

        var attempt = SolveCore(request, nameof(SketchSolveRequest2d.PointConstraints), cancellationToken,
            analyzeRedundancy: false, offsetHolds: new(sourcePoints, radii, offsetArcs))!;
        if (!attempt.Succeeded)
            return attempt;
        var result = SolveCore(WithPose(request, attempt), nameof(SketchSolveRequest2d.PointConstraints), cancellationToken,
            offsetHolds: new(new bool[sourcePoints.Length], radii, offsetArcs))!;
        if (!result.Succeeded)
            return Rejected(request, null, result.FailingConstraints, result.ExceededSolveBudget);
        for (var point = 0; point < sourcePoints.Length; point++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (sourcePoints[point] && result.Points[point].Position.DistanceTo(request.Points[point].Position) > ResidualTolerance)
                return Rejected(request, null, [], false);
        }
        return result;
    }
}
