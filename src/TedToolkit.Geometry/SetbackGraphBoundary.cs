// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar graph domain and retained-round rows in SolidCore's blend/blend_setback/graph.rs.

namespace TedToolkit.Geometry;

internal readonly record struct SetbackGraphRail(Point3d Position, Vector3d TowardCorner, double Speed);

internal sealed record SetbackGraphRound(HomogeneousPoint3d[] Position, HomogeneousPoint3d[] Derivative,
    SetbackGraphRail Start, SetbackGraphRail End, Point3d Midpoint);

internal sealed record SetbackGraphBoundary(Point3d Origin, Vector3d Axis, Vector3d AxisX, Vector3d AxisY, bool Convex,
    SetbackSupportPlane[] WorldPlanes, SetbackSupportPlane[] Planes, SetbackGraphRound[] Rounds,
    Point2d[] BasePoints, Vector2d[] SpringTangents, double[] StartSpeed, double[] EndSpeed,
    Point2d Center, double Radius, Point2d[] Domain)
{
    internal Vector3d Lift(double x, double y) => AxisX.Scale(x).Add(AxisY.Scale(y));

    internal static SetbackGraphBoundary Create(ReadOnlySpan<SetbackFace> faces, ReadOnlySpan<SetbackRound> rounds,
        ReadOnlySpan<SetbackCornerSide> cycle, double tolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var count = cycle.Length;
        if (count < 3 || count != faces.Length || count != rounds.Length)
            throw new ArgumentException("The graph needs a closed cycle of at least three rounds and supports.", nameof(cycle));
        var world = new SetbackSupportPlane[count];
        for (var i = 0; i < count; i++)
        {
            var face = faces[cycle[i].FaceIndex];
            if (face.Surface is not PlanarSurface3d plane)
                throw new ArgumentException("A planar setback graph needs planar support faces.", nameof(faces));
            world[i] = new(plane.Origin, face.OutwardNormal);
        }
        var origin = ReadOrigin(world);
        var local = Array.ConvertAll(world, plane => new SetbackSupportPlane(plane.Point.OffsetFrom(origin).AsPoint(), plane.Normal));
        var graphRounds = new SetbackGraphRound[count];
        var sum = default(Vector3d);
        int convexity = 0;
        for (var i = 0; i < count; i++)
        {
            var side = cycle[i];
            var facesAtEnds = (local[i], local[(i + 1) % count]);
            var round = ReadRound(side, rounds[side.RoundIndex].CornerAbove, origin, facesAtEnds, tolerance);
            graphRounds[i] = round;
            var face = facesAtEnds.Item1;
            sum = sum.Add(face.Normal);
            var sign = round.Midpoint.OffsetFrom(face.Point).Dot(face.Normal) < 0 ? 1 : -1;
            if (convexity != 0 && convexity != sign)
                throw new ArgumentException("A G1 setback needs rounds that are all convex or all concave.", nameof(rounds));
            convexity = sign;
        }
        if (!sum.Scale(-convexity).TryNormalizeDirection(out var axis))
            throw new ArgumentException("The corner supports do not give a graph axis.", nameof(faces));
        var (xAxis, yAxis) = ReadAxes(axis);

        var bases = new Point2d[count];
        var tangents = new Vector2d[count];
        var startSpeed = new double[count];
        var endSpeed = new double[count];
        for (var i = 0; i < count; i++)
        {
            var previous = (i + count - 1) % count;
            var a = graphRounds[i].Start;
            var b = graphRounds[previous].End;
            var (s, t) = IntersectRails(a, b);
            var hit = a.Position.Along(a.TowardCorner, s).Midpoint(b.Position.Along(b.TowardCorner, t));
            var midpoint = a.Position.Midpoint(b.Position);
            var basePoint = midpoint.Along(hit.OffsetFrom(midpoint), .5).OffsetFrom(default);
            bases[i] = new(basePoint.Dot(xAxis), basePoint.Dot(yAxis));
            var toward = a.Position.OffsetFrom(b.Position);
            tangents[i] = new(.5 * toward.Dot(xAxis), .5 * toward.Dot(yAxis));
            startSpeed[i] = s / a.Speed;
            endSpeed[previous] = t / b.Speed;
        }

        var center = default(Point2d);
        foreach (var point in bases)
            center = new(center.X + point.X / count, center.Y + point.Y / count);
        var radius = 0d;
        var domain = new Point2d[count];
        for (var i = 0; i < count; i++)
        {
            var delta = new Vector2d(bases[i].X - center.X, bases[i].Y - center.Y);
            radius = Math.Max(radius, Math.Sqrt(delta.LengthSquared));
            domain[i] = new(delta.X, delta.Y);
        }
        if (!(radius > 0 && double.IsFinite(radius)))
            throw new ArgumentException("The setback graph has a collapsed projection.", nameof(rounds));
        for (var i = 0; i < count; i++)
            domain[i] = new(domain[i].X / radius, domain[i].Y / radius);
        return new(origin, axis, xAxis, yAxis, convexity > 0, world, local, graphRounds, bases, tangents, startSpeed, endSpeed, center, radius, domain);
    }

    internal static (Vector3d X, Vector3d Y) ReadAxes(Vector3d axis)
    {
        var reference = new Vector3d(1, 0, 0);
        if (Math.Abs(axis.Y) < Math.Abs(axis.X) && Math.Abs(axis.Y) <= Math.Abs(axis.Z))
            reference = new(0, 1, 0);
        else if (Math.Abs(axis.Z) < Math.Abs(axis.X) && Math.Abs(axis.Z) < Math.Abs(axis.Y))
            reference = new(0, 0, 1);
        if (!reference.Subtract(axis.Scale(reference.Dot(axis))).TryNormalizeDirection(out var xAxis))
            throw new ArithmeticException("The setback graph basis could not be normalized.");
        return (xAxis, axis.Cross(xAxis));
    }

    internal static double Offset(HomogeneousPoint3d control, SetbackSupportPlane plane) =>
        plane.Normal.Dot(control.Numerator) - plane.Normal.Dot(plane.Point.OffsetFrom(default)) * control.Weight;

    internal static HomogeneousPoint3d Snap(HomogeneousPoint3d control, SetbackSupportPlane plane)
    {
        var position = control.Numerator.Subtract(plane.Normal.Scale(Offset(control, plane)));
        return new(new(Math.Abs(plane.Normal.X) == 1 ? plane.Point.X * control.Weight : position.X,
            Math.Abs(plane.Normal.Y) == 1 ? plane.Point.Y * control.Weight : position.Y,
            Math.Abs(plane.Normal.Z) == 1 ? plane.Point.Z * control.Weight : position.Z), control.Weight);
    }

    private static SetbackGraphRound ReadRound(SetbackCornerSide side, bool cornerAbove, Point3d origin,
        (SetbackSupportPlane Start, SetbackSupportPlane End) planes, double tolerance)
    {
        var position = side.Section.Position.ControlPoints;
        var derivative = side.Section.First.ControlPoints;
        var p = new HomogeneousPoint3d[position.Length];
        var d = new HomogeneousPoint3d[position.Length];
        var translation = origin.OffsetFrom(default);
        var sign = cornerAbove ? 1d : -1d;
        for (var i = 0; i < position.Length; i++)
        {
            var j = side.Reversed ? position.Length - 1 - i : i;
            p[i] = new(position[j].Numerator.Subtract(translation.Scale(position[j].Weight)), position[j].Weight);
            d[i] = new(derivative[j].Numerator.Subtract(translation.Scale(derivative[j].Weight)).Scale(sign), derivative[j].Weight * sign);
        }
        var start = ReadEnd(0, planes.Start);
        var end = ReadEnd(p.Length - 1, planes.End);
        var midpoint = SetbackFacePlane.Bezier(p).Evaluate(.5);
        return new(p, d, start, end, midpoint);

        SetbackGraphRail ReadEnd(int i, SetbackSupportPlane plane)
        {
            var threshold = tolerance * Math.Max(1, Math.Abs(p[i].Weight));
            if (Math.Abs(Offset(p[i], plane)) > threshold || Math.Abs(Offset(d[i], plane)) > threshold)
                throw new ArgumentException("A round does not meet its support at its setback station.");
            p[i] = Snap(p[i], plane);
            d[i] = Snap(d[i], plane);
            if (!p[i].TryGetCartesianPoint(out var point))
                throw new ArgumentException("The setback station has no finite position.");
            var velocity = d[i].Numerator.Subtract(point.OffsetFrom(default).Scale(d[i].Weight)).Divide(p[i].Weight);
            if (!velocity.TryNormalizeDirection(out var tangent))
                throw new ArgumentException("A round's rails must have a nonzero tangent.");
            return new(point, tangent, velocity.Length);
        }
    }

    private static (double S, double T) IntersectRails(SetbackGraphRail a, SetbackGraphRail b)
    {
        var aa = a.TowardCorner.Dot(a.TowardCorner);
        var ab = -a.TowardCorner.Dot(b.TowardCorner);
        var bb = b.TowardCorner.Dot(b.TowardCorner);
        var delta = b.Position.OffsetFrom(a.Position);
        var r = a.TowardCorner.Dot(delta);
        var q = -b.TowardCorner.Dot(delta);
        var determinant = aa * bb - ab * ab;
        if (!(Math.Abs(determinant) > 1e-12))
            throw new ArgumentException("Two rails on a support run parallel.");
        var s = (r * bb - ab * q) / determinant;
        var t = (aa * q - ab * r) / determinant;
        if (!(s > 0 && t > 0))
            throw new ArgumentException("Two rails on a support cross behind their ends.");
        return (s, t);
    }

    internal static Point3d ReadOrigin(ReadOnlySpan<SetbackSupportPlane> planes)
    {
        Span<double> matrix = stackalloc double[9];
        Span<double> rhs = stackalloc double[3];
        Span<double> normal = stackalloc double[3];
        matrix.Clear();
        rhs.Clear();
        foreach (var plane in planes)
        {
            (normal[0], normal[1], normal[2]) = (plane.Normal.X, plane.Normal.Y, plane.Normal.Z);
            var offset = plane.Normal.Dot(plane.Point.OffsetFrom(default));
            for (var i = 0; i < 3; i++)
            {
                rhs[i] += normal[i] * offset;
                for (var j = 0; j < 3; j++)
                    matrix[3 * i + j] += normal[i] * normal[j];
            }
        }
        var determinant = Determinant(matrix);
        if (!(Math.Abs(determinant) > 1e-12))
            throw new ArgumentException("The corner support planes meet in no unique point.", nameof(planes));
        Span<double> work = stackalloc double[9];
        Span<double> point = stackalloc double[3];
        for (var column = 0; column < 3; column++)
        {
            matrix.CopyTo(work);
            for (var row = 0; row < 3; row++)
                work[3 * row + column] = rhs[row];
            point[column] = Determinant(work) / determinant;
        }
        return new(point[0], point[1], point[2]);

        static double Determinant(ReadOnlySpan<double> a) => a[0] * (a[4] * a[8] - a[5] * a[7]) -
            a[1] * (a[3] * a[8] - a[5] * a[6]) + a[2] * (a[3] * a[7] - a[4] * a[6]);
    }
}
