// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar G2 domain and retained-round Hermite rows in SolidCore's blend/blend_setback.rs.

namespace TedToolkit.Geometry;

internal sealed record SetbackHahnBoundary(SetbackCornerSide[] Cycle, SetbackSupportPlane[] Planes, int FaceOrder,
    Point2d[] Domain, Vector2d[] Tangents, HomogeneousPoint3d[][][] RoundRows)
{
    internal const int PatchDegree = 5;

    internal static SetbackHahnBoundary Create(ReadOnlySpan<SetbackFace> faces, ReadOnlySpan<SetbackRound> rounds,
        int faceOrder, double tolerance) =>
        FromCycle(faces, rounds, SetbackCorner.ReadCycle(faces, rounds, 2, tolerance, faceOrder), faceOrder, tolerance);

    internal static SetbackHahnBoundary FromCycle(ReadOnlySpan<SetbackFace> faces, ReadOnlySpan<SetbackRound> rounds,
        SetbackCornerSide[] cycle, int faceOrder, double tolerance)
    {
        var count = cycle.Length;
        var planes = new SetbackSupportPlane[count];
        var domain = new Point2d[count];
        var chords = new Vector2d[count];
        var tangents = new Vector2d[count];
        var midpoints = new Vector3d[count];
        var speeds = new double[count];
        var center = default(Vector3d);
        for (var i = 0; i < count; i++)
        {
            var face = faces[cycle[i].FaceIndex];
            if (face.Surface is not PlanarSurface3d plane)
                throw new ArgumentException("The G2 fill requires planar supports.", nameof(faces));
            planes[i] = new(plane.Origin, face.OutwardNormal);

            var angle = Math.Tau * i / count;
            domain[i] = new(Math.Cos(angle), Math.Sin(angle));
            var section = cycle[i].Section;
            var h = section.Position.EvaluateHomogeneousJet(.5).Point;
            var derivative = section.First.EvaluateHomogeneousJet(.5).Point;
            var point = h.Numerator.Divide(h.Weight);
            var speed = derivative.Numerator.Subtract(point.Scale(derivative.Weight)).Divide(h.Weight).Length;
            if (!(speed > 0 && double.IsFinite(speed)))
                throw new ArgumentException("A round must move along its rails at its end.", nameof(rounds));
            midpoints[i] = point;
            speeds[i] = speed;
            center = center.Add(point.Scale(1d / count));
        }

        for (var i = 0; i < count; i++)
        {
            var next = domain[(i + 1) % count];
            var delta = new Vector2d(next.X - domain[i].X, next.Y - domain[i].Y);
            var length = Math.Sqrt(delta.LengthSquared);
            chords[i] = new(delta.X / length, delta.Y / length);
        }

        var rows = new HomogeneousPoint3d[count][][];
        for (var i = 0; i < count; i++)
        {
            var previous = chords[(i + count - 1) % count];
            tangents[i] = new(chords[i].X + previous.X, chords[i].Y + previous.Y);
            var side = cycle[i];
            var speed = midpoints[i].Subtract(center).Length / speeds[i];
            if (!rounds[side.RoundIndex].CornerAbove)
                speed = -speed;
            rows[i] = ReadRows(side, speed, faceOrder, planes[i], planes[(i + 1) % count], tolerance);
        }
        return new(cycle, planes, faceOrder, domain, tangents, rows);
    }

    private static HomogeneousPoint3d[][] ReadRows(SetbackCornerSide side, double speed, int faceOrder,
        SetbackSupportPlane first, SetbackSupportPlane last, double tolerance)
    {
        var section = side.Section;
        var count = section.Position.ControlPoints.Length;
        HomogeneousPoint3d[][] rows = [new HomogeneousPoint3d[count], new HomogeneousPoint3d[count], new HomogeneousPoint3d[count]];
        var velocityScale = speed / PatchDegree;
        var accelerationScale = speed * speed / (PatchDegree * (PatchDegree - 1));
        for (var i = 0; i < count; i++)
        {
            var index = side.Reversed ? count - 1 - i : i;
            var h0 = section.Position.ControlPoints[index];
            var d1 = section.First.ControlPoints[index];
            var d2 = section.Second!.ControlPoints[index];
            var h1 = Add(h0, d1, velocityScale);
            var h2 = Add(Add(h1, d1, velocityScale), d2, accelerationScale);
            rows[0][i] = h0;
            rows[1][i] = h1;
            rows[2][i] = h2;
        }
        foreach (var row in rows)
        for (var i = 0; i <= faceOrder; i++)
        {
            CheckFace(row[i], first);
            CheckFace(row[^(i + 1)], last);
        }
        return rows;

        void CheckFace(HomogeneousPoint3d control, SetbackSupportPlane plane)
        {
            if (!(control.Weight > 0) || !control.TryGetCartesianPoint(out var point))
                throw new ArgumentException("A G2 round must have positive finite weights.");
            if (!(Math.Abs(point.OffsetFrom(plane.Point).Dot(plane.Normal)) <= tolerance))
                throw new ArgumentException("A round does not meet its support plane to the requested continuity.");
        }
    }

    private static HomogeneousPoint3d Add(HomogeneousPoint3d a, HomogeneousPoint3d b, double scale) =>
        new(a.Numerator.Add(b.Numerator.Scale(scale)), a.Weight + scale * b.Weight);
}
