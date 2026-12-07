// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_cage.rs and geom/form_pipe/sweep.rs.

namespace TedToolkit.Geometry;

public sealed partial class FormControlCage3d
{
    private readonly record struct GridFace(GridPoint Origin, GridPoint U, GridPoint V, int CountU, int CountV);

    private readonly record struct GridPoint(int X, int Y, int Z)
    {
        internal GridPoint Along(GridPoint offset, int scale) =>
            new(X + offset.X * scale, Y + offset.Y * scale, Z + offset.Z * scale);
    }

    private static FormControlCage3d BuildGrid(Vector3d size, (int X, int Y, int Z) segments, bool plane)
    {
        var (nx, ny, nz) = segments;
        GridPoint x = new(1, 0, 0);
        GridPoint y = new(0, 1, 0);
        GridPoint z = new(0, 0, 1);
        ReadOnlySpan<GridFace> frames = plane
            ? [new(default, x, y, nx, ny)]
            : [
                new(new(0, 0, nz), x, y, nx, ny),
                new(new(0, ny, nz), x, new(0, 0, -1), nx, nz),
                new(new(nx, 0, 0), y, z, ny, nz),
                new(default, y, x, ny, nx),
                new(default, x, z, nx, nz),
                new(default, z, y, nz, ny),
            ];
        var ids = new Dictionary<GridPoint, int>();
        var controls = new List<Point3d>();
        var quads = new List<CageQuad>();
        foreach (var frame in frames)
            for (var t = 0; t < frame.CountV; t++)
            for (var s = 0; s < frame.CountU; s++)
                quads.Add(new(Index(frame, s, t), Index(frame, s + 1, t),
                    Index(frame, s + 1, t + 1), Index(frame, s, t + 1)));
        return new(controls.ToArray(), quads.ToArray());

        int Index(GridFace frame, int s, int t)
        {
            var key = frame.Origin.Along(frame.U, s).Along(frame.V, t);
            if (ids.TryGetValue(key, out var existing))
                return existing;
            var id = controls.Count;
            ids.Add(key, id);
            controls.Add(new((key.X / (double)nx - .5) * size.X, (key.Y / (double)ny - .5) * size.Y,
                plane ? 0 : (key.Z / (double)nz - .5) * size.Z));
            return id;
        }
    }

    private static FormControlCage3d BuildQuadball(double radius, int segments)
    {
        var cage = BuildGrid(new(2, 2, 2), (segments, segments, segments), false);
        for (var i = 0; i < cage._controls.Length; i++)
        {
            var (x, y, z) = cage._controls[i];
            cage._controls[i] = new(Spherify(x, y, z) * radius, Spherify(y, z, x) * radius, Spherify(z, x, y) * radius);
        }
        return cage;

        static double Spherify(double a, double b, double c)
        {
            var bb = b * b;
            var cc = c * c;
            return a * Math.Sqrt(Math.Max(0, 1 - bb / 2 - cc / 2 + bb * cc / 3));
        }
    }

    private static FormControlCage3d BuildCylinder(double radius, double height, int sides, int layers)
    {
        var cage = BuildGrid(new(2 * radius, 2 * radius, height), (2 * sides, 2 * sides, layers), false);
        for (var i = 0; i < cage._controls.Length; i++)
        {
            var (x, y, z) = cage._controls[i];
            var distance = Math.Max(Math.Abs(x), Math.Abs(y));
            if (distance <= radius * 1e-12)
                continue;
            var (u, v) = (x / distance, y / distance);
            var angle = GetSquareRingAngle(u, v);
            var (sin, cos) = Math.SinCos(angle);
            cage._controls[i] = new(distance * cos, distance * sin, z);
        }
        return cage;
    }

    internal static double GetSquareRingAngle(double x, double y) => Math.Abs(x) >= Math.Abs(y)
        ? (x >= 0 ? Math.PI / 4 * y : Math.PI - Math.PI / 4 * y)
        : (y >= 0 ? Math.PI / 2 - Math.PI / 4 * x : -Math.PI / 2 + Math.PI / 4 * x);

    private static FormControlCage3d BuildSphere(double radius, int longitude, int latitude)
    {
        var count = 8 * longitude;
        var rings = 4 * latitude - 1;
        var controls = new Point3d[2 + rings * count];
        controls[0] = new(0, 0, radius);
        controls[^1] = new(0, 0, -radius);
        for (var j = 0; j < rings; j++)
        {
            var (sinLat, cosLat) = Math.SinCos(Math.PI * (j + 1) / (rings + 1));
            for (var i = 0; i < count; i++)
            {
                var (sin, cos) = Math.SinCos(Math.Tau * i / count);
                controls[At(j, i)] = new(sinLat * cos * radius, sinLat * sin * radius, cosLat * radius);
            }
        }
        var faces = new List<CageQuad>(rings * count);
        for (var i = 0; i < count; i += 2)
            faces.Add(new(0, At(0, i), At(0, i + 1), At(0, i + 2)));
        for (var j = 0; j < rings - 1; j++)
        for (var i = 0; i < count; i++)
            faces.Add(new(At(j, i), At(j + 1, i), At(j + 1, i + 1), At(j, i + 1)));
        for (var i = 0; i < count; i += 2)
            faces.Add(new(controls.Length - 1, At(rings - 1, i + 2), At(rings - 1, i + 1), At(rings - 1, i)));
        return new(controls, faces.ToArray());

        int At(int ring, int i) => 1 + ring * count + i % count;
    }

    private static FormControlCage3d BuildTorus(double major, double minor, int u, int v)
    {
        var (n, m) = (4 * u, 4 * v);
        var points = new Point3d[n * m];
        var faces = new CageQuad[points.Length];
        for (var i = 0; i < n; i++)
        {
            var (sinA, cosA) = Math.SinCos(Math.Tau * i / n);
            for (var j = 0; j < m; j++)
            {
                var (sinB, cosB) = Math.SinCos(Math.Tau * j / m);
                var radius = major + minor * cosB;
                points[At(i, j)] = new(radius * cosA, radius * sinA, minor * sinB);
                faces[At(i, j)] = new(At(i, j), At(i + 1, j), At(i + 1, j + 1), At(i, j + 1));
            }
        }
        return new(points, faces);

        int At(int i, int j) => i % n * m + j % m;
    }

    private static FormControlCage3d BuildTube(double outer, double inner, double height, int sides, int layers)
    {
        var count = 4 * sides;
        var wall = (layers + 1) * count;
        var points = new Point3d[2 * wall];
        for (var j = 0; j <= layers; j++)
        for (var i = 0; i < count; i++)
        {
            var (sin, cos) = Math.SinCos(Math.Tau * i / count);
            var z = height * (j / (double)layers - .5);
            points[Outer(j, i)] = new(outer * cos, outer * sin, z);
            points[Inner(j, i)] = new(inner * cos, inner * sin, z);
        }
        var faces = new List<CageQuad>(2 * wall);
        for (var j = 0; j < layers; j++)
        for (var i = 0; i < count; i++)
        {
            faces.Add(new(Outer(j, i), Outer(j, i + 1), Outer(j + 1, i + 1), Outer(j + 1, i)));
            faces.Add(new(Inner(j, i), Inner(j + 1, i), Inner(j + 1, i + 1), Inner(j, i + 1)));
        }
        for (var i = 0; i < count; i++)
        {
            faces.Add(new(Outer(layers, i), Outer(layers, i + 1), Inner(layers, i + 1), Inner(layers, i)));
            faces.Add(new(Outer(0, i + 1), Outer(0, i), Inner(0, i), Inner(0, i + 1)));
        }
        return new(points, faces.ToArray());

        int Outer(int j, int i) => j * count + i % count;
        int Inner(int j, int i) => wall + Outer(j, i);
    }

    private static FormControlCage3d? BuildPipe(double radius, double height, int sides, int samples, ReadOnlySpan<Point3d> input)
    {
        ReadOnlySpan<Point3d> fallback = [new(0, 0, -height / 2), default, new(height / 3, 0, height / 2)];
        var path = input.IsEmpty ? fallback : input;
        var layers = samples * (path.Length - 1);
        var side = 2 * sides;
        if (path.Length < 2 || layers > 256 || 2 * side * side + 4 * side * layers > MaximumFaces)
            return null;
        var directions = new Vector3d[path.Length - 1];
        var lengths = new double[directions.Length];
        var total = 0d;
        for (var i = 0; i < directions.Length; i++)
        {
            if (!path[i + 1].OffsetFrom(path[i]).TryGetLengthAndDirection(out lengths[i], out directions[i]) ||
                !(lengths[i] > MinimumDirectionLength && double.IsFinite(lengths[i])))
                return null;
            total += lengths[i];
        }
        var frames = new (Vector3d U, Vector3d V)[path.Length];
        var previous = directions[0];
        var reference = Math.Abs(previous.X) < .9 ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
        if (!TryCageDirection(previous.Cross(reference), out var u))
            return null;
        for (var i = 0; i < path.Length; i++)
        {
            var tangent = i == 0 ? directions[0] : directions[i - 1];
            if (i > 0 && i < directions.Length && !TryCageDirection(tangent.Add(directions[i]), out tangent))
                return null;
            if (!TryTransportFrameDirection(u, previous, tangent, out u))
                return null;
            frames[i] = (u, tangent.Cross(u));
            previous = tangent;
        }
        var cage = BuildCylinder(radius, total, sides, layers);
        for (var i = 0; i < cage._controls.Length; i++)
        {
            var p = cage._controls[i];
            var distance = p.Z + total / 2;
            var segment = 0;
            while (segment + 1 < lengths.Length && distance > lengths[segment])
                distance -= lengths[segment++];
            var t = Math.Clamp(distance / lengths[segment], 0, 1);
            var first = frames[segment];
            var second = frames[segment + 1];
            if (!TryCageDirection(first.U.Scale(1 - t).Add(second.U.Scale(t)), out var x) ||
                !TryCageDirection(x.Cross(first.V.Scale(1 - t).Add(second.V.Scale(t))), out var z))
                return null;
            var origin = path[segment].OffsetFrom(default).Scale(1 - t).Add(path[segment + 1].OffsetFrom(default).Scale(t)).AsPoint();
            cage._controls[i] = origin.Along(x, p.X).Along(z.Cross(x), p.Y);
        }
        return cage;
    }

    internal static bool TryTransportFrameDirection(Vector3d direction, Vector3d from, Vector3d to, out Vector3d transported)
    {
        transported = default;
        var dot = Math.Clamp(from.Dot(to), -1, 1);
        if (dot < -1 + 1e-10)
            return false;
        var axis = from.Cross(to);
        var turn = axis.Cross(direction);
        var rotated = direction.Add(turn).Add(axis.Cross(turn).Divide(1 + dot));
        return FormCurveGeometry3d.TryGetSegmentDirection(rotated.Subtract(to.Scale(rotated.Dot(to))), out transported);
    }
}
