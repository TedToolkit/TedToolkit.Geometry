// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the toleranced whole-face contact after the exact B-spline exclusions
// in surface/surface/p8.rs and mate selection in boolean/merge/p4.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // A solid may share a wall within its Boolean zone without the two charts
    // being exactly identical. Only use complete, opposing graphs. The ordinary
    // section path remains responsible for folded graphs and partial contacts.
    internal static bool TryPairLoftWalls(Brep first, Brep second, double zone, CancellationToken token,
        out BrepFaceId left, out BrepFaceId right)
    {
        token.ThrowIfCancellationRequested();
        left = right = default;
        if (!(zone > 0 && double.IsFinite(zone)) || !ReadWall(first, token, out left, out var a) ||
            !ReadWall(second, token, out right, out var b))
            return false;
        if (a.DegreeU != b.DegreeU || a.ControlPointCountU != b.ControlPointCountU)
            return false;
        for (var axis = 0; axis < 3; axis++)
        for (var height = 0; height < 3; height++)
        {
            if (axis == height)
                continue;
            var depth = 3 - axis - height;
            var x = ReadLoftGraph(first, left, a, axis, height, depth, zone, token);
            var y = ReadLoftGraph(second, right, b, axis, height, depth, zone, token);
            if (x is not { } p || y is not { } q || p.Reverse == q.Reverse || p.Side == q.Side ||
                p.Minimum != q.Minimum || p.Maximum != q.Maximum || p.Bottom != q.Bottom || p.Top != q.Top)
                continue;
            if (HaveMatedGraphs(a, b, q.Side, axis, depth, zone, token))
                return true;
        }
        return false;

        static bool ReadWall(Brep body, CancellationToken token, out BrepFaceId id, out BSplineSurface chart)
        {
            id = default;
            chart = null!;
            if (!body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0))
                return false;
            var found = false;
            for (var i = 0; i < body._faces.Length; i++)
            {
                var face = body._faces[i];
                if (face.Plane is not null)
                    continue;
                var wall = face.NurbsForm;
                if (found || face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null ||
                    face.SurfaceLabel is not null ||
                    !wall.Weights.IsEmpty || wall.DegreeV != 1 || wall.ControlPointCountV != 2 ||
                    wall.DegreeU is < 2 or > 8 || wall.HasInteriorBreaks || wall.KnotsU[0] != 0 || wall.KnotsU[^1] != 1 ||
                    wall.DomainU != (0d, 1d) ||
                    wall.DomainV != (0d, 1d) || face.Loops.Length != 1 ||
                    body.GetLoop(face.Loops[0]) is not { TrimCount: 4 } loop || loop.Edges.Length != 4 ||
                    ReadLoftJoinChart(body, face, loop, token) is not { } active)
                    return false;

                id = new(i);
                chart = active;
                found = true;
            }
            return found;
        }
    }

    // Restrict the chart used for the proof, never the chart retained by the
    // model. Extra loft stations outside the trims may even cross the other
    // solid. The section path handles cuts through a non-Bezier U span.
    private static BSplineSurface? ReadLoftJoinChart(Brep body, BrepFace face, BrepLoop loop, CancellationToken token)
    {
        var bounds = Bounds2d.Empty;
        foreach (var use in loop.Edges)
        {
            if (use.ParameterCurve is not LineSegment3d line || body.GetRadialEdgeUses(use.Edge).Length != 2)
                return null;
            bounds = bounds.Include(new Point2d(line.Start.X, line.Start.Y)).Include(new Point2d(line.End.X, line.End.Y));
        }
        var (u0, v0) = bounds.Min;
        var (u1, v1) = bounds.Max;
        if (!(0 <= u0 && u0 < u1 && u1 <= 1 && 0 <= v0 && v0 < v1 && v1 <= 1) ||
            face.ModeledDomain is { } active && active != bounds)
            return null;

        // Four oriented sides, each once, with no holes, splits or singular uses.
        Point3d[] corners = [new(u0, v0, 0), new(u1, v0, 0), new(u1, v1, 0), new(u0, v1, 0)];
        var mask = 0;
        var previous = -1;
        foreach (var use in loop.Edges)
        {
            var line = (LineSegment3d)use.ParameterCurve;
            var index = Array.IndexOf(corners, use.IsReversed ? line.End : line.Start);
            if (index < 0 || previous >= 0 && index != (previous + 1) % 4 || (mask & (1 << index)) != 0 ||
                (use.IsReversed ? line.Start : line.End) != corners[(index + 1) % 4])
                return null;
            mask |= 1 << index;
            previous = index;
        }
        if (loop.Edges.ToArray().Select(use => use.Edge).Distinct().Count() != 4)
            return null;
        var wall = face.NurbsForm;
        if (bounds == wall.ActiveSurfaceBounds)
            return ReferenceEquals(wall, face.Surface) ? wall : null;

        // A degree-p interior knot of multiplicity p shares one pole between
        // adjacent pieces. That pole becomes the clamped end of the kept net.
        var p = wall.DegreeU;
        var knots = wall.KnotsU;
        var first = knots.LastIndexOf(u0) - p;
        var limit = knots.IndexOf(u1);
        if (first < 0 || limit - first <= p || knots.LastIndexOf(u0) - knots.IndexOf(u0) + 1 < p ||
            knots.LastIndexOf(u1) - limit + 1 < p)
            return null;

        var profile = new double[limit - first + p + 1];
        var origin = BooleanSplineExactRational.FromDouble(u0);
        var span = BooleanSplineExactRational.FromDouble(u1) - origin;
        for (var i = p + 1; i < profile.Length - p - 1; i++)
        {
            token.ThrowIfCancellationRequested();
            var knot = knots[first + i];
            var station = (knot - u0) / (u1 - u0);
            if (!double.IsFinite(station) ||
                origin + BooleanSplineExactRational.FromDouble(station) * span != BooleanSplineExactRational.FromDouble(knot))
                return null;
            profile[i] = station;
        }
        profile.AsSpan(profile.Length - p - 1).Fill(1d);

        // Restriction along the ruled direction takes a convex combination
        // of each pair of poles. Admit only exactly representable results.
        var net = new Point3d[(limit - first) * 2];
        for (var i = 0; i < net.Length; i += 2)
        {
            token.ThrowIfCancellationRequested();
            var a = wall.ControlPoints[2 * first + i];
            var b = wall.ControlPoints[2 * first + i + 1];
            if (!Restrict(a, b, v0, out net[i]) || !Restrict(a, b, v1, out net[i + 1]))
                return null;
        }
        return new BSplineSurface(p, 1, net, profile, [0, 0, 1, 1]);

        static bool Restrict(Point3d a, Point3d b, double t, out Point3d point)
        {
            point = default;
            if (!Blend(a.X, b.X, t, out var x) || !Blend(a.Y, b.Y, t, out var y) || !Blend(a.Z, b.Z, t, out var z))
                return false;
            point = new(x, y, z);
            return true;
        }

        static bool Blend(double a, double b, double t, out double value)
        {
            value = t == 1 ? b : a;
            if (a == b || t is 0 or 1)
                return true;
            value = a + (b - a) * t;
            if (!double.IsFinite(value))
                return false;
            var start = BooleanSplineExactRational.FromDouble(a);
            var difference = BooleanSplineExactRational.FromDouble(b) - start;
            return start + BooleanSplineExactRational.FromDouble(t) * difference == BooleanSplineExactRational.FromDouble(value);
        }
    }

    private readonly record struct LoftGraph(bool Reverse, int Side, double Minimum, double Maximum, double Bottom, double Top);

    // A polynomial, ruled wall with a strictly monotone horizontal projection is a single
    // graph over a rectangle. Every other support lies either on a side of that rectangle
    // or strictly beyond the entire depth hull. The far supports identify the material side.
    private static LoftGraph? ReadLoftGraph(Brep body, BrepFaceId wall, BSplineSurface chart,
        int axis, int height, int depth, double zone, CancellationToken token)
    {
        var net = chart.ControlPoints;
        var bottom = Coordinate(net[0], height);
        var top = Coordinate(net[1], height);
        if (bottom >= top)
            return null;
        var start = Coordinate(net[0], axis);
        var end = Coordinate(net[^2], axis);
        var sign = Math.Sign(end - start);
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        for (var i = 0; i < net.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            if (Coordinate(net[i], height) != (i % 2 == 0 ? bottom : top) ||
                Coordinate(net[i], axis) != Coordinate(net[i ^ 1], axis) ||
                i >= 2 && !(sign * (Coordinate(net[i], axis) - Coordinate(net[i - 2], axis)) > 0))
                return null;
            low = Math.Min(low, Coordinate(net[i], depth));
            high = Math.Max(high, Coordinate(net[i], depth));
        }
        var side = 0;
        for (var i = 0; i < body._faces.Length; i++)
        {
            if (i == wall.Index)
                continue;
            var face = body._faces[i];
            var plane = face.Plane!;
            if (Constant(plane, axis) && (Coordinate(plane.Origin, axis) == start || Coordinate(plane.Origin, axis) == end) ||
                IsEndCap(face, plane))
                continue;
            var back = Coordinate(plane.Origin, depth);
            var toward = back < low ? -1 : back > high ? 1 : 0;
            if (toward == 0 || !Constant(plane, depth) || side != 0 && side != toward)
                return null;
            side = toward;
        }
        return side == 0 ? null : new LoftGraph(sign < 0, side, Math.Min(start, end), Math.Max(start, end), bottom, top);

        bool IsEndCap(BrepFace face, PlanarSurface3d plane)
        {
            var station = Coordinate(plane.Origin, height);
            if (station != bottom && station != top)
                return false;
            if (Constant(plane, height))
                return true;

            // The fitted cap basis can tilt by roundoff even when every authored rim
            // pole has exactly the station height. Enclose the affine height excursion
            // over the complete UV rectangle. Use one ulp of the local loft height,
            // so moving the body away from the origin never widens the allowance.
            var span = top - bottom;
            var limit = Math.Min(Math.BitIncrement(span) - span, zone / 64);
            var domain = face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds;
            var u = new RoundedInterval(domain.Min.X, domain.Max.X);
            var v = new RoundedInterval(domain.Min.Y, domain.Max.Y);
            var excursion = u.TightMultiply(Component(plane.AxisU, height))
                .TightAdd(v.TightMultiply(Component(plane.AxisV, height)));
            if (!double.IsFinite(span) || !(excursion.Magnitude <= limit) || face.Loops.Length != 1 ||
                body.GetLoop(face.Loops[0]) is not { TrimCount: 4 } rim || rim.Edges.Length != 4)
                return false;
            foreach (var use in rim.Edges)
            {
                if (body.GetEdge(use.Edge).Curve is not BSplineCurve curve)
                    return false;
                foreach (var point in curve.ControlPoints)
                {
                    token.ThrowIfCancellationRequested();
                    if (Coordinate(point, height) != station)
                        return false;
                }
            }
            return true;
        }

        static bool Constant(PlanarSurface3d plane, int i) =>
            Component(plane.AxisU, i) == 0 && Component(plane.AxisV, i) == 0;
    }

    private static bool HaveMatedGraphs(BSplineSurface a, BSplineSurface b, int materialSide,
        int axis, int depth, double tolerance, CancellationToken token)
    {
        // Reversing a section and normalizing the joined profile can move an interior
        // knot by an ulp. At corresponding stations in two matching spans, each de
        // Boor blend fraction changes by at most max knot drift / shortest knot span.
        // The p blends contribute at most p times that fraction times the hull diameter.
        // Bounding the second curve's speed adds the same amount at a common station.
        var width = double.PositiveInfinity;
        var drift = 0d;
        for (var i = 0; i < a.KnotsU.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var j = b.KnotsU.Length - 1 - i;
            var mapped = ((RoundedInterval)1).TightSubtract(b.KnotsU[j]);
            drift = Math.Max(drift, (mapped - a.KnotsU[i]).Magnitude);
            if (i == 0)
                continue;
            var du = a.KnotsU[i] - a.KnotsU[i - 1];
            var dv = Math.Abs(b.KnotsU[j] - b.KnotsU[j + 1]);
            if ((du > 0) != (dv > 0))
                return false;
            if (du > 0)
                width = Math.Min(width, Math.Min(du, dv));
        }

        var offset = 0d;
        var hull = Bounds3d.Empty;
        var least = double.PositiveInfinity;
        var driftX = 0d;
        var gradient = 0d;
        for (var i = 0; i < a.ControlPoints.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var x = a.ControlPoints[i];
            var y = b.ControlPoints[(a.ControlPointCountU - 1 - i / 2) * 2 + i % 2];
            var signed = (Coordinate(y, depth) - Coordinate(x, depth)) * materialSide;
            least = Math.Min(least, signed);
            driftX = Math.Max(driftX, ((RoundedInterval)Coordinate(x, axis) - Coordinate(y, axis)).Magnitude);
            if (i >= 2)
            {
                var previous = a.ControlPoints[i - 2];
                var dx = (RoundedInterval)Coordinate(x, axis) - Coordinate(previous, axis);
                var dy = (RoundedInterval)Coordinate(x, depth) - Coordinate(previous, depth);
                gradient = Math.Max(gradient, (dy / dx).Magnitude);
            }
            offset = Math.Max(offset, (new RoundedVector3d(x) - new RoundedVector3d(y)).ScaledLength().High);
            hull = hull.Include(x).Include(y);
        }
        var scale = (new RoundedVector3d(hull.Max) - new RoundedVector3d(hull.Min)).ScaledLength().High;
        if (!(width > 0 && double.IsFinite(width) && double.IsFinite(scale)))
            return false;
        var driftBound = ((RoundedInterval)drift).TightMultiply(2 * a.DegreeU).TightMultiply(scale)
            .TightDivide(Math.BitDecrement(width));
        var gap = driftBound.TightAdd(offset);
        // Use the profile hull, not distance to the world origin. A remote placement
        // must not turn a resolved sign change into arithmetic noise.
        var noise = CertifiedGeometry.Gamma(32) * scale;
        // A nonzero offset must be ordered throughout both profiles. Only arithmetic
        // uncertainty may straddle zero. A local crossing needs the usual face solve.
        // At equal X the cost of the horizontal drift is bounded by the largest
        // slope of any control chord. The derivative is a positive blend of chords.
        var orderError = driftBound.TightAdd(driftX).TightMultiply(gradient).TightAdd(driftBound);
        return gap.IsFinite && gap.High <= tolerance && orderError.IsFinite &&
            (offset <= noise && orderError.High <= tolerance || least > orderError.High + noise);
    }
}
