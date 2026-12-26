// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the toleranced whole-face contact after the exact B-spline exclusions
// in surface/surface/p8.rs and mate selection in boolean/merge/p4.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // A solid may share a wall within its Boolean zone without the two charts
    // being exactly identical. Only use complete, opposing graphs. The ordinary
    // section path remains responsible for trimmed, folded and partial contacts.
    internal static bool TryPairLoftWalls(Brep first, Brep second, double zone, CancellationToken token,
        out BrepFaceId left, out BrepFaceId right)
    {
        token.ThrowIfCancellationRequested();
        left = right = default;
        if (!(zone > 0 && double.IsFinite(zone)) || !ReadWall(first, out left) || !ReadWall(second, out right))
            return false;
        var a = first.GetFace(left).Surface;
        var b = second.GetFace(right).Surface;
        if (a.DegreeU != b.DegreeU || a.ControlPointCountU != b.ControlPointCountU)
            return false;
        for (var axis = 0; axis < 3; axis++)
        for (var height = 0; height < 3; height++)
        {
            if (axis == height)
                continue;
            var depth = 3 - axis - height;
            var x = ReadLoftGraph(first, left, axis, height, depth, zone, token);
            var y = ReadLoftGraph(second, right, axis, height, depth, zone, token);
            if (x is not { } p || y is not { } q || p.Reverse == q.Reverse || p.Side == q.Side ||
                p.Minimum != q.Minimum || p.Maximum != q.Maximum || p.Bottom != q.Bottom || p.Top != q.Top)
                continue;
            if (HaveMatedGraphs(a, b, q.Side, axis, depth, zone, token))
                return true;
        }
        return false;

        static bool ReadWall(Brep body, out BrepFaceId id)
        {
            id = default;
            if (!body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0))
                return false;
            var found = false;
            for (var i = 0; i < body._faces.Length; i++)
            {
                var face = body._faces[i];
                if (face.Plane is not null)
                    continue;
                var wall = face.Surface;
                if (found || face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null ||
                    face.SurfaceLabel is not null || !ReferenceEquals(wall, face.NurbsForm) ||
                    !wall.Weights.IsEmpty || wall.DegreeV != 1 || wall.ControlPointCountV != 2 ||
                    wall.DegreeU is < 2 or > 8 || wall.HasInteriorBreaks || wall.KnotsU[0] != 0 || wall.KnotsU[^1] != 1 ||
                    wall.DomainU != (0d, 1d) ||
                    wall.DomainV != (0d, 1d) || face.Loops.Length != 1 ||
                    body.GetLoop(face.Loops[0]) is not { TrimCount: 4 } loop || loop.Edges.Length != 4)
                    return false;

                // Natural rectangle in UV and four different, nonsingular model edges.
                Point3d[] corners = [default, new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)];
                var mask = 0;
                foreach (var use in loop.Edges)
                {
                    if (use.ParameterCurve is not LineSegment3d line || body.GetRadialEdgeUses(use.Edge).Length != 2)
                        return false;
                    var j = Array.IndexOf(corners, use.IsReversed ? line.End : line.Start);
                    if (j < 0 || (mask & (1 << j)) != 0 || (use.IsReversed ? line.Start : line.End) != corners[(j + 1) % 4])
                        return false;
                    mask |= 1 << j;
                }
                if (loop.Edges.ToArray().Select(use => use.Edge).Distinct().Count() != 4)
                    return false;
                id = new(i);
                found = true;
            }
            return found;
        }
    }

    private readonly record struct LoftGraph(bool Reverse, int Side, double Minimum, double Maximum, double Bottom, double Top);

    // A polynomial, ruled wall with a strictly monotone horizontal projection is a single
    // graph over a rectangle. Every other support lies either on a side of that rectangle
    // or strictly beyond the entire depth hull. The far supports identify the material side.
    private static LoftGraph? ReadLoftGraph(Brep body, BrepFaceId wall, int axis, int height, int depth,
        double zone, CancellationToken token)
    {
        var net = body.GetFace(wall).Surface.ControlPoints;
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
