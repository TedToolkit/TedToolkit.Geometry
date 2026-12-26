// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's intersect/surface_drop_lib/boundary_moves.rs and p1.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed class SurfaceDropBoundaryRepair(BSplineSurface surface, Bounds2d domain,
    CancellationToken cancellationToken = default, double? offset = null)
{
    private static readonly double InteriorBasisMaximum = Math.BitIncrement(4d / 9);
    private const int MaxSpanBoundSplits = 32;
    private const int MaxSpanBoundDepth = 10;
    private readonly Dictionary<(int U, int V), BlendSupportPatch> _cells = new();

    internal bool TryRepair(ReadOnlySpan<Point3d> traced, ReadOnlySpan<double> knots, Vector2d uvTolerance,
        double remaining, out Point3d[] result, out double spent)
    {
        if (traced.Length < 4 || traced.Length % 3 != 1 || knots.Length != traced.Length / 3 + 1)
            throw new ArgumentException("A cubic control polygon requires one breakpoint per span end.", nameof(knots));

        result = [];
        spent = 0;
        cancellationToken.ThrowIfCancellationRequested();
        foreach (var point in traced)
            if (!point.IsFinite)
                return false;

        var candidate = traced.ToArray();
        ClampControls(candidate, stride: 3);
        for (var i = 3; i < candidate.Length - 1; i += 3)
        {
            FlattenIfAlong(candidate, i, alongU: true, uvTolerance.X);
            FlattenIfAlong(candidate, i, alongU: false, uvTolerance.Y);
        }
        ClampControls(candidate, stride: 1);
        var firstLimit = remaining < 0 ? double.PositiveInfinity : remaining;
        if (!TryPolygonBound(traced, candidate, firstLimit, out spent))
        {
            traced.CopyTo(candidate);
            ClampControls(candidate, stride: 3);
            ClampEndpoints(candidate, uvTolerance);
            for (var joint = 1; joint < knots.Length - 1; joint++)
            {
                var before = knots[joint] - knots[joint - 1];
                var after = knots[joint + 1] - knots[joint];
                FixJoint(traced, candidate, joint * 3, alongU: true, uvTolerance.X, before, after, remaining);
                FixJoint(traced, candidate, joint * 3, alongU: false, uvTolerance.Y, before, after, remaining);
            }
            ClampControls(candidate, stride: 1);
            if (!TryPolygonBound(traced, candidate, remaining, out spent))
            {
                spent = 0;
                return false;
            }
        }
        result = candidate;
        return true;
    }

    private void ClampControls(Span<Point3d> points, int stride)
    {
        for (var i = 0; i < points.Length; i += stride)
        {
            var point = points[i];
            points[i] = new(domain.U.Clamp(point.X), domain.V.Clamp(point.Y), point.Z);
        }
    }

    private void ClampEndpoints(Span<Point3d> points, Vector2d tolerance)
    {
        ClampNeighbor(0, 1, alongU: true, domain.U, tolerance.X, points);
        ClampNeighbor(0, 1, alongU: false, domain.V, tolerance.Y, points);
        ClampNeighbor(points.Length - 1, points.Length - 2, alongU: true, domain.U, tolerance.X, points);
        ClampNeighbor(points.Length - 1, points.Length - 2, alongU: false, domain.V, tolerance.Y, points);

        static void ClampNeighbor(int end, int inner, bool alongU, ParameterInterval axis, double tolerance, Span<Point3d> points)
        {
            if (NearEnd(Coordinate(points[end], alongU), axis, tolerance))
                points[inner] = SetCoordinate(points[inner], alongU, axis.Clamp(Coordinate(points[inner], alongU)));
        }
    }

    private void FlattenIfAlong(Span<Point3d> polygon, int joint, bool alongU, double uvTolerance)
    {
        var knot = polygon[joint];
        var k = Coordinate(knot, alongU);
        var axis = alongU ? domain.U : domain.V;
        if (!NearEnd(k, axis, uvTolerance) ||
            k != axis.Min && k != axis.Max && !(FollowsSide(polygon[joint - 1]) && FollowsSide(polygon[joint + 1])))
            return;
        polygon[joint - 1] = SetCoordinate(polygon[joint - 1], alongU, k);
        polygon[joint + 1] = SetCoordinate(polygon[joint + 1], alongU, k);

        bool FollowsSide(Point3d point) =>
            Math.Abs(Coordinate(point, alongU) - k) <= Math.Abs(Coordinate(point, !alongU) - Coordinate(knot, !alongU));
    }

    private void FixJoint(ReadOnlySpan<Point3d> traced, Span<Point3d> polygon, int joint, bool alongU,
        double uvTolerance, double before, double after, double budget)
    {
        var axis = alongU ? domain.U : domain.V;
        var k = Coordinate(polygon[joint], alongU);
        if (!NearEnd(k, axis, uvTolerance))
            return;
        var left = polygon[(joint - 3)..(joint + 1)];
        var right = polygon[joint..(joint + 4)];
        var currentA = Coordinate(left[2], alongU);
        var currentB = Coordinate(right[1], alongU);
        var oldLeft = traced[(joint - 3)..(joint + 1)];
        var oldRight = traced[joint..(joint + 4)];
        if (TryNeighbor(oldLeft, left, 2, alongU, k, budget, out _) &&
            TryNeighbor(oldRight, right, 1, alongU, k, budget, out _))
        {
            left[2] = SetCoordinate(left[2], alongU, k);
            right[1] = SetCoordinate(right[1], alongU, k);
            return;
        }
        if (!(before > 0 && after > 0 && double.IsFinite(before) && double.IsFinite(after)))
            return;

        var newA = k - (currentB - k) * (before / after);
        var newB = k + (k - currentA) * (after / before);
        var costA = double.PositiveInfinity;
        var costB = double.PositiveInfinity;
        var movesA = axis.Contains(newA) && axis.Contains(currentB) &&
            TryNeighbor(oldLeft, left, 2, alongU, newA, budget, out costA);
        var movesB = axis.Contains(newB) && axis.Contains(currentA) &&
            TryNeighbor(oldRight, right, 1, alongU, newB, budget, out costB);
        if (movesA && (!movesB || costA < costB))
            left[2] = SetCoordinate(left[2], alongU, newA);
        else if (movesB)
            right[1] = SetCoordinate(right[1], alongU, newB);
    }

    private bool TryNeighbor(ReadOnlySpan<Point3d> traced, ReadOnlySpan<Point3d> current, int index, bool alongU,
        double coordinate, double budget, out double cost)
    {
        Span<Point3d> candidate = stackalloc Point3d[4];
        current.CopyTo(candidate);
        candidate[index] = SetCoordinate(candidate[index], alongU, coordinate);
        return TrySpanBound(traced, candidate, budget, out cost);
    }

    private bool TryPolygonBound(ReadOnlySpan<Point3d> traced, ReadOnlySpan<Point3d> candidate, double budget,
        out double spent)
    {
        spent = 0;
        for (var i = 0; i < traced.Length - 1; i += 3)
        {
            if (!TrySpanBound(traced.Slice(i, 4), candidate.Slice(i, 4), budget, out var cost))
                return false;
            spent = Math.Max(cost, spent);
        }
        return true;
    }

    private bool TrySpanBound(ReadOnlySpan<Point3d> old, ReadOnlySpan<Point3d> moved, double budget, out double cost)
    {
        if (!TryCoarseSpanBound(old, moved, out cost))
            return false;
        if (cost == 0 || cost <= budget)
            return true;
        if (!(budget > 0 && double.IsFinite(budget)))
            return false;

        var uMoved = false;
        var vMoved = false;
        var newInside = true;
        for (var i = 0; i < old.Length; i++)
        {
            uMoved |= old[i].X != moved[i].X;
            vMoved |= old[i].Y != moved[i].Y;
            newInside &= domain.U.Contains(moved[i].X) && domain.V.Contains(moved[i].Y);
        }

        // A single box can combine the greatest displacement with the greatest surface
        // speed even where they occur in different stretches of the Bezier span. Split both
        // coordinate polygons at the same parameter and prove their clamped local hulls.
        var pending = new Stack<MoveSpan>();
        pending.Push(new(CubicAxis.Read(old, alongU: true), CubicAxis.Read(old, alongU: false),
            CubicAxis.Read(moved, alongU: true), CubicAxis.Read(moved, alongU: false), 0));
        var splits = 0;
        var worst = 0d;
        while (pending.TryPop(out var span))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var oldU = Clamp(span.OldU.Hull, domain.U);
            var oldV = Clamp(span.OldV.Hull, domain.V);
            var newU = Clamp(span.NewU.Hull, domain.U);
            var newV = Clamp(span.NewV.Hull, domain.V);
            if (!TryBoundPartials(oldU.Hull(newU), oldV.Hull(newV), out var speed))
                return false;

            var du = uMoved ? BoundCoordinateMove(span.OldU, span.NewU, oldU, newU, newInside) : 0;
            var dv = vMoved ? BoundCoordinateMove(span.OldV, span.NewV, oldV, newV, newInside) : 0;
            if (!(double.IsFinite(du) && double.IsFinite(dv)))
                return false;
            var piece = (((Interval)du).TightMultiply(speed.X) + ((Interval)dv).TightMultiply(speed.Y)).High;
            if (double.IsFinite(piece) && piece <= budget)
            {
                worst = Math.Max(piece, worst);
                continue;
            }
            if (span.Depth >= MaxSpanBoundDepth || splits >= MaxSpanBoundSplits)
                return false;
            splits++;
            var (left, right) = span.Split();
            pending.Push(right);
            pending.Push(left);
        }
        cost = worst;
        return true;

        static Interval Clamp(Interval value, ParameterInterval axis) => new(axis.Clamp(value.Low), axis.Clamp(value.High));
    }

    private static double BoundCoordinateMove(CubicAxis old, CubicAxis moved, Interval clampedOld, Interval clampedNew,
        bool newInside)
    {
        var sum = (Interval)0;
        var maximum = 0d;
        Add(old.First, moved.First, 1);
        Add(old.Second, moved.Second, InteriorBasisMaximum);
        Add(old.Third, moved.Third, InteriorBasisMaximum);
        Add(old.Last, moved.Last, 1);
        if (!(sum.IsFinite && double.IsFinite(maximum)))
            return double.PositiveInfinity;
        var best = Math.Min(sum.High, maximum);
        // When the new cubic lies in the domain, clamping its old partner cannot increase
        // the coordinate displacement. The two clamped hulls give another independent bound.
        if (newInside)
        {
            var clampedDifference = clampedNew.TightSubtract(clampedOld).Magnitude;
            if (!double.IsFinite(clampedDifference))
                return double.PositiveInfinity;
            best = Math.Min(best, clampedDifference);
        }
        return best;

        void Add(Interval a, Interval b, double weight)
        {
            var difference = b.TightSubtract(a).Magnitude;
            maximum = Math.Max(maximum, difference);
            sum = sum.TightAdd(((Interval)difference).TightMultiply(weight));
        }
    }

    private readonly record struct CubicAxis(Interval First, Interval Second, Interval Third, Interval Last)
    {
        internal Interval Hull => First.Hull(Second).Hull(Third).Hull(Last);

        internal static CubicAxis Read(ReadOnlySpan<Point3d> controls, bool alongU) =>
            new(Coordinate(controls[0], alongU), Coordinate(controls[1], alongU), Coordinate(controls[2], alongU),
                Coordinate(controls[3], alongU));

        internal (CubicAxis Left, CubicAxis Right) Split()
        {
            var a = Mid(First, Second);
            var b = Mid(Second, Third);
            var c = Mid(Third, Last);
            var d = Mid(a, b);
            var e = Mid(b, c);
            var center = Mid(d, e);
            return (new(First, a, d, center), new(center, e, c, Last));

            static Interval Mid(Interval a, Interval b) => a.TightAdd(b).TightMultiply(.5);
        }
    }

    private readonly record struct MoveSpan(CubicAxis OldU, CubicAxis OldV, CubicAxis NewU, CubicAxis NewV, int Depth)
    {
        internal (MoveSpan Left, MoveSpan Right) Split()
        {
            var (ou0, ou1) = OldU.Split();
            var (ov0, ov1) = OldV.Split();
            var (nu0, nu1) = NewU.Split();
            var (nv0, nv1) = NewV.Split();
            return (new(ou0, ov0, nu0, nv0, Depth + 1), new(ou1, ov1, nu1, nv1, Depth + 1));
        }
    }

    private bool TryCoarseSpanBound(ReadOnlySpan<Point3d> old, ReadOnlySpan<Point3d> moved, out double cost)
    {
        cancellationToken.ThrowIfCancellationRequested();
        cost = 0;
        if (old.SequenceEqual(moved))
            return true;
        Interval du = default, dv = default;
        var u = new Interval(old[0].X, old[0].X);
        var v = new Interval(old[0].Y, old[0].Y);
        for (var i = 0; i < old.Length; i++)
        {
            var a = old[i];
            var b = moved[i];
            u = u.Hull(new(Math.Min(a.X, b.X), Math.Max(a.X, b.X)));
            v = v.Hull(new(Math.Min(a.Y, b.Y), Math.Max(a.Y, b.Y)));
            var weight = i is 0 or 3 ? 1 : InteriorBasisMaximum;
            du += Delta(a.X, b.X) * weight;
            dv += Delta(a.Y, b.Y) * weight;
        }
        if (du == default && dv == default)
            return true;

        u = new(domain.U.Clamp(u.Low), domain.U.Clamp(u.High));
        v = new(domain.V.Clamp(v.Low), domain.V.Clamp(v.High));
        if (!TryBoundPartials(u, v, out var speed))
            return false;
        cost = (du * speed.X + dv * speed.Y).High;
        return double.IsFinite(cost);

        static Interval Delta(double a, double b) => a == b ? default : ((Interval)a).TightSubtract(b).Magnitude;
    }

    internal bool TryBoundPartials(Interval u, Interval v, out Vector2d speed)
    {
        speed = default;
        var knotsU = surface.KnotsU;
        var knotsV = surface.KnotsV;
        var degreeU = surface.DegreeU;
        var degreeV = surface.DegreeV;
        var bounds = surface.ActiveSurfaceBounds;
        if (!(u.Low <= u.High && v.Low <= v.High) || !bounds.U.Contains(u.Low) || !bounds.U.Contains(u.High) ||
            !bounds.V.Contains(v.Low) || !bounds.V.Contains(v.High))
            return false;
        var minU = SplineBasis.FindSpan(knotsU, degreeU, u.Low);
        var minV = SplineBasis.FindSpan(knotsV, degreeV, v.Low);
        var maxU = u.Low == u.High ? minU : SplineBasis.FindSpan(knotsU, degreeU, u.High, SplineKnotSide.Left);
        var maxV = v.Low == v.High ? minV : SplineBasis.FindSpan(knotsV, degreeV, v.High, SplineKnotSide.Left);
        if (CrossesJump(knotsU, degreeU, minU, maxU) || CrossesJump(knotsV, degreeV, minV, maxV))
            return false;

        var lu = 0d;
        var lv = 0d;
        for (var i = minU; i <= maxU; i++)
        for (var j = minV; j <= maxV; j++)
        {
            if (knotsU[i] == knotsU[i + 1] || knotsV[j] == knotsV[j + 1])
                continue;
            cancellationToken.ThrowIfCancellationRequested();
            if (!_cells.TryGetValue((i, j), out var cell))
            {
                cell = BlendSupportPatch.CreateCell(surface, surface.ControlPoints[0], i, j);
                if (cell is null)
                    return false;
                _cells.Add((i, j), cell);
            }
            IntervalTaylor ru = new Interval(Math.Max(u.Low, knotsU[i]), Math.Min(u.High, knotsU[i + 1]));
            IntervalTaylor rv = new Interval(Math.Max(v.Low, knotsV[j]), Math.Min(v.High, knotsV[j + 1]));
            ru[1] = 1;
            if (!TrySpeed(cell, ru, rv, out var su))
                return false;
            ru[1] = 0;
            rv[1] = 1;
            if (!TrySpeed(cell, ru, rv, out var sv))
                return false;
            lu = Math.Max(lu, su);
            lv = Math.Max(lv, sv);
        }
        if (offset is null)
        {
            var net = new CertifiedSplinePartials.Net(surface);
            // Derivative control nets preserve constant polynomial partials across a whole span.
            if (CertifiedSplinePartials.TryBoundPolynomialPartial(net, true, new(v.Low, v.High),
                default, default, out var du))
                lu = Math.Min(lu, CertifiedSplinePartials.ToUpperDouble(du));
            if (CertifiedSplinePartials.TryBoundPolynomialPartial(net, false, new(u.Low, u.High),
                default, default, out var dv))
                lv = Math.Min(lv, CertifiedSplinePartials.ToUpperDouble(dv));
        }
        speed = new(lu, lv);
        return true;

        bool CrossesJump(ReadOnlySpan<double> knots, int degree, int first, int last)
        {
            var minimum = offset is null ? degree + 1 : degree;
            for (var i = first + 1; i <= last; i++)
                if (i + minimum - 1 <= last && knots[i] == knots[i + minimum - 1])
                    return true;
            return false;
        }

        bool TrySpeed(BlendSupportPatch patch, IntervalTaylor a, IntervalTaylor b, out double upper)
        {
            upper = 0;
            if (!patch.TryRead(a, b, out var point, out var normal, requireNormal: offset is not null and not 0))
                return false;
            var rate = (point + normal * (Interval)(offset ?? 0)).Read(1);
            upper = new RoundedVector3d(rate.X, rate.Y, rate.Z).ScaledLength().High;
            return double.IsFinite(upper);
        }
    }

    private static bool NearEnd(double coordinate, ParameterInterval axis, double tolerance) =>
        coordinate < axis.Min + tolerance || coordinate > axis.Max - tolerance;

    private static double Coordinate(Point3d point, bool alongU) => alongU ? point.X : point.Y;

    private static Point3d SetCoordinate(Point3d point, bool alongU, double value) =>
        alongU ? new(value, point.Y, point.Z) : new(point.X, value, point.Z);
}
