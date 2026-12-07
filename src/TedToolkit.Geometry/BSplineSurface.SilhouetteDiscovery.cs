// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts boundary and interior start discovery in intersect/surface_tracer.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Finds and traces regular silhouette branches in a spline chart rectangle.</summary>
    /// <param name="projection">The parallel view direction or perspective eye.</param>
    /// <param name="distanceTolerance">The positive model-space deviation allowed at interior span checks.</param>
    /// <param name="angleToleranceRadians">The positive allowed tangent turn, at most π/2.</param>
    /// <param name="branches">The spatial and UV curve pairs found by the search on success.</param>
    /// <param name="domain">The tracing rectangle, or null for the active surface domain.</param>
    /// <param name="cancellationToken">Cancels discovery or tracing.</param>
    /// <returns>True when the bounded search and its discovered regular traces could be completed.</returns>
    /// <remarks>Supports degrees one through eight and continuous first partials across interior knots.
    /// Discovery uses bounded patch subdivision. Isolated singularities, two-dimensional grazing regions,
    /// and branches below the search resolution may have no returned curve.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle or a tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public bool TryFindSilhouetteBranches(PlaneProjection3d projection, double distanceTolerance, double angleToleranceRadians,
        out SurfaceSilhouetteSegment[] branches, Bounds2d? domain = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        branches = [];
        var bounds = ValidateActiveDomain(domain, nameof(domain));
        ValidateSilhouetteTraceArguments(bounds, distanceTolerance, angleToleranceRadians);
        var perspective = projection.Kind == PlaneProjection3d.ProjectionKind.Perspective;
        var view = projection.Auxiliary;
        if (DegreeU is <= 0 or > 8 || DegreeV is <= 0 or > 8 ||
            !HasContinuousPartials(KnotsU, DegreeU, bounds.U) || !HasContinuousPartials(KnotsV, DegreeV, bounds.V) ||
            (perspective ? !view.IsFinite : projection.Kind != PlaneProjection3d.ProjectionKind.Parallel ||
                !projection.Axis.TryNormalizeDirection(out view)))
            return false;
        try
        {
            var march = new SilhouetteMarch(this, bounds, projection, distanceTolerance, Math.Cos(angleToleranceRadians), cancellationToken);
            return new SilhouetteDiscovery(this, bounds, view, perspective, march, distanceTolerance, cancellationToken).TryFind(out branches);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private sealed class SilhouetteDiscovery(BSplineSurface surface, Bounds2d domain, Vector3d view, bool perspective,
        SilhouetteMarch march, double distanceTolerance, CancellationToken cancellationToken)
    {
        private const int MinimumCellDepth = 8;
        private const int MaximumCellDepth = 20;
        private const int CellBudget = 32768;
        private const int BranchBudget = 128;
        private const double SeedRoundoff = 2e-13;
        private const double ChartMatch = 1e-5;
        private readonly List<(SurfaceSilhouetteSegment Segment, BSplineCurve Uv, Bounds3d UvBounds)> _found = [];
        private readonly List<SilhouetteNode> _failed = [];
        private readonly HashSet<Point2d> _attempted = [];

        internal bool TryFind(out SurfaceSilhouetteSegment[] branches)
        {
            branches = [];
            var us = ReadSpans(surface.KnotsU, surface.DegreeU, domain.U);
            var vs = ReadSpans(surface.KnotsV, surface.DegreeV, domain.V);
            if ((long)us.Length * vs.Length > CellBudget)
                return false;
            var visited = 0;
            foreach (var (u, iu) in us)
            foreach (var (v, iv) in vs)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var box = new Bounds2d(u, v);
                var net = ReadNet(box, iu, iv);
                if (!MayContainZero(net))
                    continue;
                if (box.Min.X == domain.Min.X)
                    Scan(box.Min, new(box.Min.X, box.Max.Y), box, 8);
                if (box.Max.X == domain.Max.X)
                    Scan(new(box.Max.X, box.Min.Y), box.Max, box, 8);
                if (box.Min.Y == domain.Min.Y)
                    Scan(box.Min, new(box.Max.X, box.Min.Y), box, 8);
                if (box.Max.Y == domain.Max.Y)
                    Scan(new(box.Min.X, box.Max.Y), box.Max, box, 8);
                if (!Search(box, net, ref visited))
                    return false;
            }
            if (_found.Count >= BranchBudget || _failed.Exists(node => !IsCovered(node)))
                return false;
            branches = _found.Select(entry => entry.Segment).ToArray();
            return true;
        }

        private bool Search(Bounds2d box, ProofControl[] net, ref int visited)
        {
            var pending = new Stack<(Bounds2d Box, ProofControl[] Net, int Depth)>();
            pending.Push((box, net, 0));
            while (pending.TryPop(out var cell))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (++visited > CellBudget || _found.Count >= BranchBudget)
                    return false;
                if (!MayContainZero(cell.Net))
                    continue;
                if (cell.Depth >= MinimumCellDepth && ScanCell(cell.Box))
                    continue;
                if (cell.Depth == MaximumCellDepth)
                    continue;
                var x = cell.Box.Width / domain.Width >= cell.Box.Height / domain.Height;
                var lo = x ? cell.Box.Min.X : cell.Box.Min.Y;
                var hi = x ? cell.Box.Max.X : cell.Box.Max.Y;
                var mid = .5 * lo + .5 * hi;
                if (mid == lo || mid == hi)
                    continue;
                var (lower, upper) = BisectControlGrid(cell.Net, surface.DegreeU, surface.DegreeV, x);
                var inner = new ParameterInterval(lo, mid);
                var outer = new ParameterInterval(mid, hi);
                pending.Push((x ? cell.Box.WithU(outer) : cell.Box.WithV(outer), upper, cell.Depth + 1));
                pending.Push((x ? cell.Box.WithU(inner) : cell.Box.WithV(inner), lower, cell.Depth + 1));
            }
            return true;
        }

        private bool ScanCell(Bounds2d box)
        {
            var mid = box.Midpoint;
            var result = Scan(box.Min, new(box.Max.X, box.Min.Y), box, 1);
            result |= Scan(new(box.Min.X, box.Max.Y), box.Max, box, 1);
            result |= Scan(box.Min, new(box.Min.X, box.Max.Y), box, 1);
            result |= Scan(new(box.Max.X, box.Min.Y), box.Max, box, 1);
            result |= Scan(new(box.Min.X, mid.Y), new(box.Max.X, mid.Y), box, 2);
            result |= Scan(new(mid.X, box.Min.Y), new(mid.X, box.Max.Y), box, 2);
            return result || TryPlace(mid, box);
        }

        private bool Scan(Point2d from, Point2d to, Bounds2d box, int divisions)
        {
            var previous = from;
            var a = Read(previous, box);
            var found = double.IsFinite(a) && Math.Abs(a) <= SeedRoundoff && TryPlace(previous, box);
            for (var i = 1; i <= divisions; i++)
            {
                var current = Lerp(from, to, i / (double)divisions);
                var b = Read(current, box);
                if (double.IsFinite(b))
                {
                    if (Math.Abs(b) <= SeedRoundoff)
                        found |= TryPlace(current, box);
                    if (double.IsFinite(a) && a != 0 && b != 0 && (a < 0) != (b < 0))
                    {
                        var root = Bracket(previous, current, a < 0, box);
                        found |= TryPlace(root, box);
                    }
                }
                previous = current;
                a = b;
            }
            return found;
        }

        private Point2d Bracket(Point2d lower, Point2d upper, bool negative, Bounds2d box)
        {
            for (var step = 0; step < 44; step++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var mid = Lerp(lower, upper, .5);
                var f = Read(mid, box);
                if (!double.IsFinite(f) || f == 0 || mid == lower || mid == upper)
                    return mid;
                if ((f < 0) == negative)
                    lower = mid;
                else
                    upper = mid;
            }
            return Lerp(lower, upper, .5);
        }

        private bool TryPlace(Point2d uv, Bounds2d box)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (_found.Count >= BranchBudget)
                return false;
            var step = Math.Min(.02, Math.Max(box.Width / domain.Width, box.Height / domain.Height));
            if (!march.TryReadSeed(uv, step, out var node) ||
                !box.Contains(node.Uv, SeedRoundoff * Math.Max(domain.Width, domain.Height)))
                return false;
            if (IsCovered(node) || !_attempted.Add(node.Uv))
                return true;
            if (!march.TryTrace(node, out var candidate))
            {
                _failed.Add(node);
                return true;
            }
            var parameters = (BSplineCurve2d)candidate.Parameters;
            var controls = new Point3d[parameters.ControlPoints.Length];
            var bounds = Bounds3d.Empty;
            for (var i = 0; i < controls.Length; i++)
            {
                var p = parameters.ControlPoints[i];
                controls[i] = new((p.X - domain.Min.X) / domain.Width, (p.Y - domain.Min.Y) / domain.Height, 0);
                bounds = bounds.Include(controls[i]);
            }
            _found.Add((candidate, new(3, controls, parameters.Knots), bounds.Expand(ChartMatch)));
            return true;
        }

        private bool IsCovered(SilhouetteNode node)
        {
            var uv = new Point3d(node.Chart.X, node.Chart.Y, 0);
            var options = new CurvePointSearchOptions(CurvePointQuery.Closest, SingleResult: true, DistanceLimit: ChartMatch);
            foreach (var entry in _found)
            {
                if (!entry.UvBounds.Contains(uv))
                    continue;
                foreach (var nearest in entry.Uv.SolvePoint(uv, options))
                    if (entry.Segment.Curve.Evaluate(nearest.Parameters.Min).OffsetFrom(node.Field.Point).Length <= 2 * distanceTolerance)
                        return true;
            }
            return false;
        }

        private ProofControl[] ReadNet(Bounds2d box, int iu, int iv)
        {
            var p = surface.DegreeU;
            var q = surface.DegreeV;
            var firstU = iu - p;
            var firstV = iv - q;
            var controls = new ProofControl[(p + 1) * (q + 1)];
            var origin = perspective ? view.AsPoint() : surface._controlPoints[firstU * surface._countV + firstV];
            for (var i = 0; i <= p; i++)
            for (var j = 0; j <= q; j++)
            {
                var index = (firstU + i) * surface._countV + firstV + j;
                var position = Subtract(new(surface._controlPoints[index]), new(origin));
                var w = surface._weights.Length == 0 ? 1d : surface._weights[index];
                controls[i * (q + 1) + j] = new(Scale(position, w), w);
            }
            controls = ExtractAxis(controls, p + 1, q + 1, firstU, surface.KnotsU, box.Min.X, box.Max.X, true);
            return ExtractAxis(controls, p + 1, q + 1, firstV, surface.KnotsV, box.Min.Y, box.Max.Y, false);
        }

        private bool MayContainZero(ProofControl[] net)
        {
            // Derivatives with respect to the unit patch carry positive degree factors.
            // They can be omitted in this sign test.
            var width = surface.DegreeV + 1;
            var origin = net[0];
            var du = Difference(net[width], origin);
            var dv = Difference(net[1], origin);
            var hull = origin;
            for (var i = 0; i <= surface.DegreeU; i++)
            for (var j = 0; j < width; j++)
            {
                var at = i * width + j;
                var control = net[at];
                hull = Hull(hull, control);
                if (i < surface.DegreeU)
                    du = Hull(du, Difference(net[at + width], control));
                if (j + 1 < width)
                    dv = Hull(dv, Difference(net[at + 1], control));
            }
            var h = hull.Numerator;
            var first = du.Numerator;
            var second = dv.Numerator;
            Interval residual;
            if (perspective)
            {
                // With the eye as origin, dotting the cross product of composed
                // derivatives with the ray cancels all weight-derivative terms.
                residual = Dot(Cross(first, second), h);
            }
            else
            {
                var zu = Subtract(Scale(first, hull.Weight), Scale(h, du.Weight));
                var zv = Subtract(Scale(second, hull.Weight), Scale(h, dv.Weight));
                residual = Dot(Cross(zu, zv), new(view));
            }
            return !residual.IsFinite || residual != default && residual.Low <= 0 && residual.High >= 0;
        }

        private double Read(Point2d uv, Bounds2d box) => surface.ReadSilhouetteValue(uv, box, view, perspective);

        private static Point2d Lerp(Point2d a, Point2d b, double t) =>
            new(double.Lerp(a.X, b.X, t), double.Lerp(a.Y, b.Y, t));

        private static ProofControl Difference(ProofControl a, ProofControl b) =>
            new(Subtract(a.Numerator, b.Numerator), a.Weight.TightSubtract(b.Weight));

        private static ProofControl Hull(ProofControl a, ProofControl b) => new(new(
            a.Numerator.X.Hull(b.Numerator.X), a.Numerator.Y.Hull(b.Numerator.Y), a.Numerator.Z.Hull(b.Numerator.Z)),
            a.Weight.Hull(b.Weight));

        private static RoundedVector3d Subtract(RoundedVector3d a, RoundedVector3d b) =>
            new(a.X.TightSubtract(b.X), a.Y.TightSubtract(b.Y), a.Z.TightSubtract(b.Z));

        private static RoundedVector3d Scale(RoundedVector3d a, Interval b) =>
            new(a.X.TightMultiply(b), a.Y.TightMultiply(b), a.Z.TightMultiply(b));

        private static RoundedVector3d Cross(RoundedVector3d a, RoundedVector3d b) => new(
            a.Y.TightMultiply(b.Z).TightSubtract(a.Z.TightMultiply(b.Y)),
            a.Z.TightMultiply(b.X).TightSubtract(a.X.TightMultiply(b.Z)),
            a.X.TightMultiply(b.Y).TightSubtract(a.Y.TightMultiply(b.X)));

        private static Interval Dot(RoundedVector3d a, RoundedVector3d b) =>
            a.X.TightMultiply(b.X).TightAdd(a.Y.TightMultiply(b.Y)).TightAdd(a.Z.TightMultiply(b.Z));
    }
}
