// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the UV candidate construction in SolidCore's intersect/topology_solver/projected_bound.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int ProjectedSeedLimit = 4096;
    private const int SilhouetteSeedLimit = 256;

    internal bool TryGetProjectedMaximumCandidate(Point3d target, Vector3d normal, CancellationToken cancellationToken,
        out BrepFacePoint witness, out ParameterInterval distance)
    {
        witness = default;
        distance = default;
        if (DegreeU is <= 0 or > ProjectedBoundDegree || DegreeV is <= 0 or > ProjectedBoundDegree)
            return false;
        var domain = ActiveSurfaceBounds;
        var uSpans = ReadSpans(KnotsU, DegreeU, domain.U);
        var vSpans = ReadSpans(KnotsV, DegreeV, domain.V);
        var total = (long)uSpans.Length * vSpans.Length;
        if (total == 0 || total > ProjectedSeedLimit)
            return false;
        var cellCount = (int)total;
        var hints = CollectSilhouetteSeeds(uSpans, vSpans, normal, SilhouetteSeedLimit, cancellationToken);
        var sampleCount = Math.Min((ProjectedSeedLimit - 4 - hints.Count) / 9, cellCount);

        var best = double.NegativeInfinity;
        var bestUv = default(Point2d);
        var tested = new HashSet<Point2d>();
        Consider(domain.Min);
        Consider(new(domain.Min.X, domain.Max.Y));
        Consider(new(domain.Max.X, domain.Min.Y));
        Consider(domain.Max);
        Span<double> uSites = stackalloc double[3];
        Span<double> vSites = stackalloc double[3];
        for (var index = 0; index < sampleCount; index++)
        {
            // Distribute the fixed budget across the full knot-cell list. Include its end cells.
            var cell = sampleCount == 1 ? cellCount / 2 : index * (cellCount - 1) / (sampleCount - 1);
            ReadSites(uSpans[cell / vSpans.Length].Interval, uSites);
            ReadSites(vSpans[cell % vSpans.Length].Interval, vSites);
            foreach (var u in uSites)
            foreach (var v in vSites)
                Consider(new(u, v));
        }
        foreach (var hint in hints)
            Consider(hint);
        if (!double.IsFinite(best) || !TryGetCandidateDistance(bestUv, target, normal, out var hit, out var enclosure))
            return false;
        witness = hit;
        distance = enclosure;
        return true;

        void Consider(Point2d seed)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!tested.Add(seed))
                return;
            try
            {
                var (uv, value) = RefineProjectedMaximum(seed, domain, target, normal, cancellationToken);
                if (value > best)
                {
                    best = value;
                    bestUv = uv;
                }
            }
            catch (ArithmeticException)
            {
                // A failed seed contributes no witness. The global proof still must cover its cell.
            }
        }

        static void ReadSites(ParameterInterval span, Span<double> sites)
        {
            sites[0] = span.Min;
            sites[1] = .5 * span.Min + .5 * span.Max;
            sites[2] = span.Max;
        }
    }

    private (Point2d Parameters, double Value) RefineProjectedMaximum(Point2d uv, Bounds2d domain,
        Point3d target, Vector3d normal, CancellationToken cancellationToken)
    {
        var value = Project(Evaluate(uv.X, uv.Y).OffsetFrom(target)).LengthSquared;
        if (!double.IsFinite(value))
            return (uv, double.NegativeInfinity);
        for (var step = 0; step < 48; step++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var jet = EvaluateJet(uv.X, uv.Y);
            var q = Project(jet.Position.OffsetFrom(target));
            var u = Project(jet.DerivativeU);
            var v = Project(jet.DerivativeV);
            var gu = q.Dot(u);
            var gv = q.Dot(v);
            var uu = u.Dot(u) + q.Dot(Project(jet.DerivativeUU));
            var uv2 = u.Dot(v) + q.Dot(Project(jet.DerivativeUV));
            var vv = v.Dot(v) + q.Dot(Project(jet.DerivativeVV));
            if (!(double.IsFinite(gu) && double.IsFinite(gv) && double.IsFinite(uu) &&
                  double.IsFinite(uv2) && double.IsFinite(vv)))
                break;

            var holdU = (uv.X == domain.Min.X && gu <= 0) || (uv.X == domain.Max.X && gu >= 0);
            var holdV = (uv.Y == domain.Min.Y && gv <= 0) || (uv.Y == domain.Max.Y && gv >= 0);
            Vector2d move;
            if (holdU && !holdV && vv < 0)
                move = new(0, -gv / vv);
            else if (holdV && !holdU && uu < 0)
                move = new(-gu / uu, 0);
            else if (!holdU && !holdV)
            {
                var determinant = uu * vv - uv2 * uv2;
                if (!(uu < 0 && vv < 0 && determinant > 0 && double.IsFinite(determinant)))
                    break;
                move = new((uv2 * gv - vv * gu) / determinant, (uv2 * gu - uu * gv) / determinant);
            }
            else
                break;

            var next = new Point2d(domain.U.Clamp(uv.X + move.X), domain.V.Clamp(uv.Y + move.Y));
            if (next == uv || !double.IsFinite(next.X) || !double.IsFinite(next.Y))
                break;
            var nextValue = Project(Evaluate(next.X, next.Y).OffsetFrom(target)).LengthSquared;
            if (!double.IsFinite(nextValue) || nextValue < value)
                break;
            uv = next;
            value = nextValue;
        }
        return (uv, value);

        Vector3d Project(Vector3d v) => normal.Cross(v).Cross(normal);
    }

    private bool TryGetCandidateDistance(Point2d uv, Point3d target, Vector3d normal,
        out BrepFacePoint witness, out ParameterInterval distance)
    {
        witness = default;
        distance = default;
        if (!this.TryGetPointBounds(uv, out var box))
            return false;
        var intervals = new RoundedVector3d(new(box.Min.X, box.Max.X), new(box.Min.Y, box.Max.Y), new(box.Min.Z, box.Max.Z));
        if (!AffineCurveBounds.TryGetProjectedDistance(intervals, target, normal, out var bounded))
            return false;
        var point = Evaluate(uv.X, uv.Y);
        var measured = normal.Cross(point.OffsetFrom(target)).Cross(normal).Length;
        if (!double.IsFinite(measured) || !bounded.Contains(measured))
            return false;
        witness = new(uv, point);
        distance = bounded;
        return true;
    }
}
