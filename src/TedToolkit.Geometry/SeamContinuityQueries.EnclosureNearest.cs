// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts nearest_box and the Krawczyk steps in query/seam_bound.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SeamContinuityQueries
{
    private sealed partial class SeamAngleProof
    {
        private const int NearestSteps = 4;

        private static void NarrowNearest(BSplineSurface surface, Bounds2d domain, RoundedVector3d curve, ref Interval u, ref Interval v)
        {
            for (var i = 0; i < NearestSteps; i++)
            {
                if (!TryNarrowNearest(surface, domain, curve, u, v, out var ku, out var kv))
                    return;
                var shrunk = ku.High - ku.Low < (u.High - u.Low) * .5 || kv.High - kv.Low < (v.High - v.Low) * .5;
                (u, v) = (ku, kv);
                if (!shrunk)
                    return;
            }
        }

        private static bool TryNarrowNearest(BSplineSurface surface, Bounds2d domain, RoundedVector3d curve, Interval u, Interval v,
            out Interval nearestU, out Interval nearestV)
        {
            nearestU = nearestV = default;
            var mu = Center(u);
            var mv = Center(v);
            if (!SurfaceCertification.TryReadGapSurfaceJet(surface, u, v, 2, out var box) ||
                !SurfaceCertification.TryReadGapSurfaceJet(surface, mu, mv, 1, out var middle))
                return false;

            var g = middle.Position - curve;
            var f0 = middle.U.Dot(g);
            var f1 = middle.V.Dot(g);
            g = box.Position - curve;
            var a = box.U.LengthSquared() + box.UU.Dot(g);
            var b = box.U.Dot(box.V) + box.UV.Dot(g);
            var d = box.V.LengthSquared() + box.VV.Dot(g);
            var (ma, mb, md) = (Center(a), Center(b), Center(d));
            var det = Math.FusedMultiplyAdd(ma, md, -mb * mb);
            if (det == 0 || !double.IsFinite(det))
                return false;
            var du = u.TightSubtract(mu);
            var dv = v.TightSubtract(mv);
            var x = Row(mu, md / det, -mb / det, 1, 0);
            var y = Row(mv, -mb / det, ma / det, 0, 1);
            if (!x.IsFinite || !y.IsFinite)
                return false;

            // A constrained minimum is an interior stationary point, a stationary
            // point along a true boundary side, or a corner of the support domain.
            (Interval U, Interval V)? hull = null;
            Add(x, y);
            foreach (var (at, fixedU) in new[] { (domain.U.Min, true), (domain.U.Max, true), (domain.V.Min, false), (domain.V.Max, false) })
            {
                var fixedRange = fixedU ? u : v;
                if (at < fixedRange.Low || at > fixedRange.High)
                    continue;
                if (!TryNarrowSide(surface, curve, at, fixedU ? v : u, fixedU, out var free))
                    return false;
                if (fixedU)
                    Add(at, free, fixedU: true);
                else
                    Add(free, at, fixedV: true);
            }
            foreach (var eu in new[] { domain.U.Min, domain.U.Max })
            foreach (var ev in new[] { domain.V.Min, domain.V.Max })
                Add(eu, ev, fixedU: true, fixedV: true);
            if (hull is not { } result)
                return false;
            (nearestU, nearestV) = result;
            return true;

            Interval Row(double m, double c0, double c1, double p0, double p1) =>
                (Interval)m - (c0 * f0 + c1 * f1) + ((Interval)p0 - (c0 * a + c1 * b)) * du +
                ((Interval)p1 - (c0 * b + c1 * d)) * dv;

            void Add(Interval possibleU, Interval possibleV, bool fixedU = false, bool fixedV = false)
            {
                var nu = new Interval(Math.Max(u.Low, possibleU.Low), Math.Min(u.High, possibleU.High));
                var nv = new Interval(Math.Max(v.Low, possibleV.Low), Math.Min(v.High, possibleV.High));
                if (!nu.IsFinite || !nv.IsFinite)
                    return;
                if ((fixedU || fixedV) && SurfaceCertification.TryReadGapSurfaceJet(surface, nu, nv, 1, out var p))
                {
                    var residual = p.Position - curve;
                    if (fixedU && DescentInward(p.U.Dot(residual), nu.Low == domain.U.Min) ||
                        fixedV && DescentInward(p.V.Dot(residual), nv.Low == domain.V.Min))
                        return;
                }
                hull = hull is { } prior ? (prior.U.Hull(nu), prior.V.Hull(nv)) : (nu, nv);
            }

            static bool DescentInward(Interval gradient, bool atMinimum) =>
                atMinimum ? gradient.High < 0 : gradient.Low > 0;
        }

        private static bool TryNarrowSide(BSplineSurface surface, RoundedVector3d curve, double at, Interval free,
            bool fixedU, out Interval result)
        {
            result = default;
            var mid = Center(free);
            if (!SurfaceCertification.TryReadGapSurfaceJet(surface, fixedU ? at : free, fixedU ? free : at, 2, out var box) ||
                !SurfaceCertification.TryReadGapSurfaceJet(surface, fixedU ? at : mid, fixedU ? mid : at, 1, out var point))
                return false;
            var f = (fixedU ? point.V : point.U).Dot(point.Position - curve);
            var tangent = fixedU ? box.V : box.U;
            var acceleration = fixedU ? box.VV : box.UU;
            var derivative = tangent.LengthSquared() + acceleration.Dot(box.Position - curve);
            var inverse = 1 / Center(derivative);
            if (!double.IsFinite(inverse))
                return false;
            result = (Interval)mid - inverse * f + ((Interval)1 - inverse * derivative) * free.TightSubtract(mid);
            return result.IsFinite;
        }

        private static double Center(Interval interval) => double.Lerp(interval.Low, interval.High, .5);
    }
}
