// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts geom/nurbs_enclosure.rs and tangent_end_rib/certificate.rs::{cells,
// partials_over,partials_about} for a rational round and its affine cap.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed class NativeCuspRibNet(BSplineSurface basis, bool pastKnots)
    {
        private const int CellLimit = 256;
        private readonly record struct Cell(RoundedInterval Range, int Span);

        private readonly record struct HomogeneousBox(RoundedVector3d Position, RoundedInterval Weight)
        {
            public static HomogeneousBox operator +(HomogeneousBox a, HomogeneousBox b) =>
                new(a.Position + b.Position, a.Weight + b.Weight);

            public static HomogeneousBox operator *(HomogeneousBox a, RoundedInterval b) =>
                new(a.Position * b, a.Weight * b);
        }

        internal bool TryRead(RoundedInterval u, RoundedInterval v, int order, out SurfaceCertification.GapSurfaceJet jet)
        {
            jet = default;
            if (!TryReadCells(u, v, order, out var us, out var vs))
                return false;
            var um = Mid(u);
            var vm = Mid(v);
            var uc = us.Find(a => a.Range.Low <= um && um <= a.Range.High);
            var vc = vs.Find(a => a.Range.Low <= vm && vm <= a.Range.High);
            if (!TryReadPiece(new(um, uc.Span), new(vm, vc.Span), 0, default, out var p))
                return false;
            var origin = new Point3d(Mid(p.Position.X), Mid(p.Position.Y), Mid(p.Position.Z));
            if (!TryReadCellsAbout(us, vs, order, origin, out jet))
                return false;
            jet = jet with { Position = jet.Position + new RoundedVector3d(origin) };
            return true;
        }

        internal bool TryReadAbout(RoundedInterval u, RoundedInterval v, Point3d origin, out RoundedVector3d position)
        {
            position = default;
            if (!TryReadCells(u, v, 0, out var us, out var vs) || !TryReadCellsAbout(us, vs, 0, origin, out var jet))
                return false;
            position = jet.Position;
            return true;
        }

        private bool TryReadCells(RoundedInterval u, RoundedInterval v, int order, out List<Cell> us, out List<Cell> vs)
        {
            us = vs = [];
            if (!u.IsFinite || !v.IsFinite || order is < 0 or > 2)
                return false;
            var continuity = order == 2 ? 1 : 0;
            return TryCut(basis.KnotsU, basis.DegreeU, u, continuity, out us) &&
                TryCut(basis.KnotsV, basis.DegreeV, v, continuity, out vs) && us.Count * vs.Count <= CellLimit;
        }

        private bool TryCut(ReadOnlySpan<double> knots, int degree, RoundedInterval range, int continuity, out List<Cell> pieces)
        {
            pieces = [];
            var l = knots.Length - degree - 1;
            var first = knots[degree];
            var last = knots[l];
            if (!pastKnots && (range.Low < first || range.High > last))
                return false;
            if (range.Low < first)
                pieces.Add(new(new(range.Low, Math.Min(range.High, first)), degree));
            var a = Math.Max(range.Low, first);
            var b = Math.Min(range.High, last);
            if (a <= b)
            {
                if (continuity == 1 && SurfaceCertification.CrossesFirstDerivativeBreak(knots, degree, new(a, b)))
                    return false;
                var across = a == b;
                var start = SplineBasis.FindSpan(knots, degree, a, across ? SplineKnotSide.Left : SplineKnotSide.Right);
                var end = SplineBasis.FindSpan(knots, degree, b, across ? SplineKnotSide.Right : SplineKnotSide.Left);
                for (var span = start; span <= end; span++)
                {
                    if (knots[span] < knots[span + 1])
                        pieces.Add(new(new(Math.Max(a, knots[span]), Math.Min(b, knots[span + 1])), span));
                    if (pieces.Count > CellLimit)
                        return false;
                }
            }
            if (range.High > last)
                pieces.Add(new(new(Math.Max(last, range.Low), range.High), l - 1));
            return pieces.Count > 0 && pieces.Count <= CellLimit;
        }

        private bool TryReadCellsAbout(List<Cell> us, List<Cell> vs, int order, Point3d origin,
            out SurfaceCertification.GapSurfaceJet output)
        {
            output = default;
            var found = false;
            foreach (var u in us)
            foreach (var v in vs)
            {
                if (!TryReadPiece(u, v, order, origin, out var jet))
                    return false;
                output = found ? output.Union(jet) : jet;
                found = true;
            }
            return found;
        }

        private bool TryReadPiece(Cell u, Cell v, int order, Point3d origin, out SurfaceCertification.GapSurfaceJet jet)
        {
            jet = default;
            var pu = basis.DegreeU;
            var pv = basis.DegreeV;
            var mu = Mid(u.Range);
            var mv = Mid(v.Range);
            var a = ReadBasis(basis.KnotsU, pu, u.Span, mu);
            var b = ReadBasis(basis.KnotsV, pv, v.Span, mv);
            var d = new HomogeneousBox[pu + 1, pv + 1];
            var vector = new RoundedVector3d(origin);
            var points = basis.ControlPoints;
            var weights = basis.Weights;
            for (var i = 0; i <= pu; i++)
            for (var j = 0; j <= pv; j++)
            {
                var sum = default(HomogeneousBox);
                for (var s = 0; s <= pu; s++)
                for (var t = 0; t <= pv; t++)
                {
                    var index = (u.Span + s - pu) * basis.ControlPointCountV + v.Span + t - pv;
                    var weight = weights.IsEmpty ? 1 : weights[index];
                    var p = points[index];
                    var raw = new RoundedVector3d(p.X * weight, p.Y * weight, p.Z * weight);
                    sum += new HomogeneousBox(raw, weight) * (a[i, s] * b[j, t]);
                }
                d[i, j] = new(sum.Position - vector * sum.Weight, sum.Weight);
            }

            var up = Powers(u.Range - mu, pu);
            var vp = Powers(v.Range - mv, pv);
            var sampled = new HomogeneousBox[order + 1, order + 1];
            for (var i = 0; i <= order; i++)
            for (var j = 0; j <= order - i; j++)
            {
                var sum = default(HomogeneousBox);
                for (var s = i; s <= pu; s++)
                for (var t = j; t <= pv; t++)
                    sum += d[s, t] * (up[s - i] * vp[t - j]);
                sampled[i, j] = sum;
            }
            var baseWeight = sampled[0, 0].Weight;
            if (!(baseWeight.Low > 0))
                return false;
            var cartesian = new RoundedVector3d[3, 3];
            for (var i = 0; i <= order; i++)
            for (var j = 0; j <= order - i; j++)
            {
                var p = sampled[i, j].Position;
                for (var s = 0; s <= i; s++)
                for (var t = 0; t <= j; t++)
                {
                    if (s == 0 && t == 0)
                        continue;
                    var coefficient = (s == 1 ? i : 1) * (t == 1 ? j : 1);
                    p -= cartesian[i - s, j - t] * ((RoundedInterval)coefficient * sampled[s, t].Weight);
                }
                cartesian[i, j] = p / baseWeight;
            }
            jet = new(cartesian[0, 0], cartesian[1, 0], cartesian[0, 1],
                cartesian[2, 0], cartesian[1, 1], cartesian[0, 2]);
            return jet.IsFinite;
        }

        private static RoundedInterval[] Powers(RoundedInterval step, int degree)
        {
            var terms = new RoundedInterval[degree + 1];
            terms[0] = 1;
            for (var i = 1; i <= degree; i++)
                terms[i] = terms[i - 1] * step * ((RoundedInterval)1 / i);
            return terms;
        }

        internal static RoundedInterval[,] ReadBasis(ReadOnlySpan<double> knots, int degree, int span, RoundedInterval x)
        {
            var end = degree + 1;
            var ndu = new RoundedInterval[end, end];
            var left = new RoundedInterval[end];
            var right = new RoundedInterval[end];
            ndu[0, 0] = 1;
            for (var j = 1; j <= degree; j++)
            {
                left[j] = x - knots[span + 1 - j];
                right[j] = (RoundedInterval)knots[span + j] - x;
                RoundedInterval saved = 0;
                for (var r = 0; r < j; r++)
                {
                    ndu[j, r] = (RoundedInterval)knots[span + r + 1] - knots[span + 1 - j + r];
                    var take = ndu[r, j - 1] / ndu[j, r];
                    ndu[r, j] = saved + right[r + 1] * take;
                    saved = left[j - r] * take;
                }
                ndu[j, j] = saved;
            }
            var derivatives = new RoundedInterval[end, end];
            for (var j = 0; j <= degree; j++)
                derivatives[0, j] = ndu[j, degree];
            var a = new RoundedInterval[2, end];
            for (var r = 0; r <= degree; r++)
            {
                var from = 0;
                var to = 1;
                a[from, 0] = 1;
                for (var k = 1; k <= degree; k++)
                {
                    RoundedInterval d = 0;
                    var rk = r - k;
                    var pk = degree - k;
                    if (r >= k)
                    {
                        a[to, 0] = a[from, 0] / ndu[pk + 1, rk];
                        d = a[to, 0] * ndu[rk, pk];
                    }
                    var j1 = rk >= -1 ? 1 : -rk;
                    var j2 = r - 1 <= pk ? k - 1 : degree - r;
                    for (var j = j1; j <= j2; j++)
                    {
                        a[to, j] = (a[from, j] - a[from, j - 1]) / ndu[pk + 1, rk + j];
                        d += a[to, j] * ndu[rk + j, pk];
                    }
                    if (r <= pk)
                    {
                        a[to, k] = ((RoundedInterval)0 - a[from, k - 1]) / ndu[pk + 1, r];
                        d += a[to, k] * ndu[r, pk];
                    }
                    derivatives[k, r] = d;
                    (from, to) = (to, from);
                }
            }
            var scale = (double)degree;
            for (var k = 1; k <= degree; k++)
            {
                for (var j = 0; j <= degree; j++)
                    derivatives[k, j] *= scale;
                scale *= degree - k;
            }
            return derivatives;
        }

        private static double Mid(RoundedInterval x) => .5 * (x.Low + x.High);
    }
}
