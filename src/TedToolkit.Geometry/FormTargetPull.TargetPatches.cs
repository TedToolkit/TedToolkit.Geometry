// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_clearance/target.rs::{piece,halves,halved_error}
// and solidcore-kernel/src/surface/distance_bound.rs::quotient_error.

namespace TedToolkit.Geometry;

public static partial class FormTargetPull
{
    // A complete UV rectangle has no entering trims. The positive-weight
    // quotient is contained in the widened hull of its projected coefficients.
    private sealed class ClearancePatch
    {
        private readonly HomogeneousPoint3d[] _controls;
        private readonly double _error;
        private readonly int _degreeU;
        private readonly int _degreeV;
        private readonly double _bendU;
        private readonly double _bendV;
        private ClearancePatch[]? _halves;
        internal Vector3d[] Hull { get; }
        internal double Widening { get; }

        private ClearancePatch(HomogeneousPoint3d[] controls, double error, int u, int v,
            Vector3d[] hull, double widening)
        {
            _controls = controls;
            _error = error;
            _degreeU = u;
            _degreeV = v;
            Hull = hull;
            Widening = widening;
            (_bendU, _bendV) = Bends(hull, u, v);
        }

        // form_limit.rs::patch_bends on a general tensor net. The result
        // selects a split direction and never enters the support inequality.
        private static (double U, double V) Bends(Vector3d[] points, int u, int v)
        {
            var a = points[0];
            var b = points[v];
            var c = points[u * (v + 1)];
            var d = points[^1];
            var regular = TryClearanceDirection(d.Subtract(a).Cross(c.Subtract(b)), out var normal);
            var twist = regular ? Math.Abs(a.Add(d).Subtract(b).Subtract(c).Dot(normal)) * .125 : 0;
            return (Across(v + 1, 1, u, v + 1), Across(u + 1, v + 1, v, 1));

            double Across(int lines, int row, int degree, int stride)
            {
                var worst = 0d;
                for (var j = 0; j < lines; j++)
                {
                    var start = j * row;
                    var first = points[start];
                    var last = points[start + stride * degree];
                    for (var i = 1; i < degree; i++)
                    {
                        var t = (double)i / degree;
                        var off = points[start + i * stride].Subtract(first.Scale(1 - t).Add(last.Scale(t)));
                        worst = Math.Max(worst, regular ? Math.Abs(off.Dot(normal)) : Math.Sqrt(off.LengthSquared));
                    }
                }
                return worst + twist;
            }
        }

        internal bool Loose(double fine) => _bendU + _bendV > fine;

        internal ClearancePatch[]? Halves(ClearanceBudget budget)
        {
            if (_halves is not null)
                return _halves;
            if (!budget.Reserve(2, _controls.Length))
                return null;
            var lastColumn = _degreeV;
            var lastRow = _degreeU * (_degreeV + 1);
            var across = _bendU != _bendV ? _bendU > _bendV :
                Math.Max(Distance(0, lastRow), Distance(lastColumn, Hull.Length - 1)) >=
                Math.Max(Distance(0, lastColumn), Distance(lastRow, Hull.Length - 1));
            var count = 1 + (across ? _degreeU : _degreeV);
            var lines = across ? _degreeV + 1 : _degreeU + 1;
            var stride = across ? _degreeV + 1 : 1;
            var low = new HomogeneousPoint3d[_controls.Length];
            var high = new HomogeneousPoint3d[_controls.Length];
            var work = new HomogeneousPoint3d[count];
            var error = _error;
            for (var j = 0; j < lines; j++)
            {
                var start = across ? j : j * count;
                var top = 0d;
                for (var i = 0; i < count; i++)
                {
                    var p = _controls[start + i * stride];
                    work[i] = p;
                    top = Math.Max(top, Math.Max(p.Numerator.MaximumMagnitude, p.Weight));
                }
                error = Math.Max(error, _error + CertifiedGeometry.Gamma(count) * (top + _error) + count * double.Epsilon);
                for (var n = count; n > 0; n--)
                {
                    low[start + (count - n) * stride] = work[0];
                    high[start + (n - 1) * stride] = work[n - 1];
                    for (var i = 0; i + 1 < n; i++)
                    {
                        var p = work[i];
                        var q = work[i + 1];
                        work[i] = new(p.Numerator.Scale(.5).Add(q.Numerator.Scale(.5)), p.Weight * .5 + q.Weight * .5);
                    }
                }
            }
            var first = Read(low, error, _degreeU, _degreeV);
            var second = Read(high, error, _degreeU, _degreeV);
            if (first is null || second is null)
                return null;
            _halves = [first, second];
            return _halves;

            double Distance(int i, int j) => Math.Sqrt(Hull[i].Subtract(Hull[j]).LengthSquared);
        }

        private static ClearancePatch? Read(HomogeneousPoint3d[] controls, double error, int u, int v)
        {
            var least = double.PositiveInfinity;
            var largest = 0d;
            var hull = new Vector3d[controls.Length];
            for (var i = 0; i < controls.Length; i++)
            {
                var p = controls[i];
                if (!(p.Weight > error && double.IsFinite(p.Weight)))
                    return null;
                hull[i] = p.Numerator.Divide(p.Weight);
                if (!hull[i].IsFinite)
                    return null;
                least = Math.Min(least, p.Weight);
                largest = Math.Max(largest, hull[i].MaximumMagnitude);
            }
            var widening = (error * (1 + largest) / (least - error) + CertifiedGeometry.Gamma(2) * largest) *
                (1 + CertifiedGeometry.Gamma(8));
            return double.IsFinite(widening) ? new(controls, error, u, v, hull, widening) : null;
        }

        internal static ClearancePatch[]? ReadSpans(BSplineSurface surface, Point3d origin, ClearanceBudget budget,
            CancellationToken token, ref double size)
        {
            var u = surface.DegreeU;
            var v = surface.DegreeV;
            var count = (long)(u + 1) * (v + 1);
            if (u < 1 || v < 1 || count > ClearanceBudget.ControlLimit)
                return null;
            var us = Spans(surface.KnotsU, u, surface.ControlPointCountU);
            var vs = Spans(surface.KnotsV, v, surface.ControlPointCountV);
            var total = (long)us.Count * vs.Count;
            if (total == 0 || total > ClearanceBudget.NodeLimit ||
                !budget.Reserve((int)total, (int)count, (long)u * (u + 1) + (long)v * (v + 1)))
                return null;

            var patches = new List<ClearancePatch>((int)total);
            foreach (var i in us)
                foreach (var j in vs)
                {
                    token.ThrowIfCancellationRequested();
                    // Use the kernel's outward blossom for non-Bezier spans.
                    // Enclose every homogeneous coefficient before projection.
                    var net = new RoundedSplineControl[(int)count];
                    for (var a = 0; a <= u; a++)
                        for (var b = 0; b <= v; b++)
                        {
                            var k = (i - u + a) * surface.ControlPointCountV + j - v + b;
                            var point = surface.ControlPoints[k];
                            RoundedInterval weight = surface.Weights.IsEmpty ? 1 : surface.Weights[k];
                            if (!(weight.Low > 0))
                                return null;
                            net[a * (v + 1) + b] = new(((RoundedInterval)point.X - origin.X) * weight,
                                ((RoundedInterval)point.Y - origin.Y) * weight, ((RoundedInterval)point.Z - origin.Z) * weight, weight);
                        }
                    net = BSplineSurface.ExtractAxis(net, u + 1, v + 1, i - u, surface.KnotsU,
                        surface.KnotsU[i], surface.KnotsU[i + 1], alongU: true);
                    net = BSplineSurface.ExtractAxis(net, u + 1, v + 1, j - v, surface.KnotsV,
                        surface.KnotsV[j], surface.KnotsV[j + 1], alongU: false);
                    var controls = new HomogeneousPoint3d[net.Length];
                    var error = 0d;
                    for (var k = 0; k < controls.Length; k++)
                    {
                        var c = net[k];
                        controls[k] = new(new(Mid(c.X), Mid(c.Y), Mid(c.Z)), Mid(c.Weight));
                    }
                    var patch = Read(controls, error, u, v);
                    if (patch is null)
                        return null;
                    foreach (var p in patch.Hull)
                        size = Math.Max(size, Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z) + 3 * patch.Widening);
                    patches.Add(patch);

                    double Mid(RoundedInterval interval)
                    {
                        var value = interval.Low * .5 + interval.High * .5;
                        var radius = Math.Max(value - interval.Low, interval.High - value);
                        error = Math.Max(error, Math.BitIncrement(radius));
                        return value;
                    }
                }
            return [.. patches];

            static List<int> Spans(ReadOnlySpan<double> knots, int degree, int count)
            {
                var spans = new List<int>();
                for (var i = degree; i < count; i++)
                    if (knots[i] < knots[i + 1])
                        spans.Add(i);
                return spans;
            }
        }
    }

    // Target::MAX_NODES limits the shared tree, including its initial grouping.
    // Bound the retained coefficient count and the initial blossom work too:
    // neither a high degree nor a dense multi-span chart gets a large allocation
    // before its contribution is known.
    private sealed class ClearanceBudget
    {
        internal const int NodeLimit = 1 << 18;
        internal const int ControlLimit = 1 << 22;
        private int _nodes;
        private int _controls;
        private long _work = 1L << 26;

        internal bool Reserve(int added, int count, long extractionCost = 0)
        {
            if (added <= 0 || count <= 0)
                return false;
            var amount = (long)count * added;
            var nodes = extractionCost == 0 ? added : 2 * added;
            if (nodes > NodeLimit - _nodes || amount > ControlLimit - _controls ||
                extractionCost > _work / amount)
                return false;
            _nodes += nodes;
            _controls += (int)amount;
            _work -= extractionCost * amount;
            return true;
        }
    }
}
