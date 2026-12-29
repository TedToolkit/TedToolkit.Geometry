// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the trim sweeps and widest-cell refinement in mass/enclosure.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // mass/enclosure.rs::volume_sign_within_cells. All sweeps and strips
    // of a sign proof, including its initial cells, draw from this limit.
    internal BrepVolumeSign GetCertifiedVolumeSignWithinCells(int limit, out bool overBudget)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(limit);
        overBudget = false;
        if (_faces.Length == 0 || !(IsClosedManifold || IsClosedTouchingSolids))
            return BrepVolumeSign.Undecided;
        var cells = new VolumeProofCells(limit);
        try
        {
            return TryEncloseProjectedVolume(out var volume, signOnly: true, CancellationToken.None, cells)
                ? volume.Sign : BrepVolumeSign.Undecided;
        }
        catch (ArithmeticException)
        {
            return BrepVolumeSign.Undecided;
        }
        finally
        {
            overBudget = cells.Refused;
        }
    }

    // Reserve the two children as a pair. A certificate from the last
    // available cell still counts when no further evaluations are needed.
    private sealed class VolumeProofCells(int remaining)
    {
        internal bool Refused { get; private set; }

        internal bool TryTake(int count)
        {
            if (remaining < count)
            {
                Refused = true;
                return false;
            }
            remaining -= count;
            return true;
        }
    }

    private sealed class VolumeFluxWork(int axis, double targetWidth, bool signOnly, bool refineStrips = false,
        BrepMomentPowers powers = default, bool relative = false, bool promoteRationalSweeps = false, bool deferCuts = false, VolumeProofCells? cells = null)
    {
        private readonly PriorityQueue<TrimSweepCell, (double Width, int Order)> _faces = new();
        private readonly PriorityQueue<StripCell, (double Width, int Order)> _strips = new();
        private Interval _lower;
        private Interval _upper;
        private Interval _gapLower;
        private Interval _gapUpper;
        private int _order;
        private int _promotionCount;
        private (Interval Flux, double Allowance)? _pending;

        internal bool TryTakeCells(int count) => cells is null || cells.TryTake(count);

        internal int Axis { get; } = axis;
        internal bool SignOnly => signOnly;
        internal bool RefineStrips { get; } = refineStrips;
        internal BrepMomentPowers Powers { get; } = powers;
        internal bool ChangedCutOrder { get; private set; }
        internal int Bisections { get; private set; }

        internal bool Add(SurfaceTrimSweep sweep)
        {
            if (!TryTakeCells(1) || !TrimSweepCell.TryRead(sweep, new(0, 0, 1, 1), 0, out var cell))
                return false;
            Add(cell);
            return true;
        }

        internal void AddStrip(ProjectedVolumeTrace first, ProjectedVolumeTrace second, Interval allowance) =>
            Add(new StripCell(first, second, allowance, 0));

        private void Add(TrimSweepCell cell)
        {
            var range = cell.Value;
            _lower = _lower.TightAdd(range.Low);
            _upper = _upper.TightAdd(range.High);
            if (cell.Depth < 32 && range.Low < range.High)
                _faces.Enqueue(cell, (range.Low - range.High, _order++));
        }

        private void Add(StripCell cell)
        {
            var allowance = cell.Allowance;
            _gapLower = _gapLower.TightAdd(allowance.Low);
            _gapUpper = _gapUpper.TightAdd(allowance.High);
            if (cell.Depth < 32 && allowance.Low < allowance.High)
                _strips.Enqueue(cell, (2 * (allowance.Low - allowance.High), _order++));
        }

        internal VolumeFluxResult? Refine(Interval fixedFlux, double fixedAllowance, CancellationToken cancellationToken)
        {
            if (deferCuts)
                _pending = (fixedFlux, fixedAllowance);
            return RefineCore(fixedFlux, fixedAllowance, cancellationToken, deferCuts);
        }

        internal VolumeFluxResult? RefinePending(CancellationToken cancellationToken) =>
            _pending is { } pending ? RefineCore(pending.Flux, pending.Allowance, cancellationToken, initialOnly: false) : null;

        private VolumeFluxResult? RefineCore(Interval fixedFlux, double fixedAllowance, CancellationToken cancellationToken,
            bool initialOnly)
        {
            var best = Current();
            while (best.IsFinite)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var width = ((Interval)best.High).TightSubtract(best.Low);
                var least = Math.Max(0, ((Interval)fixedAllowance).TightAdd(_gapLower).TightMultiply(2).Low);
                var faceBounds = FaceBounds();
                var workingWidth = RefineStrips ? width : ((Interval)faceBounds.High).TightSubtract(faceBounds.Low);
                var requested = relative ? ScaleWidth(targetWidth, best.Magnitude) : (Interval)targetWidth;
                if (signOnly ? best.Low > 0 || best.High < 0 : workingWidth.High <= requested.Low)
                    return Finish(BrepVolumeEnclosureStop.Reached, least);
                if (initialOnly)
                    return Finish(BrepVolumeEnclosureStop.Budget, least);
                if (RefineStrips && least > requested.High)
                {
                    // A later interval can have less magnitude than this one.
                    // Use its least possible target before stopping at the gap floor.
                    var minimum = relative ? ScaleWidth(targetWidth, Math.Max(0, Math.Max(best.Low, -best.High))).Low : targetWidth;
                    if (width.TightSubtract(least).High <= minimum)
                        return Finish(BrepVolumeEnclosureStop.GapFloor, least);
                }
                if (signOnly && faceBounds.Low >= -fixedAllowance && faceBounds.High <= fixedAllowance)
                    return Finish(BrepVolumeEnclosureStop.Exhausted, least);
                if (cells is null && Bisections == (Powers.IsVolume ? 4096 : 16384))
                    return Finish(TryPromoteRemaining(least) ? BrepVolumeEnclosureStop.Reached : BrepVolumeEnclosureStop.Budget, least);
                if (!RefineNext(cancellationToken, out var bisected))
                    return Finish(cells is { Refused: true } ? BrepVolumeEnclosureStop.Budget : BrepVolumeEnclosureStop.Exhausted, least);
                if (bisected)
                    Bisections++;
                var next = Current();
                best = new(Math.Max(best.Low, next.Low), Math.Min(best.High, next.High));
            }
            return null;

            Interval FaceBounds() => fixedFlux.TightAdd(new(_lower.Low, _upper.High));
            double UpperAllowance() => ((Interval)fixedAllowance).TightAdd(_gapUpper).High;
            Interval Current()
            {
                var allowance = UpperAllowance();
                return FaceBounds().TightAdd(new(-allowance, allowance));
            }

            bool TryPromoteRemaining(double least)
            {
                if (!promoteRationalSweeps || least > targetWidth)
                    return false;

                // A cell narrow enough for its fourth derivative can still be
                // queued when the bisection cap is reached. Tighten the widest
                // eligible cells in place instead of making more subdivisions.
                var candidates = _faces.UnorderedItems.OrderBy(item => item.Priority)
                    .Select(item => item.Element).Where(cell => !cell.Promoted && cell.Sweep.SupportsFourthOrder).Take(2048);
                foreach (var face in candidates)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (!face.TryPromote(out var promoted))
                        continue;
                    ReplaceFaceBound(face.Value, promoted.Value);
                    var next = Current();
                    best = new(Math.Max(best.Low, next.Low), Math.Min(best.High, next.High));
                    if (((Interval)best.High).TightSubtract(best.Low).High <= targetWidth)
                        return true;
                }
                return false;
            }

            VolumeFluxResult Finish(BrepVolumeEnclosureStop stop, double least) =>
                new(best, UpperAllowance(), ((Interval)fixedAllowance).TightMultiply(2).High, least, stop, Bisections);
        }

        private bool RefineNext(CancellationToken cancellationToken, out bool bisected)
        {
            bisected = false;
            while (_faces.Count > 0 || _strips.Count > 0)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (_strips.TryPeek(out _, out var stripPriority) &&
                    (!_faces.TryPeek(out _, out var facePriority) || stripPriority.CompareTo(facePriority) < 0))
                {
                    var strip = _strips.Dequeue();
                    if (!TryTakeCells(2))
                        return false;
                    if (!strip.TryCut(Powers, out var a, out var b))
                        continue;
                    _gapLower = _gapLower.TightSubtract(strip.Allowance.Low);
                    _gapUpper = _gapUpper.TightSubtract(strip.Allowance.High);
                    Add(a);
                    Add(b);
                    bisected = true;
                    return true;
                }
                var face = _faces.Dequeue();
                if (promoteRationalSweeps && _promotionCount < 1024 && !face.Promoted && face.Sweep.SupportsFourthOrder)
                {
                    if (!TryTakeCells(1))
                        return false;
                    _promotionCount++;
                    if (face.TryPromote(out var promoted))
                    {
                        ChangedCutOrder = true;
                        ReplaceFaceBound(face.Value, promoted.Value);
                        if (promoted.Depth < 32 && promoted.Value.Low < promoted.Value.High)
                            _faces.Enqueue(promoted, (promoted.Value.Low - promoted.Value.High, _order++));
                        return true;
                    }
                }
                if (!TryTakeCells(2))
                    return false;
                if (!face.TryCut(out var first, out var last))
                    continue;
                _lower = _lower.TightSubtract(face.Value.Low);
                _upper = _upper.TightSubtract(face.Value.High);
                Add(first);
                Add(last);
                bisected = true;
                return true;
            }
            return false;
        }

        private void ReplaceFaceBound(Interval old, Interval next)
        {
            _lower = _lower.TightSubtract(old.Low).TightAdd(next.Low);
            _upper = _upper.TightSubtract(old.High).TightAdd(next.High);
        }

        private readonly record struct StripCell(ProjectedVolumeTrace First, ProjectedVolumeTrace Second, Interval Allowance, int Depth)
        {
            internal bool TryCut(BrepMomentPowers powers, out StripCell first, out StripCell last)
            {
                last = default;
                return TryRestrict(new(0, .5), powers, out first) && TryRestrict(new(.5, 1), powers, out last);
            }

            private bool TryRestrict(ParameterInterval range, BrepMomentPowers powers, out StripCell cell)
            {
                cell = default;
                if (First.Restrict(new(0, 1), range) is not { } first || Second.Restrict(new(0, 1), range) is not { } second)
                    return false;
                var allowance = first.StripAllowance(second, powers);
                cell = new(first, second, allowance, Depth + 1);
                return allowance.IsFinite;
            }
        }
    }

    private readonly record struct VolumeFluxResult(Interval Bounds, double Allowance, double FixedWidth, double LeastWidth,
        BrepVolumeEnclosureStop Stop, int Bisections);

    private readonly record struct TrimSweepCell(SurfaceTrimSweep Sweep, Bounds2d Bounds, Interval Value, int Depth, bool SplitT,
        bool Promoted = false)
    {
        internal static bool TryRead(SurfaceTrimSweep sweep, Bounds2d bounds, int depth, out TrimSweepCell cell)
        {
            var value = sweep.Enclose(bounds, out var splitT);
            cell = new(sweep, bounds, value, depth, splitT);
            return value.IsFinite;
        }

        internal bool TryPromote(out TrimSweepCell cell)
        {
            cell = default;
            if (!Sweep.TryEncloseFourthOrder(Bounds, out var improved, out var splitT))
                return false;
            var value = new Interval(Math.Max(Value.Low, improved.Low), Math.Min(Value.High, improved.High));
            if (!value.IsFinite || value == Value)
                return false;
            cell = this with { Value = value, SplitT = splitT, Promoted = true };
            return true;
        }

        internal bool TryCut(out TrimSweepCell first, out TrimSweepCell last)
        {
            var mid = Bounds.Midpoint;
            var a = SplitT ? new Bounds2d(Bounds.Min, new(mid.X, Bounds.Max.Y))
                : new Bounds2d(Bounds.Min, new(Bounds.Max.X, mid.Y));
            var b = SplitT ? new Bounds2d(new(mid.X, Bounds.Min.Y), Bounds.Max)
                : new Bounds2d(new(Bounds.Min.X, mid.Y), Bounds.Max);
            last = default;
            return TryRead(Sweep, a, Depth + 1, out first) && TryRead(Sweep, b, Depth + 1, out last);
        }
    }

    private sealed class SurfaceTrimSweep(BSplineSurface.ISurfaceSweepField sweepField, CurveTaylorSpan trim,
        Interval uDomain, Interval vDomain, int sign, bool monotoneClipping = false)
    {
        internal bool SupportsFourthOrder => sweepField is BSplineSurface.ProjectedFluxField { SupportsFourthOrder: true };

        internal bool TryEncloseFourthOrder(Bounds2d box, out Interval volume, out bool splitT)
        {
            volume = default;
            splitT = true;
            if (sweepField is not BSplineSurface.ProjectedFluxField rational || !rational.SupportsFourthOrder ||
                !trim.TryRead(box.Min.X, box.Max.X, out var uv) || uv.X[0].Low < uDomain.Low || uv.X[0].High > uDomain.High)
                return false;

            var capped = uv.Y[0].Low >= vDomain.High;
            if (!capped && (uv.Y[0].Low < vDomain.Low || uv.Y[0].High > vDomain.High))
                return false;
            IntervalTaylor upper = capped ? (Interval)vDomain.High : uv.Y;
            var tWidth = ((Interval)box.Max.X).TightSubtract(box.Min.X);
            var sWidth = ((Interval)box.Max.Y).TightSubtract(box.Min.Y);
            var s = new Interval(box.Min.Y, box.Max.Y);
            IntervalTaylor across = s.TightMultiply(upper[0]);
            across[1] = upper[0];
            if (!rational.TryReadSeries(uv.X, upper * s, out var alongFlux) ||
                !rational.TryReadSeries(uv.X[0], across, out var crossFlux))
                return false;

            var alongFourth = (alongFlux * uv.X.Derivative() * upper)[4];
            var crossFourth = crossFlux[4].TightMultiply(uv.X[1]).TightMultiply(upper[0]);
            if (!alongFourth.IsFinite || !crossFourth.IsFinite)
                return false;

            // Tensor Simpson follows by applying each one-dimensional rule in
            // turn. Its normalized signed error in either variable is
            // -h^4 f'''' / 2880, with a nonnegative kernel on the fourth derivative.
            var errorT = tWidth.Square().Square().TightMultiply(alongFourth).TightDivide(-120);
            var errorS = sWidth.Square().Square().TightMultiply(crossFourth).TightDivide(-120);
            Span<Interval> stations = stackalloc Interval[] { box.Min.X,
                ((Interval)box.Min.X).TightAdd(box.Max.X).TightMultiply(.5), box.Max.X };
            Span<Interval> marks = stackalloc Interval[] { box.Min.Y,
                ((Interval)box.Min.Y).TightAdd(box.Max.Y).TightMultiply(.5), box.Max.Y };
            ReadOnlySpan<int> weights = [1, 4, 1];
            Interval total = default;
            for (var i = 0; i < stations.Length; i++)
            {
                if (!trim.TryRead(stations[i], stations[i], out var at))
                    return false;
                var a = Clip(at.X[0], uDomain);
                var b = Clip(at.Y[0], vDomain);
                var jacobian = at.X[1].TightMultiply(b);
                for (var j = 0; j < marks.Length; j++)
                {
                    var sample = rational.Read(a, b.TightMultiply(marks[j]), derivatives: false).Value;
                    total = total.TightAdd(sample.TightMultiply(jacobian).TightMultiply(weights[i] * weights[j]));
                }
            }

            var average = total.TightDivide(36).TightAdd(errorT).TightAdd(errorS);
            volume = average.TightMultiply(tWidth).TightMultiply(sWidth).TightMultiply(-sign);
            splitT = errorT.High - errorT.Low >= errorS.High - errorS.Low;
            return volume.IsFinite;
        }

        // A trim point contributes the integral from the lower V knot up to its V,
        // clipped to the cell. The outer cells allow a short chart continuation.
        internal Interval Enclose(Bounds2d box, out bool splitT)
        {
            splitT = true;
            if (!trim.TryRead(box.Min.X, box.Max.X, out var uv))
                return new(double.NegativeInfinity, double.PositiveInfinity);
            var u = Clip(uv.X[0], uDomain);
            if (uv.X[0].High <= uDomain.Low || uv.X[0].Low >= uDomain.High ||
                vDomain.Low == 0 && uv.Y[0].High <= 0 || uv.X[1] == default)
                return default;
            var b = Clip(uv.Y[0], vDomain);
            var s = new Interval(box.Min.Y, box.Max.Y);
            var v = s.TightMultiply(b);
            var tWidth = ((Interval)box.Max.X).TightSubtract(box.Min.X);
            var sWidth = ((Interval)box.Max.Y).TightSubtract(box.Min.Y);
            var area = tWidth.TightMultiply(sWidth);
            var crossesU = uv.X[0].Low < uDomain.Low || uv.X[0].High > uDomain.High;
            var clippedV = uv.Y[0].Low >= vDomain.High;
            var crossesV = !clippedV && (uv.Y[0].Low < vDomain.Low || uv.Y[0].High > vDomain.High);
            var flux = sweepField.Read(u, v, derivatives: !crossesU && !crossesV);
            var jacobian = uv.X[1].TightMultiply(b);
            var range = flux.Value.TightMultiply(jacobian);
            if (crossesU)
                range = range.Hull(default);
            if (!crossesU && !crossesV)
            {
                splitT = u.High - u.Low + box.Max.Y * (b.High - b.Low) >= sWidth.High * b.Magnitude;
            }
            if (!crossesU && !crossesV && flux.UU.IsFinite && flux.UV.IsFinite && flux.VV.IsFinite &&
                trim.TryRead(box.Midpoint.X, box.Midpoint.X, out var at))
            {
                var middleB = Clip(at.Y[0], vDomain);
                var middleV = middleB.TightMultiply(box.Midpoint.Y);
                var center = sweepField.Read(Clip(at.X[0], uDomain), middleV, derivatives: false).Value
                    .TightMultiply(at.X[1]).TightMultiply(middleB);
                var u1 = uv.X[1];
                var u2 = 2 * uv.X[2];
                var u3 = 6 * uv.X[3];
                var b1 = clippedV ? default : uv.Y[1];
                var b2 = clippedV ? default : 2 * uv.Y[2];
                var v1 = s * b1;
                var ft = flux.U * u1 + flux.V * v1;
                var ftt = flux.UU * u1.Square() + 2 * flux.UV * u1 * v1 + flux.VV * v1.Square() +
                    flux.U * u2 + flux.V * s * b2;
                var jt = u2 * b + u1 * b1;
                var jtt = u3 * b + 2 * u2 * b1 + u1 * b2;
                // The midpoint rule's integrated error has a nonnegative kernel
                // with mass h²/24 after averaging. Keep both signed derivative
                // bounds and apply the one-axis rule successively in t and sigma.
                var errorT = tWidth.Square().TightMultiply(ftt * jacobian + 2 * ft * jt + flux.Value * jtt);
                var errorS = sWidth.Square().TightMultiply(flux.VV * jacobian * b.Square());
                splitT = errorT.High - errorT.Low >= errorS.High - errorS.Low;
                var enclosure = center.TightAdd(errorT.TightAdd(errorS).TightDivide(24));
                var intersection = new Interval(Math.Max(range.Low, enclosure.Low), Math.Min(range.High, enclosure.High));
                if (intersection.IsFinite)
                    range = intersection;
            }
            var integral = range.TightMultiply(area).TightMultiply(-sign);
            if (monotoneClipping && crossesU && (uv.X[1].Low >= 0 || uv.X[1].High <= 0) &&
                trim.TryRead(box.Min.X, box.Min.X, out var start) && trim.TryRead(box.Max.X, box.Max.X, out var end))
            {
                // On a monotone interval, the integral of the clipped signed
                // U velocity is exactly the change of the clipped coordinate.
                var variation = Clip(end.X[0], uDomain).TightSubtract(Clip(start.X[0], uDomain));
                variation = uv.X[1].Low >= 0 ? new(Math.Max(0, variation.Low), variation.High) :
                    new(variation.Low, Math.Min(0, variation.High));
                var clipped = flux.Value.TightMultiply(b).TightMultiply(variation).TightMultiply(sWidth).TightMultiply(-sign);
                var intersection = new Interval(Math.Max(integral.Low, clipped.Low), Math.Min(integral.High, clipped.High));
                if (intersection.IsFinite)
                    return intersection;
            }
            return integral;
        }

        private static Interval Clip(Interval value, Interval span) =>
            new(Math.Clamp(value.Low, span.Low, span.High), Math.Clamp(value.High, span.Low, span.High));
    }
}
