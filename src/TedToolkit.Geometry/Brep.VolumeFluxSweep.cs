// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the trim sweeps and widest-cell refinement in mass/enclosure.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed class VolumeFluxWork(int axis, double targetWidth, bool signOnly, bool refineStrips = false,
        BrepMomentPowers powers = default, bool relative = false)
    {
        private readonly PriorityQueue<TrimSweepCell, (double Width, int Order)> _faces = new();
        private readonly PriorityQueue<StripCell, (double Width, int Order)> _strips = new();
        private Interval _lower;
        private Interval _upper;
        private Interval _gapLower;
        private Interval _gapUpper;
        private int _order;

        internal int Axis { get; } = axis;
        internal bool SignOnly => signOnly;
        internal bool RefineStrips { get; } = refineStrips;
        internal BrepMomentPowers Powers { get; } = powers;

        internal bool Add(SurfaceTrimSweep sweep)
        {
            if (!TrimSweepCell.TryRead(sweep, new(0, 0, 1, 1), 0, out var cell))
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
            var best = Current();
            var count = 0;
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
                if (count == (Powers.IsVolume ? 4096 : 16384))
                    return Finish(BrepVolumeEnclosureStop.Budget, least);
                if (!CutNext(cancellationToken))
                    return Finish(BrepVolumeEnclosureStop.Exhausted, least);
                count++;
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

            VolumeFluxResult Finish(BrepVolumeEnclosureStop stop, double least) =>
                new(best, UpperAllowance(), ((Interval)fixedAllowance).TightMultiply(2).High, least, stop, count);
        }

        private bool CutNext(CancellationToken cancellationToken)
        {
            while (_faces.Count > 0 || _strips.Count > 0)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (_strips.TryPeek(out _, out var stripPriority) &&
                    (!_faces.TryPeek(out _, out var facePriority) || stripPriority.CompareTo(facePriority) < 0))
                {
                    var strip = _strips.Dequeue();
                    if (!strip.TryCut(Powers, out var a, out var b))
                        continue;
                    _gapLower = _gapLower.TightSubtract(strip.Allowance.Low);
                    _gapUpper = _gapUpper.TightSubtract(strip.Allowance.High);
                    Add(a);
                    Add(b);
                    return true;
                }
                var face = _faces.Dequeue();
                if (!face.TryCut(out var first, out var last))
                    continue;
                _lower = _lower.TightSubtract(face.Value.Low);
                _upper = _upper.TightSubtract(face.Value.High);
                Add(first);
                Add(last);
                return true;
            }
            return false;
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

    private readonly record struct TrimSweepCell(SurfaceTrimSweep Sweep, Bounds2d Bounds, Interval Value, int Depth, bool SplitT)
    {
        internal static bool TryRead(SurfaceTrimSweep sweep, Bounds2d bounds, int depth, out TrimSweepCell cell)
        {
            var value = sweep.Enclose(bounds, out var splitT);
            cell = new(sweep, bounds, value, depth, splitT);
            return value.IsFinite;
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

    private sealed class SurfaceTrimSweep(BSplineSurface.ISurfaceSweepField field, CurveTaylorSpan trim,
        Interval uDomain, Interval vDomain, int sign, bool monotoneClipping = false)
    {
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
            var flux = field.Read(u, v, derivatives: !crossesU && !crossesV);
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
                var center = field.Read(Clip(at.X[0], uDomain), middleV, derivatives: false).Value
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
