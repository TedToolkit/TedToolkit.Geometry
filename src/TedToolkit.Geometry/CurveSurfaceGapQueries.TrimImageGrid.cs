// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts TrimPair::on_grid and the fitted grid correspondence in query/curve_surface_gap.rs.

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    private static readonly TrimImageGapMemo DefaultTrimImageGapMemo = new();

    private static bool TryBoundGridTrimImage(BSplineCurve source, ICurve3d trim, BSplineSurface target,
        ParameterInterval sourceRange, ParameterInterval trimRange, Bounds2d domain, ReadOnlySpan<double> trimKnots,
        double resolution, double enough, TrimImageGapMemo? memo, CancellationToken cancellationToken, out double bound)
    {
        bound = default;
        var scaled = enough / 16384;
        if (!(enough > 0 && double.IsNormal(enough) && double.IsNormal(scaled)) ||
            !TrimControlsWithinDomain(trim, domain, cancellationToken))
            return false;

        // The largest power of two at most enough / 2^14. Both positive-weight nets
        // retain their weights, knots and degrees, hence their nonnegative rational bases.
        var step = Math.ScaleB(1, Math.ILogB(scaled));
        var slack = 2 * step;
        var origin = source.ControlPoints[0];
        if (!TryMoveTrimGridControls(source.ControlPoints, origin, step, cancellationToken, out var curvePoints, out var curveRoom) ||
            !TryMoveTrimGridControls(target.ControlPoints, origin, step, cancellationToken, out var surfacePoints, out var surfaceRoom) ||
            !(((RoundedInterval)curveRoom).TightAdd(surfaceRoom).High <= slack))
            return false;

        // For any correspondence, the original residual differs from the moved residual
        // by at most the sum of the two control displacements. The UV trim is untouched.
        // Fit on the moved geometry itself, so the proof and its cache key agree.
        var movedEnough = ((RoundedInterval)enough).TightSubtract(slack).Low;
        var movedCurve = BSplineCurve.FromControlNet(source.Degree, curvePoints, source.Knots, source.Weights);
        var movedSurface = BSplineSurface.CreateUnclamped(target.DegreeU, target.DegreeV, surfacePoints,
            target.KnotsU, target.KnotsV, target.Weights);
        var key = memo is null ? default : GridTrimKey(movedCurve, trim, movedSurface, sourceRange, trimRange, domain,
            resolution, enough, slack);
        if (memo is not null && memo.TryRead(key, out bound))
        {
            cancellationToken.ThrowIfCancellationRequested();
            return true;
        }

        var search = new LiftGapSearch(movedCurve, movedSurface, domain, trim, null, resolution, movedEnough, cancellationToken);
        if (!search.TryBoundTrimImage(movedCurve, sourceRange, trimRange, trimKnots, out var movedBound))
            return false;
        var enclosed = ((RoundedInterval)movedBound).TightAdd(slack).High;
        if (!(enclosed <= enough))
            return false;
        cancellationToken.ThrowIfCancellationRequested();
        memo?.Keep(key, enclosed);
        bound = enclosed;
        return true;
    }

    private static bool TryMoveTrimGridControls(ReadOnlySpan<Point3d> controls, Point3d origin, double step,
        CancellationToken cancellationToken, out Point3d[] moved, out double room)
    {
        moved = new Point3d[controls.Length];
        room = 0;
        for (var i = 0; i < moved.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var point = controls[i];
            var grid = new Point3d(Snap(point.X - origin.X), Snap(point.Y - origin.Y), Snap(point.Z - origin.Z));
            if (!grid.IsFinite)
                return false;
            moved[i] = grid;
            // Enclose subtraction by the original anchor as well as the grid rounding.
            // Cartesian control coordinates retain their original weights exactly.
            var displacement = new RoundedVector3d(point) - new RoundedVector3d(origin) - new RoundedVector3d(grid);
            room = Math.Max(room, displacement.ScaledLength().High);
            if (!double.IsFinite(room))
                return false;
        }
        return true;

        double Snap(double coordinate) => Math.Round(coordinate / step, MidpointRounding.AwayFromZero) * step;
    }

    private static bool TrimControlsWithinDomain(ICurve3d trim, Bounds2d domain, CancellationToken cancellationToken)
    {
        if (trim is BSplineCurve cartesian)
        {
            foreach (var point in cartesian.ControlPoints)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (point.Z != 0 || !domain.U.Contains(point.X) || !domain.V.Contains(point.Y))
                    return false;
            }
            return true;
        }

        foreach (var point in ((HomogeneousBSplineCurve)trim).ControlPoints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!(point.Weight > 0 && double.IsFinite(point.Weight)) || !point.Numerator.IsFinite ||
                point.Numerator.Z != 0 || !Within(point.Numerator.X, point.Weight, domain.U) ||
                !Within(point.Numerator.Y, point.Weight, domain.V))
                return false;
        }
        return true;

        static bool Within(double numerator, double weight, ParameterInterval axis) =>
            FloatingPointExpansion.TryProduct(axis.Min, weight, out var lower) &&
            FloatingPointExpansion.TryProduct(axis.Max, weight, out var upper) &&
            IsAtLeast(numerator, lower) && IsAtMost(numerator, upper);

        // Compare to the exact product, including the rounding residual if the high
        // component equals the numerator. This also avoids overflow in a difference.
        static bool IsAtLeast(double value, ReadOnlySpan<double> product) =>
            value > product[^1] || value == product[^1] && (product.Length == 1 || product[0] <= 0);
        static bool IsAtMost(double value, ReadOnlySpan<double> product) =>
            value < product[^1] || value == product[^1] && (product.Length == 1 || product[0] >= 0);
    }

    private static UInt128 GridTrimKey(BSplineCurve source, ICurve3d trim, BSplineSurface surface,
        ParameterInterval sourceRange, ParameterInterval trimRange, Bounds2d domain, double resolution, double enough, double slack)
    {
        var digest = new GeometryContentDigest();
        WriteCurve(ref digest, source);
        digest.WriteWord((ulong)surface.DegreeU);
        digest.WriteWord((ulong)surface.DegreeV);
        digest.WriteDoubles(surface.KnotsU);
        digest.WriteDoubles(surface.KnotsV);
        WritePoints(ref digest, surface.ControlPoints);
        digest.WriteDoubles(surface.Weights);
        digest.WriteFlag(trim is HomogeneousBSplineCurve);
        if (trim is HomogeneousBSplineCurve homogeneous)
        {
            digest.WriteWord((ulong)homogeneous.Degree);
            digest.WriteDoubles(homogeneous.Knots);
            digest.WriteWord((ulong)homogeneous.ControlPoints.Length);
            foreach (var point in homogeneous.ControlPoints)
            {
                digest.WriteDouble(point.Numerator.X);
                digest.WriteDouble(point.Numerator.Y);
                digest.WriteDouble(point.Numerator.Z);
                digest.WriteDouble(point.Weight);
            }
        }
        else
            WriteCurve(ref digest, (BSplineCurve)trim);
        digest.WriteDouble(sourceRange.Min);
        digest.WriteDouble(sourceRange.Max);
        digest.WriteDouble(trimRange.Min);
        digest.WriteDouble(trimRange.Max);
        digest.WriteDouble(domain.U.Min);
        digest.WriteDouble(domain.U.Max);
        digest.WriteDouble(domain.V.Min);
        digest.WriteDouble(domain.V.Max);
        digest.WriteDouble(resolution);
        digest.WriteDouble(enough);
        digest.WriteDouble(slack);
        return digest.Finish();

        static void WriteCurve(ref GeometryContentDigest digest, BSplineCurve curve)
        {
            digest.WriteWord((ulong)curve.Degree);
            digest.WriteDoubles(curve.Knots);
            WritePoints(ref digest, curve.ControlPoints);
            digest.WriteDoubles(curve.Weights);
        }

        static void WritePoints(ref GeometryContentDigest digest, ReadOnlySpan<Point3d> points)
        {
            digest.WriteWord((ulong)points.Length);
            foreach (var point in points)
            {
                digest.WriteDouble(point.X);
                digest.WriteDouble(point.Y);
                digest.WriteDouble(point.Z);
            }
        }
    }

    internal sealed class TrimImageGapMemo
    {
        private const int MaxEntries = 65536;
        private readonly object _gate = new();
        private readonly Dictionary<UInt128, double> _bounds = new();
        private int _hits;
        private int _proofs;

        internal (int Hits, int Proofs) Counters
        {
            get
            {
                lock (_gate)
                    return (_hits, _proofs);
            }
        }

        internal bool TryRead(UInt128 key, out double bound)
        {
            lock (_gate)
            {
                if (!_bounds.TryGetValue(key, out bound))
                    return false;
                _hits++;
                return true;
            }
        }

        internal void Keep(UInt128 key, double bound)
        {
            lock (_gate)
            {
                _proofs++;
                if (_bounds.Count >= MaxEntries)
                    _bounds.Clear();
                _bounds.TryAdd(key, bound);
            }
        }
    }
}
