// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts exact-content reuse and FIFO eviction from nurbs/b_spline_curve/analysis.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private ValidationSplineSpeedMemo? _validationSplineSpeedMemo;

    private BSplineLowSpeedIssue? FindValidationLowSpeed(BSplineCurve? curve, CancellationToken cancellationToken)
    {
        if (curve is null)
            return null;
        cancellationToken.ThrowIfCancellationRequested();
        // The degree-one and degree-two validation bounds already give the inexpensive path for regular spans.
        if (curve.Degree <= 2 || curve.ControlPoints.Length > ValidationSplineSpeedMemo.MaximumControlPoints)
            return curve.FindFirstLowSpeed(cancellationToken);
        var memo = LazyInitializer.EnsureInitialized(ref _validationSplineSpeedMemo, static () => new ValidationSplineSpeedMemo());
        return memo.FindFirstLowSpeed(curve, cancellationToken);
    }

    internal sealed class ValidationSplineSpeedMemo
    {
        internal const int MaximumControlPoints = 512;
        internal const int Capacity = 64;

        private readonly Dictionary<BSplineCurve, BSplineLowSpeedIssue?> _results = new(new ExactCurveComparer());
        private readonly Queue<BSplineCurve> _insertionOrder = new();
        private readonly object _gate = new();

        internal BSplineLowSpeedIssue? FindFirstLowSpeed(BSplineCurve curve, CancellationToken cancellationToken)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (curve.ControlPoints.Length > MaximumControlPoints)
                return curve.FindFirstLowSpeed(cancellationToken);
            if (TryGet(curve, out var kept))
            {
                cancellationToken.ThrowIfCancellationRequested();
                return kept;
            }

            // Only completed full-domain speed checks are reused. The search and any failure stay outside the cache lock.
            var result = curve.FindFirstLowSpeed(cancellationToken);
            lock (_gate)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (_results.TryAdd(curve, result))
                {
                    _insertionOrder.Enqueue(curve);
                    if (_results.Count > Capacity)
                        _results.Remove(_insertionOrder.Dequeue());
                }
            }
            return result;
        }

        internal bool TryGet(BSplineCurve curve, out BSplineLowSpeedIssue? result)
        {
            lock (_gate)
                return _results.TryGetValue(curve, out result);
        }

        // The fixed property, domain policy and tolerances are implicit in this memo. The interval comes from the keyed knot vector.
        private sealed class ExactCurveComparer : IEqualityComparer<BSplineCurve>
        {
            public bool Equals(BSplineCurve? first, BSplineCurve? second)
            {
                if (ReferenceEquals(first, second))
                    return true;
                if (first is null || second is null || first.Degree != second.Degree ||
                    first.ControlPoints.Length != second.ControlPoints.Length || !SameBits(first.Knots, second.Knots) ||
                    !SameBits(first.Weights, second.Weights))
                    return false;
                for (var i = 0; i < first.ControlPoints.Length; i++)
                {
                    var a = first.ControlPoints[i];
                    var b = second.ControlPoints[i];
                    if (Bits(a.X) != Bits(b.X) || Bits(a.Y) != Bits(b.Y) || Bits(a.Z) != Bits(b.Z))
                        return false;
                }
                return true;
            }

            public int GetHashCode(BSplineCurve curve)
            {
                var hash = new HashCode();
                hash.Add(curve.Degree);
                hash.Add(curve.ControlPoints.Length);
                foreach (var point in curve.ControlPoints)
                {
                    hash.Add(Bits(point.X));
                    hash.Add(Bits(point.Y));
                    hash.Add(Bits(point.Z));
                }
                foreach (var knot in curve.Knots)
                    hash.Add(Bits(knot));
                hash.Add(curve.Weights.Length);
                foreach (var weight in curve.Weights)
                    hash.Add(Bits(weight));
                return hash.ToHashCode();
            }

            private static bool SameBits(ReadOnlySpan<double> first, ReadOnlySpan<double> second)
            {
                if (first.Length != second.Length)
                    return false;
                for (var i = 0; i < first.Length; i++)
                {
                    if (Bits(first[i]) != Bits(second[i]))
                        return false;
                }
                return true;
            }

            private static long Bits(double value) => BitConverter.DoubleToInt64Bits(value);
        }
    }
}
