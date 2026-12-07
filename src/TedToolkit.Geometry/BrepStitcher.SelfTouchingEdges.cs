// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the all-or-none edge gluing in solidcore/src/boolean/api_brep.rs. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class BrepStitcher
{
    internal static Brep? GlueSelfTouchingEdges(Brep source, ReadOnlySpan<BrepTouchingEdgePair> pairs,
        CancellationToken cancellationToken) => new StitchState(source, solid: false, wellFormed: false,
            advanced: new(ManifoldOnly: false)).GlueTouchingCopies(pairs, cancellationToken);

    private sealed partial class StitchState
    {
        public Brep? GlueTouchingCopies(ReadOnlySpan<BrepTouchingEdgePair> pairs, CancellationToken cancellationToken)
        {
            try
            {
                foreach (var (kept, copy, sameDirection) in pairs)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (!CanJoin(kept) || !CanJoin(copy))
                        return null;
                    var primary = _edges[kept.Index];
                    var other = _edges[copy.Index];
                    if (primary.CurveLabel is { } a && other.CurveLabel is { } b && !Equals(a, b) ||
                        primary.MassAttribute is { } own && other.MassAttribute is { } inherited && own != inherited ||
                        !primary.Curve.TryBoundCorrespondenceGap(primary.Interval, other.Curve, other.Interval, out var gap,
                            reverseSecond: !sameDirection, cancellationToken: cancellationToken) || !(gap <= _source.Tolerance))
                        return null;
                    var combinedTolerance = ((RoundedInterval)other.Tolerance + gap).High;
                    if (!double.IsFinite(combinedTolerance))
                        return null;
                    _edges[kept.Index] = primary with
                    {
                        CurveLabel = primary.CurveLabel ?? other.CurveLabel,
                        MassAttribute = primary.MassAttribute ?? other.MassAttribute,
                        Tolerance = Math.Max(primary.Tolerance, combinedTolerance),
                    };
                    Join(kept, copy, new(!sameDirection, true, gap),
                        parameter => MapTouchingTrim(parameter, primary.Interval, reverse: !sameDirection));
                }

                var result = BuildBody(preserveSourceData: true, out _, out _);
                cancellationToken.ThrowIfCancellationRequested();
                result = result.ReanchorAuthoredRadialUses(cancellationToken);
                return result.GetMaterialCensus() == _source.GetMaterialCensus() &&
                    result.CheckTopology(cancellationToken).Length == 0 ? result : null;
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
            {
                return null;
            }
        }

        private static ICurve3d MapTouchingTrim(ICurve3d parameter, ParameterInterval target, bool reverse)
        {
            var domain = new ParameterInterval(parameter.DomainStart, parameter.DomainEnd);
            if (!reverse && domain == target)
                return parameter;
            var spline = BrepCurveGeometry.ReadExactAffineSpline(parameter, domain)
                ?? throw new NotSupportedException("The copied trim cannot be reparameterized exactly.");
            return (reverse ? spline.Reverse() : spline).Reparameterize(target);
        }
    }
}
