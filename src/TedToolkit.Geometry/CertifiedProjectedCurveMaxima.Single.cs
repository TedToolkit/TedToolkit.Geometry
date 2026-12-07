// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the whole-domain maximum search in solidcore/src/curve/curve/projected_pair.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

public static partial class CertifiedProjectedCurveMaxima
{
    private const int MaximumBoxes = 32_768;
    private const int MaximumDepth = 128;

    /// <summary>Finds one feasible projected pair whose distance enclosure contains the global maximum.</summary>
    /// <param name="first">The first line, polyline, Hermite cubic, exact conic, or clamped positive-weight spline.</param>
    /// <param name="second">The second curve with an admitted exact definition.</param>
    /// <param name="projection">The orthogonal projection plane. Its normal is normalized before use.</param>
    /// <param name="distanceTolerance">The finite nonnegative allowance applied to the optional distance cutoff.</param>
    /// <param name="minimumDistance">An optional lower bound on the returned projected distance.</param>
    /// <param name="firstInterval">The first search interval, or the first curve's finite natural domain.</param>
    /// <param name="secondInterval">The second search interval, or the second curve's finite natural domain.</param>
    /// <param name="cancellationToken">Cancels the search between parameter boxes.</param>
    /// <returns>One globally certified witness pair, or null for disjoint domains or a certified cutoff exclusion.</returns>
    /// <remarks>Search intervals are intersected with the natural domains and may consist of one parameter.
    /// The search uses outward-rounded bounds from each curve's definition. The distance tolerance applies
    /// to selection against the cutoff and has no effect on proof accuracy.</remarks>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    /// <exception cref="ArgumentException">The projection plane is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A requested interval or a distance option is invalid.</exception>
    /// <exception cref="NotSupportedException">An exact enclosure, a whole-domain certificate, or the cutoff classification could not be established.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static CurvePairMaximum? FindMaximum(ICurve3d first, ICurve3d second, PlaneProjection3d projection,
        double distanceTolerance = 0, double? minimumDistance = null, ParameterInterval? firstInterval = null,
        ParameterInterval? secondInterval = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        cancellationToken.ThrowIfCancellationRequested();
        ValidateDistanceOptions(distanceTolerance, minimumDistance);
        var normal = BSplineCurve.GetPointQueryNormal(projection);
        var a = ClipMaximumInterval(first, firstInterval, nameof(firstInterval));
        var b = ClipMaximumInterval(second, secondInterval, nameof(secondInterval));
        if (a is not { } rangeA || b is not { } rangeB)
            return null;
        try
        {
            var firstDefinition = ReadMaximumCurve(first, rangeA);
            var secondDefinition = ReadMaximumCurve(second, rangeB);
            return new MaximumSearch(firstDefinition, secondDefinition, normal, cancellationToken).Run(distanceTolerance, minimumDistance);
        }
        catch (ArithmeticException error)
        {
            throw new NotSupportedException("The curve-pair maximum cannot be enclosed in double precision.", error);
        }
    }

    private static ParameterInterval? ClipMaximumInterval(ICurve3d curve, ParameterInterval? requested, string argument)
    {
        var minimum = requested?.Min ?? curve.DomainStart;
        var maximum = requested?.Max ?? curve.DomainEnd;
        if (!(minimum <= maximum && double.IsFinite(minimum) && double.IsFinite(maximum)))
            throw new ArgumentOutOfRangeException(argument, "A finite closed search interval is required.");
        var lo = Math.Max(minimum, curve.DomainStart);
        var hi = Math.Min(maximum, curve.DomainEnd);
        return lo <= hi ? new(lo, hi) : null;
    }

    private sealed class MaximumSearch(MaximumCurve first, MaximumCurve second, Vector3d normal, CancellationToken cancellationToken)
    {
        private readonly Vector _normal = Vector.From(normal);

        internal CurvePairMaximum? Run(double tolerance, double? minimumDistance)
        {
            var best = Candidate(first.At(first.Domain.Min), second.At(second.Domain.Min));
            var upper = best.Enclosure.High;
            var visited = 0;
            var pending = new Stack<MaximumBox>();
            Span<MaximumSample> row = stackalloc MaximumSample[3];
            Span<MaximumSample> column = stackalloc MaximumSample[3];
            foreach (var a in first.Pieces)
            {
                foreach (var b in second.Pieces)
                {
                    pending.Push(new(a, b, 0));
                    while (pending.TryPop(out var box))
                    {
                        cancellationToken.ThrowIfCancellationRequested();
                        if (++visited > MaximumBoxes)
                            throw Refused("The projected maximum exhausted its parameter-box budget.");
                        box = Contract(box);
                        Sample(first, box.First.Range, row);
                        Sample(second, box.Second.Range, column);
                        foreach (var x in row)
                        {
                            foreach (var y in column)
                            {
                                var candidate = Candidate(x, y);
                                // A replacement must still enclose all parameter boxes already discarded.
                                if (candidate.Enclosure.High > best.Enclosure.High)
                                    best = candidate;
                            }
                        }
                        var bound = Bound(Contract(box));
                        if (bound.Low <= bound.High && bound.High <= best.Enclosure.High)
                        {
                            upper = Math.Max(upper, bound.High);
                            continue;
                        }
                        if (box.Depth == MaximumDepth)
                            throw Refused("The projected maximum reached its subdivision depth limit.");
                        Split(box, pending);
                    }
                }
            }
            if (minimumDistance is { } required)
            {
                var cutoff = (Interval)required - tolerance;
                if (best.Enclosure.Low < cutoff.High)
                {
                    if (upper < cutoff.Low)
                        return null;
                    throw Refused("The maximum enclosure straddles the requested distance cutoff.");
                }
            }
            return new(best.Witness, best.Witness, best.Distance);
        }

        private static void Sample(MaximumCurve curve, Interval range, Span<MaximumSample> samples)
        {
            samples[0] = curve.At(range.Low);
            if (range.Low == range.High)
            {
                samples[1] = samples[0];
                samples[2] = samples[0];
            }
            else
            {
                samples[1] = curve.At(Vector.Middle(range));
                samples[2] = curve.At(range.High);
            }
        }

        private Corner Candidate(MaximumSample a, MaximumSample b)
        {
            var delta = Project(a.Enclosure - b.Enclosure);
            var enclosure = Vector.SquareRoot(delta.SquaredLength);
            var distance = normal.Cross(a.Point.OffsetFrom(b.Point)).Cross(normal).Length;
            if (!(enclosure.IsFinite && double.IsFinite(distance) && enclosure.Low <= distance && distance <= enclosure.High))
                throw Refused("The projected witness distance lies outside its definition enclosure.");
            return new(new(a.Parameter, b.Parameter, a.Side, b.Side, a.Point, b.Point), distance, enclosure, delta);
        }

        private MaximumBox Contract(MaximumBox box)
        {
            var (a, b) = (box.First, box.Second);
            var left = a.Read(a.Range);
            var right = b.Read(b.Range);
            var delta = Project(left.Point - right.Point);
            var ds = delta.Dot(Project(left.Derivative));
            var reverseDt = delta.Dot(Project(right.Derivative));
            return box with
            {
                First = a with { Range = Endpoint(a.Range, ds) },
                Second = b with { Range = Endpoint(b.Range, new(-reverseDt.High, -reverseDt.Low)) },
            };

            static Interval Endpoint(Interval domain, Interval derivative) =>
                derivative.Low >= 0 ? domain.High : derivative.High <= 0 ? domain.Low : domain;
        }

        private Interval Bound(MaximumBox box)
        {
            var (a, b) = (box.First, box.Second);
            // At a continuous knot, either adjacent span represents the same singleton point.
            if (a.Range.Low == a.Range.High && b.Range.Low == b.Range.High &&
                !first.HasPositionBreak(a.Range.Low) && !second.HasPositionBreak(b.Range.Low))
                return Candidate(first.At(a.Range.Low), second.At(b.Range.Low)).Enclosure;
            var left = a.Read(a.Range);
            var right = b.Read(b.Range);
            var delta = Project(left.Point - right.Point);
            var direct = delta.SquaredLength;
            var s = Vector.Middle(a.Range);
            var t = Vector.Middle(b.Range);
            var center = Project(a.Read(s).Point - b.Read(t).Point).SquaredLength;
            var centered = center + 2 * delta.Dot(Project(left.Derivative)) * (a.Range - s)
                - 2 * delta.Dot(Project(right.Derivative)) * (b.Range - t);
            var low = Math.Max(direct.Low, centered.Low);
            var high = Math.Min(direct.High, centered.High);
            return low <= high ? Vector.SquareRoot(new(low, high)) : new(low, high);
        }

        private Vector Project(Vector delta) => _normal.Cross(delta).Cross(_normal);

        private void Split(MaximumBox box, Stack<MaximumBox> pending)
        {
            const double minimumNormal = 2.2250738585072014e-308;
            var firstWidth = (box.First.Range.High - box.First.Range.Low) / Math.Max(first.Domain.Length, minimumNormal);
            var secondWidth = (box.Second.Range.High - box.Second.Range.Low) / Math.Max(second.Domain.Length, minimumNormal);
            var splitFirst = firstWidth >= secondWidth;
            var piece = splitFirst ? box.First : box.Second;
            var middle = Vector.Middle(piece.Range);
            if (!(piece.Range.Low < middle && middle < piece.Range.High))
                throw Refused("No representable subdivision closes the projected maximum bound.");
            var low = piece with { Range = new(piece.Range.Low, middle) };
            var high = piece with { Range = new(middle, piece.Range.High) };
            var deeper = box with { Depth = box.Depth + 1 };
            pending.Push(splitFirst ? deeper with { First = high } : deeper with { Second = high });
            pending.Push(splitFirst ? deeper with { First = low } : deeper with { Second = low });
        }
    }
}
