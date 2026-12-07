// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's query/seam_bound.rs.

namespace TedToolkit.Geometry;

/// <summary>An enclosure of the largest acute normal angle along a seam.</summary>
/// <param name="LowerRadians">A lower bound on the largest angle.</param>
/// <param name="UpperRadians">An upper bound on the largest angle.</param>
public readonly record struct SeamNormalAngleEnclosure(double LowerRadians, double UpperRadians);

public static partial class SeamContinuityQueries
{
    /// <summary>Encloses the largest acute angle between the normals at the local feet of a spline seam.</summary>
    /// <param name="curve">The spline seam in model space.</param>
    /// <param name="interval">The positive-length interval on the seam.</param>
    /// <param name="first">The first spline support.</param>
    /// <param name="second">The second spline support.</param>
    /// <param name="limitRadians">The angle used to guide refinement, in radians.</param>
    /// <param name="cancellationToken">Cancels projection or subdivision.</param>
    /// <returns>The enclosure, or null when the whole interval could not be enclosed.</returns>
    /// <remarks>The feet are nearest points local to the projected parameter traces, with each search
    /// constrained to its spline domain. The upper bound includes the intervals between stations.</remarks>
    /// <exception cref="ArgumentNullException">A curve or surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or angle is invalid.</exception>
    /// <exception cref="OperationCanceledException">The query was canceled.</exception>
    public static SeamNormalAngleEnclosure? GetNormalAngleEnclosure(BSplineCurve curve, ParameterInterval interval,
        BSplineSurface first, BSplineSurface second, double limitRadians = 0, CancellationToken cancellationToken = default)
    {
        ValidateEnclosureInput(curve, interval, first, second, limitRadians, cancellationToken);
        return SeamAngleProof.Prepare(curve, interval, first, second, cancellationToken)?.Enclose(limitRadians);
    }

    /// <summary>Bounds the largest acute seam angle from below using resolved stations.</summary>
    /// <param name="curve">The spline seam in model space.</param>
    /// <param name="interval">The positive-length interval on the seam.</param>
    /// <param name="first">The first spline support.</param>
    /// <param name="second">The second spline support.</param>
    /// <param name="cancellationToken">Cancels projection or station evaluation.</param>
    /// <returns>The lower bound in radians, or null when no station could be enclosed.</returns>
    /// <inheritdoc cref="GetNormalAngleEnclosure" path="/exception"/>
    public static double? GetNormalAngleLowerBound(BSplineCurve curve, ParameterInterval interval,
        BSplineSurface first, BSplineSurface second, CancellationToken cancellationToken = default)
    {
        ValidateEnclosureInput(curve, interval, first, second, 0, cancellationToken);
        return SeamAngleProof.Prepare(curve, interval, first, second, cancellationToken)?.LowerBound();
    }

    /// <summary>Tests whether every piece of a seam has a certified acute angle at most the given limit.</summary>
    /// <param name="curve">The spline seam in model space.</param>
    /// <param name="interval">The positive-length interval on the seam.</param>
    /// <param name="first">The first spline support.</param>
    /// <param name="second">The second spline support.</param>
    /// <param name="limitRadians">The largest permitted angle in radians.</param>
    /// <param name="pieceBudget">The maximum number of pieces evaluated.</param>
    /// <param name="cancellationToken">Cancels projection or subdivision.</param>
    /// <returns>True when the limit was proved over the whole interval. False when the proof could not be completed.</returns>
    /// <inheritdoc cref="GetNormalAngleEnclosure" path="/exception"/>
    public static bool IsNormalAngleWithin(BSplineCurve curve, ParameterInterval interval, BSplineSurface first,
        BSplineSurface second, double limitRadians, int pieceBudget, CancellationToken cancellationToken = default)
    {
        ValidateEnclosureInput(curve, interval, first, second, limitRadians, cancellationToken);
        ArgumentOutOfRangeException.ThrowIfNegative(pieceBudget);
        return pieceBudget != 0 && SeamAngleProof.Prepare(curve, interval, first, second, cancellationToken)
            ?.IsWithin(limitRadians, pieceBudget) == true;
    }

    private static void ValidateEnclosureInput(BSplineCurve curve, ParameterInterval interval, BSplineSurface first,
        BSplineSurface second, double limitRadians, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (!(interval.Length > 0 && double.IsFinite(interval.Length) && interval.Min >= curve.DomainStart && interval.Max <= curve.DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (!(limitRadians >= 0 && double.IsFinite(limitRadians)))
            throw new ArgumentOutOfRangeException(nameof(limitRadians));
        cancellationToken.ThrowIfCancellationRequested();
    }

    private sealed partial class SeamAngleProof
    {
        private const int StartingPieces = 16;
        private const int EnclosureDepth = 12;
        private const int DecisionDepth = 17;
        private const int MaximumPieces = 65536;
        private readonly BSplineCurve _curve;
        private readonly double[] _stations;
        private readonly Side _first;
        private readonly Side _second;
        private readonly CancellationToken _cancellationToken;

        private SeamAngleProof(BSplineCurve curve, double[] stations, Side first, Side second, CancellationToken cancellationToken)
        {
            _curve = curve;
            _stations = stations;
            _first = first;
            _second = second;
            _cancellationToken = cancellationToken;
        }

        internal static SeamAngleProof? Prepare(BSplineCurve curve, ParameterInterval interval, BSplineSurface first,
            BSplineSurface second, CancellationToken cancellationToken)
        {
            var stops = new SortedSet<double>();
            for (var i = 0; i <= StartingPieces; i++)
                stops.Add(interval.Evaluate(i / (double)StartingPieces));
            foreach (var knot in curve.Knots)
                if (knot > interval.Min && knot < interval.Max)
                    stops.Add(knot);
            var stations = stops.ToArray();
            if (stations.Length > MaximumPieces)
                return null;
            var a = PrepareSide(curve, first, stations, cancellationToken);
            var b = PrepareSide(curve, second, stations, cancellationToken);
            return a is not null && b is not null ? new(curve, stations, a, b, cancellationToken) : null;
        }

        internal SeamNormalAngleEnclosure? Enclose(double limit)
        {
            var lower = LowerBound() ?? 0;
            var upper = 0d;
            var pending = ReadSegments();
            var made = pending.Count;
            while (pending.TryPop(out var piece))
            {
                _cancellationToken.ThrowIfCancellationRequested();
                var proved = ReadUpper(piece, limit);
                var canSplit = piece.CanSplit(EnclosureDepth) && made + 2 <= MaximumPieces;
                if (proved is { } value && (!canSplit || lower > limit || upper > limit || value <= limit))
                {
                    upper = Math.Max(upper, value);
                    continue;
                }
                if (!canSplit)
                    return null;
                piece.Split(pending);
                made += 2;
            }
            return new(lower, Math.Max(upper, lower));
        }

        internal bool IsWithin(double limit, int budget)
        {
            var pending = ReadSegments();
            while (pending.TryPop(out var piece))
            {
                _cancellationToken.ThrowIfCancellationRequested();
                if (budget-- == 0)
                    return false;
                if (ReadUpper(piece, limit) is { } angle && angle <= limit)
                    continue;
                if (!piece.CanSplit(DecisionDepth))
                    return false;
                piece.Split(pending);
            }
            return true;
        }

        internal double? LowerBound()
        {
            if (_first.FlatNormal is { } a && _second.FlatNormal is { } b)
                return LowerAngle(a, b);
            var interval = new ParameterInterval(_stations[0], _stations[^1]);
            double? lower = null;
            ReadPart(0, 1, 256);
            ReadPart(0, 1d / 32, 128);
            ReadPart(31d / 32, 1, 128);
            return lower;

            void ReadPart(double from, double to, int count)
            {
                for (var i = 0; i <= count; i++)
                {
                    _cancellationToken.ThrowIfCancellationRequested();
                    var parameter = interval.Evaluate(double.Lerp(from, to, i / (double)count));
                    var index = Array.BinarySearch(_stations, parameter);
                    var segment = Math.Clamp(index < 0 ? ~index - 1 : index, 0, _stations.Length - 2);
                    var piece = new SeamPiece(segment, parameter, parameter, 0);
                    if (ReadSide(_first, piece, out var normalsA) && ReadSide(_second, piece, out var normalsB))
                    {
                        double? at = null;
                        foreach (var n in normalsA.Cones)
                        foreach (var m in normalsB.Cones)
                        {
                            var nominal = LowerAngle(n.Normal, m.Normal) ?? 0;
                            var angle = Math.Max(0, Math.BitDecrement(Math.BitDecrement(nominal - n.Radius) - m.Radius));
                            at = at is { } prior ? Math.Min(prior, angle) : angle;
                        }
                        if (at is { } station)
                            lower = lower is { } prior ? Math.Max(prior, station) : station;
                    }
                }
            }
        }

        private Stack<SeamPiece> ReadSegments()
        {
            var pieces = new Stack<SeamPiece>(_stations.Length - 1);
            for (var i = _stations.Length - 2; i >= 0; i--)
                pieces.Push(new(i, _stations[i], _stations[i + 1], 0));
            return pieces;
        }

        private readonly record struct SeamPiece(int Segment, double Min, double Max, int Depth)
        {
            internal double Midpoint => double.Lerp(Min, Max, .5);
            internal bool CanSplit(int limit) => Depth < limit && Min < Midpoint && Midpoint < Max;
            internal void Split(Stack<SeamPiece> destination)
            {
                destination.Push(new(Segment, Midpoint, Max, Depth + 1));
                destination.Push(new(Segment, Min, Midpoint, Depth + 1));
            }
        }
    }
}
