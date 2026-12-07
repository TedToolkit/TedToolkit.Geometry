// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts classify_cubic and cubic_pieces in SolidCore's curve/hermite_curve.rs and solidcore-ops/src/curve.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Represents how a cubic Bézier can be kept at the model's tolerance.</summary>
public enum CubicStanding
{
    /// <summary>The cubic lies within the zone tolerance of its finite endpoint segment.</summary>
    Chord,

    /// <summary>The cubic passes the free spline regularity checks.</summary>
    Curve,

    /// <summary>The cubic fails the free spline regularity checks.</summary>
    Refused,
}

/// <summary>Represents a cubic Bézier piece on [0, 1] and its classification.</summary>
/// <param name="Span">The four controls of the piece in traversal order.</param>
/// <param name="Standing">The classification of these controls.</param>
public readonly record struct CubicPiece(CubicFitSpan Span, CubicStanding Standing);

public static partial class CurveOperations
{
    private const double CubicZoneTolerance = 1e-5;
    private const double CubicEffectiveZero = 1e-12;
    private const int MaximumCubicHalvings = 53;

    /// <summary>Classifies a cubic Bézier on [0, 1] at the model's 10⁻⁵ zone tolerance.</summary>
    /// <param name="span">The four control points. Each component must be finite and at most 10⁹ in magnitude.</param>
    /// <returns>The chord classification when both interior controls are within tolerance of the finite endpoint segment. Other cubics receive the free spline regularity verdict.</returns>
    /// <exception cref="ArgumentException">A control coordinate is invalid.</exception>
    /// <exception cref="ArithmeticException">A spline regularity analysis exceeds available precision.</exception>
    public static CubicStanding ClassifyCubic(CubicFitSpan span)
    {
        var start = ReadFitPoint(span.Start, nameof(span));
        var first = ReadFitPoint(span.FirstControl, nameof(span));
        var second = ReadFitPoint(span.SecondControl, nameof(span));
        var end = ReadFitPoint(span.End, nameof(span));
        var chord = end.OffsetFrom(start);
        var lengthSquared = chord.LengthSquared;
        if (DistanceToChord(first) <= CubicZoneTolerance && DistanceToChord(second) <= CubicZoneTolerance)
            return CubicStanding.Chord;

        var bounds = new Bounds3d(start, end).Include(first).Include(second);
        if (bounds.IsPointSized(Math.Max(2 * CubicZoneTolerance, CubicEffectiveZero * (1 + bounds.MaximumMagnitude))))
            return CubicStanding.Curve;

        // The pinned free-curve end-pair check reports the start pair's verdict at either end.
        var startCoincidence = CubicEffectiveZero * (1 + start.MaximumMagnitude);
        if (Math.Sqrt(first.OffsetFrom(start).LengthSquared) <= startCoincidence)
            return CubicStanding.Refused;

        // In one span, an internal pole would put every control within 1e-6 of the start, inside the chord bound.
        var curve = new BSplineCurve(3, [start, first, second, end], [0, 0, 0, 0, 1, 1, 1, 1]);
        return curve.FindFirstLowSpeed() is null && curve.FindSmallCurvatureRadius() is null
            ? CubicStanding.Curve
            : CubicStanding.Refused;

        double DistanceToChord(Point3d point)
        {
            var parameter = lengthSquared < CubicEffectiveZero * CubicEffectiveZero
                ? 0
                : Math.Clamp(point.GetSignedProjection(start, chord) / lengthSquared, 0, 1);
            return Math.Sqrt(point.OffsetFrom(start.Along(chord, parameter)).LengthSquared);
        }
    }

    /// <summary>Returns a cubic Bézier as an ordered sequence of exact midpoint subcurves when needed.</summary>
    /// <param name="span">The four control points. Each component must be finite and at most 10⁹ in magnitude.</param>
    /// <returns>The original span if accepted, the accepted pieces in source traversal order, or the original span classified as <see cref="CubicStanding.Refused"/> if the split fails.</returns>
    /// <remarks>Each piece retains all four Bézier controls, including pieces classified as <see cref="CubicStanding.Chord"/>. A chord produced by splitting must have distinct endpoints beyond the zone tolerance and strictly increasing control projections along its chord. Splitting allows 53 midpoint halvings on each branch.</remarks>
    /// <exception cref="ArgumentException">A control coordinate is invalid.</exception>
    /// <exception cref="ArithmeticException">A spline regularity analysis exceeds available precision.</exception>
    public static ImmutableArray<CubicPiece> GetCubicPieces(CubicFitSpan span)
    {
        var original = new CubicPiece(span, ClassifyCubic(span));
        if (original.Standing != CubicStanding.Refused)
            return [original];

        var pieces = ImmutableArray.CreateBuilder<CubicPiece>();
        var pending = new Stack<(CubicFitSpan Span, int Depth)>();
        PushHalves(span, 1);
        while (pending.TryPop(out var piece))
        {
            var standing = ClassifyCubic(piece.Span);
            if (standing == CubicStanding.Refused)
            {
                if (piece.Depth == MaximumCubicHalvings)
                    return [original];
                PushHalves(piece.Span, piece.Depth + 1);
                continue;
            }
            if (standing == CubicStanding.Chord && !HasUsableCubicChord(piece.Span))
                return [original];
            pieces.Add(new(piece.Span, standing));
        }
        return pieces.ToImmutable();

        void PushHalves(CubicFitSpan piece, int depth)
        {
            var first = Midpoint(piece.Start, piece.FirstControl);
            var middle = Midpoint(piece.FirstControl, piece.SecondControl);
            var last = Midpoint(piece.SecondControl, piece.End);
            var left = Midpoint(first, middle);
            var right = Midpoint(middle, last);
            var join = Midpoint(left, right);
            pending.Push((new(join, right, last, piece.End), depth));
            pending.Push((new(piece.Start, first, left, join), depth));
        }

        static Coordinate3 Midpoint(Coordinate3 a, Coordinate3 b) =>
            new((a.X + b.X) * .5, (a.Y + b.Y) * .5, (a.Z + b.Z) * .5);
    }

    private static bool HasUsableCubicChord(CubicFitSpan span)
    {
        var start = ReadFitPoint(span.Start, nameof(span));
        var chord = ReadFitPoint(span.End, nameof(span)).OffsetFrom(start);
        var lengthSquared = chord.LengthSquared;
        if (Math.Sqrt(lengthSquared) <= CubicZoneTolerance)
            return false;
        var first = ReadFitPoint(span.FirstControl, nameof(span)).GetSignedProjection(start, chord);
        var second = ReadFitPoint(span.SecondControl, nameof(span)).GetSignedProjection(start, chord);
        return 0 < first && first < second && second < lengthSquared;
    }
}
