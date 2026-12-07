// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts joined_pieces in solidcore/src/sweep/loft_sections/runs.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Joins consecutive Bézier pieces into one spline and matches their speed at each joint.</summary>
    /// <param name="pieces">An ordered nonempty chain of clamped Béziers of one degree with shared endpoints.</param>
    /// <returns>The joined spline with the first piece on [0, 1] and each interior knot repeated by the degree.</returns>
    /// <remarks>The joined spline preserves the Cartesian controls and scales each piece's weights to share the
    /// preceding endpoint weight. A piece receives unit parameter width when a finite positive speed ratio
    /// is unavailable, including at a stationary joint. Tangent directions stay as authored.</remarks>
    /// <exception cref="ArgumentException">The chain is empty, a piece is invalid, or a joint has unequal endpoints.</exception>
    /// <exception cref="ArithmeticException">The output parameter intervals or weights cannot be represented.</exception>
    public static BSplineCurve JoinProfilePieces(ReadOnlySpan<BSplineCurve> pieces)
    {
        if (pieces.IsEmpty || pieces[0] is null)
            throw new ArgumentException("At least one Bézier piece is required.", nameof(pieces));

        var degree = pieces[0].Degree;
        var retimed = new BSplineJoinSegment[pieces.Length];
        var start = 0d;
        var width = 1d;
        for (var i = 0; i < retimed.Length; i++)
        {
            var piece = pieces[i];
            if (piece is null || piece.Degree != degree || piece.ControlPoints.Length != degree + 1 || !piece.IsClamped)
                throw new ArgumentException("All pieces must be clamped Béziers of the same degree.", nameof(pieces));
            if (i > 0)
            {
                var before = pieces[i - 1];
                if (before.ControlPoints[^1] != piece.ControlPoints[0])
                    throw new ArgumentException("Consecutive profile pieces must share the same endpoint.", nameof(pieces));
                var ending = ProfileEndpointLeg(before, atStart: false) / width;
                var next = ProfileEndpointLeg(piece, atStart: true) / ending;
                width = next > 0 && double.IsFinite(next) ? next : 1;
            }
            var end = start + width;
            if (!(end > start && double.IsFinite(end)))
                throw new ArithmeticException("The profile pieces exceed the available parameter precision.");
            retimed[i] = new(piece.Reparameterize(new(start, end)));
            width = end - start;
            start = end;
        }
        return Join(retimed) ?? throw new ArithmeticException("The profile pieces could not be joined at their shared endpoints.");
    }

    private static double ProfileEndpointLeg(BSplineCurve curve, bool atStart)
    {
        var outer = atStart ? 0 : curve.ControlPoints.Length - 1;
        var inner = atStart ? 1 : outer - 1;
        var length = curve.ControlPoints[inner].OffsetFrom(curve.ControlPoints[outer]).Length;
        return curve.Weights.IsEmpty ? length : length * (curve.Weights[inner] / curve.Weights[outer]);
    }
}
