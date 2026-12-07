// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts wrapped seam coverage in surface/surface/p3.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private readonly record struct CoverAxisPiece(ParameterInterval Window, double Offset, bool RoundedEndpoint = false);

    private readonly record struct CoverParameterSum(double Value, double Residual)
    {
        internal bool IsFinite => double.IsFinite(Value) && double.IsFinite(Residual);
        internal double Lower => Residual < 0 ? double.BitDecrement(Value) : Value;
        internal double Upper => Residual > 0 ? double.BitIncrement(Value) : Value;
        internal int CompareWith(double limit) => Value == limit ? Residual.CompareTo(0) : Value.CompareTo(limit);

        internal static CoverParameterSum Add(double first, double second)
        {
            var (sum, residual) = FloatingPointExpansion.AddWithResidual(first, second);
            return new(sum, residual);
        }
    }

    private static CoverAxisPiece[] SplitCoverAxis(ParameterInterval target, ParameterInterval natural, bool periodic)
    {
        if (!periodic || natural.Contains(target.Min) && natural.Contains(target.Max))
            return [new(target, 0)];
        var period = natural.Length;
        var width = CoverParameterSum.Add(target.Max, -target.Min);
        if (!(period > 0 && double.IsFinite(period)) || !width.IsFinite || width.CompareWith(period) > 0 ||
            !ExactVectorAlignment.HasExactOffset(natural.Min, natural.Max, period))
            return [];

        // Compare translated bounds with the canonical seam in exact arithmetic.
        // The seam's location in the lifted chart need not fit in a double.
        var copy = Math.Floor((target.Min - natural.Min) / period);
        if (!TryReadCopy(copy, out var offset, out var low, out var high))
            return [];
        var correctedCopy = low.CompareWith(natural.Min) < 0 ? copy - 1 :
            low.CompareWith(natural.Max) >= 0 ? copy + 1 : copy;
        if (correctedCopy != copy && !TryReadCopy(correctedCopy, out offset, out low, out high))
            return [];
        if (low.CompareWith(natural.Min) < 0 || low.CompareWith(natural.Max) >= 0)
            return [];
        if (high.CompareWith(natural.Max) <= 0)
            return [new(new(low.Lower, high.Upper), offset, low.Residual != 0 || high.Residual != 0)];

        if (!TryReadCopy(correctedCopy + 1, out var nextOffset, out _, out var tail) ||
            !ExactVectorAlignment.HasExactOffset(offset, nextOffset, -period) ||
            tail.CompareWith(natural.Min) <= 0 || tail.CompareWith(natural.Max) > 0)
            return [];
        var seamRounds = CoverParameterSum.Add(natural.Max, -offset).Residual != 0;
        return [new(new(low.Lower, natural.Max), offset, low.Residual != 0 || seamRounds),
            new(new(natural.Min, tail.Upper), nextOffset, tail.Residual != 0)];

        bool TryReadCopy(double turn, out double offset, out CoverParameterSum start, out CoverParameterSum end)
        {
            offset = -turn * period;
            start = CoverParameterSum.Add(target.Min, offset);
            end = CoverParameterSum.Add(target.Max, offset);
            return start.IsFinite && end.IsFinite && Math.FusedMultiplyAdd(turn, period, offset) == 0;
        }
    }

    private static double MeasureCoverPieces(BSplineSurface cover, BSplineSurface aligned, CoverAxisPiece[] piecesU,
        CoverAxisPiece[] piecesV, CancellationToken cancellationToken)
    {
        var gap = 0d;
        foreach (var u in piecesU)
            foreach (var v in piecesV)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var form = aligned;
                var drift = 0d;
                if (u.Offset != 0 || v.Offset != 0)
                {
                    var knotsU = TranslateCoverKnots(aligned.KnotsU, u.Offset, aligned.DegreeU, cancellationToken, out var driftU);
                    var knotsV = TranslateCoverKnots(aligned.KnotsV, v.Offset, aligned.DegreeV, cancellationToken, out var driftV);
                    form = new(aligned.DegreeU, aligned.DegreeV, aligned.ControlPoints, knotsU, knotsV, aligned.Weights);
                    var bounds = form.ActiveSurfaceBounds;
                    if (!bounds.Contains(new(u.Window.Min, v.Window.Min)) || !bounds.Contains(new(u.Window.Max, v.Window.Max)))
                        return double.PositiveInfinity;
                    drift = MeasureCoverKnotRounding(form, driftU, driftV);
                    if (!double.IsFinite(drift))
                        return double.PositiveInfinity;
                }
                var pieceGap = ((Interval)cover.CoverGap(form, new(u.Window, v.Window), cancellationToken)).TightAdd(drift).High;
                gap = Math.Max(gap, pieceGap);
            }
        return gap;
    }

    private static double[] TranslateCoverKnots(ReadOnlySpan<double> knots, double offset, int degree,
        CancellationToken cancellationToken, out double blendDrift)
    {
        blendDrift = 0;
        if (offset == 0)
            return knots.ToArray();
        var translated = new double[knots.Length];
        var drift = new double[knots.Length];
        for (var i = 0; i < knots.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (i > 0 && knots[i] == knots[i - 1])
            {
                translated[i] = translated[i - 1];
                drift[i] = drift[i - 1];
                continue;
            }
            var exact = CoverParameterSum.Add(knots[i], offset);
            if (!exact.IsFinite)
                throw new ArithmeticException("The translated knot is outside the representable chart.");
            // Enclose both translated endpoints so every exact parameter being
            // compared is inside the written spline, including the rounding slivers.
            translated[i] = knots[i] == knots[0] ? exact.Lower : knots[i] == knots[^1] ? exact.Upper : exact.Value;
            if (exact.Residual != 0)
                drift[i] = ((Interval)exact.Value).TightSubtract(translated[i]).TightAdd(exact.Residual).Magnitude;
        }
        SplineKnots.ValidateMappedKnots(knots, translated);
        blendDrift = ReadKnotBlendDrift(translated, drift, degree);
        return translated;
    }
}
