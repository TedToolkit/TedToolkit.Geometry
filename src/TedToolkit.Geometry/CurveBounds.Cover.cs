// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curve_cover in heal/stitch/bounds.rs.

namespace TedToolkit.Geometry;

public static partial class CurveBounds
{
    /// <summary>Encloses a curve with a sequence of outward-rounded boxes in parameter order.</summary>
    /// <param name="curve">The curve to enclose.</param>
    /// <param name="range">A finite closed interval inside the active curve domain.</param>
    /// <param name="boxes">The boxes covering the interval on success.</param>
    /// <param name="partsPerSpan">The number of parameter pieces within each active span. Zero uses one.</param>
    /// <param name="cancellationToken">Cancels the enclosure work.</param>
    /// <returns>True when the entire interval is covered within the work and precision limits.</returns>
    /// <remarks>Splines split at their original knots before subdividing each span. Both sides of an
    /// included knot are retained when they differ. Unsupported curves return false.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The requested number of subdivisions is negative.</exception>
    /// <exception cref="OperationCanceledException">The computation was canceled.</exception>
    public static bool TryGetBoundsCover(this ICurve3d curve, ParameterInterval range, out Bounds3d[] boxes,
        int partsPerSpan = 1, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentOutOfRangeException.ThrowIfNegative(partsPerSpan);
        cancellationToken.ThrowIfCancellationRequested();
        boxes = [];
        if (!(curve.DomainStart <= range.Min && range.Min <= range.Max && range.Max <= curve.DomainEnd && double.IsFinite(range.Length)))
            return false;

        try
        {
            var knots = new CurveParameterMap(curve, range, range, reversed: false).MappedKnots;
            var parts = range.Length == 0 ? 1 : Math.Max(partsPerSpan, 1);
            var count = (long)(knots.Length + 1) * parts;
            if (count > MaximumNodes)
                return false;
            var result = new Bounds3d[(int)count];
            var start = range.Min;
            var output = 0;
            for (var i = 0; i <= knots.Length; i++)
            {
                var span = new ParameterInterval(start, i == knots.Length ? range.Max : knots[i]);
                var previous = start;
                for (var j = 1; j <= parts; j++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var next = span.Evaluate(j / (double)parts);
                    if (!CurveGapQueries.TryEncloseCurve(curve, new(previous, next), out var box))
                        return false;
                    result[output++] = new(box.X.Low, box.Y.Low, box.Z.Low, box.X.High, box.Y.High, box.Z.High);
                    previous = next;
                }
                start = span.Max;
            }
            boxes = result;
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
