// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts higher-order directional flux refinement in mass/enclosure.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal sealed partial class ProjectedFluxField
    {
        internal bool SupportsFourthOrder { get; }

        internal bool TryReadSeries(IntervalTaylor u, IntervalTaylor v, out IntervalTaylor flux)
        {
            flux = default;
            var weight = _weight.Value.EvaluateSeries(u, v);
            if (!(weight[0].Low > 0))
                return false;
            flux = _numerator.Value.EvaluateSeries(u, v) / weight.Square().Square();
            return flux[4].IsFinite;
        }
    }

    private sealed partial class OffsetPolynomial
    {
        internal IntervalTaylor EvaluateSeries(IntervalTaylor u, IntervalTaylor v)
        {
            Span<IntervalTaylor> rows = stackalloc IntervalTaylor[DegreeU + 1];
            Span<IntervalTaylor> columns = stackalloc IntervalTaylor[DegreeV + 1];
            for (var i = 0; i < rows.Length; i++)
            {
                for (var j = 0; j < columns.Length; j++)
                    columns[j] = Coefficients[i * columns.Length + j].Value;
                rows[i] = EvaluateRow(columns, v);
            }
            return EvaluateRow(rows, u);

            static IntervalTaylor EvaluateRow(Span<IntervalTaylor> values, IntervalTaylor parameter)
            {
                for (var length = values.Length - 1; length > 0; length--)
                    for (var i = 0; i < length; i++)
                        values[i] = values[i].Lerp(values[i + 1], parameter);
                return values[0];
            }
        }
    }
}
