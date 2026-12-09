// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-cadir/src/write/geometry.rs::pcurve.

using System.Collections.Immutable;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    private readonly record struct UvChart(double UFromU, double UFromV, double VFromU, double VFromV)
    {
        internal Coordinate2 Map(double u, double v) =>
            new(Math.FusedMultiplyAdd(UFromU, u, UFromV * v), Math.FusedMultiplyAdd(VFromU, u, VFromV * v));
    }

    private readonly record struct WrittenPcurve(JsonObject Geometry, TrimIntervalRecord Interval);

    private static WrittenPcurve? WritePcurve(TrimRecord trim, UvChart chart, WrittenEdge edge, TrimIntervalRecord? spatialClock)
    {
        var spline = trim.ParameterCurve switch
        {
            SplineCurve2dRecord curve => (curve.Degree, curve.Knots, Controls: curve.Controls, Weights: ImmutableArray<double>.Empty),
            HomogeneousSplineCurve2dRecord curve when curve.Controls.All(point => point.Weight > 0) =>
                (curve.Degree, curve.Knots,
                    Controls: curve.Controls.Select(point => new Coordinate2(point.Numerator.X / point.Weight,
                        point.Numerator.Y / point.Weight)).ToImmutableArray(),
                    Weights: curve.Controls.Select(point => point.Weight).ToImmutableArray()),
            SplineCurveRecord curve when curve.Controls.All(point => point.Z == 0) =>
                (curve.Degree, curve.Knots, Controls: curve.Controls.Select(point => new Coordinate2(point.X, point.Y)).ToImmutableArray(),
                    Weights: curve.Weights),
            SegmentRecord curve when curve.Start.Z == 0 && curve.End.Z == 0 =>
                (Degree: 1, Knots: ImmutableArray.Create(0d, 0d, 1d, 1d),
                    Controls: ImmutableArray.Create(new Coordinate2(curve.Start.X, curve.Start.Y), new Coordinate2(curve.End.X, curve.End.Y)),
                    Weights: ImmutableArray<double>.Empty),
            _ => default,
        };
        if (spline.Degree < 1)
            return null;

        var active = trim.ParameterInterval ?? new(spline.Knots[spline.Degree], spline.Knots[spline.Controls.Length]);
        // Small differences in an implicit spline can be rounding of the spatial edge's own clock.
        var parameters = trim.ParameterInterval is null && trim.ParameterCurve is not SegmentRecord &&
            spatialClock is { } spatial && IsNearMatchedInterval(active, spatial) ? RemapParameters(spatial) : null;
        parameters ??= RemapParameters(active);
        if (parameters is not { } mappedParameters)
            return null;

        var rational = !spline.Weights.IsDefaultOrEmpty;
        var poles = new JsonArray();
        for (var i = 0; i < spline.Controls.Length; i++)
        {
            var uv = spline.Controls[i];
            var mapped = chart.Map(uv.X, uv.Y);
            if (!double.IsFinite(mapped.X) || !double.IsFinite(mapped.Y))
                return null;
            var point = new JsonObject { ["u"] = mapped.X, ["v"] = mapped.Y };
            poles.Add(rational ? new JsonObject { ["point"] = point, ["weight"] = spline.Weights[i] } : point);
        }
        JsonObject geometry = new()
        {
            ["kind"] = "nurbs", ["degree"] = spline.Degree, ["knots"] = mappedParameters.Knots, ["periodic"] = false,
            ["poles"] = new JsonObject { ["form"] = PoleForm(spline.Weights), ["points"] = poles },
        };
        return new(geometry, mappedParameters.Interval);

        (JsonArray Knots, TrimIntervalRecord Interval)? RemapParameters(TrimIntervalRecord source)
        {
            var scale = (edge.Last - edge.First) / (source.End - source.Start);
            if (!(scale > 0 && double.IsFinite(scale)))
                return null;

            var interval = new TrimIntervalRecord(MapParameter(active.Start), MapParameter(active.End));
            // A mapped link can extend past a spatial endpoint only if its own clock did.
            if (!(double.IsFinite(interval.Start) && double.IsFinite(interval.End) && interval.Start < interval.End) ||
                (interval.Start < edge.First && active.Start >= source.Start) ||
                (interval.End > edge.Last && active.End <= source.End))
                return null;

            var knots = new JsonArray();
            var previousMapped = double.NegativeInfinity;
            var previousKnot = double.NegativeInfinity;
            for (var i = 0; i < spline.Knots.Length; i++)
            {
                var knot = spline.Knots[i];
                var mapped = MapParameter(knot);
                if (!double.IsFinite(mapped) || (previousKnot < knot && previousMapped >= mapped) ||
                    (i == spline.Degree && mapped > interval.Start) ||
                    (i == spline.Controls.Length && mapped < interval.End))
                    return null;
                knots.Add(mapped);
                previousKnot = knot;
                previousMapped = mapped;
            }
            return (knots, interval);

            double MapParameter(double knot)
            {
                if (source != active && source.Start == edge.First && source.End == edge.Last)
                    return knot;
                return knot == source.Start ? edge.First : knot == source.End ? edge.Last :
                    Math.FusedMultiplyAdd(knot - source.Start, scale, edge.First);
            }
        }
    }

    private static bool IsNearMatchedInterval(TrimIntervalRecord trim, TrimIntervalRecord edge)
    {
        // Match the Record reach and the same fraction of the span. A remote parameter origin
        // alone cannot make two substantially different clocks agree.
        var magnitude = Math.Max(1, Math.Max(Math.Abs(edge.Start), Math.Abs(edge.End)));
        var tolerance = 1e-9 * Math.Min(magnitude, edge.End - edge.Start);
        return trim != edge && Math.Abs(trim.Start - edge.Start) <= tolerance &&
               Math.Abs(trim.End - edge.End) <= tolerance;
    }
}
