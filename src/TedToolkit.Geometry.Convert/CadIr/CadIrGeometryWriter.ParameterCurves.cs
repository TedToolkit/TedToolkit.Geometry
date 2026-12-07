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

    private static JsonObject? WritePcurve(TrimRecord trim, UvChart chart, WrittenEdge edge)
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

        var source = trim.ParameterInterval ?? new(spline.Knots[spline.Degree], spline.Knots[spline.Controls.Length]);
        var scale = (edge.Last - edge.First) / (source.End - source.Start);
        if (!(scale > 0 && double.IsFinite(scale)))
            return null;
        var knots = new JsonArray();
        var previousMapped = double.NegativeInfinity;
        var previousKnot = double.NegativeInfinity;
        foreach (var knot in spline.Knots)
        {
            var mapped = knot == source.Start ? edge.First : knot == source.End ? edge.Last :
                Math.FusedMultiplyAdd(knot - source.Start, scale, edge.First);
            if (!double.IsFinite(mapped) || (previousKnot < knot && previousMapped >= mapped))
                return null;
            knots.Add(mapped);
            previousKnot = knot;
            previousMapped = mapped;
        }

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
        return new()
        {
            ["kind"] = "nurbs", ["degree"] = spline.Degree, ["knots"] = knots, ["periodic"] = false,
            ["poles"] = new JsonObject { ["form"] = PoleForm(spline.Weights), ["points"] = poles },
        };
    }
}
