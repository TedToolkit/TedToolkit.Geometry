// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    private sealed record NamedCylinderEnd(int Face, int Edge, PlanarSurface3d Plane, CircleRecord Circle);

    private static WholeCylinder PreferNamedCylinderEnds(BrepRecord record, string prefix, double tolerance,
        ImmutableArray<ImmutableArray<int>> solids, string? name, WholeCylinder cylinder)
    {
        if (solids is not [[var shell]])
            return cylinder;

        try
        {
            var budget = Math.Min(Math.Min(tolerance, ReadBodyTolerance(record)) / 8, 1e-9) / 4;
            var ends = ImmutableArray.CreateBuilder<NamedCylinderEnd>(2);
            foreach (var use in record.Shells[shell].Faces)
            {
                if (use.Face == cylinder.Face)
                    continue;
                var face = record.Faces[use.Face];
                if (face.Loops is not [var loop] ||
                    record.Loops[loop].Trims is not [{ Edge: int edge }] ||
                    (edge != cylinder.LowerRim && edge != cylinder.UpperRim) ||
                    record.Loops.Sum(item => item.Trims.Count(trim => trim.Edge == edge)) != 2 ||
                    ReadCylinderCapPlane(face, budget) is not { } plane)
                    return cylinder;
                var height = edge == cylinder.LowerRim ? 0 : cylinder.Height;
                var frame = cylinder.Frame;
                var center = frame.Origin.Along(frame.ZAxis, height);
                var circle = new CircleRecord(Write(center), Write(frame.XAxis), Write(frame.YAxis), cylinder.Radius);
                ends.Add(new(use.Face, edge, plane, circle));
            }

            if (ends.Count != 2 || ends[0].Edge == ends[1].Edge)
                return cylinder;

            // Commit the named carriers together only if both caps pass the same circle/UV checks
            // as other named conics and the resulting material region survives reader admission.
            // As in the native CADIR 11 form, the cylinder wall recovers its UV chart from the spatial carriers.
            var named = cylinder with { NamedEnds = ends.MoveToImmutable(), Trims = [null, null, null, null] };
            return ReadsWholeCylinder(record, prefix, tolerance, solids, name, named) ? named : cylinder;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return cylinder;
        }
    }

    private static PlanarSurface3d? ReadCylinderCapPlane(FaceRecord face, double budget)
    {
        if (face.Plane is { } authored)
            return SurfaceConverter.ReadPlane(authored);
        if (face.Surface is not { DegreeU: 1, DegreeV: 1 } form)
            return null;
        var source = SurfaceConverter.ReadSpline(form);
        if (source is not { ControlPointCountU: 2, ControlPointCountV: 2 } ||
            !AffineSurfaceChart.TryCreate(source, out var chart))
            return null;

        var u = chart.Frame.XAxis.Scale(chart.AlongU / chart.U.Length);
        var v = chart.Frame.XAxis.Scale(chart.AcrossV / chart.V.Length)
            .Add(chart.Frame.YAxis.Scale(chart.AlongV / chart.V.Length));
        var plane = new PlanarSurface3d(chart.Frame.Origin.Along(u, -chart.U.Min).Along(v, -chart.V.Min), u, v);
        return MatchesCorner(chart.U.Min, chart.V.Min) && MatchesCorner(chart.U.Min, chart.V.Max) &&
            MatchesCorner(chart.U.Max, chart.V.Min) && MatchesCorner(chart.U.Max, chart.V.Max) ? plane : null;

        bool MatchesCorner(double a, double b) =>
            CurveGapQueries.TryBoundPointDistance(plane.Evaluate(a, b), source.Evaluate(a, b), out var gap) && gap <= budget;
    }
}
