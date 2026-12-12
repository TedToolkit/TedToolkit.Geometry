// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sweep/trans_sweep_geometry.rs::edge_sweep_higher and the curve trims
// made by topology/brep/p9.rs when a swept wire is intersected with the body.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? ApplyNativeThroughSweepCarriers(Brep sheet, int primaryFaceCount, CancellationToken cancellationToken)
    {
        if (sheet._faces is not [var face] || face.Loops is not [var loopId])
            return null;
        var loop = sheet.GetLoop(loopId);
        if (loop.TrimCount != 4)
            return null;

        BSplineCurve? profile = null;
        LineSegment3d profileBasis = default;
        var planarIsocurves = new HashSet<LineSegment3d>();
        var sourceU = face.NurbsForm.DomainU.Start;
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } edgeId || !TryReadThroughSweepBasis(sheet.GetEdge(edgeId).Curve, out var basis))
                return null;
            var uv = trim.ParameterCurve;
            if (uv.Evaluate(uv.DomainStart).X == sourceU && uv.Evaluate(uv.DomainEnd).X == sourceU)
            {
                if (profile is not null || sheet.GetEdge(edgeId).Curve is not BSplineCurve spline)
                    return null;
                profile = spline;
                profileBasis = basis;
            }
            else
                planarIsocurves.Add(basis);
        }
        if (profile is null || planarIsocurves.Count != 3)
            return null;

        var edges = (BrepEdge[])_edges.Clone();
        var sourcePieces = new List<int>();
        var unit = new ParameterInterval(0, 1);
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = edges[i];
            if (edge.Curve is LineSegment3d bare)
            {
                if (edge.Interval != unit)
                    edges[i] = edge.WithNativeCarrier(true, bare);
                continue;
            }

            var uses = GetRadialEdgeUses(new(i));
            if (uses.Length != 1 || uses[0].Face.Index < primaryFaceCount ||
                !TryReadThroughSweepBasis(edge.Curve, out var sheetBasis))
                return null;
            if (sheetBasis == profileBasis)
                sourcePieces.Add(i);
            else if (planarIsocurves.Contains(sheetBasis))
            {
                // The far profile and the two rails were created as plane isocurves.
                var line = edge with { Curve = sheetBasis, CurveLabel = null };
                edges[i] = edge.Interval == unit ? line : line.WithNativeCarrier(true, sheetBasis);
            }
            else
                return null;
        }
        if (sourcePieces.Count == 0)
            return null;

        // The prototype inserts the intersections from the start of this source
        // profile. Divide each remaining child, so its exposed control is the one
        // shared by both pieces of that division, including its native rounding.
        sourcePieces.Sort((a, b) => edges[a].Interval.Min.CompareTo(edges[b].Interval.Min));
        var remaining = profile;
        foreach (var index in sourcePieces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = edges[index];
            if (edge.Interval.Min != remaining.DomainStart || edge.Interval.Max > remaining.DomainEnd)
                return null;
            var carrier = remaining;
            if (edge.Interval.Max < remaining.DomainEnd)
                (carrier, remaining) = remaining.Split(edge.Interval.Max);
            edges[index] = (edge with { Curve = carrier, CurveLabel = null }).WithNativeCarrier(false);
        }
        if (edges[sourcePieces[^1]].Interval.Max != profile.DomainEnd)
            return null;

        return new(_vertices, edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance)
        {
            SweepRecordFaceOrder = SweepRecordFaceOrder,
            SweepRecordScalePlaneCharts = SweepRecordScalePlaneCharts,
            NativeSweepRadialStarts = NativeSweepRadialStarts,
        };
    }

    private static bool TryReadThroughSweepBasis(ICurve3d curve, out LineSegment3d basis)
    {
        if (curve is BSplineCurve { Degree: 1, ControlPoints: [var start, var end], Weights.IsEmpty: true,
                Knots: [0, 0, 1, 1] } && start != end)
        {
            basis = new(start, end);
            return true;
        }
        basis = default;
        return false;
    }
}
