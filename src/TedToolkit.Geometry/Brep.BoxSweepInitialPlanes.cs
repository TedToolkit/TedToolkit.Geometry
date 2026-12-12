// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts planar wall construction in trans_sweep_geometry.rs::edge_sweep_higher
// and the corresponding plane parameterization in surface/plane/p2.rs::is_nurb_surface_plane.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? ReadBoxSweepInitialPlanes(ReadOnlySpan<bool> reverseProfile, CancellationToken cancellationToken)
    {
        var faces = (BrepFace[])_faces.Clone();
        var loops = (BrepLoop[])_loops.Clone();
        for (var fi = 0; fi < faces.Length; fi++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = faces[fi];
            if (face.Plane is not null && !reverseProfile[fi])
                continue;
            if (face.Loops is not [var id] || face.ProceduralBlend is not null || face.ProceduralSweep is not null)
                return null;
            // The native wall's V axis follows the held carrier. Reverse that axis first.
            // The separate orientation walk can transpose the prepared planar chart later.
            var reverse = reverseProfile[fi];
            var form = reverse ? face.Surface.ReverseV() : face.Surface;
            if (!TryReadBoxSweepPlane(form, out var plane))
                return null;

            var source = loops[id.Index];
            var trims = new BrepTrim[source.TrimCount];
            for (var ti = 0; ti < trims.Length; ti++)
            {
                var trim = source.GetTrim(reverse ? trims.Length - 1 - ti : ti);
                if (trim.Edge is not { } edgeId)
                    return null;
                var edge = GetEdge(edgeId);
                var (low, high) = (edge.Interval.Min, edge.Interval.Max);
                var u = plane.GetParameters(edge.Curve.Evaluate(low, SplineKnotSide.Right));
                var v = plane.GetParameters(edge.Curve.Evaluate(high, SplineKnotSide.Left));
                trims[ti] = trim with { IsReversed = trim.IsReversed ^ reverse,
                    ParameterCurve = new BSplineCurve2d(1, [u, v], [low, low, high, high]) };
            }
            loops[id.Index] = new(trims, source.Vertex);
            faces[fi] = new BrepFace(plane, form.ActiveSurfaceBounds, [id], face.FirstSideIsReversed ^ reverse,
                face.MassAttribute).WithTolerance(face.Tolerance);
        }

        var shells = (BrepShell[])_shells.Clone();
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var members = shell.Faces.ToArray();
            for (var j = 0; j < members.Length; j++)
            {
                var side = members[j];
                members[j] = side with { IsReversed = side.IsReversed ^ reverseProfile[side.Face.Index] };
            }
            shells[i] = new(shell.Region, members, shell.WireEdges.ToArray(), shell.Vertex, shell.AuthoredFaces.Length);
        }
        return new(_vertices, _edges, loops, faces, shells, _regions, tolerance: Tolerance);
    }

    private static bool TryReadBoxSweepPlane(BSplineSurface form, out PlanarSurface3d plane)
    {
        plane = null!;
        if (!AffineSurfaceChart.TryCreate(form, out var chart) || Math.Abs(chart.AcrossV) > chart.Resolution)
            return false;
        var u = chart.Frame.XAxis.Scale(chart.AlongU / chart.U.Length);
        var v = chart.Frame.YAxis.Scale(chart.AlongV / chart.V.Length);
        // The affine origin is at the lower UV corner. Plane::IsNurbSurfacePlane
        // moves that point along the scaled, final perpendicular axes to (0, 0).
        var origin = chart.Frame.Origin.Along(u, -chart.U.Min).Along(v, -chart.V.Min);
        plane = new(origin, u, v);
        return true;
    }
}
