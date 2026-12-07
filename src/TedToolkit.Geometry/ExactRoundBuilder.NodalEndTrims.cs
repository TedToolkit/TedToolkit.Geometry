// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the transverse rail trim in SolidCore's blend/fillet_geom/p5.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record NodalRoundEnds(RationalRoundPatch Patch, SetbackTrimTrace Start, SetbackTrimTrace End);

    internal static bool TryPrepareNodalRoundEnds(Brep body, BrepEdgeId sharp, BrepFace startCap, BrepFace endCap, double radius,
        double tolerance, [NotNullWhen(true)] out NodalRoundEnds? ends)
    {
        ends = null;
        if (startCap.Plane is not { } start || endCap.Plane is not { } end ||
            !body.TryCreateRationalRoundAtEdge(sharp, radius, allowNodal: true, out var patch, tolerance, extendNodal: true) ||
            patch.Definition.Class != ExactRoundClass.NodalQuartic)
            return false;
        var form = patch.Surface;
        var along = form.ActiveSurfaceBounds.U;
        var middle = along.Evaluate(.5);
        if (!TryTrimNodalRoundEnd(form, start, startCap.Surface.ActiveSurfaceBounds, new(along.Min, middle), tolerance, out var first) ||
            !TryTrimNodalRoundEnd(form, end, endCap.Surface.ActiveSurfaceBounds, new(middle, along.Max), tolerance, out var last))
            return false;
        var a = first.FirstTrim.ControlPoints.ToArray().Max(uv => uv.X);
        var b = last.FirstTrim.ControlPoints.ToArray().Min(uv => uv.X);
        if (!(b > a))
            return false;
        ends = new(patch, first, last);
        return true;
    }

    private static bool TryTrimNodalRoundEnd(BSplineSurface form, PlanarSurface3d plane, Bounds2d capBounds,
        ParameterInterval side, double tolerance, [NotNullWhen(true)] out SetbackTrimTrace? trace)
    {
        trace = null;
        if (!TryReadPlaneNormal(plane, out var normal))
            return false;
        var cutter = new Plane3d(plane.Origin, normal);
        var across = form.ActiveSurfaceBounds.V;
        var range = ParameterInterval.Empty;
        for (var i = 0; i <= 4; i++)
        {
            // Each cross section identifies the local branch. The height test on the extracted net certifies
            // one transverse root between its ends for the complete V interval, including between these samples.
            var rail = form.CreateIsoCurveAtV(across.Evaluate(i / 4d));
            var contacts = rail.IntersectPlane(cutter, side);
            if (contacts.Length != 1 || contacts[0].IsRange)
                return false;
            range = range.Include(contacts[0].Parameters.Min);
        }
        var margin = Math.Max(range.Length / 4, side.Length / 1024);
        var lower = Math.Max(side.Min, range.Min - margin);
        var upper = Math.Min(side.Max, range.Max + margin);
        if (!(upper > lower))
            return false;
        var window = form.Extract(new(new ParameterInterval(lower, upper), across));
        foreach (var point in window.ControlPoints)
            capBounds = capBounds.Include(plane.GetParameters(point));
        return TryReadTransverseSetbackEnd(window, plane.CreatePatch(capBounds.Expand(tolerance)), tolerance, out trace);
    }
}
