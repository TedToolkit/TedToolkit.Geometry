// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_solver/p2.rs::torus_fillet_geom_parts_of and
// blend/fillet_corner/topology/nx1_end.rs::finish_nx1_end.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    // The regular leg has an ordinary cliff End and a combining G1 Join.
    // The chosen End's cylinder ruling continues beyond the source vertex.
    // These are the corner classifications from which the pinned solver
    // obtains before/after extension and the cliff's Natural extension.
    internal static bool TryPrepareNativeCuspEndFaces(Brep lead, Brep.MixedCuspRolloverPlan plan,
        NativeCuspRegularRound regular, double radius, out BSplineSurface? round, out BSplineSurface? cliff)
    {
        round = cliff = null;
        if (plan.CliffEnds is not [var end] ||
            lead.GetEdge(regular.BossRuling) is not { StartVertex: { } a, EndVertex: { } b } ||
            a != end && b != end)
            return false;
        var source = lead.GetFace(regular.Cliff);
        if (source.Plane is null || !AffineSurfaceChart.TryCreate(source.Surface, out var chart))
            return false;
        var origin = lead.GetVertex(end).Point;
        var opposite = lead.GetVertex(a == end ? b : a).Point;
        var goingOut = origin.OffsetFrom(opposite);
        if (goingOut.Dot(regular.CliffBoss.OffsetFrom(origin)) <= 0)
            return false;

        var patch = regular.Patch;
        var spine = patch.Centerline;
        var turn = spine.EndAngleRadians * (180 / Math.PI);
        if (!(turn > 0 && turn < 350))
            return false;
        var before = (360 - turn) / 4;
        round = BSplineSurface.CreateRevolutionSector(patch.Section.ToBSplineCurve(),
            spine.Circle.Frame, new(-before, turn));
        var plane = OpenBlendPlane(chart);
        var lengthU = plane.AxisU.Length;
        var lengthV = plane.AxisV.Length;
        if (Math.Abs(plane.AxisU.Dot(plane.AxisV)) > AngularRoundoff * lengthU * lengthV)
            return false;
        var distance = 7.5 * radius;
        var du = distance / lengthU;
        var dv = distance / lengthV;
        cliff = plane.CreatePatch(new(chart.U.Min - du, chart.V.Min - dv, chart.U.Max + du, chart.V.Max + dv));
        return true;
    }
}
