// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts local section rows and end-tip stations in SolidCore's blend/foot_blend.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A transverse section evaluated at one station of a full-size or shaped weld.</summary>
/// <param name="SurfaceParameter">The section face's station parameter.</param>
/// <param name="Station">The corresponding root, tangent and support toes along the joint.</param>
/// <param name="Section">The transverse curve, or null where the section collapses to the joint root.</param>
public readonly record struct WeldBeadLocalSection(double SurfaceParameter, WeldBeadStation Station, BSplineCurve? Section);

public sealed partial class WeldBeadStationEvaluator
{
    /// <summary>Constructs the chord or circular profile at one station of a weld section face.</summary>
    /// <param name="surfaceParameter">A parameter along the weld face.</param>
    /// <param name="firstLeg">The first toe's distance from the root at the whole section.</param>
    /// <param name="secondLeg">The second toe's distance from the root at the whole section.</param>
    /// <param name="sagitta">The signed arc height at the whole section.</param>
    /// <param name="local">The solved toes and transverse curve, or the root alone at a shaped tip.</param>
    /// <param name="failure">The stage that failed to read the station or construct its section.</param>
    /// <param name="ramp">An optional shaped end in leader parameters.</param>
    /// <param name="previous">A nearby station used for support projection and toe retries.</param>
    /// <param name="rootTolerance">The distance allowed between the joint and its supports.</param>
    /// <returns>True when the local transverse geometry is representable.</returns>
    /// <remarks>Evaluates one station. Clearance and continuity along the whole joint require separate checks.</remarks>
    public bool TryEvaluateLocalSection(double surfaceParameter, double firstLeg, double secondLeg, double sagitta,
        out WeldBeadLocalSection local, out WeldBeadStationFailure failure, WeldBeadEndRamp? ramp = null,
        WeldBeadStation? previous = null, double rootTolerance = Brep.DefaultTolerance)
    {
        local = default;
        failure = new(WeldBeadStationRefusal.Section);
        if (!double.IsFinite(sagitta) || !(firstLeg > 0 && double.IsFinite(firstLeg) && secondLeg > 0 && double.IsFinite(secondLeg)))
            return false;
        if (ramp is { } end && !(surfaceParameter >= Math.Min(end.TipParameter, end.FullSectionParameter) &&
                surfaceParameter <= Math.Max(end.TipParameter, end.FullSectionParameter)))
            return false;

        var leaderParameter = ramp?.GetLeaderParameter(surfaceParameter) ?? surfaceParameter;
        var share = ramp?.GetSectionShare(leaderParameter) ?? 1;
        if (share == 0)
        {
            if (!TryEvaluateTip(leaderParameter, previous, rootTolerance, out var tip, out failure))
                return false;
            local = new(surfaceParameter, tip, null);
            return true;
        }
        if (!TryEvaluate(leaderParameter, firstLeg * share, secondLeg * share, out var station, out failure, previous, rootTolerance))
            return false;
        if (!WeldBeadGeometry.TryCreateSectionCurve(station.Root, station.First.Point, station.Second.Point, station.Tangent,
                sagitta * share, out var curve))
        {
            failure = new(WeldBeadStationRefusal.Section);
            return false;
        }
        local = new(surfaceParameter, station, curve);
        return true;
    }

    private bool TryEvaluateTip(double parameter, WeldBeadStation? previous, double rootTolerance, out WeldBeadStation station,
        out WeldBeadStationFailure failure)
    {
        station = default;
        failure = new(WeldBeadStationRefusal.Leader);
        if (!TryReadLeader(parameter, out var root, out var tangent))
            return false;
        failure = new(WeldBeadStationRefusal.FirstSupport, WeldBeadFootRefusal.RootOffSupport);
        if (!_first.TryLocateRoot(root, rootTolerance, previous?.First, out var first))
            return false;
        failure = new(WeldBeadStationRefusal.SecondSupport, WeldBeadFootRefusal.RootOffSupport);
        if (!_second.TryLocateRoot(root, rootTolerance, previous?.Second, out var second))
            return false;
        station = new(parameter, root, tangent, new(root, first.Parameters, first.Parameters), new(root, second.Parameters, second.Parameters));
        failure = default;
        return true;
    }
}
