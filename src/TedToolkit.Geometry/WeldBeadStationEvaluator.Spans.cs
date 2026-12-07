// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts closed-seam span assembly in SolidCore's blend/weld_bead.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class WeldBeadStationEvaluator
{
    /// <summary>Constructs detached weld solids for the contiguous portions covered by ordered spans.</summary>
    /// <param name="spans">The spans in leader parameters. An empty list covers the complete joint.</param>
    /// <param name="firstLeg">The first toe's distance at the whole section.</param>
    /// <param name="secondLeg">The second toe's distance at the whole section.</param>
    /// <param name="sagitta">The signed arc height of the whole section.</param>
    /// <param name="startShape">The shape at the start of each contiguous portion.</param>
    /// <param name="endShape">The shape at the end of each contiguous portion.</param>
    /// <param name="tolerance">The positive model-space stitch and trim tolerance, at most 1000 model units.</param>
    /// <param name="solids">The separate closed solids in span order, beginning at the seam when the first and last spans join.</param>
    /// <param name="failure">The stage that failed to build the entire request.</param>
    /// <returns>True when every covered portion forms a closed solid.</returns>
    public bool TryBuildSolids(ReadOnlySpan<ParameterInterval> spans, double firstLeg, double secondLeg, double sagitta,
        WeldBeadEnd startShape, WeldBeadEnd endShape, double tolerance, out ImmutableArray<Brep> solids,
        out WeldBeadStationFailure failure)
    {
        solids = [];
        failure = new(WeldBeadStationRefusal.EndZones);
        var joint = new ParameterInterval(_leader.DomainStart, _leader.DomainEnd);
        if (!(double.IsFinite(joint.Length) && joint.Length > 0 && tolerance / 4 > 0 && tolerance <= 1000))
            return false;
        var normalized = new List<ParameterInterval>(Math.Max(1, spans.Length));
        if (spans.IsEmpty)
            normalized.Add(joint);
        foreach (var span in spans)
        {
            if (!(span.Length > 0 && joint.Contains(span.Min) && joint.Contains(span.Max)) ||
                normalized.Count != 0 && span.Min < normalized[^1].Max)
                return false;
            if (normalized.Count != 0 && span.Min == normalized[^1].Max)
                normalized[^1] = new(normalized[^1].Min, span.Max);
            else
                normalized.Add(span);
        }
        var margin = 1e-12 * (1 + joint.MaximumMagnitude);
        var crossesSeam = normalized.Count > 1 && (normalized[0].Min - joint.Min) <= margin &&
            (joint.Max - normalized[^1].Max) <= margin && IsCompleteClosedJoint(joint, tolerance / 4);
        var result = ImmutableArray.CreateBuilder<Brep>(normalized.Count);
        for (var i = 0; i < normalized.Count; i++)
        {
            if (crossesSeam && i == 0)
            {
                if (!TryBuildAcrossSeam(normalized[0], normalized[^1], firstLeg, secondLeg, sagitta, startShape,
                        endShape, tolerance, out var seamBody, out failure))
                    return false;
                result.Add(seamBody!);
            }
            else if (!crossesSeam || i != normalized.Count - 1)
            {
                if (!TryBuildSolid(normalized[i], firstLeg, secondLeg, sagitta, startShape, endShape, tolerance,
                        out var body, out failure))
                    return false;
                result.Add(body);
            }
        }
        solids = result.ToImmutable();
        failure = default;
        return true;
    }

    private bool TryBuildAcrossSeam(ParameterInterval first, ParameterInterval last, double firstLeg, double secondLeg,
        double sagitta, WeldBeadEnd start, WeldBeadEnd end, double tolerance, out Brep? solid,
        out WeldBeadStationFailure failure)
    {
        solid = null;
        if (!TryCollectWeldSheets(last, firstLeg, secondLeg, sagitta, start, WeldBeadEnd.Square, capStart: true,
                capEnd: false, tolerance, out var lastSheets, out failure) ||
            !TryCollectWeldSheets(first, firstLeg, secondLeg, sagitta, WeldBeadEnd.Square, end, capStart: false,
                capEnd: true, tolerance, out var firstSheets, out failure))
            return false;
        lastSheets.AddRange(firstSheets);
        return TrySewWeldSheets(lastSheets, tolerance, out solid, out failure);
    }
}
