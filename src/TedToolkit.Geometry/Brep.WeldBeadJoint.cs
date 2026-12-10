// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts straight-edge support and toe tests in SolidCore's blend/weld_bead.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The reason a separate planar weld bead could not be laid on a B-rep edge.</summary>
public enum BrepPlanarWeldRefusal
{
    /// <summary>The weld beads were constructed.</summary>
    None,
    /// <summary>The requested edge is missing or curved, or a support is not planar.</summary>
    CurvedJoint,
    /// <summary>The selected incident faces are not a supported interior corner.</summary>
    FacePair,
    /// <summary>A requested toe extends beyond its support face.</summary>
    LegPastFace,
    /// <summary>The straight weld refused its section, joint or spans.</summary>
    Construction,
}

/// <summary>A planar weld refusal and its face or section dimensions when available.</summary>
/// <param name="Reason">The geometry check that failed.</param>
/// <param name="Face">The supporting face reached by a toe that could not fit.</param>
/// <param name="SuggestedLeg">The largest available leg on that supporting face.</param>
/// <param name="Construction">The straight weld's own refusal for invalid geometry.</param>
public readonly record struct BrepPlanarWeldFailure(BrepPlanarWeldRefusal Reason, BrepFaceId? Face = null,
    double? SuggestedLeg = null, StraightWeldBeadFailure Construction = default);

public sealed partial class Brep
{
    /// <summary>Constructs separate square-ended weld solids along a straight edge between trimmed planar faces.</summary>
    /// <param name="edge">The joint edge in the source body.</param>
    /// <param name="size">The sizes used to place the weld toes on the two supports.</param>
    /// <param name="sagitta">The signed arc height above the chord of the section.</param>
    /// <param name="spans">The fractions along the edge that receive weld, or an empty span for the entire edge.</param>
    /// <param name="beads">The separate closed weld solids on success.</param>
    /// <param name="failure">The geometric refusal and available fit in the source body's indices.</param>
    /// <param name="firstSupport">The face that receives the first leg. If omitted, use the first radial face.</param>
    /// <returns>True when the straight edge and its two supports admit every requested weld section.</returns>
    public bool TryCreatePlanarWeldBeads(BrepEdgeId edge, ChamferSize size, double sagitta, ReadOnlySpan<WeldBeadSpan> spans,
        out ImmutableArray<Brep> beads, out BrepPlanarWeldFailure failure, BrepFaceId? firstSupport = null)
    {
        beads = [];
        failure = new(BrepPlanarWeldRefusal.CurvedJoint);
        if ((uint)edge.Index >= _edges.Length)
            return false;
        var guide = GetEdge(edge);
        var tolerance = Math.Max(Tolerance, guide.Tolerance);
        if (!TryReadStraightWeldGuide(guide, tolerance, out var joint, out var direction))
            return false;
        failure = new(BrepPlanarWeldRefusal.FacePair);
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face ||
            firstSupport.HasValue && firstSupport != uses[0].Face && firstSupport != uses[1].Face)
            return false;
        var first = firstSupport == uses[1].Face ? uses[1] : uses[0];
        var second = firstSupport == uses[1].Face ? uses[0] : uses[1];
        failure = new(BrepPlanarWeldRefusal.CurvedJoint);
        if (ReadPlane(GetFace(first.Face)) is null || ReadPlane(GetFace(second.Face)) is null)
            return false;
        failure = new(BrepPlanarWeldRefusal.FacePair);
        if (!TryReadChamferFaceSides(first.Face, second.Face, out var firstSide, out var secondSide) ||
            !TryGetEdgeUseBinormal(first, guide.Interval.Midpoint, firstSide, out var a, projectWhenTrimMissing: true) ||
            !TryGetEdgeUseBinormal(second, guide.Interval.Midpoint, secondSide, out var b, projectWhenTrimMissing: true))
            return false;
        var firstInto = ReadAcross(a, direction);
        var secondInto = ReadAcross(b, direction);
        if (a.FaceNormal.Dot(secondInto) <= 1e-9 || b.FaceNormal.Dot(firstInto) <= 1e-9)
            return false;
        var wedge = Math.Atan2(firstInto.Cross(secondInto).Length, firstInto.Dot(secondInto));
        var rails = size.MeasureAt(wedge);
        (double First, double Second) legs;
        try
        {
            legs = rails.GetSetbacks();
        }
        catch (InvalidOperationException)
        {
            failure = new(BrepPlanarWeldRefusal.Construction, Construction: new(StraightWeldBeadRefusal.Rails));
            return false;
        }
        var resolution = Math.Max(Tolerance, DefaultTolerance);
        if (Math.Min(legs.First, legs.Second) < 8 * resolution)
        {
            failure = new(BrepPlanarWeldRefusal.Construction, Construction: new(StraightWeldBeadRefusal.LegBelowResolution));
            return false;
        }
        try
        {
            _ = rails.GetNormalOffsets();
        }
        catch (InvalidOperationException)
        {
            failure = new(BrepPlanarWeldRefusal.Construction, Construction: new(StraightWeldBeadRefusal.ObtuseToe));
            return false;
        }
        ImmutableArray<WeldBeadSpan> normalized;
        if (spans.IsEmpty)
            normalized = [WeldBeadSpan.Whole];
        else if (!WeldBeadSpan.TryNormalize(spans, out normalized))
        {
            failure = new(BrepPlanarWeldRefusal.Construction, Construction: new(StraightWeldBeadRefusal.Spans));
            return false;
        }

        if (TryFindWeldLegLimit(first.Face, joint, firstInto, legs.First, normalized, resolution, out var fit))
        {
            failure = new(BrepPlanarWeldRefusal.LegPastFace, first.Face, fit);
            return false;
        }
        if (TryFindWeldLegLimit(second.Face, joint, secondInto, legs.Second, normalized, resolution, out fit))
        {
            failure = new(BrepPlanarWeldRefusal.LegPastFace, second.Face, fit);
            return false;
        }
        if (!WeldBeadGeometry.TryCreateStraightSolidsCore(joint, firstInto, secondInto, size, sagitta, normalized.AsSpan(),
                WeldBeadEnd.Square, WeldBeadEnd.Square, out var built, out var construction, resolution, labelFlatFace: false))
        {
            failure = new(BrepPlanarWeldRefusal.Construction, Construction: construction);
            return false;
        }
        if (!TryLabelWeldBeads(built, joint, rails, sagitta, first.Face, second.Face, a, b, firstInto, secondInto,
                legs.First, legs.Second, out beads))
        {
            failure = new(BrepPlanarWeldRefusal.Construction, Construction: new(StraightWeldBeadRefusal.Sweep));
            return false;
        }
        failure = default;
        return true;
    }

    private static bool TryReadStraightWeldGuide(BrepEdge edge, double tolerance, out LineSegment3d joint, out Vector3d direction)
    {
        joint = default;
        direction = default;
        if (edge.Curve is not (Line3d or LineSegment3d or BSplineCurve))
            return false;
        var start = edge.Curve.EvaluateJet(edge.Interval.Min, SplineKnotSide.Right).Position;
        var end = edge.Curve.EvaluateJet(edge.Interval.Max, SplineKnotSide.Left).Position;
        var offset = end.OffsetFrom(start);
        if (!(offset.Length > tolerance) || !offset.TryUnitize(out direction))
            return false;
        if (edge.Curve is BSplineCurve spline)
            foreach (var control in spline.ControlPoints)
                if (!(control.OffsetFrom(start).Cross(direction).Length <= tolerance))
                    return false;
        joint = new(start, end);
        return true;
    }

    private static Vector3d ReadAcross(BrepEdgeUseBinormal side, Vector3d direction)
    {
        var across = side.FaceNormal.Cross(direction);
        return across.TryUnitize(out var unit) ? unit.Scale(Math.Sign(unit.Dot(side.Binormal))) : default;
    }

    private bool TryFindWeldLegLimit(BrepFaceId face, LineSegment3d joint, Vector3d toward, double leg,
        ImmutableArray<WeldBeadSpan> spans, double resolution, out double fit)
    {
        fit = 0;
        var tolerance = Math.Max(GetFace(face).Tolerance, Tolerance);
        if (Fits(leg))
            return false;
        var low = 0d;
        var high = leg;
        for (var i = 0; i < 64 && high - low > 1e-7 * (1 + high); i++)
        {
            var middle = (low + high) / 2;
            if (Fits(middle))
                low = middle;
            else
                high = middle;
        }
        var suggested = low - tolerance;
        fit = suggested >= 8 * resolution ? suggested : 0;
        return true;

        bool Fits(double size)
        {
            foreach (var span in spans)
                for (var i = 0; i <= 32; i++)
                {
                    var station = span.StartFraction + span.Share * i / 32;
                    if (!TryGetFaceParametersAtPoint(face, joint.Evaluate(station).Along(toward, size), tolerance, out _))
                        return false;
                }
            return true;
        }
    }
}
