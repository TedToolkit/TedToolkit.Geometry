// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts straight separate weld sweeps in SolidCore's blend/weld_bead.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The reason a straight weld solid could not be constructed.</summary>
public enum StraightWeldBeadRefusal
{
    /// <summary>The weld solids were accepted.</summary>
    None,
    /// <summary>The joint and its support directions do not define a finite wedge.</summary>
    Joint,
    /// <summary>The spans are invalid or overlap.</summary>
    Spans,
    /// <summary>The requested rail dimensions are invalid.</summary>
    Rails,
    /// <summary>A rail is below the body's resolution.</summary>
    LegBelowResolution,
    /// <summary>A weld toe is square or obtuse to its support.</summary>
    ObtuseToe,
    /// <summary>The requested transverse section is refused.</summary>
    Section,
    /// <summary>The profile could not be swept into a closed solid.</summary>
    Sweep,
    /// <summary>The shaped ends do not fit inside a span.</summary>
    EndZones,
}

/// <summary>A straight weld solid refusal and any measured fit at its section.</summary>
/// <param name="Reason">The step that could not construct the solid.</param>
/// <param name="SectionFailure">The section refusal and any retry fit.</param>
public readonly record struct StraightWeldBeadFailure(StraightWeldBeadRefusal Reason, WeldBeadSectionFailure SectionFailure = default);

public static partial class WeldBeadGeometry
{
    /// <summary>Sweeps the exact weld section along a straight joint between two planar support directions.</summary>
    /// <param name="joint">The underlying straight joint, oriented from the start to the end of the span coordinates.</param>
    /// <param name="firstSupport">The direction into the first support face, from the joint toward the first toe.</param>
    /// <param name="secondSupport">The direction into the second support face.</param>
    /// <param name="rails">The distances or angles that locate the toes at the actual reference wedge.</param>
    /// <param name="sagitta">The signed arc height above the chord. Zero produces a flat face.</param>
    /// <param name="spans">The fractions along the joint where the weld is present. An empty span list covers the whole joint.</param>
    /// <param name="beads">Separate closed solids, one per contiguous span, on success.</param>
    /// <param name="failure">The refusal and any retry fit.</param>
    /// <param name="tolerance">The positive finite model resolution for the sweep.</param>
    /// <returns>True when every requested span can be swept with square caps.</returns>
    public static bool TryCreateStraightSolids(LineSegment3d joint, Vector3d firstSupport, Vector3d secondSupport,
        ChamferSize rails, double sagitta, ReadOnlySpan<WeldBeadSpan> spans, out ImmutableArray<Brep> beads,
        out StraightWeldBeadFailure failure, double tolerance = Brep.DefaultTolerance) =>
        TryCreateStraightSolids(joint, firstSupport, secondSupport, rails, sagitta, spans, WeldBeadEnd.Square,
            WeldBeadEnd.Square, out beads, out failure, tolerance);

    /// <summary>Constructs detached weld solids with square, tapered or rounded ends on a straight joint.</summary>
    /// <param name="joint">The underlying straight joint, oriented from the start to the end of the span coordinates.</param>
    /// <param name="firstSupport">The direction into the first support face.</param>
    /// <param name="secondSupport">The direction into the second support face.</param>
    /// <param name="rails">The sizes that locate the toes at the actual reference wedge.</param>
    /// <param name="sagitta">The signed arc height above the chord.</param>
    /// <param name="spans">The weld spans as fractions of the joint. An empty list covers the whole joint.</param>
    /// <param name="startShape">The shape at the start of each contiguous span.</param>
    /// <param name="endShape">The shape at the end of each contiguous span.</param>
    /// <param name="beads">Separate closed solids, one per contiguous span, on success.</param>
    /// <param name="failure">The refusal and any retry fit.</param>
    /// <param name="tolerance">Positive finite model resolution for the solid.</param>
    /// <param name="fitTolerance">Positive finite model-space tolerance for the rounded end surface.</param>
    /// <returns>True when every requested span forms a closed solid.</returns>
    public static bool TryCreateStraightSolids(LineSegment3d joint, Vector3d firstSupport, Vector3d secondSupport,
        ChamferSize rails, double sagitta, ReadOnlySpan<WeldBeadSpan> spans, WeldBeadEnd startShape, WeldBeadEnd endShape,
        out ImmutableArray<Brep> beads, out StraightWeldBeadFailure failure, double tolerance = Brep.DefaultTolerance,
        double fitTolerance = .01) =>
        TryCreateStraightSolidsCore(joint, firstSupport, secondSupport, rails, sagitta, spans, startShape, endShape,
            out beads, out failure, tolerance, labelFlatFace: true, fitTolerance: fitTolerance);

    internal static bool TryCreateStraightSolidsCore(LineSegment3d joint, Vector3d firstSupport, Vector3d secondSupport,
        ChamferSize rails, double sagitta, ReadOnlySpan<WeldBeadSpan> spans, WeldBeadEnd startShape, WeldBeadEnd endShape,
        out ImmutableArray<Brep> beads, out StraightWeldBeadFailure failure, double tolerance, bool labelFlatFace,
        double fitTolerance = .01)
    {
        beads = [];
        failure = new(StraightWeldBeadRefusal.Joint);
        var travel = joint.End.OffsetFrom(joint.Start);
        var length = travel.Length;
        if (!joint.Start.IsFinite || !joint.End.IsFinite || !(tolerance > 0 && double.IsFinite(tolerance)) ||
            !travel.TryUnitize(out var direction) || !GetSupport(firstSupport, direction, out var first) ||
            !GetSupport(secondSupport, direction, out var second))
            return false;
        var wedge = Math.Atan2(first.Cross(second).Length, first.Dot(second));
        if (!(wedge > 0 && wedge < Math.PI))
            return false;
        failure = new(StraightWeldBeadRefusal.Spans);
        ImmutableArray<WeldBeadSpan> normalized;
        if (spans.IsEmpty)
            normalized = [WeldBeadSpan.Whole];
        else if (!WeldBeadSpan.TryNormalize(spans, out normalized))
            return false;

        var chamfer = rails.MeasureAt(wedge);
        (double First, double Second) legs;
        try
        {
            legs = chamfer.GetSetbacks();
        }
        catch (InvalidOperationException)
        {
            failure = new(StraightWeldBeadRefusal.Rails);
            return false;
        }
        if (Math.Min(legs.First, legs.Second) < 8 * tolerance)
        {
            failure = new(StraightWeldBeadRefusal.LegBelowResolution);
            return false;
        }
        try
        {
            _ = chamfer.GetNormalOffsets();
        }
        catch (InvalidOperationException)
        {
            failure = new(StraightWeldBeadRefusal.ObtuseToe);
            return false;
        }
        var shaped = startShape != WeldBeadEnd.Square || endShape != WeldBeadEnd.Square;
        if (!WeldBeadSection.TryCreate(chamfer, sagitta, out var section, out var sectionFailure))
        {
            failure = new(StraightWeldBeadRefusal.Section, sectionFailure);
            if (shaped && sectionFailure.SuggestedMagnitude is { } fit &&
                WeldBeadSection.TryCreate(chamfer, Math.CopySign(fit, sagitta), out var fitted, out _) &&
                normalized.Any(span => !fitted.TryPlanStraightEndZones(length, span, startShape, endShape, out _)))
                failure = new(StraightWeldBeadRefusal.EndZones);
            return false;
        }
        if (shaped)
            return TryBuildStraightShapedSolids(section, joint, direction, first, second, length, normalized,
                startShape, endShape, tolerance, fitTolerance, out beads, out failure);
        first = first.Scale(legs.First);
        second = second.Scale(legs.Second);
        var outward = first.Add(second).Scale(.5);
        var built = ImmutableArray.CreateBuilder<Brep>(normalized.Length);
        try
        {
            foreach (var span in normalized)
            {
                var start = joint.Evaluate(span.StartFraction);
                var toe1 = start.Along(first, 1);
                var toe2 = start.Along(second, 1);
                BSplineCurve face;
                if (sagitta == 0)
                    face = new LineSegment3d(toe1, toe2).ToBSplineCurve();
                else if (TryCreateArc(toe1, toe2, direction, outward, sagitta, out var arc))
                    face = arc.ToBSplineCurve();
                else
                {
                    failure = new(StraightWeldBeadRefusal.Sweep);
                    return false;
                }
                var distance = length * span.Share;
                var body = BrepPrimitives.CreateLinearSweep(
                    [new LineSegment3d(start, toe1).ToBSplineCurve(), face, new LineSegment3d(toe2, start).ToBSplineCurve()],
                    direction, distance, tolerance: tolerance);
                if (!body.IsManifoldSolid)
                {
                    failure = new(StraightWeldBeadRefusal.Sweep);
                    return false;
                }
                var labelled = labelFlatFace && sagitta == 0
                    ? body.TryLabelDetachedFlatWeldFace(start, direction.Scale(distance), first, second, chamfer)
                    : null;
                built.Add(labelled ?? body);
            }
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException)
        {
            failure = new(StraightWeldBeadRefusal.Sweep);
            return false;
        }
        beads = built.MoveToImmutable();
        failure = default;
        return true;

        static bool GetSupport(Vector3d support, Vector3d direction, out Vector3d unit) =>
            support.Subtract(direction.Scale(support.Dot(direction))).TryUnitize(out unit);
    }

    private static bool TryBuildStraightShapedSolids(WeldBeadSection section, LineSegment3d joint, Vector3d along,
        Vector3d first, Vector3d second, double length, ImmutableArray<WeldBeadSpan> spans,
        WeldBeadEnd start, WeldBeadEnd end, double tolerance, double fitTolerance,
        out ImmutableArray<Brep> beads, out StraightWeldBeadFailure failure)
    {
        beads = [];
        failure = new(StraightWeldBeadRefusal.EndZones);
        if (!(fitTolerance > 0 && double.IsFinite(fitTolerance)))
            return false;
        var built = ImmutableArray.CreateBuilder<Brep>(spans.Length);
        foreach (var span in spans)
        {
            if (!section.TryPlanStraightEndZones(length, span, start, end, out var zones))
            {
                failure = new(StraightWeldBeadRefusal.EndZones);
                return false;
            }
            try
            {
                var body = BrepPrimitives.BuildStraightWeldZones(section, joint, along, first, second, zones.AsSpan(),
                    tolerance, fitTolerance);
                if (body is null)
                {
                    failure = new(StraightWeldBeadRefusal.Sweep);
                    return false;
                }
                built.Add(body);
            }
            catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException)
            {
                failure = new(StraightWeldBeadRefusal.Sweep);
                return false;
            }
        }
        beads = built.MoveToImmutable();
        failure = default;
        return true;
    }
}
