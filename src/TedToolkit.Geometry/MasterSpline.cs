// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/teeth/master_spline.rs.

namespace TedToolkit.Geometry;

/// <summary>How a master spline keys the shaft to the hub.</summary>
public enum MasterSplineForm
{
    /// <summary>The shaft omits a tooth and the hub keeps material in the corresponding space.</summary>
    ToothLeftOut,
    /// <summary>The shaft fills a space to join two teeth and the hub omits the corresponding tooth.</summary>
    WideTooth,
}

/// <summary>The concentric outline circle used to replace a tooth period.</summary>
public enum ToothOutlineCircle
{
    /// <summary>The circle of minimum radius.</summary>
    Smallest,
    /// <summary>The circle of maximum radius.</summary>
    Largest,
}

/// <summary>A geometric restriction that prevents a master spline from being made.</summary>
public enum MasterSplineRefusal
{
    /// <summary>The rotation or replacement angle must be finite.</summary>
    NonfiniteAngle,
    /// <summary>No piece joint lies on the smallest circle.</summary>
    MissingSmallestJoint,
    /// <summary>No piece joint lies on the largest circle.</summary>
    MissingLargestJoint,
    /// <summary>The outlines must have equal tooth counts, a common axis and rotation, and complementary material sides.</summary>
    IncompatiblePair,
    /// <summary>The hub's starting angle must be finite.</summary>
    NonfiniteHubPhase,
}

/// <summary>A failed geometric check while constructing a master spline.</summary>
public sealed class MasterSplineException : InvalidOperationException
{
    internal MasterSplineException(MasterSplineRefusal reason) : base($"The master spline could not be made ({reason}).") => Reason = reason;

    /// <summary>The geometric check that failed.</summary>
    public MasterSplineRefusal Reason { get; }
}

/// <summary>The replacement period on a circle about the spline axis.</summary>
/// <param name="Radius">The replacement circle radius in model units.</param>
/// <param name="StartAngle">The starting angle in radians.</param>
/// <param name="EndAngle">The ending angle in radians, one pitch past the start.</param>
public readonly record struct MasterSplineArc(double Radius, double StartAngle, double EndAngle);

/// <summary>An outline whose selected period was replaced by a concentric arc.</summary>
public sealed record MasterSplineReplacement(ToothOutline Outline, MasterSplineArc Arc);

/// <summary>The selected tooth and the rotation that puts the key at its requested angle.</summary>
/// <param name="ToothIndex">The selected zero-based tooth, or the tooth immediately before a filled space.</param>
/// <param name="MiddleInPitches">The signed nominal center in pitches from the tooth on the positive X axis.</param>
/// <param name="RotationRadians">The adjustment of at most half a pitch to the requested angle, in radians.</param>
public readonly record struct MasterSplinePlacement(int ToothIndex, double MiddleInPitches, double RotationRadians);

/// <summary>The keyed pair and the replacement periods in the local coordinates of each part.</summary>
public sealed record MasterSplinePair(ToothPair Pair, MasterSplineArc ShaftArc, MasterSplineArc HubArc);

/// <summary>The keyed pair placed at the requested angle, its placement, and its replacement periods.</summary>
/// <param name="Pair">The resulting shaft and hub.</param>
/// <param name="Placement">The tooth selection and adjustment used to put the key in place.</param>
/// <param name="MiddleRadians">The requested key middle measured counterclockwise from the positive X axis.</param>
/// <param name="ShaftArc">The replacement period in the shaft's local coordinates.</param>
/// <param name="HubArc">The replacement period in the hub's local coordinates, before its relative phase is applied.</param>
public sealed record MasterSplineResult(ToothPair Pair, MasterSplinePlacement Placement, double MiddleRadians,
    MasterSplineArc ShaftArc, MasterSplineArc HubArc);

/// <summary>Keys a repeating shaft and hub to one angular assembly position.</summary>
public static class MasterSpline
{
    /// <summary>The greatest absolute placement angle in degrees.</summary>
    public const double MaximumAngleDegrees = 360;

    private const double SameCircleRadiusRatio = 16 * 2.2204460492503131e-16;

    /// <summary>Gets the concentric replacement circle associated with a master spline form.</summary>
    public static ToothOutlineCircle GetCircle(MasterSplineForm form) => form switch
    {
        MasterSplineForm.ToothLeftOut => ToothOutlineCircle.Smallest,
        MasterSplineForm.WideTooth => ToothOutlineCircle.Largest,
        _ => throw new ArgumentOutOfRangeException(nameof(form)),
    };

    /// <summary>Finds the nearest tooth or space and the rotation that centers it on a requested angle.</summary>
    /// <remarks>At a half-pitch tie, the following tooth or space is selected.</remarks>
    public static MasterSplinePlacement GetPlacement(int toothCount, MasterSplineForm form, double angleDegrees)
    {
        if (toothCount is < 2 or > ToothOutline.MaximumTeeth)
            throw new ArgumentOutOfRangeException(nameof(toothCount));
        if (!(Math.Abs(angleDegrees) <= MaximumAngleDegrees))
            throw new ArgumentOutOfRangeException(nameof(angleDegrees));
        var offset = GetCircle(form) == ToothOutlineCircle.Largest ? .5 : 0;
        var nearest = Math.Floor(angleDegrees / 360 * toothCount - offset + .5);
        var tooth = Math.Min((int)ToothOutline.PositiveModulo(nearest, toothCount), toothCount - 1);
        var middle = nearest + offset;
        return new(tooth, middle, double.DegreesToRadians(angleDegrees - middle * 360 / toothCount));
    }

    /// <summary>Replaces the period containing an angle in radians with an arc on the selected outline circle.</summary>
    /// <remarks>The returned outline covers one full revolution. A replacement arc continues any adjoining native arc on the same circle.</remarks>
    public static MasterSplineReplacement ReplacePeriod(ToothOutline outline, ToothMaterialSide materialSide, ToothOutlineCircle circle,
        double angleRadians)
    {
        ArgumentNullException.ThrowIfNull(outline);
        if (outline.ToothCount < 2)
            throw new ArgumentOutOfRangeException(nameof(outline), "At least two periods are required to replace one.");
        if (!double.IsFinite(angleRadians))
            throw new MasterSplineException(MasterSplineRefusal.NonfiniteAngle);
        if (materialSide is not ToothMaterialSide.Inside and not ToothMaterialSide.Outside)
            throw new ArgumentOutOfRangeException(nameof(materialSide));
        var on = circle switch
        {
            ToothOutlineCircle.Smallest => outline.MinimumRadius,
            ToothOutlineCircle.Largest => outline.MaximumRadius,
            _ => throw new ArgumentOutOfRangeException(nameof(circle)),
        };
        var tooth = outline.ToothPieces;
        var limit = 1e-6 * (1 + on);
        var index = -1;
        var distance = double.PositiveInfinity;
        var radius = 0d;
        var startAngle = 0d;
        for (var i = 0; i < tooth.Length; i++)
        {
            var point = tooth[i].Start;
            var currentRadius = double.Hypot(point.X, point.Y);
            var error = Math.Abs(currentRadius - on);
            if (error <= limit && error < distance)
            {
                index = i;
                distance = error;
                radius = currentRadius;
                startAngle = Math.Atan2(point.Y, point.X);
            }
        }
        if (index < 0)
            throw new MasterSplineException(circle == ToothOutlineCircle.Smallest
                ? MasterSplineRefusal.MissingSmallestJoint : MasterSplineRefusal.MissingLargestJoint);

        var period = new ToothOutlinePiece[tooth.Length];
        var pitch = outline.PitchAngle;
        for (var i = 0; i < period.Length; i++)
        {
            var source = index + i;
            period[i] = source < tooth.Length ? tooth[source] : tooth[source - tooth.Length].Rotate(pitch);
        }
        var role = (materialSide == ToothMaterialSide.Inside) == (circle == ToothOutlineCircle.Smallest)
            ? ToothOutlineRole.Root : ToothOutlineRole.Tip;
        foreach (var piece in period)
            if (piece is ToothOutlinePiece.Arc arc && double.Hypot(arc.Center.X, arc.Center.Y) < 1e-9 &&
                Math.Abs(arc.Radius - radius) <= 1e-6 * (1 + arc.Radius))
            {
                role = arc.Role;
                break;
            }
        var replacedIndex = (int)Math.Clamp(Math.Floor(ToothOutline.PositiveModulo(angleRadians - startAngle, Math.Tau) / pitch),
            0, outline.ToothCount - 1);
        startAngle += pitch * replacedIndex;
        var span = new MasterSplineArc(radius, startAngle, startAngle + pitch);
        var pieces = new List<ToothOutlinePiece>();
        var placed = 0;
        for (var i = 0; i < outline.ToothCount; i++)
        {
            if (i == replacedIndex)
            {
                placed = pieces.Count;
                pieces.Add(new ToothOutlinePiece.Arc(default, radius, startAngle, pitch, role));
            }
            else
            {
                foreach (var piece in period)
                    pieces.Add(piece.Rotate(pitch * i));
            }
        }
        JoinReplacement(pieces, placed);
        return new(ToothOutline.Create(1, [.. pieces], outline.Tolerance), span);
    }

    /// <summary>Keys a shaft and hub at a selected tooth while preserving their axes and relative phase.</summary>
    public static MasterSplinePair CreatePair(ToothPair pair, MasterSplineForm form, int toothIndex)
    {
        ArgumentNullException.ThrowIfNull(pair);
        var teeth = pair.First.Outline.ToothCount;
        var first = pair.First.Axis;
        var second = pair.Second.Axis;
        if (pair.Second.Outline.ToothCount != teeth || first.X != second.X || first.Y != second.Y || pair.RotationRatio != 1 ||
            pair.First.MaterialSide != ToothMaterialSide.Inside || pair.Second.MaterialSide != ToothMaterialSide.Outside)
            throw new MasterSplineException(MasterSplineRefusal.IncompatiblePair);
        if (toothIndex < 0 || toothIndex >= teeth)
            throw new ArgumentOutOfRangeException(nameof(toothIndex));
        if (!double.IsFinite(pair.SecondStartAngle))
            throw new MasterSplineException(MasterSplineRefusal.NonfiniteHubPhase);

        var circle = GetCircle(form);
        var at = pair.First.Outline.PitchAngle * (toothIndex + (circle == ToothOutlineCircle.Largest ? .5 : 0));
        var shaft = ReplacePeriod(pair.First.Outline, pair.First.MaterialSide, circle, at);
        var hub = ReplacePeriod(pair.Second.Outline, pair.Second.MaterialSide, circle, at - pair.SecondStartAngle);
        var keyed = pair with { First = pair.First with { Outline = shaft.Outline }, Second = pair.Second with { Outline = hub.Outline }, CycleAngle = Math.Tau };
        return new(keyed, shaft.Arc, hub.Arc);
    }

    /// <summary>Makes and rotates a master spline so its middle sits at the requested angle in degrees.</summary>
    public static MasterSplineResult Create(ToothPair pair, MasterSplineForm form, double angleDegrees)
    {
        ArgumentNullException.ThrowIfNull(pair);
        var placement = GetPlacement(pair.First.Outline.ToothCount, form, angleDegrees);
        var keyed = CreatePair(pair, form, placement.ToothIndex);
        var turn = placement.RotationRadians;
        var rotated = keyed.Pair with
        {
            First = keyed.Pair.First with { Outline = keyed.Pair.First.Outline.Rotate(turn) },
            Second = keyed.Pair.Second with { Outline = keyed.Pair.Second.Outline.Rotate(turn) },
        };
        var middle = placement.MiddleInPitches * pair.First.Outline.PitchAngle + turn;
        return new(rotated, placement, middle, TurnSpan(keyed.ShaftArc, turn), TurnSpan(keyed.HubArc, turn));
    }

    private static MasterSplineArc TurnSpan(MasterSplineArc span, double turn) =>
        span with { StartAngle = span.StartAngle + turn, EndAngle = span.EndAngle + turn };

    private static void JoinReplacement(List<ToothOutlinePiece> pieces, int at)
    {
        if (pieces.Count < 3 || pieces[at] is not ToothOutlinePiece.Arc arc)
            return;
        var before = (at + pieces.Count - 1) % pieces.Count;
        var after = (at + 1) % pieces.Count;
        var leading = Neighbour(before);
        var trailing = Neighbour(after);
        if ((leading ?? trailing) is not { } source)
            return;
        var length = (leading?.Sweep ?? 0) + arc.Sweep + (trailing?.Sweep ?? 0);
        if (!(length < Math.Tau))
            return;
        pieces[at] = source with { StartAngle = leading?.StartAngle ?? arc.StartAngle, Sweep = length };
        // Removing the higher index first preserves the lower index across the cyclic seam.
        for (var i = pieces.Count - 1; i >= 0; i--)
            if ((i == before && leading is not null) || (i == after && trailing is not null))
                pieces.RemoveAt(i);

        ToothOutlinePiece.Arc? Neighbour(int i) => pieces[i] is ToothOutlinePiece.Arc next && next.Role == arc.Role &&
            next.Center == default && Math.Abs(next.Radius - arc.Radius) <= SameCircleRadiusRatio * arc.Radius && next.Sweep > 0 ? next : null;
    }
}
