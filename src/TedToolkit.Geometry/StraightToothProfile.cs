// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Profile and corners_keep in solidcore/src/teeth/straight.rs.

namespace TedToolkit.Geometry;

internal readonly record struct StraightToothProfile(int Teeth, Vector2d Normal, double Offset, double Major, double Minor,
    ToothTipFinish OuterFinish, double InnerRound, bool IsHub)
{
    private const double InverseSqrtTwo = 0.7071067811865475244;
    private Vector2d Inward => new(-Normal.Y, Normal.X);
    internal double Pitch => Math.Tau / Teeth;

    internal readonly record struct Layout(Vector2d OuterApex, Vector2d InnerApex, Vector2d OuterFlank, Vector2d InnerFlank,
        double OuterAngle, double InnerAngle, Vector2d OuterContact, Vector2d? InnerCenter);

    internal static double CheckLength(double length, string name, bool allowZero = false)
    {
        if (!(length <= ToothOutline.MaximumLength && (allowZero ? length >= 0 : length > 0)))
            throw new ArgumentOutOfRangeException(name, length, "The dimension lies outside the supported range.");
        return length;
    }

    internal static (double Major, double Minor) GetRadii(int toothCount, double majorDiameter, double minorDiameter)
    {
        if (toothCount is < 2 or > ToothOutline.MaximumTeeth)
            throw new ArgumentOutOfRangeException(nameof(toothCount));
        var major = CheckLength(majorDiameter, nameof(majorDiameter)) / 2;
        var minor = CheckLength(minorDiameter, nameof(minorDiameter)) / 2;
        if (!(minor < major))
            throw new StraightToothException(StraightToothRefusal.MinorNotSmaller);
        return (major, minor);
    }

    internal Layout LayOut()
    {
        var inward = Inward;
        var outerApex = CrossCircle(Offset, Major, StraightToothRefusal.FlankMissesCircles);
        var innerApex = CrossCircle(Offset, Minor, StraightToothRefusal.FlankMissesCircles);
        var outerFlank = outerApex;
        var outerContact = outerApex;
        switch (OuterFinish.Kind)
        {
            case ToothTipFinish.Treatment.Chamfer:
            {
                outerFlank += inward * OuterFinish.Size;
                if (!(Length(outerFlank) < Major))
                    throw new StraightToothException(StraightToothRefusal.ChamferTooLarge);
                var direction = -(inward + Normal) * InverseSqrtTwo;
                var projection = outerFlank.Dot(direction);
                var radialDifference = outerFlank.LengthSquared - Major * Major;
                outerContact = outerFlank + direction * (-projection + Math.Sqrt(Math.Max(0, projection * projection - radialDifference)));
                break;
            }
            case ToothTipFinish.Treatment.Round:
            {
                var radius = OuterFinish.Size;
                outerContact = CrossCircle(Offset - radius, Major - radius, StraightToothRefusal.MajorRoundTooLarge);
                outerFlank = outerContact + Normal * radius;
                break;
            }
        }
        var innerFlank = innerApex;
        Vector2d? innerCenter = null;
        if (InnerRound > 0)
        {
            innerCenter = CrossCircle(Offset + InnerRound, Minor + InnerRound, StraightToothRefusal.MinorRoundTooLarge);
            innerFlank = innerCenter.Value - Normal * InnerRound;
        }
        var outerAngle = Angle(outerContact);
        var innerAngle = Angle(innerCenter ?? innerApex);
        var halfPitch = Pitch / 2;
        if (!(outerAngle >= -1e-12))
            throw new StraightToothException(IsHub ? StraightToothRefusal.HubRootRoundsMeet : StraightToothRefusal.TipCornersMeet);
        if (!(innerAngle <= halfPitch + 1e-12 && outerAngle < halfPitch))
            throw new StraightToothException(IsHub ? StraightToothRefusal.HubTeethTooNarrow : StraightToothRefusal.TeethMeetAtRoot);
        if (!(innerFlank.Dot(inward) - outerFlank.Dot(inward) >= -1e-12 * Major))
            throw new StraightToothException(StraightToothRefusal.NoStraightFlank);
        return new(outerApex, innerApex, outerFlank, innerFlank, Math.Max(0, outerAngle), Math.Min(halfPitch, innerAngle), outerContact, innerCenter);
    }

    internal ToothOutline CreateOutline(double tolerance)
    {
        var laid = LayOut();
        ToothOutline.ValidateTolerance(tolerance);
        var pieces = BuildPieces(laid);
        return ToothOutline.Create(Teeth, [.. pieces], tolerance);
    }

    private List<ToothOutlinePiece> BuildPieces(Layout laid)
    {
        var outerArc = IsHub ? ToothOutlineRole.Root : ToothOutlineRole.Tip;
        var outerCorner = IsHub ? ToothOutlineRole.Fillet : ToothOutlineRole.Tip;
        var innerArc = IsHub ? ToothOutlineRole.Tip : ToothOutlineRole.Root;
        var innerRound = IsHub ? ToothOutlineRole.Tip : ToothOutlineRole.Fillet;
        var outerAngle = laid.OuterAngle;
        var pitch = Pitch;
        var normalAngle = Angle(Normal);
        var outerRoundAngle = Angle(laid.OuterContact);
        var outerSweep = Wrap(normalAngle - outerRoundAngle);
        var tiny = 1e-12 * (1 + Major);
        var pieces = new List<ToothOutlinePiece>(8);

        Line(Mirror(laid.InnerFlank), Mirror(laid.OuterFlank), ToothOutlineRole.Flank);
        if (OuterFinish.Kind == ToothTipFinish.Treatment.Chamfer)
            Line(Mirror(laid.OuterFlank), Mirror(laid.OuterContact), outerCorner);
        else if (OuterFinish.Kind == ToothTipFinish.Treatment.Round)
            Arc(Mirror(laid.OuterContact), OuterFinish.Size, -normalAngle, outerSweep, outerCorner);
        if (outerAngle > 1e-15)
            Arc(default, Major, -outerAngle, 2 * outerAngle, outerArc);
        if (OuterFinish.Kind == ToothTipFinish.Treatment.Chamfer)
            Line(laid.OuterContact, laid.OuterFlank, outerCorner);
        else if (OuterFinish.Kind == ToothTipFinish.Treatment.Round)
            Arc(laid.OuterContact, OuterFinish.Size, outerRoundAngle, outerSweep, outerCorner);
        Line(laid.OuterFlank, laid.InnerFlank, ToothOutlineRole.Flank);

        var innerStart = Angle(-Normal);
        var innerSweep = laid.InnerCenter is { } center ? Wrap(Angle(-center) - innerStart) : 0;
        if (laid.InnerCenter is { } left)
            Arc(left, InnerRound, innerStart, innerSweep, innerRound);
        var rootSweep = pitch - 2 * laid.InnerAngle;
        if (rootSweep > 1e-15)
            Arc(default, Minor, laid.InnerAngle, rootSweep, innerArc);
        if (laid.InnerCenter is { } right)
            Arc(Mirror(right).Rotate(pitch), InnerRound, -innerStart - innerSweep + pitch, innerSweep, innerRound);
        return pieces;

        void Line(Vector2d from, Vector2d to, ToothOutlineRole role)
        {
            if (Length(to - from) > tiny)
                pieces.Add(new ToothOutlinePiece.Line(new(from.X, from.Y), new(to.X, to.Y), role));
        }

        void Arc(Vector2d at, double radius, double start, double sweep, ToothOutlineRole role) =>
            pieces.Add(new ToothOutlinePiece.Arc(new(at.X, at.Y), radius, start, sweep, role));
    }

    internal void CheckCornerClearances(Layout shaft, StraightToothProfile hub, Layout opening, double clearance)
    {
        var inward = Inward;
        var slack = 1e-9 * (1 + hub.Major);
        switch (OuterFinish.Kind)
        {
            case ToothTipFinish.Treatment.Chamfer:
                CheckOuter(shaft.OuterFlank, 0);
                CheckOuter(shaft.OuterContact, 0);
                break;
            case ToothTipFinish.Treatment.Round:
                CheckOuter(shaft.OuterContact, OuterFinish.Size);
                break;
            default:
                CheckOuter(shaft.OuterApex, 0);
                break;
        }

        var center = opening.InnerCenter ?? opening.InnerApex;
        var needed = hub.InnerRound + clearance;
        var fits = center.Dot(Normal) >= Offset + needed - slack && Length(center) >= Minor + needed - slack;
        if (shaft.InnerCenter is { } round && InnerRound > needed)
        {
            var fromRound = center - round;
            var inCorner = fromRound.Dot(inward) >= 0 && round.Cross(center) <= 0;
            fits &= !inCorner || Length(fromRound) <= InnerRound - needed + slack;
        }
        if (!fits)
            throw new StraightToothException(StraightToothRefusal.HubTipsTooClose);

        void CheckOuter(Vector2d point, double radius)
        {
            var need = radius + clearance;
            var fits = point.Dot(hub.Normal) <= hub.Offset - need + slack && Length(point) <= hub.Major - need + slack;
            if (hub.OuterFinish.Kind == ToothTipFinish.Treatment.Round && hub.OuterFinish.Size > need)
            {
                var fromRound = point - opening.OuterContact;
                var inCorner = fromRound.Dot(inward) <= 0 && opening.OuterContact.Cross(point) >= 0;
                fits &= !inCorner || Length(fromRound) <= hub.OuterFinish.Size - need + slack;
            }
            if (!fits)
                throw new StraightToothException(StraightToothRefusal.HubRootRoundsTooClose);
        }
    }

    private Vector2d CrossCircle(double level, double radius, StraightToothRefusal failure)
    {
        if (!(radius > Math.Abs(level)))
            throw new StraightToothException(failure);
        return Normal * level - Inward * Math.Sqrt(radius * radius - level * level);
    }

    private static Vector2d Mirror(Vector2d point) => new(point.X, -point.Y);
    private static double Angle(Vector2d point) => Math.Atan2(point.Y, point.X);
    private static double Length(Vector2d vector) => double.Hypot(vector.X, vector.Y);

    private static double Wrap(double angle)
    {
        var wrapped = ToothOutline.PositiveModulo(angle + Math.PI, Math.Tau) - Math.PI;
        return wrapped <= -Math.PI ? wrapped + Math.Tau : wrapped;
    }
}
