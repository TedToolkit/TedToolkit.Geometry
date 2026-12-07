// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's teeth/round_face.rs.

namespace TedToolkit.Geometry;

/// <summary>A frame at one end of a circular wall, with its signed inward direction and axial length.</summary>
public readonly record struct RoundFaceSeat(Point3d Origin, Vector3d XAxis, Vector3d YAxis, double Inward, double Room,
    Point3d ReferencePoint)
{
    /// <summary>The end plane's placement with the cross product of its axes as the normal.</summary>
    public Transform3d Placement => new(Origin, XAxis, YAxis);
}

/// <summary>The axial interval and the largest transverse coordinate magnitude in the seat frame.</summary>
public readonly record struct RoundFaceExtent(double Low, double High, double Across);

/// <summary>A cylindrical probe positioned along the seat frame's normal.</summary>
public readonly record struct RoundFaceProbe(double? InnerRadius, double OuterRadius, double From, double To);

/// <summary>The outcome of intersecting a probe with body material.</summary>
public enum RoundFaceProbeStatus
{
    /// <summary>The intersection or its bounds could not be read.</summary>
    Unread,
    /// <summary>The intersection is empty.</summary>
    Empty,
    /// <summary>The intersection has material and a measured box.</summary>
    Piece,
}

/// <summary>A probe outcome and the measured box in the seat's coordinates when it meets material.</summary>
public readonly record struct RoundFaceProbeResult(RoundFaceProbeStatus Status, Bounds3d Bounds = default);

/// <summary>What the body has past the end of the cylindrical wall.</summary>
/// <param name="Free">Whether the body ends where the cylindrical wall ends.</param>
/// <param name="Open">Whether material clears the cylindrical wall's radius past the end.</param>
/// <param name="CanRunOut">Whether the requested radial reach comes out of the body locally.</param>
/// <param name="Through">How far past the end the requested reach intersects material.</param>
/// <param name="Step">Whether a shaft neck or counterbore begins at the end.</param>
/// <param name="NeckRadius">The shaft's radius immediately beside an outside step.</param>
/// <param name="EndLength">The axial length of a short end transition.</param>
/// <param name="RimRadius">The shaft rim or bore mouth radius at the body's own end.</param>
/// <param name="IsConical">Whether the end transition follows a straight slope.</param>
public readonly record struct RoundFaceEnd(bool Free, bool Open, bool CanRunOut, double Through, bool Step,
    double NeckRadius, double EndLength, double RimRadius, bool IsConical)
{
    /// <summary>Creates the conservative reading of an obstructed or unreadable end.</summary>
    public static RoundFaceEnd Shut(double radius) => new(false, false, false, 0, false, radius, 0, radius, false);

    /// <summary>Gets how far an operation at the requested radial reach needs to run beyond the end.</summary>
    public double RunOut => CanRunOut ? double.MaxNumber(Through, EndLength) : 0;

    /// <summary>Gets how far an operation covering the whole end extends beyond it with the specified margin.</summary>
    public double RunPast(double margin) => EndLength > 0 ? EndLength + margin : Free ? margin : 0;

    /// <summary>Gets the axial displacement where the original conical end meets a changed radius.</summary>
    public double CarryChamfer(double fromRadius, double toRadius)
    {
        if (!IsConical || EndLength <= 0)
            return 0;
        var displacement = EndLength * (toRadius - fromRadius) / (fromRadius - RimRadius);
        return double.IsFinite(displacement) ? displacement : 0;
    }
}

/// <summary>A placement and cylindrical span containing the wall stretch to be grown.</summary>
public readonly record struct RoundFaceGrowBlock(Transform3d Frame, double Radius, double From, double To);

/// <summary>The reason a round-face measurement could not be made.</summary>
public enum RoundFaceRefusal
{
    /// <summary>A numerical input is invalid.</summary>
    Number,
    /// <summary>The seat does not define an invertible frame.</summary>
    Seat,
    /// <summary>The body extent could not be read.</summary>
    Extent,
    /// <summary>The probe intersection or its extent could not be read.</summary>
    Probe,
    /// <summary>The body has no cylindrical face on the requested seat and radius.</summary>
    NoBand,
    /// <summary>Boundary geometry could not be read.</summary>
    Faces,
}

/// <summary>A failure to make a round-face measurement.</summary>
public sealed class RoundFaceQueryException(RoundFaceRefusal reason, Exception? innerException = null)
    : InvalidOperationException($"The round-face measurement was refused ({reason}).", innerException)
{
    /// <summary>Gets the geometric cause.</summary>
    public RoundFaceRefusal Reason { get; } = reason;
}

/// <summary>Reads round walls and their end transitions from geometric extents and bounded probes.</summary>
public static partial class RoundFaceGeometry
{
    /// <summary>The maximum number of probes used by one end reading.</summary>
    public const int MaximumEndProbes = 7;

    /// <summary>Returns the mapping from world coordinates into the seat's frame.</summary>
    /// <exception cref="RoundFaceQueryException">The seat does not define an invertible finite frame.</exception>
    public static Transform3d IntoSeat(RoundFaceSeat seat)
    {
        if (!RoundFaceSeatGeometry.TryGetWorldToFrame(seat.Placement, out var inverse))
            throw new RoundFaceQueryException(RoundFaceRefusal.Seat);
        return inverse;
    }

    /// <summary>Reads inward and transverse distances from a box in the seat frame.</summary>
    /// <exception cref="RoundFaceQueryException">A box coordinate or the measured extent is invalid.</exception>
    public static RoundFaceExtent GetExtent(RoundFaceSeat seat, Bounds3d bounds) =>
        TryReadExtent(seat, bounds, out var extent) ? extent : throw new RoundFaceQueryException(RoundFaceRefusal.Extent);

    /// <summary>Moves the seat to the opposite end and reverses its inward direction.</summary>
    public static RoundFaceSeat GetFarEnd(RoundFaceSeat seat) => seat with
    {
        Origin = seat.Origin.Along(seat.XAxis.Cross(seat.YAxis), seat.Inward * seat.Room),
        Inward = -seat.Inward,
    };

    /// <summary>Measures what lies beyond the free end at the requested radius and radial reach.</summary>
    /// <remarks>An unreadable extent or an obstructed first probe yields a shut end. Each subsequent observation refines the result.</remarks>
    public static RoundFaceEnd ReadPastEnd(RoundFaceSeat seat, double radius, bool bore, double reach, RoundFaceExtent? body,
        Func<RoundFaceProbe, RoundFaceProbeResult> probe)
    {
        var shut = RoundFaceEnd.Shut(radius);
        if (body is not { } extent || !IsRadius(radius) || !double.IsFinite(extent.Low))
            return shut;
        var zone = -extent.Low;
        var same = Math.Max(1e-3 * radius, 1e-3);
        if (zone <= same)
            return shut with { Free = true, Open = true, CanRunOut = true };
        var clear = Clearance(radius);
        var far = radius + extent.Across + 1;
        var reader = new ProbeReader(seat, probe);
        var blocked = bore ? reader.Read(0, radius - clear, -(zone + clear), -clear)
            : reader.Read(radius + clear, far, -(zone + clear), -clear);
        if (blocked.Status != RoundFaceProbeStatus.Empty)
            return shut;

        var cut = bore ? reader.Read(0, reach + clear, -(zone + clear), -clear)
            : reader.Read(double.MaxNumber(reach - clear, clear), far, -(zone + clear), -clear);
        var stands = cut.Status == RoundFaceProbeStatus.Empty ? 0
            : reader.TryGetExtent(cut, out var cutExtent) ? -cutExtent.Low : double.PositiveInfinity;
        var exits = double.IsFinite(stands) && stands <= radius;
        var open = shut with { Open = true, CanRunOut = exits, Through = exits ? Math.Clamp(stands, 0, zone) : 0 };
        return bore ? ReadBoreEnd(reader, open, radius, zone, same, clear) : ReadShaftEnd(reader, open, radius, zone, same, clear, far);
    }

    /// <summary>Measures the largest transverse reach of material outside a radius within an axial interval.</summary>
    /// <exception cref="RoundFaceQueryException">An input or the required probe reading is invalid.</exception>
    public static double StandsOver(RoundFaceSeat seat, double radius, RoundFaceExtent body, double above, double from, double to,
        Func<RoundFaceProbe, RoundFaceProbeResult> probe)
    {
        if (!IsRadius(radius) || !double.IsFinite(above))
            throw new RoundFaceQueryException(RoundFaceRefusal.Number);
        var clear = Clearance(radius);
        if (!(to > from) || body.Across <= above + clear)
            return above;
        var reader = new ProbeReader(seat, probe);
        var met = reader.Read(above + clear, body.Across + 1, from, to);
        if (met.Status == RoundFaceProbeStatus.Empty)
            return above;
        return reader.TryGetExtent(met, out var extent) ? Math.Max(extent.Across, above)
            : throw new RoundFaceQueryException(RoundFaceRefusal.Probe);
    }

    /// <summary>Tests whether the short stretch beside the end is empty within the given radius.</summary>
    /// <exception cref="RoundFaceQueryException">A radius or the probe reading is invalid.</exception>
    public static bool IsBesideClear(RoundFaceSeat seat, double radius, double within, Func<RoundFaceProbe, RoundFaceProbeResult> probe)
    {
        if (!IsRadius(radius) || !IsRadius(within))
            throw new RoundFaceQueryException(RoundFaceRefusal.Number);
        var clear = Clearance(radius);
        var result = new ProbeReader(seat, probe).Read(0, within, -(1e3 * clear + clear), -clear);
        return result.Status switch
        {
            RoundFaceProbeStatus.Empty => true,
            RoundFaceProbeStatus.Piece => false,
            _ => throw new RoundFaceQueryException(RoundFaceRefusal.Probe),
        };
    }

    /// <summary>Constructs the slab parameters enclosing the full wall stretch for growth.</summary>
    /// <exception cref="RoundFaceQueryException">A length or radius is invalid, or the slab is empty or unrepresentable.</exception>
    public static RoundFaceGrowBlock CreateGrowBlock(RoundFaceSeat seat, double radius, RoundFaceExtent body, double by,
        double before, double after)
    {
        var slab = body.Across + radius + Math.Abs(by) + 1;
        var (from, to) = AlongNormal(seat, -before, seat.Room + after);
        if (!IsRadius(radius) || !IsRadius(slab) || !double.IsFinite(after) ||
            !double.IsFinite(from) || !double.IsFinite(to) || !(from < to))
            throw new RoundFaceQueryException(RoundFaceRefusal.Number);
        return new(seat.Placement, slab, from, to);
    }

    private static RoundFaceEnd ReadBoreEnd(ProbeReader reader, RoundFaceEnd open, double radius, double zone, double same, double clear)
    {
        var wider = zone / 16;
        if (reader.Reaches(radius + wider, zone, clear) is not { } first)
            return open;
        if (first <= 10 * clear)
            return open with { Step = true };
        if (zone > radius || first >= zone - 10 * clear)
            return open;
        var across = wider * zone / first;
        if (across > 2 * zone + same)
            return open;
        bool AtSlope(double fraction) => reader.Reaches(radius + fraction * across, zone, clear) is { } at &&
            IsNearTransition(at, fraction * zone, zone, clear);
        var cone = AtSlope(.5) && AtSlope(.9);
        return open with { EndLength = zone, RimRadius = cone ? radius + across : radius, IsConical = cone };
    }

    private static RoundFaceEnd ReadShaftEnd(ProbeReader reader, RoundFaceEnd open, double radius, double zone, double same,
        double clear, double far)
    {
        var thin = Math.Max(clear, Math.Min(.05 * zone, 1e3 * clear));
        if (reader.RadiusIn(far, -(thin + clear), -clear) is not { } beside)
            return open;
        if (beside < radius - 10 * clear)
            return open with { Step = true, NeckRadius = beside };
        if (zone > radius || reader.RadiusIn(far, -(zone + clear), -zone + thin) is not { } last)
            return open;
        var across = (radius - last) * zone / (zone - thin);
        if (!(across >= -same && across <= 2 * zone + same))
            return open;
        bool AtSlope(double fraction) => reader.RadiusIn(far, -(fraction * zone + thin), -fraction * zone) is { } at &&
            IsNearTransition(at, radius - fraction * across, zone, clear);
        var cone = across > 10 * clear && AtSlope(.5) && AtSlope(.1);
        return open with { EndLength = zone, RimRadius = cone ? radius - across : last, IsConical = cone };
    }

    private static bool TryReadExtent(RoundFaceSeat seat, Bounds3d bounds, out RoundFaceExtent extent)
    {
        var low = bounds.Min;
        var high = bounds.Max;
        var a = low.Z * seat.Inward;
        var b = high.Z * seat.Inward;
        var across = Math.Max(Math.Max(Math.Abs(low.X), Math.Abs(high.X)), Math.Max(Math.Abs(low.Y), Math.Abs(high.Y)));
        extent = new(Math.Min(a, b), Math.Max(a, b), across);
        return low.IsFinite && high.IsFinite && bounds.IsDefined && double.IsFinite(a) && double.IsFinite(b);
    }

    private static (double, double) AlongNormal(RoundFaceSeat seat, double from, double to) =>
        seat.Inward > 0 ? (from, to) : (-to, -from);

    private static double Clearance(double radius) => 1e-6 * (1 + radius);
    private static bool IsRadius(double radius) => double.IsFinite(radius) && radius > 0;
    private static bool IsNearTransition(double actual, double expected, double zone, double clear) =>
        Math.Abs(actual - expected) <= 1e-3 * zone + 10 * clear;

    private sealed class ProbeReader(RoundFaceSeat seat, Func<RoundFaceProbe, RoundFaceProbeResult> probe)
    {
        private int _asked;

        internal RoundFaceProbeResult Read(double inner, double outer, double from, double to)
        {
            var (a, b) = AlongNormal(seat, from, to);
            if (!IsRadius(outer) || inner > 0 && !(inner < outer) ||
                !double.IsFinite(a) || !double.IsFinite(b) || !(a < b) || _asked >= MaximumEndProbes)
                return default;
            _asked++;
            return probe(new(inner > 0 ? inner : null, outer, a, b));
        }

        internal bool TryGetExtent(RoundFaceProbeResult result, out RoundFaceExtent extent)
        {
            extent = default;
            return result.Status == RoundFaceProbeStatus.Piece && TryReadExtent(seat, result.Bounds, out extent);
        }

        internal double? Reaches(double radius, double zone, double clear)
        {
            var met = Read(0, radius, -(zone + clear), -clear);
            if (met.Status == RoundFaceProbeStatus.Empty)
                return 0;
            return TryGetExtent(met, out var extent) ? Math.Clamp(-extent.Low, 0, zone) : null;
        }

        internal double? RadiusIn(double far, double from, double to)
        {
            var met = Read(0, far, from, to);
            if (met.Status == RoundFaceProbeStatus.Empty)
                return 0;
            return TryGetExtent(met, out var extent) ? extent.Across : null;
        }
    }
}
