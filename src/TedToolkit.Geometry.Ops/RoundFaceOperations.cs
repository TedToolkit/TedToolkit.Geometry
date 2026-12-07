// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/round_face.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Queries cylindrical wall ends and bands using a portable B-rep.</summary>
public static class RoundFaceOperations
{
    /// <summary>The number of interior samples used for a band edge of another curve kind.</summary>
    public const int BandEdgeSampleCount = 24;

    /// <summary>Measures the tight body extent in the seat's coordinates.</summary>
    /// <exception cref="RoundFaceQueryException">The seat or the body's tight extent cannot be read.</exception>
    public static RoundFaceExtentRecord GetExtent(BrepRecord body, RoundFaceSeatRecord seat)
    {
        var local = PlaceBody(body, seat, out var target);
        return RoundFaceConverter.ToRecord(ReadExtent(local, target));
    }

    /// <summary>Reads the material beyond the free end using exact cylindrical probe intersections.</summary>
    /// <remarks>An unreadable body or obstructed end yields a shut result.</remarks>
    public static RoundFaceEndRecord ReadPastEnd(BrepRecord body, RoundFaceSeatRecord seat, double radius, bool bore, double reach,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            var local = PlaceBody(body, seat, out var target);
            var extent = ReadExtent(local, target);
            return RoundFaceConverter.ToRecord(RoundFaceGeometry.ReadPastEnd(target, radius, bore, reach, extent,
                ReadProbes(local, cancellationToken)));
        }
        catch (RoundFaceQueryException)
        {
            return ShutEnd(radius);
        }
    }

    /// <summary>Measures material standing beyond a radius over a signed inward interval.</summary>
    /// <exception cref="RoundFaceQueryException">A required extent or probe cannot be read.</exception>
    public static double StandsOver(BrepRecord body, RoundFaceSeatRecord seat, double radius, double above, double from, double to,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var local = PlaceBody(body, seat, out var target);
        return RoundFaceGeometry.StandsOver(target, radius, ReadExtent(local, target), above, from, to,
            ReadProbes(local, cancellationToken));
    }

    /// <summary>Tests whether the short stretch past the free end is clear within a radius.</summary>
    /// <exception cref="RoundFaceQueryException">An input or the probe cannot be read.</exception>
    public static bool IsBesideClear(BrepRecord body, RoundFaceSeatRecord seat, double radius, double within,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var local = PlaceBody(body, seat, out var target);
        return RoundFaceGeometry.IsBesideClear(target, radius, within, ReadProbes(local, cancellationToken));
    }

    /// <summary>Tests whether all matching cylindrical faces are bounded by rims or axial seams.</summary>
    /// <exception cref="RoundFaceQueryException">The body or seat is invalid or the requested cylindrical band is absent.</exception>
    public static bool IsWholeBand(BrepRecord body, RoundFaceSeatRecord seat, double radius, CancellationToken cancellationToken = default)
    {
        try
        {
            var bands = RoundFaceConverter.ReadBands(body, BandEdgeSampleCount, cancellationToken);
            return RoundFaceGeometry.IsWholeBand(RoundFaceConverter.ToKernel(seat), radius, bands.AsSpan());
        }
        catch (Exception error) when (error is not RoundFaceQueryException && IsGeometryFailure(error))
        {
            throw new RoundFaceQueryException(RoundFaceRefusal.Faces, error);
        }
    }

    /// <summary>Returns the cylindrical slab that isolates the face's intended stretch when growing it.</summary>
    public static RoundFaceGrowBlockRecord CreateGrowBlock(BrepRecord body, RoundFaceSeatRecord seat, double radius, double by,
        double before, double after)
    {
        var local = PlaceBody(body, seat, out var target);
        var block = RoundFaceGeometry.CreateGrowBlock(target, radius, ReadExtent(local, target), by, before, after);
        return RoundFaceConverter.ToRecord(block);
    }

    /// <inheritdoc cref="RoundFaceGeometry.GetFarEnd" path="/summary"/>
    public static RoundFaceSeatRecord GetFarEnd(RoundFaceSeatRecord seat) =>
        RoundFaceConverter.ToRecord(RoundFaceGeometry.GetFarEnd(RoundFaceConverter.ToKernel(seat)));

    /// <inheritdoc cref="RoundFaceEnd.Shut" path="/summary"/>
    public static RoundFaceEndRecord ShutEnd(double radius) => RoundFaceConverter.ToRecord(RoundFaceEnd.Shut(radius));

    /// <inheritdoc cref="RoundFaceEnd.RunOut" path="/summary"/>
    public static double GetRunOut(RoundFaceEndRecord end) => RoundFaceConverter.ToKernel(end).RunOut;

    /// <inheritdoc cref="RoundFaceEnd.RunPast" path="/summary"/>
    public static double GetRunPast(RoundFaceEndRecord end, double margin) => RoundFaceConverter.ToKernel(end).RunPast(margin);

    /// <inheritdoc cref="RoundFaceEnd.CarryChamfer" path="/summary"/>
    public static double CarryChamfer(RoundFaceEndRecord end, double fromRadius, double toRadius) =>
        RoundFaceConverter.ToKernel(end).CarryChamfer(fromRadius, toRadius);

    private static Brep PlaceBody(BrepRecord body, RoundFaceSeatRecord seat, out RoundFaceSeat target)
    {
        ArgumentNullException.ThrowIfNull(body);
        target = RoundFaceConverter.ToKernel(seat);
        var into = RoundFaceGeometry.IntoSeat(target);
        try
        {
            var source = BrepConverter.ToKernel(body);
            return into == Transform3d.Identity ? source : source.Transform(into);
        }
        catch (Exception error) when (IsGeometryFailure(error))
        {
            throw new RoundFaceQueryException(RoundFaceRefusal.Extent, error);
        }
    }

    private static RoundFaceExtent ReadExtent(Brep local, RoundFaceSeat seat)
    {
        try
        {
            return RoundFaceGeometry.GetExtent(seat, local.GetBounds(BrepBoundsMode.Tight));
        }
        catch (Exception error) when (error is not RoundFaceQueryException && IsGeometryFailure(error))
        {
            throw new RoundFaceQueryException(RoundFaceRefusal.Extent, error);
        }
    }

    private static Func<RoundFaceProbe, RoundFaceProbeResult> ReadProbes(Brep local, CancellationToken cancellationToken)
    {
        Func<RoundFaceProbe, RoundFaceProbeResult>? reader = null;
        return probe => (reader ??= CreateReader())(probe);

        Func<RoundFaceProbe, RoundFaceProbeResult> CreateReader()
        {
            try
            {
                if (local.ReadRoundFaceMeridian(cancellationToken) is { } meridian)
                    return meridian;
            }
            catch (Exception error) when (IsGeometryFailure(error))
            {
                // The complete meridian could not be established. Use the spatial probe.
            }
            return p => ReadProbeByBoolean(local, p, cancellationToken);
        }
    }

    private static RoundFaceProbeResult ReadProbeByBoolean(Brep local, RoundFaceProbe probe, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            Brep tool;
            if (probe.InnerRadius is { } inner)
            {
                var region = new PlanarProfileRegion(new([new ProfileArc(default, probe.OuterRadius, 0, Math.Tau)]),
                    [new([new ProfileArc(default, inner, Math.Tau, -Math.Tau)])]);
                tool = BrepPrimitives.CreateProfilePrism(region, Frame3d.Identity, probe.From, probe.To);
            }
            else
            {
                var frame = Frame3d.Identity.Translate(new(0, 0, probe.From));
                tool = BrepPrimitives.CreateCylinder(frame, probe.OuterRadius, probe.To - probe.From);
            }
            var part = Brep.Boolean(local, tool, BrepBooleanOperation.Intersection, cancellationToken: cancellationToken);
            if (part.Faces.IsEmpty && part.Edges.IsEmpty && part.Vertices.IsEmpty)
                return new(RoundFaceProbeStatus.Empty);
            var bounds = part.GetBounds(BrepBoundsMode.Tight);
            return bounds.IsDefined ? new(RoundFaceProbeStatus.Piece, bounds) : default;
        }
        catch (Exception error) when (IsGeometryFailure(error))
        {
            return default;
        }
    }

    private static bool IsGeometryFailure(Exception error) =>
        error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException;
}
