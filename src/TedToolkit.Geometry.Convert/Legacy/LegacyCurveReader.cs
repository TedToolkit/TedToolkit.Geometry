// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the curve database dispatch in curve/curve/p2.rs and the corresponding curve readers.

using System.Collections.Immutable;
using static TedToolkit.Geometry.Convert.LegacyGeometryFormat;

namespace TedToolkit.Geometry.Convert;

/// <summary>Reads curve records embedded in legacy SolidCore geometry databases.</summary>
public static partial class LegacyCurveReader
{
    private const long CurveInVolumeType = 14053;

    /// <summary>Reads a spatial curve starting at its two-field object header.</summary>
    /// <param name="data">The bytes starting at the curve type and dimension header.</param>
    /// <param name="version">The database version from the enclosing format.</param>
    /// <param name="encoding">The text or binary representation of the record.</param>
    /// <returns>The kernel curve and the byte count consumed, relative to the beginning of <paramref name="data"/>.</returns>
    /// <remarks>
    /// Supports lines, conics, splines, cubic Hermite curves, offsets, projections, composites and associations with supported surfaces.
    /// Supports three-dimensional curves embedded in a supported volume map, including their stored break metadata.
    /// The count can be used to continue reading the enclosing stream.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The encoding is invalid.</exception>
    /// <exception cref="InvalidDataException">The record is truncated, malformed, or contains invalid geometry.</exception>
    /// <exception cref="NotSupportedException">The record or a nested record has an unsupported curve type.</exception>
    public static (ICurve3d Curve, int BytesRead) Read(ReadOnlySpan<byte> data, ulong version, LegacyDatabaseEncoding encoding)
    {
        var (curve, _, bytesRead) = ReadWithDimension(data, version, encoding);
        return (curve, bytesRead);
    }

    internal static (ICurve3d Curve, int Dimension, int BytesRead) ReadWithDimension(ReadOnlySpan<byte> data, ulong version,
        LegacyDatabaseEncoding encoding)
    {
        if (!Enum.IsDefined(encoding))
            throw new ArgumentOutOfRangeException(nameof(encoding));
        var reader = new LegacyDatabaseReader(data, encoding);
        try
        {
            var curve = ReadCurve(ref reader, version, depth: 0, out var dimension);
            return (curve, dimension, reader.Position);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            throw new InvalidDataException($"Legacy curve geometry is invalid at byte {reader.Position}.", error);
        }
    }

    internal static ICurve3d ReadCurve(ref LegacyDatabaseReader reader, ulong version, int depth) =>
        ReadCurve(ref reader, version, depth, out _);

    internal static ICurve3d ReadCurve(ref LegacyDatabaseReader reader, ulong version, int depth, out int dimension)
        => ReadTypedCurve(ref reader, version, depth, preserveGeneratorLine: false, out dimension);

    internal static ICurve3d ReadOldPartSpline(ref LegacyDatabaseReader reader, ulong version)
    {
        var type = reader.ReadObjectType();
        if (type != SplineType)
            throw new NotSupportedException($"Legacy part version {version} cannot contain standalone curve type {type}.");
        try
        {
            var curve = ReadSpline(ref reader, 3, version, out var dimension);
            if (dimension != 3)
                throw new NotSupportedException("A legacy standalone curve must have a stored spatial spline.");
            return curve;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            throw new InvalidDataException($"Legacy curve geometry is invalid at byte {reader.Position}.", error);
        }
    }

    internal static ICurve3d ReadOldBrepCurve(ref LegacyDatabaseReader reader, ulong version, int dimension, int depth = 0,
        bool requireEmptySegmentAttributes = false)
    {
        if (depth >= MaximumNesting)
            throw reader.Invalid("The curve nesting limit was exceeded.");
        var type = reader.ReadObjectType();
        return type switch
        {
            SplineType => ReadSpline(ref reader, dimension, version),
            CompositeType => ReadOldBrepComposite(ref reader, version, dimension, depth, requireEmptySegmentAttributes),
            _ => throw new NotSupportedException($"Legacy B-rep version {version} cannot contain curve type {type}."),
        };
    }

    private static CompositeCurve3d ReadOldBrepComposite(ref LegacyDatabaseReader reader, ulong version, int dimension, int depth,
        bool requireEmptySegmentAttributes)
    {
        var count = reader.ReadUInt64();
        var storedDimension = reader.ReadUInt64();
        var closed = reader.ReadUInt64() != 0;
        reader.SkipLine();
        if (count > (ulong)Array.MaxLength || storedDimension is not (2 or 3) || closed && count == 0)
            throw reader.Invalid("An old composite curve has an invalid segment count or dimension.");
        reader.EnsureAvailable(count, reader.IsAscii ? 3 : 3 * sizeof(long));
        var segments = new CompositeCurveSegment[(int)count];
        var precedingEnd = 0d;
        for (var i = 0; i < segments.Length; i++)
        {
            var sameSense = reader.ReadUInt64() != 0;
            var startGap = reader.ReadDouble();
            var endGap = reader.ReadDouble();
            reader.SkipLine();
            // The legacy constructor consumes the first start gap followed by the preceding end gaps.
            var gap = i == 0 ? startGap : precedingEnd;
            precedingEnd = endGap;
            var segment = ReadOldBrepCurve(ref reader, version, dimension, depth + 1, requireEmptySegmentAttributes);
            // In an attached pre-33 composite each contained curve has its own indexed attribute list.
            if (requireEmptySegmentAttributes)
                LegacyBrepFileReader.RequireEmptyPartAttributeList(ref reader);
            segments[i] = new(segment, !sameSense, gap);
        }
        return new(segments, closed);
    }

    internal static ICurve3d ReadGenerator(ref LegacyDatabaseReader reader, ulong version, int depth) =>
        ReadGenerator(ref reader, version, depth, out _);

    internal static ICurve3d ReadGenerator(ref LegacyDatabaseReader reader, ulong version, int depth,
        out (long KnotType, long Form)? splineMetadata, bool onlySpatialSplineMetadata = false)
    {
        var curve = ReadTypedCurve(ref reader, version, depth, preserveGeneratorLine: true, out _, out splineMetadata,
            onlySpatialSplineMetadata);
        return curve is BSplineCurve or HomogeneousBSplineCurve or LegacyGeneratorLine or LegacyConicCurve
            ? curve : throw reader.Invalid("The archived surface requires a spline, line, or conic generator.");
    }

    private static ICurve3d ReadTypedCurve(ref LegacyDatabaseReader reader, ulong version, int depth,
        bool preserveGeneratorLine, out int dimension) =>
        ReadTypedCurve(ref reader, version, depth, preserveGeneratorLine, out dimension, out _);

    private static ICurve3d ReadTypedCurve(ref LegacyDatabaseReader reader, ulong version, int depth,
        bool preserveGeneratorLine, out int dimension, out (long KnotType, long Form)? splineMetadata,
        bool onlySpatialSplineMetadata = false)
    {
        if (depth >= MaximumNesting)
            throw reader.Invalid("The curve nesting limit was exceeded.");
        var (type, storedDimension) = reader.ReadCurveHeader();
        dimension = storedDimension;
        splineMetadata = null;
        return type switch
        {
            LineType => ReadLine(ref reader, dimension, version, preserveGeneratorLine),
            RationalConicType => ReadRationalConic(ref reader),
            CircleType or EllipseType or ParabolaType or HyperbolaType => ReadConic(ref reader, type, dimension, version),
            SplineType => ReadSpline(ref reader, dimension, version, out _, out splineMetadata, onlySpatialSplineMetadata),
            HermiteType => ReadHermite(ref reader),
            OffsetType => ReadOffset(ref reader, version, depth),
            ProjectedType => ReadProjected(ref reader, version, depth),
            CompositeType => ReadComposite(ref reader, version, depth),
            CurveOnSurfaceType => ReadCurveOnSurface(ref reader, version, depth),
            TangentFieldType => ReadTangentField(ref reader, version, depth),
            IsoCurveType => ReadIsoCurve(ref reader, version, depth),
            CurveInVolumeType => ReadCurveInVolume(ref reader, dimension, version, depth),
            _ => throw new NotSupportedException($"Legacy database curve type {type} is unsupported."),
        };
    }

    private static CurveInVolume3d ReadCurveInVolume(ref LegacyDatabaseReader reader, int dimension, ulong version, int depth)
    {
        if (dimension != 3)
            throw new NotSupportedException("A legacy curve in a volume requires a three-dimensional record.");

        // The flag requests recomputation when true. Only the false case stores break rows.
        var needsBreaks = reader.ReadFlag();
        reader.SkipLine();
        reader.SkipLine(); // Base curve section label.
        var basis = ReadCurve(ref reader, version, depth + 1);
        var inParameters = reader.IsAscii ? reader.ReadFlag() : LegacyVolumeMapReader.ReadMixedInputFlag(ref reader);
        if (reader.IsAscii)
            reader.SkipLine();
        var input = inParameters ? VolumeInputSpace.Parameters : VolumeInputSpace.Model;
        reader.SkipLine(); // Compound volume section label.
        var volume = LegacyVolumeMapReader.Read(ref reader, input, depth + 1,
            allowDeformation: true, allowNext: true, allowDeformationChain: true);
        var storedBreaks = needsBreaks ? default : ReadStoredVolumeCurveBreaks(ref reader);
        return new(basis, volume, input, storedBreaks);
    }

    private static ImmutableArray<CurveInVolumeBreak> ReadStoredVolumeCurveBreaks(ref LegacyDatabaseReader reader)
    {
        var count = reader.ReadUInt64();
        reader.SkipLine();
        if (count > (ulong)Array.MaxLength)
            throw reader.Invalid("The curve in a volume has too many stored breaks.");
        if (count == 0)
            return [];

        reader.EnsureAvailable(count, reader.IsAscii ? 2 : 2 * sizeof(long));
        var parameters = new double[(int)count];
        for (var i = 0; i < parameters.Length; i++)
            parameters[i] = reader.ReadDouble();
        reader.SkipLine();

        var breaks = ImmutableArray.CreateBuilder<CurveInVolumeBreak>(parameters.Length);
        foreach (var parameter in parameters)
        {
            var code = reader.ReadUInt64();
            if (code > (ulong)CurveInVolumeContinuity.CInfinity)
                throw reader.Invalid("A curve in a volume has an unknown stored continuity code.");
            breaks.Add(new(parameter, (CurveInVolumeContinuity)code));
        }
        reader.SkipLine();
        return breaks.MoveToImmutable();
    }

    private static RationalConic2d ReadRationalConic(ref LegacyDatabaseReader reader)
    {
        var kind = reader.ReadUInt64();
        reader.SkipLine();
        var a = reader.ReadDouble();
        reader.SkipLine();
        var b = reader.ReadDouble();
        reader.SkipLine();
        var origin = new Point2d(reader.ReadDouble(), reader.ReadDouble());
        reader.SkipLine();
        var theta = reader.ReadDouble();
        reader.SkipLine();
        if (kind > (ulong)RationalConicKind.Line)
            throw reader.Invalid("The rational conic has an unknown equation family.");
        return new((RationalConicKind)kind, a, b, origin, -theta);
    }

    // The curve's knot type and form are validated metadata. The control net determines its geometry.
    private static ICurve3d ReadSpline(ref LegacyDatabaseReader reader, int dimension, ulong version) =>
        ReadSpline(ref reader, dimension, version, out _);

    private static ICurve3d ReadSpline(ref LegacyDatabaseReader reader, int dimension, ulong version, out short storedDimension) =>
        ReadSpline(ref reader, dimension, version, out storedDimension, out _);

    private static ICurve3d ReadSpline(ref LegacyDatabaseReader reader, int dimension, ulong version, out short storedDimension,
        out (long KnotType, long Form)? splineMetadata, bool onlySpatialSplineMetadata = false)
    {
        var lastControl = reader.ReadInt64();
        reader.SkipLine();
        var degree = reader.ReadInt16();
        reader.SkipLine();
        var rationalFlag = reader.ReadInt16();
        reader.SkipLine();
        storedDimension = reader.ReadInt16();
        reader.SkipLine();
        splineMetadata = null;
        if (version > 32)
        {
            var knotType = reader.ReadUInt64();
            reader.SkipLine();
            var form = reader.ReadUInt64();
            reader.SkipLine();
            if (knotType > 4 || form > 6)
                throw reader.Invalid("The B-spline's knot type or form is outside its enumeration.");
            if (!onlySpatialSplineMetadata || (dimension == 3 && storedDimension == 3))
                splineMetadata = ((long)knotType, (long)form);
        }
        if (degree is < 1 or > MaximumSplineDegree || lastControl < degree ||
            lastControl >= Array.MaxLength - degree - 2 || rationalFlag is not (0 or 1) ||
            storedDimension is not (2 or 3))
            throw reader.Invalid("The B-spline's degree, control count, rational flag, or dimension is invalid.");
        var count = (int)lastControl + 1;
        var knots = count + degree + 1;
        var rational = rationalFlag == 1;
        reader.EnsureAvailable((ulong)count * (ulong)(storedDimension + rationalFlag) + (ulong)knots, reader.IsAscii ? 1 : 8);

        if (rational)
        {
            var controls = new HomogeneousPoint3d[count];
            var allPositive = true;
            for (var i = 0; i < controls.Length; i++)
            {
                var numerator = ReadSplineCoordinates(ref reader, dimension, storedDimension);
                var weight = reader.ReadDouble();
                reader.SkipLine();
                if (weight == -double.MaxValue)
                    weight = 1;
                allPositive &= weight > 0;
                controls[i] = new(numerator, weight);
            }
            var curve = new HomogeneousBSplineCurve(degree, controls, reader.ReadKnots(knots));
            return allPositive && curve.TryToBSplineCurve(out var cartesian) ? cartesian : curve;
        }
        var points = new Point3d[count];
        for (var i = 0; i < points.Length; i++)
        {
            points[i] = ReadSplineCoordinates(ref reader, dimension, storedDimension).AsPoint();
            reader.SkipLine();
        }
        return BSplineCurve.FromControlNet(degree, points, reader.ReadKnots(knots));
    }

    private static Vector3d ReadSplineCoordinates(ref LegacyDatabaseReader reader, int dimension, int storedDimension)
    {
        var x = reader.ReadDouble();
        var y = reader.ReadDouble();
        var z = storedDimension == 3 ? reader.ReadDouble() : 0;
        return new(x, y, dimension == 2 ? 0 : z);
    }

    private static ICurve3d ReadLine(ref LegacyDatabaseReader reader, int dimension, ulong version, bool preserveDefinition)
    {
        var origin = reader.ReadVector().AsPoint();
        var vector = reader.ReadVector();
        var analytic = reader.ReadInterval();
        var scale = reader.ReadDouble();
        reader.SkipLine();
        var reversed = reader.ReadFlag();
        reader.SkipLine();
        var basis = ReadSpline(ref reader, dimension, version);
        var domain = new ParameterInterval(basis.DomainStart, basis.DomainEnd);
        if (dimension == 2)
        {
            origin = new(origin.X, origin.Y, 0);
            vector = new(vector.X, vector.Y, 0);
        }
        var direction = vector.Scale(scale);
        if (!direction.IsFinite)
            throw reader.Invalid("The line has no finite direction.");
        if (preserveDefinition)
            return new LegacyGeneratorLine(origin, vector, scale, analytic, basis, reversed, dimension);

        // The native evaluator takes its parameter domain from the spline, but its points from the analytic line.
        var bounded = analytic.IsBounded;
        var useAnalyticDomain = bounded && domain.Length >= Line3d.EffectiveZero;
        var source = useAnalyticDomain ? analytic : domain;
        var line = new Line3d(origin, !bounded && reversed ? direction.Scale(-1) : direction);
        if (analytic.BoundaryKind == IntervalBoundaryKind.Unbounded && analytic == domain)
            return line;
        var reverseDomain = useAnalyticDomain && reversed;
        var start = line.Evaluate(reverseDomain ? source.Max : source.Min);
        var end = line.Evaluate(reverseDomain ? source.Min : source.Max);
        if (!start.IsFinite || !end.IsFinite)
            throw reader.Invalid("A line endpoint is not finite.");
        return domain == new ParameterInterval(0, 1)
            ? new LineSegment3d(start, end)
            : BSplineCurve.FromControlNet(1, [start, end], [domain.Min, domain.Min, domain.Max, domain.Max]);
    }

    private static HermiteCurve3d ReadHermite(ref LegacyDatabaseReader reader)
    {
        var start = reader.ReadVector().AsPoint();
        var tangent = reader.ReadVector();
        _ = reader.ReadVector(); // The stored endpoint and derivative are redundant for power-basis evaluation.
        _ = reader.ReadVector();
        var quadratic = reader.ReadVector();
        var cubic = reader.ReadVector();
        var end = start.Along(tangent.Add(quadratic.Add(cubic)), 1);
        var endTangent = tangent.Add(quadratic.Scale(2).Add(cubic.Scale(3)));
        return new(start, tangent, end, endTangent);
    }

    private static ICurve3d ReadProjected(ref LegacyDatabaseReader reader, ulong version, int depth)
    {
        var point = reader.ReadVector().AsPoint();
        var axis = reader.ReadVector();
        var auxiliary = version > 34 ? reader.ReadVector() : new Vector3d(Undefined, Undefined, Undefined);
        var type = reader.ReadUInt64();
        reader.SkipLine();
        reader.SkipLine(); // ASCII association line before the nested object header.
        var source = ReadCurve(ref reader, version, depth + 1);
        return type switch
        {
            0 => new ProjectedCurve3d(source, PlaneProjection3d.StoredParallel(point, axis)),
            1 => ProjectedCurve3d.FromStoredProjection(source, PlaneProjection3d.Perspective(point, axis, auxiliary.AsPoint())),
            2 => ProjectedCurve3d.FromStoredProjection(source, PlaneProjection3d.Rotation(point, axis, auxiliary)),
            _ => source, // Unknown native projection codes evaluate the source unchanged.
        };
    }

    private static OffsetCurve3d ReadOffset(ref LegacyDatabaseReader reader, ulong version, int depth)
    {
        var normal = reader.ReadVector();
        var distance = reader.ReadDouble();
        reader.SkipLine();
        var domain = reader.ReadInterval();
        var reversed = reader.ReadFlag();
        reader.SkipLine();
        reader.SkipLine();
        var offset = new OffsetCurve3d(ReadCurve(ref reader, version, depth + 1), normal, distance, domain);
        return reversed ? offset.Reverse() : offset;
    }

    private static CompositeCurve3d ReadComposite(ref LegacyDatabaseReader reader, ulong version, int depth)
    {
        var count = reader.ReadUInt64();
        reader.SkipLine();
        var closed = reader.ReadFlag();
        reader.SkipLine();
        reader.EnsureAvailable(count, reader.IsAscii ? 3 : 32);
        var segments = new List<CompositeCurveSegment>();
        for (ulong i = 0; i < count; i++)
        {
            var transition = reader.ReadUInt64();
            reader.SkipLine();
            var sameSense = reader.ReadFlag();
            reader.SkipLine();
            _ = reader.ReadDouble(); // Incoming gap is redundant with the preceding segment's outgoing gap.
            reader.SkipLine();
            var gap = reader.ReadDouble();
            reader.SkipLine();
            var hasCurve = reader.ReadFlag();
            reader.SkipLine();
            reader.SkipLine();
            if (!hasCurve || transition > 13)
                throw reader.Invalid("A composite segment has no curve or has an invalid transition.");
            segments.Add(new(ReadCurve(ref reader, version, depth + 1), !sameSense, gap));
        }
        return new(System.Runtime.InteropServices.CollectionsMarshal.AsSpan(segments), closed);
    }

    private static CurveOnSurface ReadCurveOnSurface(ref LegacyDatabaseReader reader, ulong version, int depth)
    {
        var clip = reader.ReadDomain();
        var needsBreaks = reader.ReadFlag();
        reader.SkipLine();
        reader.SkipLine();
        var uv = ReadCurve(ref reader, version, depth + 1);
        reader.SkipLine();
        var (surface, _) = LegacySurfaceReader.ReadSurface(ref reader, version, depth + 1);
        if (!needsBreaks)
        {
            // Breaks are derived from the retained definitions and are recomputed by CurveOnSurface.
            var count = reader.ReadUInt64();
            reader.SkipLine();
            reader.EnsureAvailable(count, reader.IsAscii ? 1 : 8);
            for (ulong i = 0; i < count; i++)
                _ = reader.ReadDouble();
            if (count != 0)
                reader.SkipLine();
        }

        var parameters = uv switch
        {
            BSplineCurve spline => spline,
            HomogeneousBSplineCurve homogeneous when homogeneous.TryToBSplineCurve(out var spline) => spline,
            LineSegment3d segment => segment.ToBSplineCurve(),
            HermiteCurve3d hermite => hermite.ToBSplineCurve(),
            _ => throw new NotSupportedException("The UV curve cannot be represented as a Cartesian spline."),
        };
        return new(LegacySurfaceReader.RequireCartesianSpline(surface), parameters, clip,
            continueEndSpans: false, useStoredUv: true);
    }

    private static SurfaceTangentField3d ReadTangentField(ref LegacyDatabaseReader reader, ulong version, int depth)
    {
        var direction = reader.ReadUInt64();
        reader.SkipLine();
        var start = reader.ReadVector();
        var end = reader.ReadVector();
        return new(ReadCurveOnSurface(ref reader, version, depth), start, end, direction);
    }

    private static SurfaceIsoCurve3d ReadIsoCurve(ref LegacyDatabaseReader reader, ulong version, int depth)
    {
        var axis = reader.ReadUInt64() == 0 ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
        reader.SkipLine();
        var parameter = reader.ReadDouble();
        reader.SkipLine();
        // The archived "from left" flag selects the span starting at the knot.
        var side = reader.ReadFlag() ? SplineKnotSide.Right : SplineKnotSide.Left;
        reader.SkipLine();
        reader.SkipLine();
        var (surface, _) = LegacySurfaceReader.ReadSurface(ref reader, version, depth + 1);
        return new(LegacySurfaceReader.RequireCartesianSpline(surface), axis, parameter, side);
    }
}
