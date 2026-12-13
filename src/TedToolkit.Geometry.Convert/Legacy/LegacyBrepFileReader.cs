// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the standalone B-rep tables in topology/brep_data.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Convert;

/// <summary>Reads a standalone legacy B-rep database file into an immutable geometry snapshot.</summary>
public static partial class LegacyBrepFileReader
{
    private const ulong UndefinedReference = 123_456_789;
    private const ulong NoObject = 9_999_999;
    private const ulong NoUvCurve = 999_999;

    /// <summary>Reads the oriented topology and geometry of one body.</summary>
    /// <param name="data">The contents of the legacy B-rep file.</param>
    /// <param name="encoding">The ASCII encoding or binary byte order.</param>
    /// <returns>The rebuilt body, with the archived edge and face parameterizations.</returns>
    /// <remarks>Missing or inconsistent UV curves can be recovered using an exact lift or a fitted spline with
    /// a certified gap. The input is a standalone B-rep with versioned or headerless geometry records.
    /// Offset supports require an exact or certified spline chart.
    /// Procedural blends are certified against their stored spline form before they are attached to a face.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The encoding is invalid.</exception>
    /// <exception cref="InvalidDataException">A table, reference, or geometry record is malformed or truncated.</exception>
    /// <exception cref="NotSupportedException">The archive uses a geometry form that cannot be represented in a body.</exception>
    public static Brep Read(ReadOnlySpan<byte> data, LegacyDatabaseEncoding encoding)
    {
        var header = LegacyBrepFileHeader.Read(data, encoding);
        var reader = new LegacyDatabaseReader(data[header.BodyOffset..], encoding);
        try
        {
            return Build(ReadTables(ref reader, header.Version, out _), retainStoredTypedGeometry: header.Version == LegacyBrepFileHeader.CurrentVersion);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException)
        {
            throw new InvalidDataException($"Legacy B-rep geometry is invalid at byte {header.BodyOffset + reader.Position}.", error);
        }
    }

    // Standalone B-rep files never read the part table's interleaved attribute lists.
    internal static bool HasSupportedPartBodyAttributes(ulong version) => version is 31 or 32 or 42;

    internal static (Brep Body, Vector3d Color, ImmutableArray<(int Surface, int Attribute)> ColorIndices,
        ImmutableArray<(int Curve, int Attribute)> UvAttributeIndices, ImmutableArray<int> BodyAttributeIndices, int BytesRead)
        ReadPartBody(ReadOnlySpan<byte> data, ulong version, LegacyDatabaseEncoding encoding)
    {
        var attributed = HasSupportedPartBodyAttributes(version);
        var reader = new LegacyDatabaseReader(data, encoding, requireAsciiLineEnd: attributed);
        var colorIndices = attributed ? ImmutableArray.CreateBuilder<(int Surface, int Attribute)>() : null;
        var uvIndices = version == 32 && reader.IsAscii ? ImmutableArray.CreateBuilder<(int Curve, int Attribute)>() : null;
        try
        {
            var tables = ReadTables(ref reader, version, out var bodyAttributeIndices, partBody: true, colorIndices, uvIndices);
            return (Build(tables), tables.Color, colorIndices?.ToImmutable() ?? [], uvIndices?.ToImmutable() ?? [],
                bodyAttributeIndices, reader.Position);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException)
        {
            throw new InvalidDataException($"Legacy part body geometry is invalid at body byte {reader.Position}.", error);
        }
    }

    private sealed record Tables(Vector3d Color, double Tolerance, bool IsManifold, RegionRow[] Regions, ShellRow[] Shells,
        FaceUseRow[] FaceUses, FaceRow[] Faces, LoopRow[] Loops, EdgeUseRow[] EdgeUses, EdgeRow[] Edges, VertexRow[] Vertices,
        ICurve3d[] UvCurves, ICurve3d[] Curves, ISurface3d[] Surfaces);

    private readonly record struct RegionRow(ulong Count, ulong First, bool IsVoid);
    private readonly record struct ShellRow(ulong Kind, ulong First, ulong Count);
    private readonly record struct FaceUseRow(ulong Face, bool Same);
    private readonly record struct FaceRow(ulong Surface, ulong FirstLoop, ulong LoopCount, Bounds2d Domain, double Tolerance);
    private readonly record struct LoopRow(ulong Kind, ulong First, ulong Count);
    private readonly record struct EdgeUseRow(ulong Kind, ulong Entity, ulong Owner, bool Same, ulong Uv, long Next, long MateNext);
    private readonly record struct EdgeRow(double Tolerance, ulong Curve, ulong Start, ulong End, long Primary, ParameterInterval Interval);
    private readonly record struct VertexRow(double Tolerance, Point3d Point);
    private delegate T ReadRow<T>(ref LegacyDatabaseReader reader, ulong version);

    private static Tables ReadTables(ref LegacyDatabaseReader reader, ulong version, out ImmutableArray<int> bodyAttributeIndices,
        bool partBody = false, ImmutableArray<(int Surface, int Attribute)>.Builder? colorIndices = null,
        ImmutableArray<(int Curve, int Attribute)>.Builder? uvIndices = null)
    {
        bodyAttributeIndices = [];
        var attributeLists = colorIndices is null ? 0 : 1;
        Vector3d color = default;
        if (attributeLists != 0)
        {
            if (reader.IsAscii && !reader.ReadRequiredAsciiLine().SequenceEqual("//Brep Starts"u8))
                throw reader.Invalid("The attached B-rep heading is missing.");
            if (version == 32)
                bodyAttributeIndices = ReadIndexedPartAttributes(ref reader);
            else
                RequireEmptyPartAttributeList(ref reader);
        }
        else
        {
            reader.SkipLine(); // B-rep label.
            color = reader.ReadVector();
        }
        var tolerance = version <= 43 ? reader.ReadDouble() : 0;
        reader.SkipLine();
        var manifold = reader.ReadFlag();
        reader.SkipLine();
        var hasComposites = reader.ReadFlag();
        reader.SkipLine();

        var regionCount = ReadCount(ref reader, hasHeading: true);
        var startRegion = reader.ReadUInt64();
        if (partBody && (hasComposites || startRegion != 0))
            throw new NotSupportedException("The legacy part body requires a zero starting region and no composite topology.");
        reader.SkipLine();
        reader.SkipLine(); // Region columns.
        var regions = ReadTable(ref reader, version, regionCount, ReadRegion, hasTopologyPrefix: true, attributeLists);
        var shells = ReadSection(ref reader, version, 3, ReadShell, attributeLists: attributeLists);
        SkipComposites(ref reader, partBody);
        var faceUses = ReadSection(ref reader, version, 1, ReadFaceUse, attributeLists: attributeLists);
        var faces = ReadSection(ref reader, version, 2, ReadFace, attributeLists: attributeLists);
        var loops = ReadSection(ref reader, version, 2, ReadLoop, attributeLists: 3 * attributeLists);
        SkipComposites(ref reader, partBody);
        var edgeUses = ReadSection(ref reader, version, 4, ReadEdgeUse, attributeLists: 2 * attributeLists);
        var edges = ReadSection(ref reader, version, 1, ReadEdge, attributeLists: attributeLists);
        var vertices = ReadSection(ref reader, version, 1, ReadVertex, attributeLists: attributeLists);
        var attributedAnalyticBody = attributeLists != 0 && version == 42;
        var spatialType = attributedAnalyticBody ? LegacyGeometryFormat.LineType : LegacyGeometryFormat.SplineType;
        var surfaceType = attributedAnalyticBody ? LegacyGeometryFormat.PlaneType : LegacyGeometryFormat.SplineSurfaceType;
        long? alternateSurfaceType = attributeLists != 0 ? version switch
        {
            32 => LegacyGeometryFormat.OffsetSurfaceType,
            42 => LegacyGeometryFormat.CylinderType,
            _ => null,
        } : null;
        var uvCurves = ReadSection(ref reader, version, 0, ReadUvCurve, hasTopologyPrefix: false, attributeLists,
            requiredType: attributeLists != 0 ? LegacyGeometryFormat.SplineType : null,
            attributeIndices: uvIndices, alternateType: attributedAnalyticBody ? LegacyGeometryFormat.LineType : null);
        var attributedCompositeWire = attributeLists != 0 && reader.IsAscii && version == 32 &&
            regions is [{ IsVoid: true }] && faces.Length == 0 && loops.Length == 0 &&
            edges is [{ Curve: 0 }] && edgeUses is [{ Kind: 2, Entity: 0 }];
        ReadRow<ICurve3d> readSpatial = attributedCompositeWire ? ReadAttributedWireCurve : ReadSpatialCurve;
        var curves = ReadSection(ref reader, version, 0, readSpatial, hasTopologyPrefix: false, attributeLists,
            requiredType: attributeLists != 0 ? spatialType : null,
            alternateType: attributedCompositeWire ? LegacyGeometryFormat.CompositeType :
                attributedAnalyticBody ? LegacyGeometryFormat.CircleType : null);
        if (attributedCompositeWire && curves.Length != 1 && curves.Any(curve => curve is CompositeCurve3d))
            throw new NotSupportedException("An attached legacy composite wire requires a single stored spatial curve.");
        var surfaces = ReadSection(ref reader, version, 0, ReadSurface, hasTopologyPrefix: false, attributeLists,
            requiredType: attributeLists != 0 ? surfaceType : null, attributeIndices: colorIndices,
            alternateType: alternateSurfaceType);
        return new(color, tolerance, manifold, regions, shells, faceUses, faces, loops, edgeUses, edges, vertices, uvCurves, curves, surfaces);
    }

    private static T[] ReadSection<T>(ref LegacyDatabaseReader reader, ulong version, int commentLines, ReadRow<T> read,
        bool hasTopologyPrefix = true, int attributeLists = 0, long? requiredType = null,
        ImmutableArray<(int Row, int Attribute)>.Builder? attributeIndices = null, long? alternateType = null)
    {
        var count = ReadCount(ref reader, hasHeading: true);
        for (var i = 0; i < commentLines; i++)
            reader.SkipLine();
        return ReadTable(ref reader, version, count, read, hasTopologyPrefix, attributeLists, requiredType, attributeIndices, alternateType);
    }

    private static T[] ReadTable<T>(ref LegacyDatabaseReader reader, ulong version, int count, ReadRow<T> read,
        bool hasTopologyPrefix, int attributeLists, long? requiredType = null,
        ImmutableArray<(int Row, int Attribute)>.Builder? attributeIndices = null, long? alternateType = null)
    {
        var rows = new T[count];
        for (var i = 0; i < rows.Length; i++)
        {
            if (reader.IsAscii)
            {
                _ = reader.ReadUInt64(); // Display row number.
                if (!hasTopologyPrefix)
                    reader.SkipLine();
            }
            if (hasTopologyPrefix)
                ReadTopologyFields(ref reader, version);
            if (requiredType is { } type)
            {
                var header = reader;
                var stored = header.ReadObjectType();
                if (stored != type && stored != alternateType)
                    throw new NotSupportedException("The attributed legacy part body stores an unsupported geometry type.");
            }
            rows[i] = read(ref reader, version);
            if (hasTopologyPrefix)
                reader.SkipLine();
            for (var j = 0; j < attributeLists; j++)
            {
                var index = ReadPartAttributeIndex(ref reader, allowIndex: attributeIndices is not null);
                if (index.HasValue)
                    attributeIndices!.Add((i, index.Value));
            }
        }
        return rows;
    }

    internal static void RequireEmptyPartAttributeList(ref LegacyDatabaseReader reader) =>
        _ = ReadPartAttributeIndex(ref reader, allowIndex: false);

    private static int? ReadPartAttributeIndex(ref LegacyDatabaseReader reader, bool allowIndex)
    {
        if (!reader.IsAscii)
            return ReadPartAttributeFields(ref reader, allowIndex);
        var line = reader.ReadRequiredAsciiLine();
        var fields = new LegacyDatabaseReader(line, LegacyDatabaseEncoding.Ascii);
        var index = ReadPartAttributeFields(ref fields, allowIndex);
        if (!LegacyPartFileReader.IsAsciiWhitespace(line[fields.Position..]))
            throw reader.Invalid("An attached attribute index line is invalid.");
        return index;
    }

    private const ulong MaximumIndexedAttributes = 1 << 20;

    internal static ImmutableArray<int> ReadIndexedPartAttributes(ref LegacyDatabaseReader reader)
    {
        if (!reader.IsAscii)
            return ReadBodyAttributeFields(ref reader, sizeof(ulong));

        var line = reader.ReadRequiredAsciiLine();
        var fields = new LegacyDatabaseReader(line, LegacyDatabaseEncoding.Ascii);
        var indices = ReadBodyAttributeFields(ref fields, 1);
        if (!LegacyPartFileReader.IsAsciiWhitespace(line[fields.Position..]))
            throw reader.Invalid("An attached body attribute index line is invalid.");
        return indices;
    }

    private static ImmutableArray<int> ReadBodyAttributeFields(ref LegacyDatabaseReader reader, int bytesPerIndex)
    {
        var count = reader.ReadUInt64();
        if (count > MaximumIndexedAttributes)
            throw reader.Invalid("The attached body attribute index count exceeds the native limit.");
        reader.EnsureAvailable(count, bytesPerIndex);

        var indices = ImmutableArray.CreateBuilder<int>((int)count);
        for (var i = 0; i < (int)count; i++)
            indices.Add(ReadPartAttributeIndexValue(ref reader));
        return indices.MoveToImmutable();
    }

    private static int? ReadPartAttributeFields(ref LegacyDatabaseReader reader, bool allowIndex)
    {
        var count = reader.ReadUInt64();
        if (count > MaximumIndexedAttributes)
            throw reader.Invalid("The attached attribute index count exceeds the native limit.");
        if (count == 0)
            return null;
        if (!allowIndex || count != 1)
            throw new NotSupportedException("The attached legacy B-rep contains unsupported attribute references.");

        return ReadPartAttributeIndexValue(ref reader);
    }

    private static int ReadPartAttributeIndexValue(ref LegacyDatabaseReader reader)
    {
        var index = reader.ReadUInt64();
        if (index > MaximumIndexedAttributes)
            throw reader.Invalid("An attached attribute index exceeds the native limit.");
        return (int)index;
    }

    private static int ReadCount(ref LegacyDatabaseReader reader, bool hasHeading = false)
    {
        if (hasHeading)
        {
            reader.SkipLine(); // Blank line.
            reader.SkipLine(); // Table name.
        }
        var count = reader.ReadUInt64();
        if (hasHeading)
            reader.SkipLine();
        if (count > (ulong)Array.MaxLength)
            throw reader.Invalid("The B-rep table count is too large.");
        reader.EnsureAvailable(count, reader.IsAscii ? 1 : sizeof(ulong));
        return (int)count;
    }

    private static void ReadTopologyFields(ref LegacyDatabaseReader reader, ulong version)
    {
        if (version <= 31)
            return;
        _ = reader.ReadUInt64(); // Persistent flags.
        _ = reader.ReadUInt64(); // User index 1.
        _ = reader.ReadUInt64(); // User index 2.
    }

    private static void SkipComposites(ref LegacyDatabaseReader reader, bool partBody)
    {
        var count = ReadCount(ref reader, hasHeading: true);
        if (partBody && count != 0)
            throw new NotSupportedException("The legacy part body contains composite topology.");
        if (count != 0)
            reader.SkipLine(); // Composite columns.
        for (var i = 0; i < count; i++)
        {
            if (reader.IsAscii)
                _ = reader.ReadUInt64();
            var members = ReadCount(ref reader);
            for (var j = 0; j < members; j++)
                _ = reader.ReadUInt64();
            reader.SkipLine();
        }
    }

    private static RegionRow ReadRegion(ref LegacyDatabaseReader reader, ulong version) =>
        new(reader.ReadUInt64(), reader.ReadUInt64(), reader.ReadFlag());

    private static ShellRow ReadShell(ref LegacyDatabaseReader reader, ulong version)
    {
        var kind = reader.ReadUInt64();
        if (kind is 1 or 2)
            return new(kind, reader.ReadUInt64(), 1);
        if (kind != 0)
            throw reader.Invalid("The shell type is unknown.");
        if (reader.IsAscii)
            _ = reader.ReadFlag();
        var count = reader.ReadUInt64();
        var first = reader.ReadUInt64();
        if (!reader.IsAscii)
            _ = reader.ReadFlag();
        return new(kind, first, count);
    }

    private static FaceUseRow ReadFaceUse(ref LegacyDatabaseReader reader, ulong version) =>
        new(reader.ReadUInt64(), reader.ReadFlag());

    private static FaceRow ReadFace(ref LegacyDatabaseReader reader, ulong version)
    {
        var domain = reader.IsAscii ? default : ReadFaceDomain(ref reader);
        var tolerance = reader.ReadDouble();
        var surface = reader.ReadUInt64();
        var firstLoop = reader.ReadUInt64();
        var count = reader.ReadUInt64();
        _ = reader.ReadFlag(); // Rectangular-trim flag.
        if (reader.IsAscii)
        {
            reader.SkipLine();
            domain = ReadFaceDomain(ref reader);
        }
        return new(surface, firstLoop, count, domain, tolerance);
    }

    private static Bounds2d ReadFaceDomain(ref LegacyDatabaseReader reader)
    {
        var u0 = reader.ReadDouble();
        var u1 = reader.ReadDouble();
        var v0 = reader.ReadDouble();
        var v1 = reader.ReadDouble();
        return new(u0, v0, u1, v1);
    }

    private static LoopRow ReadLoop(ref LegacyDatabaseReader reader, ulong version)
    {
        var kind = reader.ReadUInt64();
        if (kind == 1)
            return new(kind, reader.ReadUInt64(), 1);
        if (kind != 0)
            throw reader.Invalid("The loop type is unknown.");
        var count = reader.ReadUInt64();
        return new(kind, reader.ReadUInt64(), count);
    }

    private static EdgeUseRow ReadEdgeUse(ref LegacyDatabaseReader reader, ulong version)
    {
        ReadTopologyFields(ref reader, version); // The mate stores the same topology metadata.
        var kind = reader.ReadUInt64();
        if (kind > 3)
            throw reader.Invalid("The edge-use type is unknown.");
        var entity = reader.ReadUInt64();
        var owner = reader.ReadUInt64();
        var same = reader.ReadFlag();
        var uv = reader.ReadUInt64();
        return new(kind, entity, owner, same, uv, kind == 0 ? reader.ReadInt64() : 0, kind == 0 ? reader.ReadInt64() : 0);
    }

    private static EdgeRow ReadEdge(ref LegacyDatabaseReader reader, ulong version)
    {
        var tolerance = reader.ReadDouble();
        var curve = reader.ReadUInt64();
        var start = reader.ReadUInt64();
        var end = reader.ReadUInt64();
        var primary = reader.ReadInt64();
        var min = reader.ReadDouble();
        var max = reader.ReadDouble();
        if (!(max > min && double.IsFinite(max - min)))
            throw reader.Invalid("An edge interval is invalid.");
        var interval = new ParameterInterval(min, max);
        return new(tolerance, curve, start, end, primary, interval);
    }

    private static VertexRow ReadVertex(ref LegacyDatabaseReader reader, ulong version) =>
        new(reader.ReadDouble(), new(reader.ReadDouble(), reader.ReadDouble(), reader.ReadDouble()));

    private static ICurve3d ReadUvCurve(ref LegacyDatabaseReader reader, ulong version) => ReadCurve(ref reader, version, 2);
    private static ICurve3d ReadSpatialCurve(ref LegacyDatabaseReader reader, ulong version) => ReadCurve(ref reader, version, 3);
    private static ICurve3d ReadAttributedWireCurve(ref LegacyDatabaseReader reader, ulong version) =>
        LegacyCurveReader.ReadOldBrepCurve(ref reader, version, 3, requireEmptySegmentAttributes: true);

    private static ICurve3d ReadCurve(ref LegacyDatabaseReader reader, ulong version, int dimension)
    {
        if (version <= 32)
            return LegacyCurveReader.ReadOldBrepCurve(ref reader, version, dimension);
        var curve = LegacyCurveReader.ReadCurve(ref reader, version, 0, out var stored);
        if (stored != dimension)
            throw reader.Invalid("The curve dimension disagrees with its B-rep table.");
        return curve;
    }

    private static ISurface3d ReadSurface(ref LegacyDatabaseReader reader, ulong version) =>
        LegacySurfaceReader.ReadBrepSurface(ref reader, version);
}
