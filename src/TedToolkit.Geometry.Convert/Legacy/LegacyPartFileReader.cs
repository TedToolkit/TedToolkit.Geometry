// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the part summary and standalone geometry sections in topology/part_file.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Convert;

/// <summary>Represents the standalone geometry, ordered Boolean tree nodes, and attached bodies in a legacy part.</summary>
/// <param name="Version">The database version, or 30 when the summary does not encode a version.</param>
/// <param name="HealerVersion">The healer version, or zero when the summary does not encode one.</param>
/// <param name="Curves">The spatial curves in file order, in their stored parameterizations.</param>
/// <param name="Surfaces">The surfaces and their original natural parameter rectangles in file order.</param>
/// <param name="BooleanTreeNodes">The signed authored tree node values, in file order.</param>
public sealed record LegacyPartGeometry(ulong Version, ulong HealerVersion, ImmutableArray<ICurve3d> Curves,
    ImmutableArray<(ISurface3d Surface, Bounds2d Domain)> Surfaces, ImmutableArray<long> BooleanTreeNodes)
{
    /// <summary>Gets the body of a supported single-body part, or null for a part with zero or multiple bodies.</summary>
    public LegacyPartBrep? Body { get; init; }

    /// <summary>Gets the attached bodies in file order, or an empty array for a part without bodies.</summary>
    public ImmutableArray<LegacyPartBrep> Bodies => Body is { } body ? [body] : MultipartBodies;

    /// <summary>Gets the standalone curve assets of an ASCII part in file order.</summary>
    /// <value>The same curves as <see cref="Curves"/>, with their original dimension, payload and supported attribute references.
    /// The array is empty for binary parts and parts without standalone curves.</value>
    public ImmutableArray<LegacyPartCurveAsset> CurveAssets { get; internal init; } = [];

    /// <summary>Gets the standalone surface assets of an ASCII part in file order.</summary>
    /// <value>The same surfaces and domains as <see cref="Surfaces"/>, with their original payloads.
    /// The array is empty for binary parts and parts without standalone surfaces.</value>
    public ImmutableArray<LegacyPartSurfaceAsset> SurfaceAssets { get; internal init; } = [];

    /// <summary>Gets the immutable original attribute footer for a supported attributed part.</summary>
    /// <value>The encoded count and attribute records, with the divider in ASCII, or an empty array if no footer is retained.</value>
    public ImmutableArray<byte> AttributeTablePayload { get; internal init; } = [];

    internal ImmutableArray<LegacyPartBrep> MultipartBodies { get; init; } = [];
}

/// <summary>Represents a standalone curve and its retained ASCII part data.</summary>
/// <param name="Curve">The decoded kernel curve in its authored parameterization.</param>
/// <param name="Payload">The original ASCII curve record from its type header through its attribute index line.</param>
/// <param name="Attributes">The resolved attributes in serialized reference order, including repeated references.</param>
public sealed record LegacyPartCurveAsset(ICurve3d Curve, ImmutableArray<byte> Payload,
    ImmutableArray<LegacyPartCurveAttribute> Attributes)
{
    /// <summary>Gets the native dimension of the stored curve record.</summary>
    /// <value>The declared dimension of a typed record, or 3 for a supported version-32 spatial spline.</value>
    public int Dimension { get; internal init; } = 3;
}

/// <summary>Represents a standalone surface and its retained ASCII part data.</summary>
/// <param name="Surface">The decoded kernel surface in its authored parameterization.</param>
/// <param name="Domain">The original natural UV rectangle.</param>
/// <param name="Payload">The original ASCII record from its type header through its empty attribute index line.</param>
public sealed record LegacyPartSurfaceAsset(ISurface3d Surface, Bounds2d Domain, ImmutableArray<byte> Payload);

/// <summary>Represents an attribute referenced by one standalone curve asset.</summary>
/// <param name="AttributeIndex">The zero-based index in the part's original attribute footer.</param>
/// <param name="Id">The authored numeric attribute identifier.</param>
/// <param name="Behavior">The authored copy behavior code, zero in the supported subset.</param>
/// <param name="Integers">The signed integer fields in their original order.</param>
/// <param name="Reals">The real fields in their original order.</param>
/// <param name="Characters">The original character bytes, in file order.</param>
public readonly record struct LegacyPartCurveAttribute(int AttributeIndex, ulong Id, long Behavior,
    ImmutableArray<long> Integers, ImmutableArray<double> Reals, ImmutableArray<byte> Characters);

/// <summary>Represents a decoded attached body and its original body data.</summary>
/// <param name="Geometry">The snapshot reconstructed by the legacy B-rep reader.</param>
/// <param name="Color">The original directly encoded red, green and blue values, or zero when the body encodes no direct color.</param>
/// <param name="Payload">The immutable original headerless payload in the part's database encoding.</param>
public sealed record LegacyPartBrep(Brep Geometry, Vector3d Color, ImmutableArray<byte> Payload)
{
    /// <summary>Gets the ASCII or binary byte order of <see cref="Payload"/>. The default is ASCII.</summary>
    public LegacyDatabaseEncoding Encoding { get; init; } = LegacyDatabaseEncoding.Ascii;

    /// <summary>Gets whether the body payload contains an RGB triple of its own, as in version 30.</summary>
    public bool HasEmbeddedColor { get; internal init; } = true;

    /// <summary>Gets the resolved color references in original surface-table order.</summary>
    public ImmutableArray<LegacyPartSurfaceColor> SurfaceColors { get; internal init; } = [];

    /// <summary>Gets the attributes named by this body's original index list, including repeated references.</summary>
    /// <value>The resolved entries in serialized reference order, or an empty array if the body has none.</value>
    public ImmutableArray<LegacyPartBodyAttribute> BodyAttributes { get; internal init; } = [];

    /// <summary>Gets the resolved non-color attributes of the original UV curve and surface rows.</summary>
    /// <value>UV curve rows followed by surface rows, each in original table order.</value>
    public ImmutableArray<LegacyPartGeometryAttribute> GeometryAttributes { get; internal init; } = [];
}

/// <summary>Represents one authored color reference on a legacy body surface record.</summary>
/// <param name="SurfaceIndex">The zero-based row of the surface in this body's original surface table.</param>
/// <param name="AttributeIndex">The zero-based index in the part's original attribute footer.</param>
/// <param name="Color">The stored red, green and blue values, in that order.</param>
public readonly record struct LegacyPartSurfaceColor(int SurfaceIndex, int AttributeIndex, Vector3d Color);

/// <summary>Represents the value of a legacy attribute on an attached body or one of its geometry rows.</summary>
/// <param name="AttributeIndex">The zero-based index in the part's original attribute footer.</param>
/// <param name="Id">The authored numeric attribute identifier.</param>
/// <param name="Behavior">The authored copy behavior code, zero in the supported subset.</param>
/// <param name="Integers">The signed integer fields in their original order.</param>
/// <param name="Reals">The real fields in their original order. A color stores red, green, and blue.</param>
/// <param name="Characters">The original character bytes, including leading spaces.</param>
public readonly record struct LegacyPartBodyAttribute(int AttributeIndex, ulong Id, long Behavior,
    ImmutableArray<long> Integers, ImmutableArray<double> Reals, ImmutableArray<byte> Characters);

/// <summary>Identifies the original geometry table that owns an attached part attribute.</summary>
public enum LegacyPartGeometryOwner
{
    /// <summary>The body's UV curve table.</summary>
    UvCurve,

    /// <summary>The body's surface table.</summary>
    Surface,
}

/// <summary>Represents a copy attribute on one stored geometry row in an attached body.</summary>
/// <param name="Owner">The original table.</param>
/// <param name="RowIndex">The zero-based row within that table.</param>
/// <param name="Attribute">The resolved attribute at its original footer index.</param>
public readonly record struct LegacyPartGeometryAttribute(LegacyPartGeometryOwner Owner, int RowIndex,
    LegacyPartBodyAttribute Attribute);

/// <summary>Reads the ASCII or binary envelope of a legacy part database.</summary>
public static class LegacyPartFileReader
{
    private const ulong VersionBase = 1_000_000;
    private const ulong MaximumItems = 1_000_000;
    private const ulong MaximumBreps = 100_000;
    private const int MinimumGeometryBytes = 16;
    private const int MinimumBrepBytes = 128;
    private const int MaximumSummaryLineBytes = 256;

    /// <summary>Reads curves, surfaces, signed Boolean tree nodes, and supported bodies from one ASCII part file.</summary>
    /// <param name="data">The contents of the ASCII part, starting at its output summary.</param>
    /// <returns>The complete independent result in file order.</returns>
    /// <remarks>The modern layouts for standalone curves and surfaces use versions 33 through 42. Standalone curves
    /// retain their original records and dimensions. All supported versions can carry signed tree nodes.
    /// Version-30 noncomposite bodies retain their original payload and color.
    /// Versions 31 and 32 support noncomposite spline bodies, and version 32 also supports offset surfaces
    /// with a legacy spline basis. Version-32 ASCII permits a single exterior composite wire whose segments
    /// carry no attributes. Version 42 supports noncomposite bodies with spline or line UV curves,
    /// line or circle carrier curves, and planar or cylindrical surfaces. These bodies may carry one copy-color
    /// attribute per stored surface and retain the original body and attribute footer payloads.
    /// Version-32 ASCII bodies also retain supported copy attributes referenced by their body index lists. Supported body
    /// declarations are color 100, empty generic 9511, generic 9515 with one signed integer, and generic 9506
    /// with one integer and eight character bytes. A color slot can also be referenced by surfaces. Version-32 ASCII bodies
    /// can retain one 9506 boundary marker per UV curve or one 9506 face marker per surface. Version-32 ASCII parts with
    /// standalone curves may instead contain spatial splines with the same direct declarations and signed integer attribute 9503.
    /// This standalone curve layout applies to parts with no surfaces or attached bodies.</remarks>
    /// <exception cref="InvalidDataException">A summary, count, geometry record, or required line is invalid or truncated.</exception>
    /// <exception cref="NotSupportedException">The part uses a version, geometry, B-rep model, or attribute outside this subset.</exception>
    public static LegacyPartGeometry ReadAscii(ReadOnlySpan<byte> data) => Read(data, LegacyDatabaseEncoding.Ascii);

    /// <summary>Reads curves, surfaces, signed Boolean tree nodes, and supported bodies from one binary part file.</summary>
    /// <param name="data">The complete contents of the binary part, starting at its four count words.</param>
    /// <param name="encoding">The file's little- or big-endian binary byte order.</param>
    /// <returns>The complete independent result in file order.</returns>
    /// <remarks>Standalone curves and surfaces require versions 33 through 42. Supported versions can carry signed tree nodes.
    /// Version-30 noncomposite bodies retain their geometry, original payload, and direct color.
    /// Versions 31, 32, and 42 support the spline and analytic attached bodies and surface colors described in <see cref="ReadAscii"/>.
    /// Version 32 also retains the direct body attributes described in <see cref="ReadAscii"/>. Counts, indices,
    /// signed integers, and color values occupy eight bytes each. Character bytes are retained in file order.</remarks>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="encoding"/> is not a supported binary byte order.</exception>
    /// <exception cref="InvalidDataException">A count or geometry record is invalid, the data ends early, or bytes follow the last section.</exception>
    /// <exception cref="NotSupportedException">The part uses a version, geometry, B-rep model, or attribute outside this subset.</exception>
    public static LegacyPartGeometry ReadBinary(ReadOnlySpan<byte> data, LegacyDatabaseEncoding encoding)
    {
        if (encoding is not (LegacyDatabaseEncoding.BinaryLittleEndian or LegacyDatabaseEncoding.BinaryBigEndian))
            throw new ArgumentOutOfRangeException(nameof(encoding));
        return Read(data, encoding);
    }

    private static LegacyPartGeometry Read(ReadOnlySpan<byte> data, LegacyDatabaseEncoding encoding)
    {
        var ascii = encoding == LegacyDatabaseEncoding.Ascii;
        var (curveCount, surfaceCount, nodeCount, bodyCount) = ReadSummary(ref data, encoding);

        var version = DecodeVersion(ref curveCount, 30);
        var healerVersion = DecodeVersion(ref surfaceCount, 0);
        if (nodeCount > MaximumItems || bodyCount > MaximumBreps)
            throw new InvalidDataException("The part summary exceeds a native item limit.");
        var legacyCurveAssets = ascii && version == 32 && curveCount != 0 && surfaceCount == 0 && bodyCount == 0;
        if (version < 30 || version > LegacyBrepFileHeader.CurrentVersion ||
            version <= 32 && !legacyCurveAssets && (curveCount != 0 || surfaceCount != 0))
            throw new NotSupportedException($"The {(ascii ? "ASCII" : "binary")} part geometry is unsupported at version {version}.");
        var attributedBodies = bodyCount != 0 && LegacyBrepFileReader.HasSupportedPartBodyAttributes(version);
        if (bodyCount != 0 && version != 30 && !attributedBodies)
            throw new NotSupportedException($"This {(ascii ? "ASCII" : "binary")} part reader does not support the declared B-rep models.");

        var curves = ImmutableArray.CreateBuilder<ICurve3d>();
        var curveAssets = ascii && curveCount != 0 ? ImmutableArray.CreateBuilder<LegacyPartCurveAsset>() : null;
        var curveIndices = legacyCurveAssets ? new List<ImmutableArray<int>>() : null;
        RequireAvailable(curveCount, data, MinimumGeometryBytes);
        for (var index = 0UL; index < curveCount; index++)
        {
            if (curveAssets is not null && curveIndices is not null)
            {
                var (asset, indices) = ReadAsciiCurveAsset(ref data, version);
                curveAssets.Add(asset);
                curveIndices.Add(indices);
                curves.Add(asset.Curve);
                continue;
            }

            if (ascii)
                SkipObjectPrefix(ref data);
            var start = data;
            var (curve, dimension, consumed) = LegacyCurveReader.ReadWithDimension(data, version, encoding);
            data = data[consumed..];
            ReadUnattributedObject(ref data, encoding);
            curves.Add(curve);
            curveAssets?.Add(new(curve, [.. start[..(start.Length - data.Length)]], []) { Dimension = dimension });
        }

        var surfaces = ImmutableArray.CreateBuilder<(ISurface3d Surface, Bounds2d Domain)>();
        var surfaceAssets = ascii && surfaceCount != 0 ? ImmutableArray.CreateBuilder<LegacyPartSurfaceAsset>() : null;
        RequireAvailable(surfaceCount, data, MinimumGeometryBytes);
        for (var index = 0UL; index < surfaceCount; index++)
        {
            if (ascii)
                SkipObjectPrefix(ref data);
            var start = data;
            var (surface, domain, consumed) = LegacySurfaceReader.Read(data, version, encoding);
            data = data[consumed..];
            ReadUnattributedObject(ref data, encoding);
            surfaces.Add((surface, domain));
            surfaceAssets?.Add(new(surface, domain, [.. start[..(start.Length - data.Length)]]));
        }

        var nodes = ImmutableArray.CreateBuilder<long>();
        if (ascii)
        {
            _ = ReadLine(ref data);
            _ = ReadLine(ref data);
            RequireAvailable(nodeCount, data, 1);
            for (var index = 0UL; index < nodeCount; index++)
                nodes.Add(new LegacyDatabaseReader(ReadLine(ref data), encoding).ReadInt64());
            _ = ReadLine(ref data);
            _ = ReadLine(ref data);
        }
        else
        {
            RequireAvailable(nodeCount, data, sizeof(long));
            var reader = new LegacyDatabaseReader(data, encoding);
            for (var index = 0UL; index < nodeCount; index++)
                nodes.Add(reader.ReadInt64());
            data = data[reader.Position..];
        }

        var bodies = ImmutableArray.CreateBuilder<LegacyPartBrep>();
        var surfaceIndices = attributedBodies ? new List<ImmutableArray<(int Surface, int Attribute)>>() : null;
        var bodyIndices = version == 32 && attributedBodies ? new List<ImmutableArray<int>>() : null;
        var uvIndices = ascii && bodyIndices is not null ? new List<ImmutableArray<(int Curve, int Attribute)>>() : null;
        RequireAvailable(bodyCount, data, MinimumBrepBytes);
        for (var index = 0UL; index < bodyCount; index++)
        {
            if (ascii)
            {
                if (attributedBodies)
                    ReadAttributedBodyPrefix(ref data);
                else
                {
                    _ = ReadLine(ref data);
                    _ = ReadLine(ref data);
                    _ = ReadLine(ref data);
                }
            }
            var (geometry, color, surfaceAttributes, uvCurves, attributes, consumed) =
                LegacyBrepFileReader.ReadPartBody(data, version, encoding);
            bodies.Add(new(geometry, color, [.. data[..consumed]]) { Encoding = encoding, HasEmbeddedColor = !attributedBodies });
            surfaceIndices?.Add(surfaceAttributes);
            uvIndices?.Add(uvCurves);
            bodyIndices?.Add(attributes);
            data = data[consumed..];
        }

        ImmutableArray<byte> footerPayload = [];
        if (surfaceIndices is not null)
        {
            var start = data;
            if (bodyIndices is not null && (bodyIndices.Any(static indices => !indices.IsEmpty) ||
                uvIndices is not null && (uvIndices.Any(static indices => !indices.IsEmpty) ||
                    surfaceIndices.Any(static indices => !indices.IsEmpty))))
                ReadAndResolveBodyAttributes(ref data, encoding, bodies, bodyIndices, surfaceIndices, uvIndices);
            else
            {
                var colors = ascii ? ReadAsciiSurfaceColorTable(ref data) : ReadBinarySurfaceColorTable(ref data, encoding);
                ResolveSurfaceColors(bodies, surfaceIndices, colors);
            }
            footerPayload = [.. start[..(start.Length - data.Length)]];
        }
        else if (curveAssets is not null && curveIndices is not null)
        {
            var start = data;
            ReadAndResolveCurveAttributes(ref data, curveAssets, curveIndices);
            footerPayload = [.. start[..(start.Length - data.Length)]];
        }
        else if (version > 30)
        {
            if (ascii)
                _ = ReadLine(ref data);
            ReadUnattributedObject(ref data, encoding);
        }

        if (!ascii && !data.IsEmpty)
            throw new InvalidDataException("Unexpected bytes follow the last binary part section.");
        foreach (var remaining in data)
            if (!IsSpace(remaining))
                throw new InvalidDataException("Unexpected data follows the last ASCII part section.");

        return new(version, healerVersion, curves.ToImmutable(), surfaces.ToImmutable(), nodes.ToImmutable())
        {
            Body = bodies.Count == 1 ? bodies[0] : null,
            MultipartBodies = bodies.Count > 1 ? bodies.ToImmutable() : [],
            AttributeTablePayload = footerPayload,
            CurveAssets = curveAssets?.ToImmutable() ?? [],
            SurfaceAssets = surfaceAssets?.ToImmutable() ?? [],
        };
    }

    private static (LegacyPartCurveAsset Asset, ImmutableArray<int> Indices) ReadAsciiCurveAsset(
        ref ReadOnlySpan<byte> data, ulong version)
    {
        var separator = ReadRequiredLine(ref data);
        var heading = ReadRequiredLine(ref data);
        if (!IsAsciiWhitespace(separator) || !heading.StartsWith("[Curve #"u8) || heading.IndexOf((byte)']') < 8)
            throw new InvalidDataException("A version-32 standalone curve heading is invalid.");

        var reader = new LegacyDatabaseReader(data, LegacyDatabaseEncoding.Ascii, requireAsciiLineEnd: true);
        var curve = LegacyCurveReader.ReadOldPartSpline(ref reader, version);
        var indices = LegacyBrepFileReader.ReadIndexedPartAttributes(ref reader);
        var asset = new LegacyPartCurveAsset(curve, [.. data[..reader.Position]], []);
        data = data[reader.Position..];
        return (asset, indices);
    }

    private static void ReadAttributedBodyPrefix(ref ReadOnlySpan<byte> data)
    {
        var first = ReadRequiredLine(ref data);
        var second = ReadRequiredLine(ref data);
        var heading = ReadRequiredLine(ref data);
        if (!IsAsciiWhitespace(first) || !IsAsciiWhitespace(second) || !heading.StartsWith("[Brep #"u8) ||
            heading.IndexOf((byte)']') < 7)
            throw new InvalidDataException("The attached legacy B-rep separator or heading is invalid.");
    }

    private static Vector3d[] ReadAsciiSurfaceColorTable(ref ReadOnlySpan<byte> data)
    {
        var colors = ReadAsciiAttributeSlots(ref data);
        for (var i = 0; i < colors.Length; i++)
        {
            RequireCopyColor(ReadAsciiAttributeDeclaration(ref data));
            colors[i] = ReadAsciiAttributeColor(ref data);
        }
        return colors;
    }

    private static Vector3d[] ReadAsciiAttributeSlots(ref ReadOnlySpan<byte> data)
    {
        const int minimumAttributeBytes = 12;
        _ = ReadRequiredLine(ref data);
        var count = ReadCount(ReadRequiredLine(ref data));
        return AllocateSurfaceColors(count, data, minimumAttributeBytes);
    }

    private static (ulong Id, long Behavior, ulong Longs, ulong Doubles, ulong Characters)
        ReadAsciiAttributeDeclaration(ref ReadOnlySpan<byte> data)
    {
        var separator = ReadRequiredLine(ref data);
        var heading = ReadRequiredLine(ref data);
        if (!IsAsciiWhitespace(separator) || !heading.StartsWith("Attribute #"u8))
            throw new InvalidDataException("A legacy part attribute heading is invalid.");

        var declaration = ReadRequiredLine(ref data);
        var fields = new LegacyDatabaseReader(declaration, LegacyDatabaseEncoding.Ascii);
        var kind = ReadPartAttributeDeclaration(ref fields);
        if (!IsAsciiWhitespace(declaration[fields.Position..]))
            throw new InvalidDataException("A legacy part attribute declaration has unexpected fields.");
        return kind;
    }

    private static Vector3d ReadAsciiAttributeColor(ref ReadOnlySpan<byte> data)
    {
        var values = ReadRequiredLine(ref data);
        var rgb = new LegacyDatabaseReader(values, LegacyDatabaseEncoding.Ascii);
        var color = new Vector3d(rgb.ReadDouble(), rgb.ReadDouble(), rgb.ReadDouble());
        if (!IsAsciiWhitespace(values[rgb.Position..]))
            throw new InvalidDataException("A legacy part color has unexpected fields.");
        return color;
    }

    private static Vector3d[] ReadBinarySurfaceColorTable(ref ReadOnlySpan<byte> data, LegacyDatabaseEncoding encoding)
    {
        var reader = new LegacyDatabaseReader(data, encoding);
        var count = reader.ReadUInt64();
        var colors = AllocateSurfaceColors(count, data[reader.Position..], 5 * sizeof(long));
        for (var i = 0; i < colors.Length; i++)
        {
            RequireCopyColor(ReadPartAttributeDeclaration(ref reader));
            colors[i] = reader.ReadVector();
        }
        data = data[reader.Position..];
        return colors;
    }

    private static Vector3d[] AllocateSurfaceColors(ulong count, ReadOnlySpan<byte> data, int minimumAttributeBytes)
    {
        if (count > MaximumItems)
            throw new InvalidDataException("The legacy part attribute table exceeds the native limit.");
        RequireAvailable(count, data, minimumAttributeBytes);
        return new Vector3d[(int)count];
    }

    private static (ulong Id, long Behavior, ulong Longs, ulong Doubles, ulong Characters) ReadPartAttributeDeclaration(
        ref LegacyDatabaseReader reader) =>
        (reader.ReadUInt64(), reader.ReadInt64(), reader.ReadUInt64(), reader.ReadUInt64(), reader.ReadUInt64());

    private static void RequireCopyColor((ulong Id, long Behavior, ulong Longs, ulong Doubles, ulong Characters) kind)
    {
        if (kind != (100UL, 0L, 0UL, 3UL, 0UL))
            throw new NotSupportedException("An attached legacy part attribute lacks a supported copy-color declaration.");
    }

    private static void ReadAndResolveBodyAttributes(ref ReadOnlySpan<byte> data, LegacyDatabaseEncoding encoding,
        ImmutableArray<LegacyPartBrep>.Builder bodies, List<ImmutableArray<int>> bodyIndices,
        List<ImmutableArray<(int Surface, int Attribute)>> surfaceIndices,
        List<ImmutableArray<(int Curve, int Attribute)>>? uvIndices)
    {
        var owners = bodyIndices;
        if (uvIndices is not null)
            owners = [.. bodyIndices, .. uvIndices.Select(AttributeSlots), .. surfaceIndices.Select(AttributeSlots)];
        var (colors, referenced, bodyAttributes) = ReadReferencedAttributes(ref data, encoding, owners);
        for (var i = 0; i < bodies.Count; i++)
        {
            if (bodyIndices[i].IsEmpty)
                continue;
            var resolved = ImmutableArray.CreateBuilder<LegacyPartBodyAttribute>(bodyIndices[i].Length);
            foreach (var index in bodyIndices[i])
                resolved.Add(bodyAttributes[index]);
            bodies[i] = bodies[i] with { BodyAttributes = resolved.MoveToImmutable() };
        }

        ResolveSurfaceColors(bodies, surfaceIndices, colors, referenced, bodyAttributes, uvIndices);

        static ImmutableArray<int> AttributeSlots(ImmutableArray<(int Row, int Attribute)> rows) =>
            [.. rows.Select(static row => row.Attribute)];
    }

    private static void ReadAndResolveCurveAttributes(ref ReadOnlySpan<byte> data,
        ImmutableArray<LegacyPartCurveAsset>.Builder curves, List<ImmutableArray<int>> curveIndices)
    {
        var (_, _, attributes) = ReadReferencedAttributes(ref data, LegacyDatabaseEncoding.Ascii, curveIndices, curveAssets: true);
        for (var i = 0; i < curves.Count; i++)
        {
            if (curveIndices[i].IsEmpty)
                continue;
            var resolved = ImmutableArray.CreateBuilder<LegacyPartCurveAttribute>(curveIndices[i].Length);
            foreach (var index in curveIndices[i])
            {
                var value = attributes[index];
                resolved.Add(new(index, value.Id, value.Behavior, value.Integers, value.Reals, value.Characters));
            }
            curves[i] = curves[i] with { Attributes = resolved.MoveToImmutable() };
        }
    }

    private static (Vector3d[] Colors, bool[] OwnerSlots, LegacyPartBodyAttribute[] Attributes) ReadReferencedAttributes(
        ref ReadOnlySpan<byte> data, LegacyDatabaseEncoding encoding, List<ImmutableArray<int>> ownerIndices, bool curveAssets = false)
    {
        var ascii = encoding == LegacyDatabaseEncoding.Ascii;
        var binary = new LegacyDatabaseReader(data, encoding);
        var colors = ascii ? ReadAsciiAttributeSlots(ref data) :
            AllocateSurfaceColors(binary.ReadUInt64(), data[binary.Position..], 5 * sizeof(long));
        var ownerSlots = new bool[colors.Length];
        foreach (var indices in ownerIndices)
        foreach (var index in indices)
        {
            if ((uint)index >= (uint)ownerSlots.Length)
                throw new InvalidDataException("A legacy part attribute index is outside the attribute table.");

            ownerSlots[index] = true;
        }
        if (curveAssets && ownerSlots.Contains(false))
            throw new InvalidDataException("A standalone curve attribute has no supported reference.");

        var attributes = new LegacyPartBodyAttribute[colors.Length];
        for (var i = 0; i < colors.Length; i++)
        {
            var kind = ascii ? ReadAsciiAttributeDeclaration(ref data) : ReadPartAttributeDeclaration(ref binary);
            if (!ownerSlots[i] || kind.Id == 100)
            {
                RequireCopyColor(kind);
                var color = colors[i] = ascii ? ReadAsciiAttributeColor(ref data) : binary.ReadVector();
                if (ownerSlots[i])
                    attributes[i] = new(i, kind.Id, kind.Behavior, [], [color.X, color.Y, color.Z], []);
                continue;
            }
            attributes[i] = kind switch
            {
                (9511, 0, 0, 0, 0) => new(i, kind.Id, kind.Behavior, [], [], []),
                (9506, 0, 1, 0, 8) => ascii ? ReadAsciiGenericBodyAttribute(ref data, i) :
                    ReadBinaryGenericBodyAttribute(ref binary, i),
                (9503, 0, 1, 0, 0) when curveAssets => new(i, kind.Id, kind.Behavior, [ReadAsciiAttributeInteger(ref data)], [], []),
                (9515, 0, 1, 0, 0) when ascii && !curveAssets =>
                    new(i, kind.Id, kind.Behavior, [ReadAsciiAttributeInteger(ref data)], [], []),
                _ => throw new NotSupportedException("A legacy part attribute declaration is unsupported for its owner."),
            };
        }

        if (!ascii)
            data = data[binary.Position..];
        return (colors, ownerSlots, attributes);
    }

    private static LegacyPartBodyAttribute ReadBinaryGenericBodyAttribute(ref LegacyDatabaseReader reader, int index)
    {
        var integer = reader.ReadInt64();
        const int characterCount = 8;
        reader.EnsureAvailable(characterCount, sizeof(byte));
        var characters = ImmutableArray.CreateBuilder<byte>(characterCount);
        for (var i = 0; i < characterCount; i++)
            characters.Add(reader.ReadByte());
        return new(index, 9506, 0, [integer], [], characters.MoveToImmutable());
    }

    private static LegacyPartBodyAttribute ReadAsciiGenericBodyAttribute(ref ReadOnlySpan<byte> data, int index)
    {
        var integer = ReadAsciiAttributeInteger(ref data);
        const int characterCount = 8;
        if (data.Length < characterCount)
            throw new InvalidDataException("A legacy body attribute's character bytes are truncated.");
        ImmutableArray<byte> characters = [.. data[..characterCount]];
        data = data[characterCount..];
        // A generic attribute's character bytes are positional and may include whitespace.
        if (data.StartsWith("\r\n"u8))
            data = data[2..];
        else if (data.StartsWith("\n"u8))
            data = data[1..];
        else
            throw new InvalidDataException("A legacy body attribute's character bytes must end at the line delimiter.");
        return new(index, 9506, 0, [integer], [], characters);
    }

    private static long ReadAsciiAttributeInteger(ref ReadOnlySpan<byte> data)
    {
        var line = ReadRequiredLine(ref data);
        var fields = new LegacyDatabaseReader(line, LegacyDatabaseEncoding.Ascii);
        var integer = fields.ReadInt64();
        if (!IsAsciiWhitespace(line[fields.Position..]))
            throw new InvalidDataException("A legacy part attribute has unexpected integer fields.");
        return integer;
    }

    private static void ResolveSurfaceColors(ImmutableArray<LegacyPartBrep>.Builder bodies,
        List<ImmutableArray<(int Surface, int Attribute)>> surfaceIndices, Vector3d[] colors, bool[]? bodySlots = null,
        LegacyPartBodyAttribute[]? bodyAttributes = null, List<ImmutableArray<(int Curve, int Attribute)>>? uvIndices = null)
    {
        var referenced = bodySlots?.ToArray() ?? new bool[colors.Length];
        for (var i = 0; i < bodies.Count; i++)
        {
            var resolved = ImmutableArray.CreateBuilder<LegacyPartSurfaceColor>(surfaceIndices[i].Length);
            var geometryAttributes = ImmutableArray.CreateBuilder<LegacyPartGeometryAttribute>();
            if (uvIndices is not null)
            {
                foreach (var (curve, attribute) in uvIndices[i])
                {
                    var value = bodyAttributes![attribute];
                    if (!IsCopyGeometryMarker(value, "Bnd2dCrv"u8))
                        throw new InvalidDataException("A legacy UV curve reference requires a boundary curve copy attribute.");
                    geometryAttributes.Add(new(LegacyPartGeometryOwner.UvCurve, curve, value));
                }
            }
            foreach (var (surface, attribute) in surfaceIndices[i])
            {
                if ((uint)attribute >= (uint)colors.Length)
                    throw new InvalidDataException("An attached legacy surface color index is outside the attribute table.");
                if (bodyAttributes is not null && bodyAttributes[attribute] is { Id: not (0 or 100) } value)
                {
                    if (uvIndices is null || !IsCopyGeometryMarker(value, " FaceSrf"u8))
                        throw new InvalidDataException("A legacy surface reference requires a color or a supported surface copy attribute.");
                    geometryAttributes.Add(new(LegacyPartGeometryOwner.Surface, surface, value));
                }
                else
                    resolved.Add(new(surface, attribute, colors[attribute]));
                referenced[attribute] = true;
            }
            bodies[i] = bodies[i] with { SurfaceColors = resolved.ToImmutable(), GeometryAttributes = geometryAttributes.ToImmutable() };
        }
        if (referenced.Contains(false))
            throw new InvalidDataException("An attached legacy part attribute has no supported reference.");

        static bool IsCopyGeometryMarker(LegacyPartBodyAttribute value, ReadOnlySpan<byte> marker) =>
            value.Id == 9506 && value.Characters.AsSpan().SequenceEqual(marker);
    }

    private static ReadOnlySpan<byte> ReadRequiredLine(ref ReadOnlySpan<byte> data) => ReadLine(ref data, requireNewline: true);

    internal static bool IsAsciiWhitespace(ReadOnlySpan<byte> data)
    {
        foreach (var value in data)
            if (!IsSpace(value))
                return false;
        return true;
    }

    private static (ulong Curves, ulong Surfaces, ulong Nodes, ulong Breps) ReadSummary(ref ReadOnlySpan<byte> data,
        LegacyDatabaseEncoding encoding)
    {
        if (encoding == LegacyDatabaseEncoding.Ascii)
        {
            if (!ReadLine(ref data).SequenceEqual("//[Output Summary]"u8))
                throw new InvalidDataException("The ASCII part output summary is missing.");
            return (ReadSummaryCount(ref data, "(1)"u8), ReadSummaryCount(ref data, "(2)"u8),
                ReadSummaryCount(ref data, "(3)"u8), ReadSummaryCount(ref data, "(4)"u8));
        }

        var reader = new LegacyDatabaseReader(data, encoding);
        var summary = (reader.ReadUInt64(), reader.ReadUInt64(), reader.ReadUInt64(), reader.ReadUInt64());
        data = data[reader.Position..];
        return summary;
    }

    private static ulong DecodeVersion(ref ulong count, ulong unversioned)
    {
        if (count <= VersionBase)
            return unversioned;
        var version = count / VersionBase;
        count %= VersionBase;
        return version;
    }

    private static void SkipObjectPrefix(ref ReadOnlySpan<byte> data)
    {
        _ = ReadLine(ref data);
        _ = ReadLine(ref data);
    }

    private static void ReadUnattributedObject(ref ReadOnlySpan<byte> data, LegacyDatabaseEncoding encoding)
    {
        if (encoding == LegacyDatabaseEncoding.Ascii)
        {
            if (ReadCount(ReadLine(ref data)) != 0)
                throw new NotSupportedException("The ASCII part contains authored attributes.");
            return;
        }

        var reader = new LegacyDatabaseReader(data, encoding);
        if (reader.ReadUInt64() != 0)
            throw new NotSupportedException("The binary part contains authored attributes.");
        data = data[reader.Position..];
    }

    private static void RequireAvailable(ulong items, ReadOnlySpan<byte> data, int minimumBytes)
    {
        if (items > (ulong)(data.Length / minimumBytes))
            throw new InvalidDataException("A part item count exceeds the remaining input.");
    }

    private static ulong ReadSummaryCount(ref ReadOnlySpan<byte> data, ReadOnlySpan<byte> field)
    {
        var line = ReadLine(ref data);
        if (!line.StartsWith("//"u8))
            throw new InvalidDataException("An ASCII part summary count is missing.");
        line = line[2..];
        while (!line.IsEmpty && IsSpace(line[0]))
            line = line[1..];
        if (!line.StartsWith(field))
            throw new InvalidDataException("An ASCII part summary count is out of order.");
        return ReadCount(line[field.Length..]);
    }

    private static bool IsSpace(byte value) => value == ' ' || value is >= 9 and <= 13;

    private static ulong ReadCount(ReadOnlySpan<byte> line)
    {
        var count = new LegacyDatabaseReader(line, LegacyDatabaseEncoding.Ascii).ReadInt64();
        return count >= 0 ? (ulong)count : throw new InvalidDataException("An ASCII part count is negative.");
    }

    private static ReadOnlySpan<byte> ReadLine(ref ReadOnlySpan<byte> data, bool requireNewline = false)
    {
        var end = data[..Math.Min(data.Length, MaximumSummaryLineBytes)].IndexOf((byte)'\n');
        var length = end < 0 ? data.Length : end;
        if (data.IsEmpty || length >= MaximumSummaryLineBytes || requireNewline && end < 0)
            throw new InvalidDataException("An ASCII part line is missing or too long.");
        var line = data[..length];
        data = data[(end < 0 ? length : length + 1)..];
        return line.EndsWith("\r"u8) ? line[..^1] : line;
    }
}
