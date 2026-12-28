// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts io/src/dxf3d.rs::read_dxf_3d_counting, polyline_pieces and finish_polyline,
// io/src/dxf.rs::insunits_mm and engine/src/cmd/sketch_3d.rs::insert_entities_3d.

using System.Collections.Immutable;
using System.Globalization;
using System.IO;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry.Convert;

/// <summary>An elevated drawing entity in world millimetres.</summary>
/// <param name="Layer">The authored layer name or "0" when omitted.</param>
/// <param name="Stations">One point, an ordered polyline, or the start, interior and end of an arc.</param>
/// <param name="IsArc">Whether the three stations describe a circular arc.</param>
public sealed record DxfSpatialEntity(string Layer, ImmutableArray<Point3d> Stations, bool IsArc);

/// <summary>Reads the wire geometry of a text DXF with elevation preserved.</summary>
public sealed class DxfSpatialAssembly
{
    private const int MaximumEntities = 1_000_000;
    private const double Coincidence = 1e-12;
    private readonly record struct Group(int Code, string Value);
    private readonly record struct Vertex(Point3d Position, double Bulge);

    /// <summary>Gets the admitted entities in drawing order, with one entry per arc or straight run.</summary>
    public ImmutableArray<DxfSpatialEntity> Entities { get; }

    /// <summary>Gets the layers in order of first use.</summary>
    public ImmutableArray<string> Layers { get; }

    /// <summary>Gets unsupported entity counts in ordinal name order.</summary>
    public ImmutableSortedDictionary<string, int> Skipped { get; }

    private DxfSpatialAssembly(ImmutableArray<DxfSpatialEntity> entities, ImmutableSortedDictionary<string, int> skipped)
    {
        Entities = entities;
        Layers = [.. entities.Select(entity => entity.Layer).Distinct(StringComparer.Ordinal)];
        Skipped = skipped;
    }

    /// <summary>Reads the first ENTITIES section of a text drawing and applies $INSUNITS after admitting the geometry.</summary>
    /// <param name="text">DXF text consisting of alternating group codes and values.</param>
    /// <returns>World points, lines, polylines, arcs and circles. A missing section yields an empty assembly.</returns>
    /// <remarks>Block references and other unsupported records are counted by name. Polygon meshes and
    /// polyface records belong to the polyline record stream and do not contribute wires.</remarks>
    /// <exception cref="InvalidDataException">The drawing would produce over one million entities.</exception>
    public static DxfSpatialAssembly Read(string text)
    {
        ArgumentNullException.ThrowIfNull(text);
        var groups = ReadGroups(text);
        var scale = Units(groups);
        var result = ImmutableArray.CreateBuilder<DxfSpatialEntity>();
        var skipped = ImmutableSortedDictionary.CreateBuilder<string, int>(StringComparer.Ordinal);
        for (var i = 1; i < groups.Count; i++)
        {
            if (groups[i - 1] != new Group(0, "SECTION") || groups[i] != new Group(2, "ENTITIES"))
                continue;
            var at = i + 1;
            while (at < groups.Count)
            {
                var (code, kind) = groups[at++];
                if (code != 0)
                    continue;
                if (kind == "ENDSEC")
                    break;
                var body = TakeBody(groups, ref at);
                var layer = Find(body, 8) ?? "0";
                switch (kind)
                {
                    case "POINT":
                        var point = Position(body);
                        if (point.IsFinite)
                            Add(layer, [point]);
                        break;
                    case "LINE":
                        var a = Position(body);
                        var b = new Point3d(Number(body, 11), Number(body, 21), Number(body, 31));
                        if (a.IsFinite && b.IsFinite && !Coincident(a, b))
                            Add(layer, [a, b]);
                        break;
                    case "CIRCLE":
                    case "ARC":
                        var from = kind == "ARC" ? Number(body, 50) : 0;
                        var to = kind == "ARC" ? Number(body, 51) : 0;
                        foreach (var piece in SpatialArcPlacement.ReadArc(Position(body), Number(body, 40), from, to, Normal(body)))
                            AddPiece(layer, piece);
                        break;
                    case "LWPOLYLINE":
                        AddRuns(layer, Lightweight(body), (Flags(body) & 1) != 0, Normal(body));
                        break;
                    case "POLYLINE":
                        var flags = Flags(body);
                        var spatial = (flags & 8) != 0;
                        var vertices = new List<Vertex>();
                        while (at < groups.Count && groups[at].Code == 0 && groups[at].Value != "SEQEND")
                        {
                            var name = groups[at++].Value;
                            var vertex = TakeBody(groups, ref at);
                            if (name == "VERTEX" && (Flags(vertex) & (16 | 128)) == 0 && Position(vertex) is { IsFinite: true } p)
                                vertices.Add(new(p, spatial ? 0 : Number(vertex, 42)));
                        }
                        if ((flags & (16 | 64)) == 0)
                            AddRuns(layer, vertices, (flags & 1) != 0, spatial ? new(0, 0, 1) : Normal(body));
                        break;
                    case "VERTEX":
                    case "SEQEND":
                        break;
                    default:
                        skipped.TryGetValue(kind, out var count);
                        skipped[kind] = count + 1;
                        break;
                }
            }
            break;
        }
        return new(result.ToImmutable(), skipped.ToImmutable());

        void Add(string layer, Point3d[] points, bool arc = false)
        {
            if (result.Count >= MaximumEntities)
                throw new InvalidDataException("The drawing is too complex.");
            if (scale != 1)
                SpatialArcPlacement.Scale(points, scale);
            result.Add(new(layer, ImmutableCollectionsMarshal.AsImmutableArray(points), arc));
        }

        void AddPiece(string layer, SpatialArcPiece piece)
        {
            if (piece.Through is { } middle)
                Add(layer, [piece.Start, middle, piece.End], true);
            else
                Add(layer, [piece.Start, piece.End]);
        }

        void AddRuns(string layer, List<Vertex> vertices, bool closed, Vector3d normal)
        {
            var run = new List<Point3d>();
            if (vertices.TrueForAll(v => v.Bulge == 0 || !double.IsFinite(v.Bulge)))
            {
                foreach (var vertex in vertices)
                    Append(SpatialArcPlacement.ToWorld(vertex.Position, normal));
                if (closed && run.Count > 0)
                {
                    if (Coincident(run[0], run[^1]))
                        run[^1] = run[0];
                    else
                        run.Add(run[0]);
                }
                Flush();
                return;
            }

            var segments = closed ? vertices.Count : vertices.Count - 1;
            for (var index = 0; index < segments; index++)
            {
                var (start, bulge) = vertices[index];
                var end = vertices[(index + 1) % vertices.Count].Position;
                if (bulge != 0 && double.IsFinite(bulge))
                {
                    Flush();
                    if (SpatialArcPlacement.ReadBulge(start, end, bulge, normal) is { } piece)
                        AddPiece(layer, piece);
                }
                else
                {
                    Append(SpatialArcPlacement.ToWorld(start, normal));
                    Append(SpatialArcPlacement.ToWorld(end, normal));
                }
            }
            Flush();

            void Append(Point3d vertex)
            {
                if (run.Count == 0 || !Coincident(run[^1], vertex))
                    run.Add(vertex);
            }

            void Flush()
            {
                if (run.Count >= 2)
                    Add(layer, [.. run]);
                run.Clear();
            }
        }
    }

    /// <summary>Returns the sketch insertion sequence with points and line spans ahead of three-point arcs.</summary>
    /// <param name="byLayer">When true, applies the ordering separately in first-use layer order.</param>
    public IEnumerable<DxfSpatialEntity> GetWires(bool byLayer = false)
    {
        if (byLayer)
        {
            foreach (var group in Entities.GroupBy(entity => entity.Layer, StringComparer.Ordinal))
                foreach (var wire in Wires(group))
                    yield return wire;
        }
        else
        {
            foreach (var wire in Wires(Entities))
                yield return wire;
        }

        static IEnumerable<DxfSpatialEntity> Wires(IEnumerable<DxfSpatialEntity> items)
        {
            foreach (var item in items)
            {
                if (item.IsArc)
                    continue;
                var points = item.Stations;
                if (points.Length <= 2)
                    yield return item;
                else
                    for (var i = 1; i < points.Length; i++)
                        yield return new(item.Layer, [points[i - 1], points[i]], false);
            }
            foreach (var item in items)
                if (item.IsArc)
                    yield return item;
        }
    }

    /// <summary>Creates a placed copy of the drawing by mapping its XY pivot to the offset after a
    /// right-handed rotation about Z and a uniform scale including height.</summary>
    public DxfSpatialAssembly Place(Point2d pivot, double factor, double angleRadians, Point2d offset)
    {
        if (!double.IsFinite(factor) || factor <= 0)
            throw new ArgumentOutOfRangeException(nameof(factor));
        if (!double.IsFinite(angleRadians))
            throw new ArgumentOutOfRangeException(nameof(angleRadians));
        if (!pivot.IsFinite)
            throw new ArgumentException("The drawing pivot must be finite.", nameof(pivot));
        if (!offset.IsFinite)
            throw new ArgumentException("The drawing offset must be finite.", nameof(offset));
        var placed = ImmutableArray.CreateBuilder<DxfSpatialEntity>(Entities.Length);
        foreach (var entity in Entities)
        {
            var stations = entity.Stations.ToArray();
            SpatialArcPlacement.Place(stations, pivot, factor, angleRadians, offset);
            placed.Add(entity with { Stations = ImmutableCollectionsMarshal.AsImmutableArray(stations) });
        }
        return new(placed.MoveToImmutable(), Skipped);
    }

    /// <summary>Gets the world XY extent including interior extrema of each arc.</summary>
    public Bounds2d GetXYBounds()
    {
        var bounds = Bounds2d.Empty;
        foreach (var entity in Entities)
            foreach (var p in Extent(entity))
                bounds = bounds.Include(new(p.X, p.Y));
        return bounds;
    }

    /// <summary>Checks whether the elevation range including arc extrema exceeds a distance in millimetres.</summary>
    public bool SpansZ(double tolerance)
    {
        var min = double.PositiveInfinity;
        var max = double.NegativeInfinity;
        foreach (var entity in Entities)
        {
            foreach (var p in Extent(entity))
            {
                min = Math.Min(min, p.Z);
                max = Math.Max(max, p.Z);
            }
        }
        return max - min > tolerance;
    }

    private static ReadOnlySpan<Point3d> Extent(DxfSpatialEntity entity)
    {
        var p = entity.Stations;
        return entity.IsArc ? SpatialArcPlacement.GetExtentPoints(new(p[0], p[1], p[2])) : p.AsSpan();
    }

    private static bool Coincident(Point3d a, Point3d b) => Math.Sqrt(a.OffsetFrom(b).LengthSquared) <= Coincidence;

    private static List<Vertex> Lightweight(ReadOnlySpan<Group> body)
    {
        var z = Number(body, 38);
        var vertices = new List<Vertex>();
        double? x = null;
        foreach (var (code, text) in body)
        {
            var valid = double.TryParse(text, NumberStyles.Float, CultureInfo.InvariantCulture, out var value);
            switch (code)
            {
                case 10:
                    x = valid ? value : null;
                    break;
                case 20:
                    if (x is { } first && valid)
                        vertices.Add(new(new(first, value, z), 0));
                    x = null;
                    break;
                case 42 when valid && vertices.Count > 0:
                    vertices[^1] = vertices[^1] with { Bulge = value };
                    break;
            }
        }
        return vertices;
    }

    private static ReadOnlySpan<Group> TakeBody(List<Group> groups, ref int at)
    {
        var start = at;
        while (at < groups.Count && groups[at].Code != 0)
            at++;
        return CollectionsMarshal.AsSpan(groups)[start..at];
    }

    private static string? Find(ReadOnlySpan<Group> groups, int code)
    {
        foreach (var group in groups)
            if (group.Code == code)
                return group.Value;
        return null;
    }

    private static Point3d Position(ReadOnlySpan<Group> body) =>
        new(Number(body, 10), Number(body, 20), Number(body, 30));

    private static long Flags(ReadOnlySpan<Group> body)
    {
        var value = Number(body, 70);
        if (double.IsNaN(value))
            return 0;
        if (value >= long.MaxValue)
            return long.MaxValue;
        return value <= long.MinValue ? long.MinValue : (long)value;
    }

    private static Vector3d Normal(ReadOnlySpan<Group> body) =>
        Find(body, 210) is null && Find(body, 220) is null && Find(body, 230) is null
            ? new(0, 0, 1) : new(Number(body, 210), Number(body, 220), Number(body, 230));

    private static double Number(ReadOnlySpan<Group> groups, int code) =>
        double.TryParse(Find(groups, code), NumberStyles.Float, CultureInfo.InvariantCulture, out var number) ? number : 0;

    private static List<Group> ReadGroups(string text)
    {
        var groups = new List<Group>();
        using var reader = new StringReader(text);
        while (reader.ReadLine() is { } code && reader.ReadLine() is { } value)
            if (int.TryParse(code, NumberStyles.Integer, CultureInfo.InvariantCulture, out var number))
                groups.Add(new(number, value.Trim()));
        return groups;
    }

    private static double Units(List<Group> groups)
    {
        var i = groups.IndexOf(new Group(9, "$INSUNITS"));
        if (i < 0 || i + 1 >= groups.Count ||
            !int.TryParse(groups[i + 1].Value, NumberStyles.Integer, CultureInfo.InvariantCulture, out var code))
            return 1;
        const double surveyFoot = 1_200_000d / 3937;
        return code switch
        {
            1 => 25.4, 2 => 304.8, 3 => 1_609_344, 5 => 10, 6 => 1000, 7 => 1e6, 8 => 25.4e-6,
            9 => .0254, 10 => 914.4, 11 => 1e-7, 12 => 1e-6, 13 => 1e-3, 14 => 100,
            15 => 1e4, 16 => 1e5, 17 => 1e12, 18 => 149_597_870_700_000, 19 => 9.4607304725808e18,
            20 => 3.085677581491367e19, 21 => surveyFoot, 22 => surveyFoot / 12, 23 => surveyFoot * 3,
            24 => surveyFoot * 5280, _ => 1,
        };
    }
}
