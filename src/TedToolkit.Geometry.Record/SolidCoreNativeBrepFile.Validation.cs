// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts envelope.rs and native.rs::check.

using System.Text.Json;

namespace TedToolkit.Geometry.Record;

public sealed partial class SolidCoreNativeBrepFile
{
    private static void ValidateEnvelope(JsonElement document)
    {
        Fields(document, ["solid", "metadata", "runtime"]);
        var solid = Member(document, "solid");
        Fields(solid, ["version", "tolerance", "regions", "shells", "faces", "edges", "vertices"]);
        Check(IsSupportedGeometryVersion(Unsigned(Member(solid, "version"))), "The SolidCore geometry schema version is invalid.");
        var tolerance = Number(Member(solid, "tolerance"));
        Check(tolerance > 0 && tolerance <= 1000, "The native body tolerance is invalid.");
        var shells = Array(Member(solid, "shells")).GetArrayLength();
        var regions = Array(Member(solid, "regions")).GetArrayLength();
        Check(shells is >= 1 and <= 1024 && regions is >= 1 and <= 2049, "The native shell or region count is invalid.");
        var faces = Array(Member(solid, "faces")).GetArrayLength();
        var edges = Array(Member(solid, "edges")).GetArrayLength();
        _ = Array(Member(solid, "vertices"));

        var runtime = Member(document, "runtime");
        Fields(runtime, ["size", "coarse_missing"]);
        Check(Number(Member(runtime, "size")) >= 0, "The runtime size is negative.");
        if (Optional(runtime, "coarse_missing") is { } coarse)
        {
            _ = Array(coarse, 2);
            _ = Number(coarse[0]);
            _ = Unsigned(coarse[1]);
        }
        ValidateMetadata(Member(document, "metadata"), faces, edges);
    }

    internal static bool IsSupportedGeometryVersion(ulong version) => version is 4 or 5;

    private static void ValidateMetadata(JsonElement value, int faces, int edges)
    {
        Fields(value, ["version", "color", "paint", "boundaries", "face_sources", "history", "preserve_boundaries"]);
        Check(Unsigned(Member(value, "version")) == 1, "The native metadata version is invalid.");
        Boolean(Member(value, "preserve_boundaries"));
        if (Optional(value, "color") is { } color)
            Color(color);
        if (Optional(value, "paint") is { } paint)
        {
            Fields(paint, ["opacity", "faces"]);
            UnitFloat(Member(paint, "opacity"));
            foreach (var face in Array(Member(paint, "faces")).EnumerateArray())
            {
                Fields(face, ["face", "color", "opacity"]);
                Check(Unsigned(Member(face, "face")) < (ulong)faces, "A paint face index is outside the geometry.");
                Color(Member(face, "color"));
                UnitFloat(Member(face, "opacity"));
            }
        }
        if (Optional(value, "boundaries") is { } boundaries)
            foreach (var boundary in Array(boundaries).EnumerateArray())
                foreach (var point in Array(boundary).EnumerateArray())
                    Coordinates(point, 3);
        if (Optional(value, "face_sources") is { } sources)
        {
            Check(Array(sources).GetArrayLength() == faces, "The face source count differs from the face table.");
            foreach (var source in sources.EnumerateArray())
                if (source.ValueKind != JsonValueKind.Null)
                    FaceSource(source);
        }
        if (Optional(value, "history") is { } history)
            History(history, faces, edges);
    }

    private static void FaceSource(JsonElement source)
    {
        while (true)
        {
            switch (Kind(source, "kind"))
            {
                case "extrusion_side":
                    Fields(source, ["kind", "segment", "plane", "coalesced"]);
                    Segment(Member(source, "segment"));
                    OptionalPlane(source);
                    Boolean(Member(source, "coalesced"));
                    return;
                case "certified_extrusion_side":
                    Fields(source, ["kind", "producer", "sketch", "curve", "plane"]);
                    _ = Unsigned(Member(source, "producer"));
                    _ = Unsigned(Member(source, "sketch"));
                    _ = String(Member(source, "curve"));
                    OptionalPlane(source);
                    return;
                case "extrusion_cap":
                    Fields(source, ["kind", "high", "region", "plane"]);
                    Boolean(Member(source, "high"));
                    Plane(Member(source, "plane"));
                    var region = Member(source, "region");
                    Fields(region, ["outer", "holes"]);
                    foreach (var segment in Array(Member(region, "outer")).EnumerateArray())
                        Segment(segment);
                    foreach (var hole in Array(Member(region, "holes")).EnumerateArray())
                        foreach (var segment in Array(hole).EnumerateArray())
                            Segment(segment);
                    return;
                case "certified_extrusion_cap":
                    Fields(source, ["kind", "producer", "sketch", "high", "outer", "holes", "plane"]);
                    _ = Unsigned(Member(source, "producer"));
                    _ = Unsigned(Member(source, "sketch"));
                    Boolean(Member(source, "high"));
                    Strings(Member(source, "outer"));
                    foreach (var hole in Array(Member(source, "holes")).EnumerateArray())
                        Strings(hole);
                    Plane(Member(source, "plane"));
                    return;
                case "cylinder_cap":
                    Fields(source, ["kind", "producer", "high", "plane"]);
                    _ = Unsigned(Member(source, "producer"));
                    Boolean(Member(source, "high"));
                    Plane(Member(source, "plane"));
                    return;
                case "box_face":
                    Fields(source, ["kind", "producer", "axis", "high", "plane"]);
                    OptionalProducer(source);
                    _ = Unsigned(Member(source, "axis"), byte.MaxValue);
                    Boolean(Member(source, "high"));
                    Plane(Member(source, "plane"));
                    return;
                case "planar_shell":
                    Fields(source, ["kind", "producer", "source", "inner", "plane"]);
                    OptionalProducer(source);
                    Boolean(Member(source, "inner"));
                    Plane(Member(source, "plane"));
                    source = Member(source, "source");
                    break;
                case "imported":
                    Fields(source, ["kind", "item", "face", "payload_sha256", "producer"]);
                    _ = Unsigned(Member(source, "item"));
                    _ = Unsigned(Member(source, "face"));
                    if (Optional(source, "payload_sha256") is { } hash)
                        _ = String(hash);
                    OptionalProducer(source);
                    return;
                default:
                    throw new InvalidDataException("The native face source kind is invalid.");
            }
        }
    }

    private static void Segment(JsonElement value)
    {
        var kind = Kind(value, "kind");
        switch (kind)
        {
            case "line":
                Fields(value, ["kind", "start", "end"]);
                Coordinates(Member(value, "start"), 2);
                Coordinates(Member(value, "end"), 2);
                return;
            case "arc":
                Fields(value, ["kind", "center", "radius", "start", "sweep"]);
                Coordinates(Member(value, "center"), 2);
                _ = Number(Member(value, "radius"));
                _ = Number(Member(value, "start"));
                _ = Number(Member(value, "sweep"));
                return;
            case "conic":
                Fields(value, ["kind", "points", "middle_weight"]);
                _ = Number(Member(value, "middle_weight"));
                break;
            case "cubic" or "bezier":
                Fields(value, ["kind", "points"]);
                break;
            default:
                throw new InvalidDataException("The native boundary segment kind is invalid.");
        }
        var count = kind == "conic" ? 3 : kind == "cubic" ? 4 : -1;
        foreach (var point in Array(Member(value, "points"), count).EnumerateArray())
            Coordinates(point, 2);
    }

    private static void History(JsonElement value, int faces, int edges)
    {
        Fields(value, ["operands", "faces", "edges"]);
        _ = Unsigned(Member(value, "operands"), SolidCoreTaggedBinary.MaximumCollectionItems);
        foreach (var face in Array(Member(value, "faces"), faces).EnumerateArray())
        {
            Fields(face, ["origins", "change"]);
            Check(Kind(face, "change") is "kept" or "modified" or "split" or "merged" or "generated",
                "The native history change kind is invalid.");
            FaceOrigins(Member(face, "origins"));
        }
        foreach (var edge in Array(Member(value, "edges"), edges).EnumerateArray())
        {
            Fields(edge, ["faces", "origins"]);
            foreach (var face in Array(Member(edge, "faces")).EnumerateArray())
                Check(Unsigned(face) < (ulong)faces, "A history face index is outside the geometry.");
            foreach (var origin in Array(Member(edge, "origins")).EnumerateArray())
                switch (Kind(origin, "kind"))
                {
                    case "edge":
                        Fields(origin, ["kind", "operand", "edge"]);
                        _ = Unsigned(Member(origin, "operand"), uint.MaxValue);
                        _ = Unsigned(Member(origin, "edge"), uint.MaxValue);
                        break;
                    case "meeting":
                        Fields(origin, ["kind", "sides"]);
                        foreach (var side in Array(Member(origin, "sides"), 2).EnumerateArray())
                            FaceOrigins(side);
                        break;
                    default:
                        throw new InvalidDataException("The native edge origin kind is invalid.");
                }
        }
    }

    private static void FaceOrigins(JsonElement origins)
    {
        foreach (var origin in Array(origins).EnumerateArray())
            switch (Kind(origin, "kind"))
            {
                case "face" or "offset":
                    Fields(origin, ["kind", "operand", "face"]);
                    _ = Unsigned(Member(origin, "operand"), uint.MaxValue);
                    _ = Unsigned(Member(origin, "face"), uint.MaxValue);
                    break;
                case "edge":
                    Fields(origin, ["kind", "operand", "edge"]);
                    _ = Unsigned(Member(origin, "operand"), uint.MaxValue);
                    _ = Unsigned(Member(origin, "edge"), uint.MaxValue);
                    break;
                case "profile":
                    Fields(origin, ["kind", "segment"]);
                    _ = Unsigned(Member(origin, "segment"), uint.MaxValue);
                    break;
                case "cap":
                    Fields(origin, ["kind", "end"]);
                    Boolean(Member(origin, "end"));
                    break;
                default:
                    throw new InvalidDataException("The native face origin kind is invalid.");
            }
    }

    private static void OptionalPlane(JsonElement value)
    {
        if (Optional(value, "plane") is { } plane)
            Plane(plane);
    }

    private static void OptionalProducer(JsonElement value)
    {
        if (Optional(value, "producer") is { } producer)
            _ = Unsigned(producer);
    }

    private static void Plane(JsonElement value)
    {
        Fields(value, ["origin", "x_axis", "y_axis"]);
        Coordinates(Member(value, "origin"), 3);
        Coordinates(Member(value, "x_axis"), 3);
        Coordinates(Member(value, "y_axis"), 3);
    }

    private static void Coordinates(JsonElement value, int count)
    {
        foreach (var item in Array(value, count).EnumerateArray())
            _ = Number(item);
    }

    private static void Color(JsonElement value)
    {
        foreach (var component in Array(value, 3).EnumerateArray())
            UnitFloat(component);
    }

    private static void UnitFloat(JsonElement value) =>
        Check((float)Number(value) is >= 0 and <= 1, "A colour or opacity is outside its unit range.");

    private static void Strings(JsonElement value)
    {
        foreach (var item in Array(value).EnumerateArray())
            _ = String(item);
    }

    internal static string Kind(JsonElement value, string name)
    {
        Check(value.ValueKind == JsonValueKind.Object, "A native record object is required.");
        return String(Member(value, name));
    }

    internal static void Fields(JsonElement value, ReadOnlySpan<string> allowed)
    {
        Check(value.ValueKind == JsonValueKind.Object, "A native record object is required.");
        var seen = 0u;
        foreach (var field in value.EnumerateObject())
        {
            var position = allowed.IndexOf(field.Name);
            Check(position >= 0, "A native record has an unknown field.");
            var bit = 1u << position;
            Check((seen & bit) == 0, "A native record has a repeated field.");
            seen |= bit;
        }
    }

    internal static JsonElement Member(JsonElement value, string name) => value.TryGetProperty(name, out var member)
        ? member : throw new InvalidDataException($"The native record is missing '{name}'.");

    internal static JsonElement? Optional(JsonElement value, string name) =>
        value.TryGetProperty(name, out var member) && member.ValueKind != JsonValueKind.Null ? member : null;

    internal static JsonElement Array(JsonElement value, int count = -1)
    {
        Check(value.ValueKind == JsonValueKind.Array && value.GetArrayLength() <= SolidCoreTaggedBinary.MaximumCollectionItems &&
            (count < 0 || value.GetArrayLength() == count), "A native record array has the wrong length.");
        return value;
    }

    internal static double Number(JsonElement value)
    {
        if (value.ValueKind != JsonValueKind.Number || !value.TryGetDouble(out var number) || !double.IsFinite(number))
            throw new InvalidDataException("A finite native record number is required.");
        return number;
    }

    internal static ulong Unsigned(JsonElement value, ulong maximum = ulong.MaxValue)
    {
        if (value.ValueKind != JsonValueKind.Number || !value.TryGetUInt64(out var number) || number > maximum)
            throw new InvalidDataException("A native record integer is outside its supported range.");
        return number;
    }

    private static string String(JsonElement value) => value.ValueKind == JsonValueKind.String
        ? value.GetString()! : throw new InvalidDataException("A native record string is required.");

    internal static void Boolean(JsonElement value) =>
        Check(value.ValueKind is JsonValueKind.True or JsonValueKind.False, "A native record boolean is required.");

    internal static void Check(bool condition, string message)
    {
        if (!condition)
            throw new InvalidDataException(message);
    }
}
