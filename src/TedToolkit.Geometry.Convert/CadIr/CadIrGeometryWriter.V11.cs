// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Globalization;
using System.Text;
using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    /// <summary>Writes the solid and sheet regions of a B-rep to CADIR version 11.</summary>
    /// <param name="record">The B-rep in millimeters with planar, bilinear spline, or certified cylindrical faces and explicit edge endpoints.</param>
    /// <param name="idPrefix">Two nonempty, colon-separated CADIR identity components with a lowercase alphanumeric format.</param>
    /// <param name="name">The optional body name.</param>
    /// <returns>A UTF-8 CADIR geometry document with a document root and identity-sorted arenas.</returns>
    /// <exception cref="ArgumentNullException">The record or identity prefix is null.</exception>
    /// <exception cref="ArgumentException">The record or identity prefix is invalid.</exception>
    /// <exception cref="NotSupportedException">A face, trim, edge or shell is outside this CADIR version 11 writer's supported geometry.</exception>
    public static byte[] WriteBodyV11(BrepRecord record, string idPrefix, string? name = null) =>
        BuildBody(record, idPrefix, name, preferV11Carriers: true).SerializeV11();

    /// <summary>Writes separate B-reps into one CADIR version 11 geometry document.</summary>
    /// <param name="bodies">The nonempty list of bodies, each with a distinct CADIR identity prefix.</param>
    /// <param name="documentLinearTolerance">The finite positive document linear tolerance in millimeters.</param>
    /// <returns>A UTF-8 CADIR geometry document with a document root and identity-sorted arenas.</returns>
    /// <exception cref="ArgumentNullException">A body has a null identity prefix.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="documentLinearTolerance"/> is invalid.</exception>
    /// <exception cref="ArgumentException">A body, record, or identity prefix is invalid, the list is empty, or prefixes repeat.</exception>
    /// <exception cref="NotSupportedException">A face, trim, edge or shell is outside this CADIR version 11 writer's supported geometry.</exception>
    public static byte[] WriteBodiesV11(ReadOnlySpan<CadIrExportBody> bodies, double documentLinearTolerance = Brep.DefaultTolerance) =>
        BuildBodies(bodies, documentLinearTolerance, preferV11Carriers: true).SerializeV11();

    private sealed partial class DocumentWriter
    {
        private static readonly UTF8Encoding StrictUtf8 = new(false, true);
        private static readonly IComparer<byte[]> IdentityOrder =
            Comparer<byte[]>.Create((left, right) => left.AsSpan().SequenceCompareTo(right));

        internal byte[] SerializeV11()
        {
            foreach (var body in Bodies.Cast<JsonObject>())
            {
                var id = Text(body, "id");
                var format = id.AsSpan(0, id.IndexOf(':'));
                foreach (var character in format)
                    if (character is not (>= 'a' and <= 'z' or >= '0' and <= '9'))
                        throw new ArgumentException("A CADIR 11 identity format must contain only lowercase ASCII letters and digits.");
                body.Remove("regions");
            }
            var regionIds = WriteOrdinalIdentities(Regions);
            foreach (var shell in Shells.Cast<JsonObject>())
            {
                shell["region"] = regionIds[Text(shell, "region")];
                var members = shell["members"]!.AsArray();
                for (var i = members.Count - 1; i >= 0; i--)
                    if (Text(members[i]!.AsObject(), "kind") == "face")
                        members.RemoveAt(i);
            }
            var faceIds = WriteOrdinalIdentities(Faces);
            foreach (var face in Faces.Cast<JsonObject>())
                WriteKindTag(face["loops"]!.AsObject(), "classification");
            foreach (var loop in Loops.Cast<JsonObject>())
            {
                loop["face"] = faceIds[Text(loop, "face")];
                var boundary = loop["boundary"]!.AsObject();
                if (Text(boundary, "kind") == "ring")
                {
                    if (boundary.TryGetPropertyValue("vertex_uses", out _))
                        throw new NotSupportedException("CADIR 11 export does not support anchored pole occurrences.");
                    boundary["vertex_uses"] = new JsonArray();
                }
                else
                    throw new NotSupportedException("CADIR 11 export requires spatial edge rings.");
            }
            foreach (var edge in Edges.Cast<JsonObject>())
            {
                edge["ends"] = new JsonObject { ["start"] = Text(edge, "start"), ["end"] = Text(edge, "end") };
                edge.Remove("start");
                edge.Remove("end");
            }
            foreach (var coedge in Coedges.Cast<JsonObject>())
                coedge["pcurves"] ??= new JsonArray();
            foreach (var surface in Surfaces.Cast<JsonObject>())
            {
                var geometry = surface["geometry"]!.AsObject();
                switch (Text(geometry, "kind"))
                {
                    case "plane":
                    case "cylinder":
                        break;
                    case "nurbs" when geometry["u_degree"]!.GetValue<int>() == 1 && geometry["v_degree"]!.GetValue<int>() == 1:
                        WriteKindTag(geometry["poles"]!.AsObject(), "form");
                        // The spline net keeps its authored UV normal. Face sense carries the shell orientation.
                        geometry["normal_reversed"] = false;
                        break;
                    default:
                        throw new NotSupportedException("CADIR 11 export currently supports planes, cylinders, and bilinear spline face carriers.");
                }
                WrapSolved(surface, geometry);
            }
            foreach (var curve in Curves.Cast<JsonObject>())
            {
                var geometry = curve["geometry"]!.AsObject();
                switch (Text(geometry, "kind"))
                {
                    case "line":
                    case "circle":
                        break;
                    case "nurbs":
                        WriteKindTag(geometry["poles"]!.AsObject(), "form");
                        break;
                    default:
                        throw new NotSupportedException("CADIR 11 export currently supports line, circle, and NURBS edge carriers.");
                }
                WrapSolved(curve, geometry);
            }
            foreach (var pcurve in Pcurves.Cast<JsonObject>())
            {
                var geometry = pcurve["geometry"]!.AsObject();
                if (Text(geometry, "kind") != "nurbs")
                    throw new NotSupportedException("CADIR 11 export currently supports NURBS parameter curves.");
                WriteKindTag(geometry["poles"]!.AsObject(), "form");
                pcurve["metadata"] = new JsonObject { ["kind"] = "general", ["form"] = new JsonObject() };
            }

            var geometryModel = new JsonObject
            {
                ["bodies"] = SortArena(Bodies), ["regions"] = SortArena(Regions), ["shells"] = SortArena(Shells),
                ["faces"] = SortArena(Faces), ["loops"] = SortArena(Loops), ["coedges"] = SortArena(Coedges),
                ["edges"] = SortArena(Edges), ["vertices"] = SortArena(Vertices), ["points"] = SortArena(Points),
                ["surfaces"] = SortArena(Surfaces), ["curves"] = SortArena(Curves), ["subds"] = new JsonArray(),
                ["pcurves"] = SortArena(Pcurves), ["procedural_surfaces"] = new JsonArray(),
                ["procedural_curves"] = new JsonArray(),
            };
            var root = new JsonObject
            {
                ["id"] = "toolkit:document:product-definition#root",
                ["bom_properties"] = new JsonObject(),
                ["storage"] = new JsonObject { ["kind"] = "file", ["document"] = new JsonObject() },
                ["bodies"] = new JsonArray(Bodies.Cast<JsonObject>().Select(body => (JsonNode?)JsonValue.Create(Text(body, "id"))).ToArray()),
                ["occurrences"] = new JsonArray(),
                ["instance_bodies"] = new JsonArray(),
            };
            var model = EmptyArenas("assets", "product_definitions", "occurrences", "drawings", "tessellations",
                "appearances", "appearance_bindings", "attributes", "pmi", "presentation_layers", "physical_materials",
                "mass_properties", "rigid_bodies", "colliders", "articulations", "physics_scenes", "solver_settings",
                "declared_measures", "point_clouds");
            model["product_definitions"] = new JsonArray(root);
            var design = EmptyArenas("scopes", "containers", "features", "sketches", "sketch_entities", "sketch_constraints",
                "spatial_sketches", "spatial_sketch_entities", "spatial_sketch_constraints", "parameters", "spreadsheets",
                "sheet_metal_rules", "programs", "configurations", "arrangements", "publications", "evaluations", "names");
            var process = EmptyArenas("setups", "operations", "features", "groups", "tools", "presets", "machines", "programs",
                "parameters", "toolpaths", "states");
            return JsonSerializer.SerializeToUtf8Bytes(new JsonObject
            {
                ["ir_version"] = "11", ["fragment"] = false,
                ["scope"] = new JsonObject { ["model"] = true, ["design"] = false, ["process"] = false },
                ["units"] = new JsonObject { ["length"] = "millimeter", ["angle"] = "radian", ["mass"] = "kilogram", ["time"] = "second" },
                ["tolerances"] = new JsonObject { ["linear"] = LinearTolerance, ["angular"] = 1e-10 },
                ["geometry"] = geometryModel, ["model"] = model, ["design"] = design, ["process"] = process,
                ["native"] = new JsonObject(),
            });
        }

        private static Dictionary<string, string> WriteOrdinalIdentities(JsonArray arena)
        {
            var mapped = new Dictionary<string, string>(arena.Count, StringComparer.Ordinal);
            var counts = new Dictionary<string, int>(StringComparer.Ordinal);
            foreach (var row in arena.Cast<JsonObject>())
            {
                var oldId = Text(row, "id");
                var stem = oldId[..(oldId.LastIndexOf('#') + 1)];
                counts.TryGetValue(stem, out var ordinal);
                var id = stem + ordinal.ToString("D10", CultureInfo.InvariantCulture);
                counts[stem] = ordinal + 1;
                mapped.Add(oldId, id);
                row["id"] = id;
            }
            return mapped;
        }

        private static void WriteKindTag(JsonObject row, string tag)
        {
            var value = Text(row, tag);
            row.Remove(tag);
            row["kind"] = value;
        }

        private static void WrapSolved(JsonObject carrier, JsonObject geometry)
        {
            carrier.Remove("geometry");
            carrier["geometry"] = new JsonObject { ["kind"] = "solved", ["value"] = geometry };
        }

        private static JsonArray SortArena(JsonArray arena)
        {
            // Rust orders admitted identities by their UTF-8 bytes.
            var sorted = arena.Cast<JsonObject>().OrderBy(row => StrictUtf8.GetBytes(Text(row, "id")), IdentityOrder).ToArray();
            arena.Clear();
            foreach (var row in sorted)
                arena.Add(row);
            return arena;
        }

        private static JsonObject EmptyArenas(params string[] names)
        {
            var result = new JsonObject();
            foreach (var name in names)
                result[name] = new JsonArray();
            return result;
        }

        private static string Text(JsonObject row, string field) => row[field]!.GetValue<string>();
    }
}
