// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays procedural_blend/convert.rs::proved_plane and surface/implicit.rs::plane_matches_form.

using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativePlaneSupportImportTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_accept_the_rim_plane_with_its_signed_parameter_scales(bool reverseU)
    {
        var (root, volume) = await ReadRim(reverseU);
        var imported = BrepConverter.FromSolidCoreRecord(JsonSerializer.SerializeToElement(root));
        var reopened = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(imported))!;
        var round = (ExactRoundSurfaceRecord)reopened.Faces[0].SurfaceLabel!;
        await Assert.That(round.First.Kind).IsEqualTo(BlendSupportKindRecord.Plane);
        await Assert.That(round.Class).IsEqualTo(ExactRoundClassRecord.Circle);
        await Assert.That(round.Radius).IsEqualTo(2.5);
        await Assert.That(BrepOperations.Measure(reopened, 1e-8).Volume).IsEqualTo(volume).Within(1e-6);
    }

    [Test]
    [Arguments("origin")]
    [Arguments("axes")]
    [Arguments("scale")]
    [Arguments("zero-u")]
    [Arguments("zero-v")]
    [Arguments("non-unit")]
    [Arguments("cylinder")]
    [Arguments("conflict")]
    [Arguments("unknown-placement-field")]
    [Arguments("unknown-support-field")]
    public async Task Should_reject_a_forged_or_ambiguous_plane_placement(string change)
    {
        var (root, _) = await ReadRim(false);
        var support = Support(root, 0);
        var plane = support["plane"]!;
        switch (change)
        {
            // These three changes preserve the geometric plane while altering its parameter map.
            case "origin": plane["origin"]![0] = plane["origin"]![0]!.GetValue<double>() + 1; break;
            case "axes":
                plane["x_axis"] = new JsonArray(0d, 1d, 0d);
                plane["y_axis"] = new JsonArray(1d, 0d, 0d);
                break;
            case "scale": plane["uv_scale"]![1] = 1d; break;
            case "zero-u": plane["uv_scale"]![0] = 0d; break;
            case "zero-v": plane["uv_scale"]![1] = 0d; break;
            case "non-unit":
                // Equal products at every control cannot make a non-unit axis valid.
                const double factor = 1 + 1e-10;
                plane["x_axis"]![0] = -factor;
                plane["uv_scale"]![0] = plane["uv_scale"]![0]!.GetValue<double>() / factor;
                break;
            case "cylinder": Support(root, 1)["plane"] = plane.DeepClone(); break;
            case "conflict":
                support["revolution"] = JsonNode.Parse("""
                    {"origin":[0,0,0],"x_axis":[1,0,0],"y_axis":[0,1,0],"radius":10,"semi_angle_deg":0}
                    """);
                break;
            case "unknown-placement-field": plane["normal"] = new JsonArray(0d, 0d, -1d); break;
            case "unknown-support-field": support["placement"] = plane.DeepClone(); break;
            default: throw new ArgumentOutOfRangeException(nameof(change));
        }

        var forged = JsonSerializer.SerializeToElement(root);
        await Assert.That(() => BrepConverter.FromSolidCoreRecord(forged)).Throws<InvalidDataException>();
    }

    [Test]
    public async Task Should_check_the_interior_control_and_weights_of_a_degree_elevated_plane()
    {
        var (solid, _) = await SolidCoreReference.ReadRecord("native_exact_analytic",
            "TEDTOOLKIT_NATIVE_EXACT_ANALYTIC_REFERENCE", "line-body");
        var root = JsonNode.Parse(solid.GetRawText())!;
        var support = Support(root, 0);
        // The fixture's first chart is (0,u,v) on the unit square. Elevate U
        // to degree two and represent each control with homogeneous weight two.
        support["plane"] = JsonNode.Parse("""
            {"origin":[0,0,0],"x_axis":[0,1,0],"y_axis":[0,0,1],"uv_scale":[1,1]}
            """);
        var form = support["form"]!;
        form["u_degree"] = 2;
        form["u_count"] = 3;
        form["u_knots"] = new JsonArray(0d, 0d, 0d, 1d, 1d, 1d);
        form["points"] = JsonNode.Parse("[[0,0,0],[0,0,2],[0,1,0],[0,1,2],[0,2,0],[0,2,2]]");
        form["weights"] = new JsonArray(2d, 2d, 2d, 2d, 2d, 2d);
        var record = BrepConverter.FromSolidCoreRecord(JsonSerializer.SerializeToElement(root));
        var definition = (ExactRoundSurfaceRecord)record.Faces[0].SurfaceLabel!;
        await Assert.That(definition.Class).IsEqualTo(ExactRoundClassRecord.Line);
        await Assert.That(definition.First.Form).IsTypeOf<HomogeneousSplineSurfaceRecord>();

        form["points"]![2]![1] = 1.01d;
        var displaced = JsonSerializer.SerializeToElement(root);
        await Assert.That(() => BrepConverter.FromSolidCoreRecord(displaced)).Throws<InvalidDataException>();
        // Restore that Cartesian position with a different weight, leaving the map non-affine.
        form["points"]![2]![1] = 2d;
        form["weights"]![2] = 4d;
        var reweighted = JsonSerializer.SerializeToElement(root);
        await Assert.That(() => BrepConverter.FromSolidCoreRecord(reweighted)).Throws<InvalidDataException>();
    }

    private static async Task<(JsonNode Root, double Volume)> ReadRim(bool reverseU)
    {
        var (solid, native) = await SolidCoreReference.ReadRecord("native_geometry_import",
            "TEDTOOLKIT_NATIVE_GEOMETRY_IMPORT_REFERENCE", "rim-round-body");
        var root = JsonNode.Parse(solid.GetRawText())!;
        var support = Support(root, 0);
        var points = support["form"]!["points"]!;
        // The cap runs toward negative X along U and positive Y along V, both over [0,1].
        var width = points[0]![0]!.GetValue<double>() - points[2]![0]!.GetValue<double>();
        var height = points[1]![1]!.GetValue<double>() - points[0]![1]!.GetValue<double>();
        support["plane"] = new JsonObject
        {
            ["origin"] = points[0]!.DeepClone(),
            ["x_axis"] = new JsonArray(reverseU ? 1d : -1d, 0d, 0d),
            ["y_axis"] = new JsonArray(0d, 1d, 0d),
            ["uv_scale"] = new JsonArray(reverseU ? -width : width, height),
        };
        return (root, native["rim-round"][1]);
    }

    private static JsonNode Support(JsonNode root, int side) =>
        root["faces"]![0]!["surface"]!["definition"]!["exact_round"]!["supports"]![side]!["Nurbs"]!;
}
