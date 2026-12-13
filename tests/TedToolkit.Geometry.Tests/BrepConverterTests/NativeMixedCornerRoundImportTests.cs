// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeMixedCornerRoundImportTests
{
    private const string Fixture = "mixed_corner_tangent_side_rollover";
    private const string Reference = "TEDTOOLKIT_MIXED_CORNER_TANGENT_SIDE_ROLLOVER_REFERENCE";

    [Test]
    public async Task Should_reopen_a_native_round_with_a_zero_taper_cone_support()
    {
        // SolidCore d8b62e4e, final 0.5 mm mixed Cusp rollover captured with the application fixes.
        var (native, observations) = await SolidCoreReference.ReadRecord(Fixture, Reference, "half-solid");
        var expected = observations["radius-0.5-convex-first"];
        var record = BrepConverter.FromSolidCoreRecord(native);
        var exact = record.Faces.Select(face => face.SurfaceLabel).OfType<ExactRoundSurfaceRecord>().Single();
        await Assert.That(exact.Class).IsEqualTo(ExactRoundClassRecord.Circle);
        await Assert.That(exact.Second.Kind).IsEqualTo(BlendSupportKindRecord.Cone);
        await Assert.That(exact.NetKind).IsEqualTo(ExactRoundNetKindRecord.Revolution);

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length))
            .IsEqualTo(((int)expected[2], (int)expected[3], (int)expected[4]));
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expected[1]).Within(5e-5);
    }

    [Test]
    public async Task Should_reject_a_native_round_when_its_zero_taper_support_moves_off_the_round()
    {
        var (native, _) = await SolidCoreReference.ReadRecord(Fixture, Reference, "half-solid");
        var modified = JsonNode.Parse(native.GetRawText())!;
        var exact = modified["faces"]!.AsArray()
            .Select(face => face?["surface"]?["definition"]?["exact_round"])
            .OfType<JsonObject>().Single();
        var form = exact["supports"]![1]!["Nurbs"]!["form"]!;
        var weights = form["weights"]!.AsArray();
        var controls = form["points"]!.AsArray();
        // Translate the still-cylindrical support while retaining the round's authored net.
        for (var i = 0; i < controls.Count; i++)
        {
            var point = controls[i]!.AsArray();
            point[0] = point[0]!.GetValue<double>() + .01 * weights[i]!.GetValue<double>();
        }

        using var wrong = JsonDocument.Parse(modified.ToJsonString());
        var refusal = await Assert.That(() => BrepConverter.FromSolidCoreRecord(wrong.RootElement))
            .Throws<InvalidDataException>();
        await Assert.That(refusal?.Message).Contains("does not certify its authored spline form");
    }
}
