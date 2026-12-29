// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts #25628 and #25627 from solidcore-ops/tests/{blend_chamfer_corner,measure}.rs.

using System.IO.Compression;
using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class RoundedNotchChamferTests
{
    private const string SplineRim = "issue_25628_notched_spline_rim.record.json.gz";

    [Test]
    public async Task Should_chamfer_the_notch_through_the_round_in_both_pick_orders()
    {
        using var input = await Read(SplineRim);
        var stock = BrepConverter.FromSolidCoreRecord(input.RootElement);
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var original = JsonSerializer.Serialize(stock);
        var solid = BrepConverter.ToKernel(stock, validateTopology: true);
        var before = solid.GetVolume(1e-12);
        var size = ChamferSize.FromSetbacks(.4, .198);
        Vector3d up = new(0, 0, 1);
        const double rim = 90.000_054_7;
        var back = new Point3d(0, 89.76, 1);
        var quarter = .2 * Math.Sin(Math.PI / 4);
        Point3d Top(int sign) => new(.24 * sign, 89.78, 1);
        Point3d Arc(int sign) => new(.24 * sign, rim - .2 + quarter, .8 + quarter);
        Point3d Side(int sign) => new(.24 * sign, rim, .65);

        var app = await Cut([back, Arc(-1), Arc(1), Top(-1), Side(-1), Top(1), Side(1)]);
        var chain = await Cut([back, Top(-1), Arc(-1), Side(-1), Top(1), Arc(1), Side(1)]);
        await Assert.That(app.Counts).IsEqualTo(chain.Counts);
        await Assert.That(app.Counts).IsEqualTo((16, 35, 21));
        await Assert.That(Math.Abs(app.Removed - chain.Removed)).IsLessThanOrEqualTo(1e-6);

        // Pappus gives the quarter turn's volume. Each reflex corner also
        // removes a square pyramid bounded by the two extended mitres.
        const double area = .4 * .198 / 2;
        const double mitre = .198 * .4 * .4 / 3;
        const double turn = area * (.2 - .198 / 3) * (Math.PI / 2);
        const double oneSide = area * (rim - .2 - 89.76) + turn + area * .3;
        const double expected = area * .48 + 2 * mitre + 2 * oneSide;
        await Assert.That(Math.Abs(app.Removed - expected)).IsLessThanOrEqualTo(1e-4);

        // In the original record 4 is the cap, 1 and 3 are the two rounds,
        // and 2 is their common upright wall. Name them independently of +Z.
        int[] first = [4, 4, 1, 2, 4, 3, 2];
        var named = chain.Picked.Select((id, i) => new BrepChamferRequest(id, new(first[i]), size)).ToArray();
        await Assert.That(BrepOperations.TryChamferSplineNotchRim(stock, named, out var result, out var faces)).IsTrue();
        await Assert.That(faces.Distinct().Count()).IsEqualTo(7);
        var namedVolume = BrepConverter.ToKernel(result!, validateTopology: true).GetVolume(1e-12);
        await Assert.That(Math.Abs(before - namedVolume - app.Removed)).IsLessThanOrEqualTo(1e-6);
        var oversized = ChamferSize.FromSetbacks(.4, .21);
        var beyond = named.Select(request => request with { Size = oversized }).ToArray();
        await Assert.That(BrepOperations.TryChamferSplineNotchRim(stock, beyond, out var invalid, out var absent)).IsFalse();
        await Assert.That(invalid).IsNull();
        await Assert.That(absent.IsEmpty).IsTrue();

        var partial = chain.Picked[..^1];
        await Assert.That(BrepOperations.TryChamferSplineNotchRimFacing(stock, partial, up, size, out var refused,
            out var none)).IsFalse();
        await Assert.That(refused).IsNull();
        await Assert.That(none.IsEmpty).IsTrue();
        await Assert.That(() => BrepOperations.TryChamferSplineNotchRimFacing(stock, [.. partial, partial[0]], up,
            size, out _, out _)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.TryChamferSplineNotchRimFacing(stock, partial, up, size, out _, out _,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(original);

        async Task<(double Removed, (int, int, int) Counts, BrepEdgeId[] Picked)> Cut(Point3d[] picks)
        {
            var edges = solid.PickEdges(picks, 1e-3);
            await Assert.That(edges.Miss).IsNull();
            await Assert.That(edges.Picked.Distinct().Count()).IsEqualTo(7);
            await Assert.That(BrepOperations.TryChamferSplineNotchRimFacing(stock, edges.Picked.AsSpan(), up, size,
                out var record, out var ids)).IsTrue();
            await Assert.That(ids.Distinct().Count()).IsEqualTo(7);
            record!.ValidateTopology(requireMatchingTrimParameters: true);
            var body = BrepConverter.ToKernel(record, validateTopology: true);
            await Assert.That(body.IsManifoldSolid).IsTrue();
            await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(body.Faces.ToArray().Count(face => face.ProceduralBlend is not null)).IsEqualTo(2);
            foreach (var id in ids)
                await Assert.That(body.GetLoop(body.GetFace(id).Loops[0]).TrimCount).IsEqualTo(4);
            return (before - body.GetVolume(1e-12), (body.Faces.Length, body.Edges.Length, body.Vertices.Length),
                edges.Picked.ToArray());
        }
    }

    [Test]
    public async Task Should_reject_a_displaced_rail_or_an_interior_section_control()
    {
        using var input = await Read(SplineRim);
        var stock = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(input.RootElement));
        var blend = stock.GetFace(new(1)).ProceduralBlend!;
        var form = blend.NurbsForm;
        var wrongSection = BSplineSurface.CreateUnclamped(3, 2, form.ControlPoints, form.KnotsU,
            [-2, -1, 0, 1, 2, 3], form.Weights);
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(wrongSection, null);
        await Assert.That(() => sheet.WithProceduralBlend(new(0), blend)).Throws<ArgumentException>();

        var root = JsonNode.Parse(input.RootElement.GetRawText())!;
        var net = root["faces"]![1]!["nurbs"]!["homogeneous"]!.AsArray();
        foreach (var (row, column) in new[] { (0, 0), (net.Count / 2, 1) })
        {
            var control = net[row]![column]!;
            var x = control[0]!.GetValue<double>();
            control[0] = x + .01;
            var changed = JsonSerializer.SerializeToElement(root);
            await Assert.That(() => BrepConverter.FromSolidCoreRecord(changed)).Throws<InvalidDataException>();
            control[0] = x;
        }
    }

    [Test]
    public async Task Should_preserve_the_notched_cylinder_measurements_after_translation()
    {
        using var input = await Read("issue_25627_notched_rim_chamfer.record.json.gz");
        var stock = BrepConverter.FromSolidCoreRecord(input.RootElement);
        var solid = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That(solid.TryGetMassProperties(1, default, out var here, 1e-8)).IsTrue();
        await Assert.That(here.Volume).IsGreaterThan(74428.2);
        await Assert.That(here.Volume).IsLessThan(75292.8);
        foreach (var x in new[] { 1000d, 5000d, 10000d })
        {
            var moved = solid.Transform(Transform3d.CreateTranslation(new(x, 0, 0)));
            await Assert.That(moved.TryGetMassProperties(1, default, out var there, 1e-8)).IsTrue();
            await Near(there.Volume, here.Volume);
            await Near(there.SurfaceArea, here.SurfaceArea);
            await Near(there.Centroid.X, here.Centroid.X + x);
        }

        // The change of contact units must still detect a damaged chamfer.
        var root = JsonNode.Parse(input.RootElement.GetRawText())!;
        var control = root["faces"]![0]!["nurbs"]!["points"]![0]![0]!;
        control[0] = control[0]!.GetValue<double>() + .01;
        var changed = JsonSerializer.SerializeToElement(root);
        await Assert.That(() => BrepConverter.FromSolidCoreRecord(changed)).Throws<InvalidDataException>();

        static async Task Near(double actual, double expected) =>
            await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(1e-8 * Math.Max(Math.Abs(expected), 1));
    }

    private static async Task<JsonDocument> Read(string file)
    {
        await using var stream = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", file));
        await using var gzip = new GZipStream(stream, CompressionMode.Decompress);
        return await JsonDocument.ParseAsync(gzip);
    }
}
