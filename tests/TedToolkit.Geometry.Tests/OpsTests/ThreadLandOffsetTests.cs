// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/tests/kernel_cases.rs::reimport_thread_offset_case
// and the five tilted_thread_offset_* cases in solidcore/tests/kernel_cases/shell.

using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class ThreadLandOffsetTests
{
    private const string RoundedMoved = "31237-offset-tilted-rounded-thread-moved-cap";
    private const string PlainFixed = "31237-offset-tilted-thread-fixed-cap";
    private const double Root = 8.646835306586814;

    [Test]
    [Arguments(RoundedMoved, -.2, 169.8)]
    [Arguments(PlainFixed, -.2, 170d)]
    [Arguments("31237-offset-tilted-thread-unrounded-moved-cap", -.2, 169.8)]
    [Arguments("31237-offset-tilted-rounded-thread-fixed-cap-inward", -.2, 170d)]
    [Arguments("31237-offset-tilted-rounded-thread-fixed-cap-outward", .05, 170d)]
    public async Task Should_reimport_the_signed_lands_shoulder_and_cap(string name, double distance,
        double height, CancellationToken cancellationToken)
    {
        var (source, selection, offset, expected) = Read(name);
        await Assert.That(offset).IsEqualTo(distance);
        var input = JsonSerializer.Serialize(source);
        var result = BrepOperations.OffsetFaces(source, selection, offset, cancellationToken: cancellationToken);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(input);
        var reopened = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result))!;
        reopened.ValidateTopology(requireMatchingTrimParameters: true);
        var solid = BrepConverter.ToKernel(reopened, validateTopology: true);
        var check = BrepOperations.Check(reopened, BrepValidationLevel.Full, cancellationToken: cancellationToken);
        await Assert.That(check.IsValid).IsTrue();
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward).IsTrue();
        await Assert.That(solid.GetMaterialCensus()).IsEqualTo((expected.GetProperty("body_count").GetInt32(), 0));
        var margin = expected.GetProperty("tolerance").GetProperty("abs_mm").GetDouble();
        await Assert.That(solid.GetVolume()).IsEqualTo(expected.GetProperty("volume_mm3").GetDouble()).Within(margin);

        var record = BrepConverter.ToRecord(solid);
        var analytic = Enumerable.Range(0, record.Faces.Length)
            .Where(i => record.Faces[i].Plane != null || record.Faces[i].SurfaceLabel != null)
            .Select(i => (Face: record.Faces[i], Support: DatumOperations.GetFaceAnalytic(record, new(i)))).ToArray();
        foreach (var radius in new[] { 10 + offset, Root + offset })
            await Assert.That(analytic.Any(item => item.Support is AnalyticSurfaceDefinition.Cylinder cylinder &&
                Math.Abs(cylinder.Radius - radius) < 1e-5)).IsTrue();
        foreach (var z in new[] { 155, height })
            await Assert.That(analytic.Any(item => item.Support is AnalyticSurfaceDefinition.Plane plane &&
                Math.Abs(plane.Point.Z - z) < 1e-5 && Math.Abs(plane.Normal.X) < 1e-5 &&
                Math.Abs(plane.Normal.Y) < 1e-5)).IsTrue();
        if (name == RoundedMoved)
            await Assert.That(analytic.Any(item =>
                item.Face.SurfaceLabel is ExactRoundSurfaceRecord { Class: ExactRoundClassRecord.Circle } &&
                item.Support is AnalyticSurfaceDefinition.Torus torus &&
                Math.Abs(torus.Center.Z - 168) < 1e-5 && Math.Abs(torus.MajorRadius - 8) < 1e-5 &&
                Math.Abs(torus.MinorRadius - 1.8) < 1e-5)).IsTrue();
    }

    [Test]
    public async Task Should_move_the_flanks_along_the_screw_normals_on_the_original_turn(CancellationToken cancellationToken)
    {
        var (source, selection, _, _) = Read(PlainFixed);
        const double distance = -.125;
        Array.Reverse(selection);
        var moved = BrepOperations.OffsetFacesWithHistory(source, selection, distance, cancellationToken: cancellationToken);
        var before = BrepConverter.ToKernel(source);
        var after = BrepConverter.ToKernel(moved.Body, validateTopology: true);
        moved.History.ValidateCounts(new(after.Faces.Length, after.Edges.Length), [new(before.Faces.Length, before.Edges.Length)]);
        var checkedFlanks = 0;
        foreach (var id in selection)
        {
            var sweep = before.GetFace(id).ScrewSweepDefinition;
            if (sweep == null)
                continue;
            checkedFlanks++;
            await Assert.That(moved.History.Faces[id.Index].Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Face(0, id.Index));
            await Assert.That(moved.Body.Faces[id.Index].ScrewSweep).IsNull();
            var surface = after.GetFace(id).Surface;
            for (var i = 1; i < 10; i++)
            {
                var u = sweep.Domain.U.Evaluate(i / 10d);
                var (point, du, dv) = sweep.EvaluateWithDerivatives(u, sweep.Domain.V.Midpoint);
                var normal = dv.Cross(du);
                var expected = point.Along(normal, distance / normal.Length);
                // Both source profiles start on the positive Y meridian. Unwrap the displaced
                // point on the same turn, accounting for the normal's azimuthal component.
                var angle = Math.Atan2(-expected.X, expected.Y);
                angle += Math.Tau * Math.Round((u - angle) / Math.Tau);
                var v = (double.Hypot(expected.X, expected.Y) - Root - distance) / (10 - Root);
                if (dv.Z < 0 && dv.X * point.X + dv.Y * point.Y < 0)
                    v = 1 - v;
                await Assert.That(surface.Evaluate(angle, v).OffsetFrom(expected).Length).IsLessThan(1e-5);
            }
        }
        await Assert.That(checkedFlanks).IsEqualTo(2);
    }

    [Test]
    public async Task Should_refuse_a_partial_land_or_a_collapsed_crest_and_honor_cancellation(CancellationToken cancellationToken)
    {
        var (source, selection, _, _) = Read(PlainFixed);
        await Assert.That(() => BrepOperations.OffsetFaces(source, selection[1..], -.125, cancellationToken: cancellationToken))
            .Throws<NotSupportedException>();
        await Assert.That(() => BrepOperations.OffsetFaces(source, selection, -.5, cancellationToken: cancellationToken))
            .Throws<NotSupportedException>();
        using var canceled = new CancellationTokenSource();
        canceled.Cancel();
        await Assert.That(() => BrepOperations.OffsetFaces(source, selection, -.125, cancellationToken: canceled.Token))
            .Throws<OperationCanceledException>();
    }

    private static (BrepRecord Body, BrepFaceId[] Selection, double Distance, JsonElement Expected) Read(string name)
    {
        var folder = Path.Combine(AppContext.BaseDirectory, "Reference");
        using var entry = JsonDocument.Parse(File.ReadAllText(Path.Combine(folder, name + ".json")));
        var data = entry.RootElement;
        var operation = data.GetProperty("calls").EnumerateArray().Single(call => call.GetProperty("op").GetString() == "offset_faces");
        var parameters = operation.GetProperty("params");
        var selection = parameters.GetProperty("faces").GetProperty("picked").EnumerateArray()
            .Select(face => new BrepFaceId(face.GetProperty("index").GetInt32())).ToArray();
        using var file = File.OpenRead(Path.Combine(folder, data.GetProperty("records").GetString()!));
        using var zip = new GZipStream(file, CompressionMode.Decompress);
        using var records = JsonDocument.Parse(zip);
        var body = BrepConverter.FromSolidCoreRecord(records.RootElement.GetProperty(operation.GetProperty("inputs")[0].GetString()!));
        return (body, selection, parameters.GetProperty("distance").GetDouble(), data.GetProperty("expected").Clone());
    }
}
