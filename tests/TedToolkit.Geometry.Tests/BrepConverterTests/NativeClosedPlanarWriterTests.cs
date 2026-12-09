// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Compares the closed planar output with native_binary_brep.rs's independently written box.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeClosedPlanarWriterTests
{
    /// <summary>Writes a closed box with one shared shell, canonical radial pairs and exact plane and line carriers.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_write_a_fresh_closed_box_with_exact_native_carriers(bool translated)
    {
        var location = translated ? new Vector3d(7, -2, 1) : default;
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity.Translate(location), 2, 3, 4));
        await Assert.That(record.Edges.Any(edge => edge.IsRayTraversalReversed)).IsTrue();

        var file = BrepConverter.ToSolidCoreNative(record);
        var bytes = file.Encode();
        var decoded = SolidCoreNativeBrepFile.Decode(bytes);
        await CheckNativeBox(decoded.Solid);
        await Assert.That(decoded.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsFalse();
        var imported = BrepConverter.FromSolidCoreNative(decoded);
        var body = await CheckManagedBox(imported, location);
        foreach (var loopId in body.Loops.ToArray().Select((_, index) => new BrepLoopId(index)))
        {
            var faceId = imported.Faces.Select((face, index) => (face, index)).Single(item => item.face.Loops.Contains(loopId.Index)).index;
            var surface = body.GetFace(new(faceId)).Surface;
            foreach (var use in body.GetLoop(loopId).Edges.ToArray())
            {
                var uv = body.EvaluateParameterCurve(use, .375);
                var space = body.EvaluateEdgeUse(use, .375);
                var point = surface.Evaluate(uv.X, uv.Y);
                await Assert.That(point).IsEqualTo(space);
            }
        }
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(imported).Encode())).IsTrue();
    }

    /// <summary>Re-exports the pinned archived native box through its portable geometry record.</summary>
    [Test]
    public async Task Should_reexport_the_archived_native_box_geometry()
    {
        var (wire, _) = await SolidCoreReference.ReadRecord("native_binary_brep", "TEDTOOLKIT_NATIVE_BINARY_BREP_REFERENCE", "box-wire");
        var source = SolidCoreNativeBrepFile.Decode(System.Convert.FromHexString(wire.GetString()!));
        await CheckNativeBox(source.Solid);
        var portable = BrepConverter.FromSolidCoreNative(source);
        await Assert.That(portable.Regions[0].Shells[0].IsReversed).IsTrue();
        var preserveBoundaries = source.Metadata.GetProperty("preserve_boundaries").GetBoolean();
        var output = BrepConverter.ToSolidCoreNative(portable, preserveBoundaries);
        await Assert.That(output.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsEqualTo(preserveBoundaries);
        await Assert.That(output.Metadata.GetProperty("face_sources").ValueKind).IsEqualTo(JsonValueKind.Null);
        await CheckNativeBox(output.Solid);
        _ = await CheckManagedBox(BrepConverter.FromSolidCoreNative(SolidCoreNativeBrepFile.Decode(output.Encode())), default);
    }

    /// <summary>Refuses a Full-valid affine shear that native planes cannot represent with their existing charts.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_nonorthogonal_native_plane_axes(bool throughPoints)
    {
        var shear = new Transform3d(default, new(1, 0, 0), new(.25, 1, 0), new(0, 0, 1));
        var sheared = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4).Transform(shear);
        var record = BrepConverter.ToRecordWithRadialUses(sheared);
        if (throughPoints)
            record = record with { Faces = [.. record.Faces.Select(AsPlaneThroughPoints)] };
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetVolume()).IsEqualTo(24).Within(1e-8);
        await Assert.That(() => BrepConverter.ToSolidCoreNative(record)).Throws<NotSupportedException>()
            .WithMessageMatching("*orthogonal plane axes*");

        static FaceRecord AsPlaneThroughPoints(FaceRecord face)
        {
            var plane = (PlaneSurfaceRecord)face.Plane!;
            var origin = plane.Origin;
            return face with
            {
                Plane = new PlaneThroughPointsRecord(origin, Add(origin, plane.AxisU), Add(origin, plane.AxisV)),
            };
        }

        static Coordinate3 Add(Coordinate3 first, Coordinate3 second) =>
            new(first.X + second.X, first.Y + second.Y, first.Z + second.Z);
    }

    /// <summary>Refuses a partial cylinder outside the supported closed native shapes.</summary>
    [Test]
    public async Task Should_refuse_a_partial_cylinder()
    {
        var cylinder = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3, 15, 185));
        await Assert.That(() => BrepConverter.ToSolidCoreNative(cylinder)).Throws<NotSupportedException>();
    }

    private static async Task CheckNativeBox(JsonElement solid)
    {
        var regions = solid.GetProperty("regions");
        var shells = solid.GetProperty("shells");
        var nativeFaces = solid.GetProperty("faces");
        var nativeEdges = solid.GetProperty("edges");
        await Assert.That(regions.GetArrayLength()).IsEqualTo(2);
        await Assert.That(shells.GetArrayLength()).IsEqualTo(1);
        await Assert.That(nativeFaces.GetArrayLength()).IsEqualTo(6);
        await Assert.That(nativeEdges.GetArrayLength()).IsEqualTo(12);
        await Assert.That(solid.GetProperty("vertices").GetArrayLength()).IsEqualTo(8);
        foreach (var region in regions.EnumerateArray())
        {
            await Assert.That(region.GetProperty("void").GetBoolean()).IsFalse();
            await Assert.That(region.GetProperty("shells").GetArrayLength()).IsEqualTo(1);
            await Assert.That(region.GetProperty("shells")[0].GetInt32()).IsEqualTo(0);
        }
        var uses = shells[0].GetProperty("faces");
        for (var face = 0; face < nativeFaces.GetArrayLength(); face++)
        {
            await Assert.That(uses[face].GetProperty("face").GetInt32()).IsEqualTo(face);
            await Assert.That(uses[face].GetProperty("forward").GetBoolean()).IsTrue();
            await Assert.That(nativeFaces[face].GetProperty("surface").GetProperty("kind").GetString()).IsEqualTo("plane");
        }
        for (var index = 0; index < nativeEdges.GetArrayLength(); index++)
        {
            var edge = nativeEdges[index];
            var curve = edge.GetProperty("curve");
            var start = curve.GetProperty("start");
            var end = curve.GetProperty("end");
            await Assert.That(curve.GetProperty("kind").GetString()).IsEqualTo("line");
            await Assert.That(end[0].GetDouble() - start[0].GetDouble() + end[1].GetDouble() - start[1].GetDouble() +
                end[2].GetDouble() - start[2].GetDouble()).IsGreaterThan(0);
            var radial = edge.GetProperty("uses");
            await Assert.That(radial.GetArrayLength()).IsEqualTo(2);
            await Assert.That(radial[0].GetProperty("face").GetInt32()).IsLessThan(radial[1].GetProperty("face").GetInt32());
            foreach (var use in radial.EnumerateArray())
            {
                var face = nativeFaces[use.GetProperty("face").GetInt32()];
                var trim = face.GetProperty("loops")[use.GetProperty("loop").GetInt32()]
                    .GetProperty("edges")[use.GetProperty("position").GetInt32()];
                await Assert.That(trim.GetProperty("edge").GetInt32()).IsEqualTo(index);
                await Assert.That(use.GetProperty("upper").GetBoolean()).IsEqualTo(!trim.GetProperty("forward").GetBoolean());
            }
        }
    }

    private static async Task<Brep> CheckManagedBox(BrepRecord record, Vector3d location)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetVolume()).IsEqualTo(24).Within(1e-8);
        await Assert.That(body.GetSurfaceArea()).IsEqualTo(52).Within(1e-8);
        await Assert.That(body.ClassifyPoint(new(location.X + 1, location.Y + 1.5, location.Z + 2), includeBoundary: false).Region)
            .IsEqualTo(new BrepRegionId(1));
        await Assert.That(body.ClassifyPoint(new(location.X - 1, location.Y + 1.5, location.Z + 2), includeBoundary: false).Region)
            .IsEqualTo(new BrepRegionId(0));
        return body;
    }
}
