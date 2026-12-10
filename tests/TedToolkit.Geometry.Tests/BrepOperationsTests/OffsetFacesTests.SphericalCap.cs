// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the cut-ball cap move and its PastSide refusal in solidcore-ops/src/offset/tests.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed partial class OffsetFacesTests
{
    /// <summary>Moves a planar disk on its unchanged sphere and rebuilds the exact trimmed rim.</summary>
    [Test]
    [Arguments(true, 10d)]
    [Arguments(false, 10d)]
    [Arguments(false, -10d)]
    public async Task Should_move_the_planar_cap_of_a_sphere(bool booleanStock, double distance)
    {
        var stock = CutSphereStock(booleanStock);
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        var original = JsonSerializer.Serialize(record);
        var disk = CutSphereDisk(stock);
        await CheckCutSphere(stock, 30);

        var output = BrepOperations.OffsetFaces(record, [disk], distance);
        output.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(output, validateTopology: true);
        var direct = stock.OffsetFaces([disk], distance);
        await Assert.That(JsonSerializer.Serialize(output))
            .IsEqualTo(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(direct)));
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(original);
        var originalSphere = stock.Faces.ToArray().Select(face => face.SurfaceLabel).OfType<SphereFaceLabel>().Single();
        await Assert.That(body.Faces.ToArray().Select(face => face.SurfaceLabel).OfType<SphereFaceLabel>().Single())
            .IsEqualTo(originalSphere);
        await CheckCutSphere(body, 30 + distance);
    }

    /// <summary>Reports a cap move beyond the far pole and refuses an inward move that consumes the cell.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(2048d)]
    public async Task Should_refuse_a_planar_cap_move_past_either_sphere_pole(double centerZ)
    {
        var body = CutSphereStock(booleanStock: false, centerZ);
        var disk = CutSphereDisk(body);
        var source = BrepConverter.ToRecordWithRadialUses(body);
        var original = JsonSerializer.Serialize(source);
        var error = await Assert.That(() => BrepOperations.OffsetFaces(source, [disk], 25))
            .Throws<BrepOffsetPastSideException>();
        await Assert.That(error?.Message).IsEqualTo(
            "The displaced cap reaches the opposite pole. The distance to that pole is 20.");
        await Assert.That(error?.Face).IsEqualTo(disk);
        await Assert.That(error?.Distance).IsEqualTo(25d);
        await Assert.That(error?.LargestDistance is double largest && Math.Abs(largest - 20) <= 1e-9).IsTrue();
        await Assert.That(() => BrepOperations.OffsetFaces(source, [disk], -81)).Throws<InvalidOperationException>()
            .WithMessageMatching("*consumes the spherical cell*");
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
    }

    /// <summary>Preserves the ordinary refusal within the pole's unresolved tolerance band.</summary>
    [Test]
    [Arguments(20 - Brep.DefaultTolerance / 2, 0d)]
    [Arguments(20d, 0d)]
    [Arguments(20 + Brep.DefaultTolerance / 2, 0d)]
    [Arguments(20 + Brep.DefaultTolerance, 0d)]
    [Arguments(20 + Brep.DefaultTolerance, 2048d)]
    public async Task Should_refuse_a_spherical_cap_in_the_pole_tolerance_band(double distance, double centerZ)
    {
        var body = CutSphereStock(booleanStock: false, centerZ);
        var source = BrepConverter.ToRecordWithRadialUses(body);
        var disk = CutSphereDisk(body);
        var error = await Assert.That(() => BrepOperations.OffsetFaces(source, [disk], distance))
            .Throws<NotSupportedException>();
        await Assert.That(error?.GetType()).IsEqualTo(typeof(NotSupportedException));
        await Assert.That(error?.Message).IsEqualTo(
            "The displaced cap reaches the opposite pole. The distance to that pole is 20.");
    }

    /// <summary>Refuses a nonzero relative move that rounds to the original disk in world coordinates.</summary>
    [Test]
    public async Task Should_refuse_a_spherical_cap_move_below_placed_coordinate_resolution()
    {
        const double centerZ = 4096;
        var small = Math.ScaleB(1, -46);
        var stock = CutSphereStock(booleanStock: false, centerZ: centerZ);
        var disk = CutSphereDisk(stock);
        var source = BrepConverter.ToRecordWithRadialUses(stock);
        var original = JsonSerializer.Serialize(source);
        await CheckCutSphere(stock, 30, centerZ);
        await Assert.That(30 + small > 30).IsTrue();
        await Assert.That(centerZ + (30 + small)).IsEqualTo(centerZ + 30);
        await Assert.That(() => BrepOperations.OffsetFaces(source, [disk], small)).Throws<ArithmeticException>()
            .WithMessageMatching("*world coordinates*");
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(original);
        var moved = BrepOperations.OffsetFaces(source, [disk], 10);
        moved.ValidateTopology(requireMatchingTrimParameters: true);
        await CheckCutSphere(BrepConverter.ToKernel(moved, validateTopology: true), 40, centerZ);
    }

    /// <summary>Checks the emitted oblique disk's controls when a stored displacement is too small to move them.</summary>
    [Test]
    public async Task Should_refuse_a_spherical_cap_move_below_oblique_disk_resolution()
    {
        if (!Frame3d.TryReadOrthonormalAxes(default, new(.6, .8, 0), new(0, 0, 1), out var frame))
            throw new InvalidOperationException("The oblique pole frame could not be constructed.");
        var stock = BrepPrimitives.CreateSphericalCapCell(frame, 50, .25, Brep.DefaultTolerance);
        var disk = CutSphereDisk(stock);
        var source = BrepConverter.ToRecordWithRadialUses(stock);
        await Assert.That(() => BrepOperations.OffsetFaces(source, [disk], Math.ScaleB(1, -52)))
            .Throws<ArithmeticException>().WithMessageMatching("*world coordinates*");
        var control = BrepOperations.OffsetFaces(source, [disk], .125);
        control.ValidateTopology(requireMatchingTrimParameters: true);
        var moved = BrepConverter.ToKernel(control, validateTopology: true);
        var rim = moved.GetEdge(moved.GetFaceEdgeIds(CutSphereDisk(moved)).Single());
        var witness = rim.Curve.Evaluate(rim.Interval.Min);
        await Assert.That(witness.GetSignedProjection(frame.Origin, frame.ZAxis)).IsEqualTo(.125).Within(1e-9);
    }

    /// <summary>Refuses a close authored radius contradicted by the stationary face's held net.</summary>
    [Test]
    public async Task Should_refuse_a_spherical_cap_move_with_an_uncertified_radius_label()
    {
        var stock = CutSphereStock(booleanStock: false);
        var disk = CutSphereDisk(stock);
        var source = BrepConverter.ToRecordWithRadialUses(stock);
        var dome = 1 - disk.Index;
        var face = source.Faces[dome];
        var sphere = (SphereSurfaceRecord)face.SurfaceLabel!;
        var wrongRadius = sphere.Radius + Brep.DefaultTolerance / 128;
        var wrong = source with
        {
            Faces = source.Faces.SetItem(dome, face with { SurfaceLabel = sphere with { Radius = wrongRadius } }),
        };
        wrong.ValidateTopology(requireMatchingTrimParameters: true);
        var authored = BrepConverter.ToKernel(wrong, validateTopology: true);
        var label = (SphereFaceLabel)authored.Faces[dome].SurfaceLabel!;
        await Assert.That(label.Radius).IsEqualTo(wrongRadius);
        await Assert.That(authored.Faces[dome].Surface.LiesOnAnalyticSupport(new SphereSurface3d(label.Frame, label.Radius)))
            .IsFalse();
        var original = JsonSerializer.Serialize(wrong);
        await Assert.That(() => BrepOperations.OffsetFaces(wrong, [disk], 10)).Throws<NotSupportedException>()
            .WithMessageMatching("*authored spherical support disagrees*");
        await Assert.That(JsonSerializer.Serialize(wrong)).IsEqualTo(original);
    }

    /// <summary>Uses model-space reach to reject a nearly aligned label that changes the rim anchor.</summary>
    [Test]
    public async Task Should_refuse_a_spherical_cap_move_that_would_reanchor_a_large_rim()
    {
        const double radius = 1e6;
        const double turn = 5e-13;
        var stock = CutSphereStock(booleanStock: false, radius: radius);
        var disk = CutSphereDisk(stock);
        var source = BrepConverter.ToRecordWithRadialUses(stock);
        var dome = 1 - disk.Index;
        var face = source.Faces[dome];
        var sphere = (SphereSurfaceRecord)face.SurfaceLabel!;
        var turned = sphere.Frame with { XAxis = new(1, -turn, 0), YAxis = new(-turn, -1, 0) };
        var wrong = source with
        {
            Faces = source.Faces.SetItem(dome, face with { SurfaceLabel = sphere with { Frame = turned } }),
        };
        wrong.ValidateTopology(requireMatchingTrimParameters: true);
        var control = BrepOperations.OffsetFaces(source, [disk], 10);
        control.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(control.Faces.Select(item => item.SurfaceLabel).OfType<SphereSurfaceRecord>().Single())
            .IsEqualTo(sphere);
        await Assert.That(() => BrepOperations.OffsetFaces(wrong, [disk], 10)).Throws<NotSupportedException>()
            .WithMessageMatching("*cannot preserve the retained rim*");
    }

    private static Brep CutSphereStock(bool booleanStock, double centerZ = 0, double radius = 50)
    {
        if (booleanStock)
        {
            var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, radius);
            var tool = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-60, -60, 30)), 120, 120, 40);
            var cut = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(sphere),
                BrepConverter.ToRecordWithRadialUses(tool), BrepBooleanOperation.Difference, Brep.DefaultTolerance);
            cut.ValidateTopology(requireMatchingTrimParameters: true);
            return BrepConverter.ToKernel(cut, validateTopology: true);
        }
        if (!Frame3d.TryCreateFromStep(new(0, 0, centerZ), new(0, 0, -1), new(1, 0, 0), out var frame))
            throw new InvalidOperationException("The retained pole frame could not be constructed.");
        return BrepPrimitives.CreateSphericalCapCell(frame, radius, -.6 * radius, Brep.DefaultTolerance);
    }

    private static BrepFaceId CutSphereDisk(Brep body) => Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
        .Single(id => IsPlanar(body.GetFace(id)));

    private static bool IsPlanar(BrepFace face) => face.Plane is not null ||
        face.Surface.TryRecognizeAnalyticSupport(0, out var support) && support.IsCertified && support.Support is PlanarSurface3d;

    private static async Task CheckCutSphere(Brep body, double level, double centerZ = 0)
    {
        const double radius = 50;
        var report = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(report.IsValid).IsTrue().Because(string.Join(" | ", report.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((2, 2, 2));
        var disk = CutSphereDisk(body);
        var rim = body.GetEdge(body.GetFaceEdgeIds(disk).Single());
        await Assert.That(rim.StartVertex).IsEqualTo(rim.EndVertex);
        var rimRadius = Math.Sqrt((radius - level) * (radius + level));
        for (var i = 0; i <= 8; i++)
        {
            var point = rim.Curve.Evaluate(rim.Interval.Evaluate(i / 8d));
            await Assert.That(point.Z).IsEqualTo(centerZ + level).Within(1e-8);
            await Assert.That(double.Hypot(point.X, point.Y)).IsEqualTo(rimRadius).Within(1e-8);
        }
        var expected = Math.PI * Math.Pow(radius + level, 2) * (2 * radius - level) / 3;
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expected).Within(1e-3);
        await ClassifyMaterial(level - .5, isVoid: false);
        await ClassifyMaterial(level + .5, isVoid: true);

        async Task ClassifyMaterial(double z, bool isVoid)
        {
            var region = body.ClassifyPoint(new(1, 2, centerZ + z), includeBoundary: false).Region;
            await Assert.That(region.HasValue).IsTrue();
            await Assert.That(body.Regions[region.GetValueOrDefault().Index].IsVoid).IsEqualTo(isVoid);
        }
    }
}
