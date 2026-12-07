using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class OffsetSolidTests
{
    private const string Fixture = "round_definition_offsets";
    private const string Reference = "TEDTOOLKIT_ROUND_DEFINITION_OFFSETS_REFERENCE";

    /// <summary>Checks a clipped through hole, an untouched neighboring hole, and the separated-hole control.</summary>
    [Test]
    [Arguments("whole-crossing", 0)]
    [Arguments("whole-uncut", 1)]
    [Arguments("whole-clear", 1)]
    public async Task Should_split_displaced_cap_loops_where_a_bore_reaches_the_side(string name, int holeCount)
    {
        var (raw, observations) = await SolidCoreReference.ReadRecord("crossing_offset_loops", "TEDTOOLKIT_CROSSING_OFFSET_LOOPS_REFERENCE", name + "-input");
        var input = BrepConverter.FromSolidCoreRecord(raw);
        var row = observations[name];
        var record = BrepOperations.OffsetSolid(input, row[1]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length))
            .IsEqualTo(((int)row[3], (int)row[4], (int)row[5]));
        await Assert.That(result.GetVolume(1e-7)).IsEqualTo(row[7]).Within(2e-5);
        await Assert.That(result.GetSurfaceArea(1e-7)).IsEqualTo(row[6]).Within(2e-5);
        var cut = name == "whole-clear" ? 0 : 9 * Math.Acos(1d / 3) - Math.Sqrt(8);
        var disk = 9 * Math.PI - cut + (name == "whole-uncut" ? 6.25 * Math.PI : 0);
        await Assert.That(result.GetVolume(1e-7)).IsEqualTo(3 * (27 * 17 - disk)).Within(2e-5);
        var geometry = result.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(geometry.IsValid).IsTrue().Because(string.Join(", ", geometry.Findings));
        if (name != "whole-clear")
        {
            var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02, maximumEdgeLength: 4)));
            await Assert.That(mesh.OpenEdges).IsEqualTo(0);
            await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
            await Assert.That(mesh.Euler).IsEqualTo(2 - 2 * holeCount);
        }
    }

    /// <summary>Checks the offset refusal when a through-hole wall meets the outer wall along a line.</summary>
    [Test]
    public async Task Should_refuse_when_displaced_cap_loops_only_touch()
    {
        const string name = "whole-tangent";
        var (raw, observations) = await SolidCoreReference.ReadRecord("crossing_offset_loops", "TEDTOOLKIT_CROSSING_OFFSET_LOOPS_REFERENCE", name + "-input");
        var row = observations[name];
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(raw));
        await Assert.That(row[0]).IsEqualTo(1d);
        await Assert.That(() => body.OffsetSolid(row[1])).Throws<BrepOffsetWallsTouchException>();
        await Assert.That(body.CheckTopology()).IsEmpty();
    }

    /// <summary>Checks merged offsets, original definitions and a collapsed edge round on native rectangular bodies.</summary>
    [Test]
    [Arguments("line", "out", .5)]
    [Arguments("line", "in", -.5)]
    [Arguments("line", "deep", -2.5)]
    [Arguments("chord", "out", .5)]
    [Arguments("chord", "in", -.5)]
    [Arguments("chord", "deep", -2.5)]
    public async Task Should_match_native_offset_of_a_blended_box(string blend, string direction, double distance)
    {
        var (raw, samples) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"solid-{blend}-record");
        var original = BrepConverter.FromSolidCoreRecord(raw);
        var source = BrepConverter.ToKernel(original, validateTopology: true);
        var face = new BrepFaceId((int)samples[$"solid-{blend}-index"][0]);
        await Assert.That(source.GetFace(face).SurfaceLabel is ExactRoundFaceLabel).IsTrue();

        var record = BrepOperations.OffsetSolid(original, distance);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await AssertMatchesNativeSolid(result, samples[$"solid-{blend}-{direction}"]);
        await Assert.That(source.Faces.Length).IsEqualTo(7);

        if (blend == "chord")
        {
            var diagonal = new Vector3d(0, 1, 1);
            var planes = result.Faces.ToArray().Where(candidate => candidate.Plane is { } plane &&
                plane.Normal.Cross(diagonal).Length < 1e-10).ToArray();
            await Assert.That(planes.Length).IsEqualTo(1);
            var origin = planes[0].Plane!.Origin;
            await Assert.That(origin.Y + origin.Z).IsEqualTo(48 + distance * Math.Sqrt(2)).Within(1e-9);
        }
        if (blend == "line" && direction == "out")
        {
            var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.025, maximumEdgeLength: 4));
            await Assert.That(HollowCylinderTests.MeasureMesh(mesh).OpenEdges).IsEqualTo(0);
        }
    }

    /// <summary>Checks signed cap and radial displacements of analytic solids against the native executive.</summary>
    [Test]
    [Arguments("solid-cylinder-in", -.5, false)]
    [Arguments("solid-sphere-out", .5, true)]
    public async Task Should_match_native_offset_of_an_analytic_solid(string name, double distance, bool sphere)
    {
        var frame = Frame3d.Identity.Translate(new(3, 4, 5));
        var source = sphere ? BrepPrimitives.CreateSphere(frame, 5) : BrepPrimitives.CreateCylinder(frame, 5, 8);
        var samples = await SolidCoreReference.ReadObservations(Fixture, Reference);
        await AssertMatchesNativeSolid(source.OffsetSolid(distance), samples[name]);
    }

    /// <summary>Checks a circular boss as its floor, cylindrical wall, cap, and optional root round move together.</summary>
    [Test]
    [Arguments("sharp-boss", "in", -.25, false)]
    [Arguments("ring", "out", .25, false)]
    [Arguments("ring", "in", -.25, false)]
    [Arguments("ring", "out", .25, true)]
    public async Task Should_match_native_offset_of_a_circular_boss(string shape, string direction, double distance, bool placed)
    {
        var (raw, samples) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"solid-{shape}-record");
        var source = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(raw), validateTopology: true);
        var originalFrame = Frame3d.Identity;
        if (placed)
        {
            await Assert.That(Frame3d.TryCreate(new(8, 7, -2), new(.6, .8, 0), new(-.48, .36, .8), out originalFrame)).IsTrue();
            source = source.Transform(Transform3d.FromFrame(originalFrame));
        }
        var record = BrepOperations.OffsetSolid(BrepConverter.ToRecord(source), distance);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await AssertMatchesNativeSolid(result, samples[$"solid-{shape}-{direction}"], allowUnenclosedVolume: true, areaRelativeTolerance: 2e-8);

        var cylinder = result.Faces.ToArray().Select(face => face.NurbsForm.RecognizeAnalyticSupport(0))
            .OfType<CylinderSurface3d>().Single();
        await Assert.That(cylinder.Radius).IsEqualTo(3 + distance).Within(1e-8);
        var roof = result.Faces.ToArray().Single(face => face.Loops.Length == 2).Plane!;
        await Assert.That(originalFrame.ToLocal(roof.Origin).Z).IsEqualTo(4 + distance).Within(1e-8);
        if (shape == "ring")
        {
            var width = 20 + 2 * distance;
            var thickness = 4 + 2 * distance;
            var wallRadius = 3 + distance;
            var ballRadius = 1 - distance;
            var plateArea = 2 * width * width + 4 * width * thickness - Math.PI * 16;
            var bossArea = Math.Tau * wallRadius * (5 + distance) + Math.PI * wallRadius * wallRadius;
            var roundArea = Math.Tau * ballRadius * (Math.Tau - ballRadius);
            await Assert.That(result.GetSurfaceArea(1e-9)).IsEqualTo(plateArea + bossArea + roundArea).Within(1e-6);
        }
        if (shape == "ring" && !placed)
        {
            var id = new BrepFaceId((int)samples["solid-ring-index"][0]);
            var oldRound = (ExactRoundFaceLabel)source.GetFace(id).SurfaceLabel!;
            var movedRound = result.Faces.ToArray().Select(face => face.SurfaceLabel).OfType<ExactRoundFaceLabel>().Single();
            await Assert.That(oldRound.Radius).IsEqualTo(1d);
            await Assert.That(movedRound.ClassificationCenter).IsEqualTo(oldRound.ClassificationCenter);
        }
    }

    /// <summary>Checks the pinned extended offset refusal at and beyond the concave round's collapse.</summary>
    [Test]
    [Arguments("collapse", 1d)]
    [Arguments("past", 1.25)]
    public async Task Should_refuse_when_a_concave_round_can_no_longer_join_its_supports(string name, double distance)
    {
        var (raw, samples) = await SolidCoreReference.ReadRecord(Fixture, Reference, "solid-ring-record");
        var source = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(raw), validateTopology: true);
        await Assert.That(samples[$"solid-ring-{name}"][0]).IsEqualTo(-1d);
        await Assert.That(() => source.OffsetSolid(distance)).Throws<InvalidOperationException>();
    }

    /// <summary>Checks face-owned attributes on all six displaced supports across the portable operation.</summary>
    [Test]
    public async Task Should_copy_each_faces_attribute_to_its_displaced_support()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        for (var i = 0; i < source.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            var point = source.GetFaceBounds(id, BrepBoundsMode.Tight).Midpoint;
            var axis = Math.Abs(point.X - 5) > 4 ? 0 : Math.Abs(point.Y - 5) > 4 ? 1 : 2;
            var coordinate = axis == 0 ? point.X : axis == 1 ? point.Y : point.Z;
            var tag = 2 * axis + (coordinate > 5 ? 1 : 0);
            source = source.WithFaceMassAttribute(id, new(tag, 2));
        }

        var record = BrepOperations.OffsetSolid(BrepConverter.ToRecord(source), 1);
        var moved = BrepConverter.ToKernel(record, validateTopology: true);
        var samples = await SolidCoreReference.ReadObservations(Fixture, Reference);
        var tags = new HashSet<int>();
        for (var i = 0; i < moved.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            var attribute = moved.GetFace(id).MassAttribute;
            await Assert.That(attribute.HasValue).IsTrue();
            var tag = (int)attribute!.Value.Density;
            await Assert.That(attribute.Value.Thickness).IsEqualTo(2d);
            await Assert.That(tags.Add(tag)).IsTrue();
            var expected = samples[$"owner-{tag}"];
            var actual = moved.GetFaceBounds(id, BrepBoundsMode.Tight).Midpoint;
            await Assert.That(actual.OffsetFrom(new(expected[0], expected[1], expected[2])).Length).IsLessThan(1e-9);
        }
        await Assert.That(tags.Count).IsEqualTo(6);
        await Assert.That(source.GetVolume()).IsEqualTo(1000d).Within(1e-8);
    }

    /// <summary>Checks that a detached exact chamfer keeps its original chart and drops its previous construction data.</summary>
    [Test]
    public async Task Should_move_a_detached_exact_chamfer_in_its_plane_chart()
    {
        var (raw, samples) = await SolidCoreReference.ReadRecord(Fixture, Reference, "solid-chord-record");
        var source = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(raw), validateTopology: true);
        var face = new BrepFaceId((int)samples["solid-chord-index"][0]);
        var domain = source.GetFace(face).NurbsForm.ActiveSurfaceBounds;
        var (body, closed) = source.OffsetSurfaces([face], .5, 1e-6);
        var output = body.GetFace(new(0));
        var expected = samples["chord-surface"];
        await Assert.That(closed).IsFalse();
        await Assert.That(output.SurfaceLabel is ExactRoundFaceLabel).IsEqualTo(expected[0] != 0);
        await Assert.That(output.NurbsForm.ActiveSurfaceBounds).IsEqualTo(domain);
        var point = output.Surface.Evaluate(domain.U.Evaluate(.45), domain.V.Evaluate(.6));
        await Assert.That(point.OffsetFrom(new(expected[1], expected[2], expected[3])).Length).IsLessThan(1e-8);
        await Assert.That(source.GetFace(face).SurfaceLabel is ExactRoundFaceLabel).IsTrue();
    }

    /// <summary>Checks that a zero offset preserves the snapshot and that cancellation is observed.</summary>
    [Test]
    public async Task Should_preserve_zero_and_observe_cancellation()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        await Assert.That(ReferenceEquals(body, body.OffsetSolid(0))).IsTrue();
        await Assert.That(() => body.OffsetSolid(.5, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static async Task AssertMatchesNativeSolid(Brep result, double[] expected, bool allowUnenclosedVolume = false,
        double areaRelativeTolerance = 0)
    {
        await Assert.That(result.CheckTopology()).IsEmpty();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        var status = result.CheckOutwardSolid().Status;
        await Assert.That(status == BrepSolidCheckStatus.Outward ||
            (expected[5] > 0 || allowUnenclosedVolume) && status == BrepSolidCheckStatus.VolumeUnavailable).IsTrue();
        await Assert.That(result.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(result.Vertices.Length).IsEqualTo((int)expected[2]);
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(expected[3]).Within(1e-5);
        await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(expected[4]).Within(Math.Max(1e-5, areaRelativeTolerance * expected[4]));
        var exact = result.Faces.ToArray().Where(face => face.SurfaceLabel is ExactRoundFaceLabel).ToArray();
        await Assert.That(exact.Length).IsEqualTo((int)expected[5]);
        if (exact.Length == 1 && exact[0].SurfaceLabel is ExactRoundFaceLabel round)
        {
            await Assert.That(round.Radius).IsEqualTo(expected[6]).Within(1e-9);
            await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(round, exact[0].NurbsForm)).IsTrue();
        }
    }
}
