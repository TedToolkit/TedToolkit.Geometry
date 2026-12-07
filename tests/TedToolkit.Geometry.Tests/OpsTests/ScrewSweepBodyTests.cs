using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class ScrewSweepBodyTests
{
    private static readonly Point3d Origin = new(1, -2, 3);
    private static readonly Vector3d Axis = new(0, 0, 2);
    private static readonly CurveRecord[] Profile =
    [
        new SegmentRecord(new(3, -2, 3), new(4, -2, 3)),
        new SegmentRecord(new(4, -2, 3), new(4, -2, 3.5)),
        new SegmentRecord(new(4, -2, 3.5), new(3, -2, 3.5)),
        new SegmentRecord(new(3, -2, 3.5), new(3, -2, 3)),
    ];

    [Test]
    [Arguments("constant", 0.7)]
    [Arguments("radial", 0.7)]
    [Arguments("multi-turn", 1.3)]
    public async Task Should_match_the_pinned_capped_screw_sweep_through_record_exchange(string name, double turns)
    {
        var native = (await CurvatureSampleReference.Read())["screw-sweep-body-" + name];
        var radial = name == "radial";
        var record = BrepOperations.SweepScrew(Profile, Origin, Axis, radial ? -2.8 : 2.8, turns,
            radial ? [(0.08, 0.1), (0.33, -0.22), (0.63, 0.35)] : [], tolerance: 0.0005);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var definitions = BrepOperations.GetScrewSweepDefinitions(record);
        await Assert.That(definitions.Count(definition => definition is not null)).IsGreaterThan(0);
        await Assert.That(body.Faces.ToArray().Count(face => face.ScrewSweepDefinition is not null))
            .IsEqualTo(definitions.Count(definition => definition is not null));
        await Assert.That(body.Faces.ToArray().All(face => face.ProceduralSweep is null)).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Regions.Length).IsEqualTo((int)native[3]);
        await Assert.That(record.Faces.Count(face => face.SurfaceLabel is CylinderSurfaceRecord)).IsEqualTo((int)native[4]);
        await Assert.That(body.Faces.ToArray().Count(face => face.Surface.IsPlanar())).IsEqualTo((int)native[5]);
        var measure = BrepOperations.Measure(record, 1e-7);
        await Assert.That(measure.SurfaceArea).IsEqualTo(native[6]).Within(0.005);
        await Assert.That(measure.Volume).IsEqualTo(native[7]).Within(0.002);
        var bounds = body.GetBounds(BrepBoundsMode.Tight);
        await Assert.That(bounds.Min.OffsetFrom(new(native[8], native[9], native[10])).Length).IsLessThan(0.002);
        await Assert.That(bounds.Max.OffsetFrom(new(native[11], native[12], native[13])).Length).IsLessThan(0.002);
    }

    [Test]
    public async Task Should_exchange_and_adopt_screw_wall_definitions_without_trusting_a_claimed_bound()
    {
        var record = BrepOperations.SweepScrew(Profile, Origin, Axis, 2.8, .3, tolerance: .001);
        var definitions = BrepOperations.GetScrewSweepDefinitions(record);
        var index = Array.FindIndex(definitions.ToArray(), definition => definition is not null);
        await Assert.That(index).IsGreaterThanOrEqualTo(0);
        var id = new BrepFaceId(index);
        var definition = definitions[index]!;
        var restored = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        var face = BrepConverter.ToKernel(restored).GetFace(id);
        var attached = face.ScrewSweepDefinition;
        await Assert.That(attached).IsNotNull();
        var domain = attached!.Domain;
        var sample = attached.Evaluate(domain.U.Midpoint, domain.V.Midpoint);

        var plain = restored with { Faces = restored.Faces.SetItem(index, restored.Faces[index] with { ScrewSweep = null }) };
        var adopted = BrepOperations.AdoptScrewSweepDefinitions(plain, [(id, definition)]);
        var read = BrepConverter.ToKernel(adopted).GetFace(id).ScrewSweepDefinition;
        await Assert.That(read).IsNotNull();
        await Assert.That(read!.Evaluate(domain.U.Midpoint, domain.V.Midpoint).OffsetFrom(sample).Length).IsLessThan(1e-10);
        var forged = definition with { Origin = new(101, -2, 3), FormDeviationBound = 1_000 };
        var rejected = BrepOperations.AdoptScrewSweepDefinitions(plain, [(id, forged)]);
        await Assert.That(rejected.Faces[index].ScrewSweep).IsNull();
        await Assert.That(BrepConverter.ToKernel(rejected).GetFace(id).ScrewSweepDefinition).IsNull();
    }

    /// <summary>Checks the inclusive deviation limit on a portable screw wall after JSON readback.</summary>
    [Test]
    public async Task Should_refuse_a_portable_screw_wall_bound_above_1000()
    {
        var record = BrepOperations.SweepScrew(Profile, Origin, Axis, 2.8, .3, tolerance: .001);
        var index = Array.FindIndex(record.Faces.ToArray(), face => face.ScrewSweep is not null);
        await Assert.That(index).IsGreaterThanOrEqualTo(0);
        var face = record.Faces[index];
        var definition = face.ScrewSweep!;
        var halfAngles = definition.Stations.Zip(definition.Stations.Skip(1), (from, to) => (to - from) / 2).ToImmutableArray();

        RoundTripWithBound(.01).ValidateStructure();
        const double upperBound = 1_000;
        RoundTripWithBound(upperBound).ValidateStructure();

        var aboveBound = Math.BitIncrement(upperBound);
        var rejected = RoundTripWithBound(aboveBound);
        await Assert.That(rejected.Faces[index].ScrewSweep!.FormDeviationBound).IsEqualTo(aboveBound);
        await Assert.That(() => rejected.ValidateStructure()).Throws<ArgumentException>();

        BrepRecord RoundTripWithBound(double bound)
        {
            var screw = definition with { HalfAngles = halfAngles, FormDeviationBound = bound };
            var authored = record with { Faces = record.Faces.SetItem(index, face with { ScrewSweep = screw }) };
            return JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(authored))!;
        }
    }

    [Test]
    public async Task Should_preserve_explicit_half_angles_when_adopting_and_exchanging_a_screw_wall()
    {
        var record = BrepOperations.SweepScrew(Profile, Origin, Axis, 2.8, .3, tolerance: .001);
        var index = Array.FindIndex(record.Faces.ToArray(), face => face.ScrewSweep is not null);
        var id = new BrepFaceId(index);
        var original = record.Faces[index].ScrewSweep!;
        var halfAngles = original.Stations.Zip(original.Stations.Skip(1), (from, to) => (to - from) / 3).ToImmutableArray();
        var edited = original with { HalfAngles = halfAngles, FormDeviationBound = 0 };
        var adopted = BrepOperations.AdoptScrewSweepDefinitions(record, [(id, edited)]);
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(adopted))!;
        var body = BrepConverter.ToKernel(exchanged, validateTopology: true);
        var sweep = body.GetFace(id).ScrewSweepDefinition;
        await Assert.That(sweep).IsNotNull();
        await Assert.That(BrepConverter.ToRecord(body).Faces[index].ScrewSweep!.HalfAngles.SequenceEqual(halfAngles)).IsTrue();
        var form = sweep!.ScrewDefinition!;
        var start = original.Stations[0];
        var end = original.Stations[1];
        await Assert.That(form.GetAngle(start).Angle).IsEqualTo(start + (end - start) / 2 - halfAngles[0]).Within(1e-14);
        var domain = sweep.Domain;
        var separation = sweep.Evaluate(domain.U.Min, domain.V.Midpoint)
            .OffsetFrom(sweep.NurbsForm.Evaluate(domain.U.Min, domain.V.Midpoint)).Length;
        await Assert.That(separation).IsGreaterThan(1e-4);
        await Assert.That(separation).IsLessThanOrEqualTo(sweep.FormDeviationBound);
        await Assert.That(sweep.NurbsForm.ControlPoints.SequenceEqual(BrepConverter.ToKernel(record).GetFace(id).Surface.ControlPoints))
            .IsTrue();
        using var wire = JsonDocument.Parse(CadIrGeometryWriter.WriteBody(exchanged, "test:screw"));
        var wireFace = wire.RootElement.GetProperty("model").GetProperty("faces").EnumerateArray()
            .Single(face => face.GetProperty("id").GetString() == FormattableString.Invariant($"test:screw:face#{index}"));
        await Assert.That(wireFace.GetProperty("tolerance").GetDouble()).IsEqualTo(sweep.FormDeviationBound);

        var legacy = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        await Assert.That(legacy.Faces[index].ScrewSweep!.HalfAngles.IsDefault).IsTrue();
        await Assert.That(BrepConverter.ToKernel(legacy).GetFace(id).ScrewSweepDefinition).IsNotNull();
        var malformed = edited with { HalfAngles = [] };
        await Assert.That(() => BrepOperations.AdoptScrewSweepDefinitions(record, [(id, malformed)])).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_keep_a_screw_definition_and_its_deviation_after_placing_a_body()
    {
        var record = BrepOperations.SweepScrew(Profile, Origin, Axis, 2.8, .3, tolerance: .001);
        var body = BrepConverter.ToKernel(record);
        var index = Array.FindIndex(body.Faces.ToArray(), face => face.ScrewSweepDefinition is not null);
        await Assert.That(index).IsGreaterThanOrEqualTo(0);
        var id = new BrepFaceId(index);
        var movement = new Transform3d(new(4, -1, 6), new(0, 1, 0), new(-1, 0, 0));
        var moved = body.Transform(movement);
        var restored = BrepConverter.ToKernel(BrepConverter.ToRecord(moved));
        var definition = restored.GetFace(id).ScrewSweepDefinition;
        await Assert.That(definition).IsNotNull();
        var domain = definition!.Domain;
        var expected = movement.Transform(body.GetFace(id).ScrewSweepDefinition!.Evaluate(domain.U.Midpoint, domain.V.Midpoint));
        await Assert.That(definition.Evaluate(domain.U.Midpoint, domain.V.Midpoint).OffsetFrom(expected).Length)
            .IsLessThan(1e-10);
    }

    [Test]
    public async Task Should_recertify_swapped_and_reversed_screw_coordinates_against_the_same_wall()
    {
        var record = BrepOperations.SweepScrew(Profile, Origin, Axis, 2.8, .3, tolerance: .001);
        var body = BrepConverter.ToKernel(record);
        var source = body.Faces.ToArray().First(face => face.ScrewSweepDefinition is not null).ScrewSweepDefinition!;
        var chart = new Bounds2d(-2, -3, 1, 7);
        var edited = source.SwapUV().ReverseV().Reparameterize(chart);
        var (u, v, swapped, placement) = edited.ScrewDefinitionChart;
        var adopted = BrepSweepSurface3d.TryAdoptScrewDefinition(edited.ScrewDefinition!, edited.NurbsForm,
            u, v, swapped, placement, 0, out var certificate);
        await Assert.That(adopted).IsTrue();
        var test = new Point2d(-.15, 2.75);
        await Assert.That(certificate!.Evaluate(test.X, test.Y).OffsetFrom(edited.Evaluate(test.X, test.Y)).Length).IsLessThan(1e-10);
        var difference = certificate.Evaluate(test.X, test.Y).OffsetFrom(certificate.NurbsForm.Evaluate(test.X, test.Y));
        await Assert.That(difference.Length).IsLessThanOrEqualTo(certificate.FormDeviationBound);
    }

    [Test]
    public async Task Should_keep_the_walls_and_caps_closed_in_the_welded_mesh()
    {
        var record = BrepOperations.SweepScrew(Profile, Origin, Axis, 2.8, 0.7, tolerance: 0.0005);
        var mesh = BrepTessellator.Tessellate(record, curvedEdgeSegments: 40);
        var topology = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(mesh.Triangles.Select(triangle => triangle.Face).Distinct().Count()).IsEqualTo(record.Faces.Length);
        await Assert.That(topology.OpenEdges).IsEqualTo(0);
        await Assert.That(topology.InvalidEdges).IsEqualTo(0);
        await Assert.That(topology.Euler).IsEqualTo(2);
        await Assert.That(topology.Volume).IsEqualTo(1.25 * 0.7 * Math.Tau).Within(0.05);
    }

    [Test]
    public async Task Should_reject_open_caps_and_offsets_that_reach_the_axis()
    {
        Action open = () => BrepOperations.SweepScrew(Profile.AsSpan(0, 3), Origin, Axis, 2.8, 0.7);
        Action radial = () => BrepOperations.SweepScrew(Profile, Origin, Axis, 2.8, 0.7, [(0, -2.1)]);
        await Assert.That(open).Throws<ArgumentException>();
        await Assert.That(radial).Throws<ArgumentException>();
    }
}
