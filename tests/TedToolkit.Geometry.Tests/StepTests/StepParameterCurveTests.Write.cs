using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed partial class StepParameterCurveTests
{
    [Test]
    public async Task Should_write_seam_pcurves_with_one_surface_and_one_parametric_context()
    {
        var source = (StepSurfaceCurve)Reader().ReadCurve(31);
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var firstSurface = writer.AddSurface(source.Associations[0].Surface);
        var secondPcurve = writer.AddParameterCurve((StepParameterCurve)source.Associations[1]);
        var id = writer.AddCurve(source);
        var exchange = ParseOutput(data);
        var reader = new StepGeometryReader(exchange);
        var restored = (StepSurfaceCurve)reader.ReadCurve(id);
        var first = (StepParameterCurve)restored.Associations[0];
        var second = (StepParameterCurve)restored.Associations[1];
        await Assert.That(first.SurfaceId).IsEqualTo(firstSurface);
        await Assert.That(second.SurfaceId).IsEqualTo(firstSurface);
        await Assert.That(ReferenceEquals(first.Surface, second.Surface)).IsTrue();
        var associations = ((StepParameter.List)exchange.Entities[id].Parameters[2]).Items;
        var firstId = ((StepParameter.Reference)associations[0]).Id;
        await Assert.That(((StepParameter.Reference)associations[1]).Id).IsEqualTo(secondPcurve);
        var firstDefinition = Resolve(exchange, exchange.Entities[firstId].Parameters[2]);
        var secondDefinition = Resolve(exchange, exchange.Entities[secondPcurve].Parameters[2]);
        await Assert.That(firstDefinition.Parameters[2]).IsEqualTo(secondDefinition.Parameters[2]);
        var context = Resolve(exchange, firstDefinition.Parameters[2]);
        await Assert.That(context.FindRecord("GEOMETRIC_REPRESENTATION_CONTEXT")!.Parameters.Single()).IsEqualTo(new StepParameter.Integer(2));
        await Assert.That(context.FindRecord("PARAMETRIC_REPRESENTATION_CONTEXT")).IsNotNull();
        await Assert.That(exchange.Entities.Values.Count(entity => entity.FindRecord("PARAMETRIC_REPRESENTATION_CONTEXT") is not null)).IsEqualTo(1);

        var rust = await ReadRust();
        await Compare([(double)restored.Kind, (double)restored.PreferredRepresentation, ReferenceEquals(first.Surface, second.Surface) ? 1 : 0],
            rust["written-seam"], "written seam and shared surface");
        await CompareCurve(first, rust["written-seam-1"], "written first seam pcurve");
        await CompareCurve(second, rust["written-seam-2"], "written second seam pcurve");
        await Compare(Coordinates(restored.Evaluate(3)), rust["written-seam-spatial"], "written spatial line");
        await Compare(Coordinates(first.EvaluateOnSurface(2)), Coordinates(second.EvaluateOnSurface(2)), "equivalent seam lifts");
    }

    [Test]
    [Arguments(45, "LINE")]
    [Arguments(46, "LINE")]
    [Arguments(47, "LINE")]
    [Arguments(48, "LINE")]
    [Arguments(50, "LINE")]
    [Arguments(66, "B_SPLINE_CURVE")]
    [Arguments(69, "TRIMMED_CURVE")]
    [Arguments(83, "CIRCLE")]
    [Arguments(123, "POLYLINE")]
    [Arguments(126, "PARABOLA")]
    public async Task Should_write_pcurve_geometry_in_two_coordinates_with_normalized_units(int sourceId, string name)
    {
        var source = Reader(120).ReadParameterCurve((ulong)sourceId);
        var data = new StepPart21Writer();
        var id = new StepGeometryWriter(data).AddParameterCurve(source);
        var exchange = ParseOutput(data);
        var definition = Resolve(exchange, exchange.Entities[id].Parameters[2]);
        var planar = Resolve(exchange, ((StepParameter.List)definition.Parameters[1]).Items.Single());
        await Assert.That(planar.FindRecord(name)).IsNotNull();
        if (name is "CIRCLE" or "PARABOLA")
            await Assert.That(Resolve(exchange, planar.Parameters[1]).Name).IsEqualTo("AXIS2_PLACEMENT_2D");
        var pending = new Stack<StepEntity>();
        pending.Push(planar);
        var visited = new HashSet<ulong>();
        var coordinateEntities = 0;
        while (pending.TryPop(out var entity))
        {
            if (!visited.Add(entity.Id))
                continue;
            if (entity.Name is "CARTESIAN_POINT" or "DIRECTION")
            {
                var coordinates = (StepParameter.List)entity.Parameters[1];
                await Assert.That(coordinates.Items.Length).IsEqualTo(2);
                coordinateEntities++;
            }
            foreach (var reference in entity.Records.SelectMany(record => record.Parameters).SelectMany(References))
                pending.Push(exchange.Entities[reference.Id]);
        }
        await Assert.That(coordinateEntities).IsGreaterThan(0);

        var restored = new StepGeometryReader(exchange).ReadParameterCurve(id);
        await Assert.That(restored.DomainStart).IsEqualTo(source.DomainStart);
        await Assert.That(restored.DomainEnd).IsEqualTo(source.DomainEnd);
        var rust = await ReadRust();
        var key = $"pcurve-{sourceId}";
        var samples = rust[$"written-{key}"];
        await CompareCurve(restored, samples, key, includeLift: sourceId != 48, reverse: sourceId == 69);
        var t = sourceId == 69 ? .6 : samples[0];
        await Compare(UvJet(restored, t), UvJet(source, t), key + " round-trip derivative");
    }

    /// <summary>Translates raw pcurve coordinates with the written revolution profile phase.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_write_raw_pcurves_through_an_ellipse_profile_translation(bool trimmed)
    {
        var surface = StepGeometryWriterTests.RecordedMinorFirstRevolution();
        var line = new Line3d(new(.25, .125, 0), new(0, 1, 0));
        ICurve3d geometry = line;
        if (trimmed)
        {
            geometry = new StepTrimmedCurve(line, new(.25, .75),
                [new StepTrimSelection.Parameter(.75), new StepTrimSelection.Cartesian(line.Evaluate(.75))],
                [new StepTrimSelection.Parameter(.25), new StepTrimSelection.Cartesian(line.Evaluate(.25))],
                senseAgreement: false, StepTrimPreference.Parameter);
        }

        var source = new StepParameterCurve(0, surface, geometry);
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var support = writer.AddSurface(surface, out var map);
        var id = writer.AddParameterCurve(source);
        var exchange = ParseOutput(data);
        var planarId = new StepGeometryRecordReader(exchange).ReadParameterCurve(id).CurveId;
        await Assert.That(exchange.Entities[planarId].Name).IsEqualTo(trimmed ? "TRIMMED_CURVE" : "LINE");
        var restored = new StepGeometryReader(exchange).ReadParameterCurve(id);
        await Assert.That(restored.SurfaceId).IsEqualTo(support);
        await Assert.That(restored.DomainStart).IsEqualTo(source.DomainStart);
        await Assert.That(restored.DomainEnd).IsEqualTo(source.DomainEnd);

        if (trimmed)
        {
            var directed = (StepTrimmedCurve)restored.EmbeddedCurve;
            await Assert.That(directed.SenseAgreement).IsFalse();
            await Assert.That(directed.Preference).IsEqualTo(StepTrimPreference.Parameter);
            await Assert.That(directed.Trim1[0]).IsEqualTo(new StepTrimSelection.Parameter(.75));
            await Assert.That(directed.Trim2[0]).IsEqualTo(new StepTrimSelection.Parameter(.25));
            await CheckCartesian(directed.Trim1[1], .75);
            await CheckCartesian(directed.Trim2[1], .25);
        }

        for (var i = 0; i <= 16; i++)
        {
            var t = .25 + .5 * (i / 16d);
            var uv = source.Evaluate(t);
            await Assert.That(restored.Evaluate(t).DistanceTo(map.Map(uv))).IsLessThan(1e-12);
            await Assert.That(restored.EvaluateOnSurface(t).OffsetFrom(source.EvaluateOnSurface(t)).Length).IsLessThan(1e-9);
        }

        async Task CheckCartesian(StepTrimSelection selection, double parameter)
        {
            var position = ((StepTrimSelection.Cartesian)selection).Point;
            var original = line.Evaluate(parameter);
            var expected = map.Map(new(original.X, original.Y));
            await Assert.That(position.Z).IsEqualTo(0d);
            await Assert.That(new Point2d(position.X, position.Y).DistanceTo(expected)).IsLessThan(1e-12);
        }
    }

    /// <summary>Refuses a raw pcurve whose revolution changes the chart directions.</summary>
    [Test]
    public async Task Should_refuse_a_raw_pcurve_for_a_reordered_revolution_chart()
    {
        var surface = StepGeometryWriterTests.RecordedMinorFirstRevolution(profileFirst: true);
        var curve = new StepParameterCurve(0, surface, new Line3d(default, new(0, 1, 0)));
        var writer = new StepGeometryWriter(new StepPart21Writer());
        Action write = () => writer.AddParameterCurve(curve);
        await Assert.That(write).Throws<NotSupportedException>().WithMessageMatching("*change of STEP surface coordinates*");
    }

    [Test]
    public async Task Should_write_surface_curve_kinds_preferences_and_associated_items_in_their_authored_order()
    {
        var source = Reader(120);
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var ids = new[] { 58UL, 59UL, 60UL }.Select(id => writer.AddCurve(source.ReadCurve(id))).ToArray();
        var exchange = ParseOutput(data);
        var reader = new StepGeometryReader(exchange);
        var metadata = new List<double>();
        foreach (var id in ids)
        {
            var curve = (StepSurfaceCurve)reader.ReadCurve(id);
            metadata.AddRange([(double)curve.Kind, (double)curve.PreferredRepresentation, curve.Associations.Length]);
            metadata.AddRange(curve.Associations.Select(item => item is StepParameterCurve ? 1d : 0d));
        }
        var bounded = (StepSurfaceCurve)reader.ReadCurve(ids[2]);
        await Assert.That(ReferenceEquals(bounded.Associations[0].Surface, bounded.Associations[1].Surface)).IsTrue();
        var ordinary = (StepSurfaceCurve)reader.ReadCurve(ids[0]);
        var rust = await ReadRust();
        await Compare(metadata.ToArray(), rust["written-associations"], "associated items and curve metadata");
        await CompareCurve((StepParameterCurve)ordinary.Associations[0], rust["written-imperial"], "written imperial pcurve");
        await Compare(Coordinates(ordinary.Evaluate(2)), rust["written-imperial-spatial"], "spatial representation in millimeters");
        await Compare(Coordinates(ordinary.EvaluateJet(2, SplineKnotSide.Right).FirstDerivative), [0, 0, 25.4], "spatial parameter speed");
    }

    private static StepExchange ParseOutput(StepPart21Writer data) =>
        StepPart21.Parse(data.WriteFile("pcurves.stp", "AUTOMOTIVE_DESIGN"));

    private static StepEntity Resolve(StepExchange exchange, StepParameter reference) =>
        exchange.Entities[((StepParameter.Reference)reference).Id];

    private static IEnumerable<StepParameter.Reference> References(StepParameter parameter) => parameter switch
    {
        StepParameter.Reference reference => [reference],
        StepParameter.List list => list.Items.SelectMany(References),
        StepParameter.Typed typed => typed.Arguments.SelectMany(References),
        _ => [],
    };
}
