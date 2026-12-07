using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepExactRoundTests
{
    [Test]
    public async Task Should_round_trip_the_definition_and_evaluate_the_original_nurbs_chart()
    {
        var reference = await ReadReference();
        var (form, definition) = ReadRound(reference);
        await Assert.That(definition.Class).IsEqualTo(ExactRoundClassRecord.Circle);
        await Assert.That(definition.Radius).IsEqualTo(2.5);
        var source = StepAnalyticFaceWriterTests.Sheet(form, definition);
        var json = JsonSerializer.Serialize(source);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        var face = body.GetFace(new(0));
        var label = (ExactRoundFaceLabel)face.SurfaceLabel!;
        await Assert.That(label.SectionOrder).IsEqualTo(1);
        await Assert.That(label.Class).IsEqualTo(ExactRoundClass.Circle);
        await Assert.That(new[] { label.First.Kind, label.Second.Kind }).IsEquivalentTo(new[] { BlendSupportKind.Plane, BlendSupportKind.Cylinder });

        var jets = reference["jets"];
        for (var i = 0; i < jets.Length; i += 11)
        {
            var (point, du, dv) = face.Surface.EvaluateWithDerivatives(jets[i], jets[i + 1]);
            await Near(point.OffsetFrom(PointAt(jets, i + 2)).Length, 0);
            await Near(du.Subtract(PointAt(jets, i + 5).OffsetFrom(default)).Length, 0);
            await Near(dv.Subtract(PointAt(jets, i + 8).OffsetFrom(default)).Length, 0);
            var distance = Math.Sqrt(point.X * point.X + point.Y * point.Y) - 7.5;
            await Near(distance * distance + Math.Pow(point.Z - label.ClassificationCenter.Z, 2), 6.25);
        }

        var transposed = (ExactRoundFaceLabel)face.SwapParameterAxes().SurfaceLabel!;
        await Assert.That(transposed.LeaderMap.Axis).IsNotEqualTo(label.LeaderMap.Axis);
        await Assert.That(transposed.LeaderMap.Scale).IsEqualTo(label.LeaderMap.Scale);
        var transform = new Transform3d(new(3, 4, 5), new(-2, 0, 0), new(0, 2, 0), new(0, 0, 2));
        var moved = (ExactRoundFaceLabel)body.Transform(transform).GetFace(new(0)).SurfaceLabel!;
        await Near(moved.Radius, 5);
        await Near(moved.ClassificationCenter.OffsetFrom(transform.Transform(label.ClassificationCenter)).Length, 0);
        await Near(moved.First.CenterOffset, -2 * label.First.CenterOffset);
        await Near(moved.Second.CenterOffset, -2 * label.Second.CenterOffset);
        if (label.Leader is { } leader)
        {
            var mapped = moved.Leader!;
            await Near(mapped.Evaluate(mapped.DomainStart).OffsetFrom(transform.Transform(leader.Evaluate(leader.DomainStart))).Length, 0);
        }
        else
            await Assert.That(moved.Leader).IsNull();
        foreach (var (oldContact, newContact) in new[] { (label.First, moved.First), (label.Second, moved.Second) })
        {
            var (u, v) = (oldContact.Parameters.X, oldContact.Parameters.Y);
            var before = oldContact.Form.Evaluate(u, v);
            await Near(newContact.Form.Evaluate(u, v).OffsetFrom(transform.Transform(before)).Length, 0);
        }
        await Assert.That(body.Scale(new(2, 3, 2)).GetFace(new(0)).SurfaceLabel).IsNull();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_select_the_step_support_from_the_certified_net(bool bent)
    {
        var reference = await ReadReference();
        var (form, definition) = ReadRound(reference, bent);
        var source = StepAnalyticFaceWriterTests.Sheet(form, definition);
        var file = new StepPart21Writer();
        var items = new StepGeometryWriter(file).AddBrep(source);
        var exchange = StepPart21.Parse(file.WriteFile("round.stp", "AUTOMOTIVE_DESIGN"));
        var face = exchange.Entities[items.Faces.Single()];
        var surfaceId = ((Reference)face.Parameters[2]).Id;
        var surface = new StepGeometryReader(exchange).ReadSurface(surfaceId);
        var expected = reference[bent ? "bent-step" : "exact-step"];
        await Assert.That(surface is TorusSurface3d ? 1d : 0d).IsEqualTo(expected[0]);
        await Assert.That(surface is BSplineSurface ? 1d : 0d).IsEqualTo(expected[1]);
        if (surface is TorusSurface3d torus)
        {
            await Near(torus.MajorRadius, expected[2]);
            await Near(torus.MinorRadius, expected[3]);
        }
        var pcurves = exchange.Entities.Values.Count(item => item.Name == "PCURVE" && ((Reference)item.Parameters[1]).Id == surfaceId);
        var expectedCurves = surface is TorusSurface3d
            ? source.Faces.Single().Loops.Sum(index => source.Loops[index].Trims.Count(trim => trim.Edge.HasValue))
            : expected[4];
        await Assert.That((double)pcurves).IsEqualTo(expectedCurves);
        await Assert.That(source.Faces.Single().SurfaceLabel).IsSameReferenceAs(definition);
    }

    [Test]
    public async Task Should_recertify_a_portable_rim_round_against_its_supports()
    {
        var reference = await ReadReference();
        var native = (await SolidCoreReference.ReadObservations("exact_round_and_face_offsets",
            "TEDTOOLKIT_EXACT_ROUND_AND_FACE_OFFSETS_REFERENCE"))["exact-adopt"];
        var (form, definition) = ReadRound(reference);
        var closed = WriteRoundedCylinder();
        var index = Enumerable.Range(0, closed.Faces.Length).Single(i => closed.Faces[i].Surface is { DegreeU: 2, DegreeV: 2 });
        var id = new BrepFaceId(index);
        var found = BrepOperations.GetExactRoundDefinitions(closed);
        await Assert.That(found.Length).IsEqualTo((int)native[0]);
        await Assert.That(found[index] is null).IsEqualTo(native[1] == 1);

        var adopted = BrepOperations.AdoptExactRoundDefinitions(closed, [(id, definition)]);
        var definitions = BrepOperations.GetExactRoundDefinitions(adopted);
        await Assert.That(definitions[index] is not null).IsEqualTo(native[2] == 1);
        await Assert.That(definitions.Count(item => item is not null)).IsEqualTo((int)native[3]);
        await Assert.That(adopted.Faces[index].Surface).IsSameReferenceAs(closed.Faces[index].Surface);
        var rebuilt = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(adopted))!);
        await Assert.That(((ExactRoundFaceLabel)rebuilt.GetFace(id).SurfaceLabel!).Radius).IsEqualTo(definition.Radius);

        var bent = StepAnalyticFaceWriterTests.Sheet(ReadRound(reference, bent: true).Form, null);
        await Assert.That(native[4]).IsEqualTo(1);
        await Assert.That(() => BrepOperations.AdoptExactRoundDefinitions(bent, [(new(0), definition)]))
            .Throws<ArgumentException>();
        await Assert.That(native[5]).IsEqualTo(1);
        await Assert.That(() => BrepOperations.AdoptExactRoundDefinitions(closed, [(new(closed.Faces.Length), definition)]))
            .Throws<ArgumentException>();
        var displaced = StepAnalyticFaceWriterTests.Sheet(form.Transform(Transform3d.Identity.Translate(new(0, 0, .2))), null);
        await Assert.That(() => BrepOperations.AdoptExactRoundDefinitions(displaced, [(new(0), definition)]))
            .Throws<ArgumentException>();

        var direct = StepAnalyticFaceWriterTests.Sheet(form, definition with { NetKind = ExactRoundNetKindRecord.Torus });
        await Assert.That(BrepOperations.GetExactRoundDefinitions(direct)[0]).IsNull();
    }

    [Test]
    public async Task Should_reopen_a_closed_cylinder_with_its_exact_rim_round()
    {
        var reference = await ReadReference();
        var (_, definition) = ReadRound(reference);
        const double radius = 2.5, major = 7.5, height = 8;
        var record = WriteRoundedCylinder();
        var index = Enumerable.Range(0, record.Faces.Length).Single(i => record.Faces[i].Surface is { DegreeU: 2, DegreeV: 2 });
        var marked = record with { Faces = record.Faces.SetItem(index, record.Faces[index] with { SurfaceLabel = definition }) };
        var export = StepPartWriter.Write([new(marked)]);
        var exchange = StepPart21.Parse(export.Text);
        var reader = new StepGeometryReader(exchange);
        var face = exchange.Entities[export.Bodies.Single().Faces[index]];
        await Assert.That(reader.ReadSurface(((Reference)face.Parameters[2]).Id)).IsTypeOf<TorusSurface3d>();
        var restored = reader.ReadSolid(export.Bodies.Single().Solids.Single());
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var native = reference["closed-round"];
        await Assert.That((double)restored.Faces.Length).IsEqualTo(native[0]);
        var measured = BrepOperations.Measure(restored, 1e-8);
        var area = Math.PI * (major * major + Math.Pow(major + radius, 2)) +
            Math.Tau * ((major + radius) * (height - radius) + radius * (major * Math.PI / 2 + radius));
        var volume = Math.PI * (major * major * radius + major * Math.PI * radius * radius / 2 +
            2 * radius * radius * radius / 3 + Math.Pow(major + radius, 2) * (height - radius));
        await Near(measured.SurfaceArea, area, 3e-8);
        await Near(measured.Volume, volume, 3e-8);
        await Near(measured.SurfaceArea, native[1], 3e-8);
        await Near(measured.Volume, native[2], 3e-8);
    }

    private static BrepRecord WriteRoundedCylinder()
    {
        const double radius = 2.5, major = 7.5, height = 8;
        Point3d bottom = default, inner = new(major, 0, 0), rim = new(major + radius, 0, radius),
            upper = new(major + radius, 0, height), top = new(0, 0, height);
        Frame3d.TryCreate(new(major, 0, radius), new(0, 0, -1), new(1, 0, 0), out var meridian);
        var quarter = new CircularArc3d(new(meridian, radius), 0, Math.PI / 2).ToBSplineCurve();
        BSplineCurve[] profile = [Segment(bottom, inner), quarter, Segment(rim, upper), Segment(upper, top), Segment(top, bottom)];
        return BrepConverter.ToRecord(BrepPrimitives.CreateRotationalSweep(profile, default, new(0, 0, 1), 360));

        static BSplineCurve Segment(Point3d a, Point3d b) => new LineSegment3d(a, b).ToBSplineCurve();
    }

    [Test]
    public async Task Should_validate_the_section_order_and_support_forms()
    {
        var (form, definition) = ReadRound(await ReadReference());
        foreach (var invalid in new[]
        {
            definition with { SectionOrder = 0 },
            definition with { Radius = 0 },
            definition with { First = definition.First with { Form = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0)) } },
            definition with { LeaderMap = definition.LeaderMap with { Scale = 0 } },
            definition with { Class = ExactRoundClassRecord.Chord, Radius = 0, SectionOrder = 0 },
        })
            await Assert.That(() => StepAnalyticFaceWriterTests.Sheet(form, invalid).ValidateStructure()).Throws<ArgumentException>();

        var patches = new Bounds2d(0, 0, 1, 1);
        var chordForm = new PlanarSurface3d(new(1, 0, 0), new(0, 0, 1), new(-1, 2, 0)).CreatePatch(patches);
        var first = new PlanarSurface3d(default, new(0, 0, 1), new(1, 0, 0)).CreatePatch(new(0, 0, 1, 2));
        var second = new PlanarSurface3d(default, new(0, 0, 1), new(0, 1, 0)).CreatePatch(new(0, 0, 1, 2));
        var leader = BrepConverter.WriteCurve(new LineSegment3d(default, new(0, 0, 1)).ToBSplineCurve());
        ExactChamferRecord[] sizes = [new SetbackChamferRecord(1, 2, Math.PI / 2),
            new AngledChamferRecord(1, Math.Atan(2), Math.PI / 2), new ChordChamferRecord(Math.Sqrt(5), Math.PI / 2)];
        foreach (var size in sizes)
        {
            var chord = new ExactRoundSurfaceRecord(ExactRoundClassRecord.Chord,
                new(BlendSupportKindRecord.Plane, SurfaceConverter.ToRecord(first), new(.5, 1), 0),
                new(BlendSupportKindRecord.Plane, SurfaceConverter.ToRecord(second), new(.5, 2), 0),
                0, 0, new(0, 0, .5), 1e-8, false, false, leader, new(0, 1, false), ExactRoundNetKindRecord.Plane, size);
            var source = StepAnalyticFaceWriterTests.Sheet(chordForm, chord);
            var json = JsonSerializer.Serialize(source);
            var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
            var moved = (ExactRoundFaceLabel)body.Translate(new(3, 4, 5)).GetFace(new(0)).SurfaceLabel!;
            await Near(moved.Leader!.Evaluate(.5).OffsetFrom(new(3, 4, 5.5)).Length, 0);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("step_exact_round", "TEDTOOLKIT_STEP_EXACT_ROUND_SOLIDCORE_REFERENCE");

    private static (BSplineSurface Form, ExactRoundSurfaceRecord Definition) ReadRound(IReadOnlyDictionary<string, double[]> native, bool bent = false)
    {
        var field = native["definition"];
        var definition = new ExactRoundSurfaceRecord((ExactRoundClassRecord)field[0],
            Contact(native["support-0"], 13), Contact(native["support-1"], 16), field[2], (int)field[3],
            CoordinateAt(field, 4), field[7], field[8] != 0, field[9] != 0, ReadLeader(native["leader"]),
            new(field[10], field[11], field[12] != 0), (ExactRoundNetKindRecord)field[1]);
        var data = native["form"];
        int u = (int)data[4], v = (int)data[5], countU = (int)data[6], countV = (int)data[7];
        var knotsU = data.AsSpan(8, u);
        var knotsV = data.AsSpan(8 + u, v);
        var controls = new Point3d[countU * countV];
        var weights = new double[controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var row = u + v + 8 + 4 * i;
            var numerator = PointAt(data, row).OffsetFrom(default);
            if (bent && i == countV * 2 + 1)
                numerator = numerator.Add(new(.3, 0, 0));
            weights[i] = data[row + 3];
            controls[i] = numerator.Divide(weights[i]).AsPoint();
        }
        var form = BSplineSurface.CreateUnclamped(u - countU - 1, v - countV - 1, controls, knotsU, knotsV, weights);
        return (form.Extract(new(data[0], data[2], data[1], data[3])), definition);

        ExactRoundContactRecord Contact(double[] row, int i) => new((BlendSupportKindRecord)row[0], ReadSupport(row),
            new(field[i], field[i + 1]), field[i + 2]);
    }

    private static SurfaceRecord ReadSupport(double[] row)
    {
        int degreeU = (int)row[1], degreeV = (int)row[2], countU = (int)row[3], countV = (int)row[4];
        var u = countU + degreeU + 1;
        var v = countV + degreeV + 1;
        var knotsU = row[6..(6 + u)];
        var knotsV = row[(6 + u)..(6 + u + v)];
        var points = Enumerable.Range(0, countU * countV).Select(i => CoordinateAt(row, 6 + u + v + 3 * i)).ToArray();
        if (row[5] == 0)
            return new SplineSurfaceRecord(degreeU, degreeV, [.. points], [.. knotsU], [.. knotsV], []);
        var weights = row.AsSpan(6 + u + v + 3 * points.Length).ToArray();
        return new HomogeneousSplineSurfaceRecord(degreeU, degreeV, [.. points.Select((point, i) => new HomogeneousCoordinate3(point, weights[i]))],
            [.. knotsU], [.. knotsV]);
    }

    private static CurveRecord? ReadLeader(double[] row)
    {
        if (row.Length == 1 && row[0] == 0)
            return null;
        int degree = (int)row[0], count = (int)row[1];
        var start = 3 + count + degree + 1;
        var knots = row[3..start];
        var points = Enumerable.Range(0, count).Select(i => CoordinateAt(row, start + 3 * i)).ToArray();
        if (row[2] == 0)
            return new SplineCurveRecord(degree, [.. points], [.. knots], []);
        var weights = row.AsSpan(start + 3 * count).ToArray();
        return new HomogeneousSplineCurveRecord(degree, [.. points.Select((point, i) => new HomogeneousCoordinate3(point, weights[i]))],
            [.. knots]);
    }

    private static Coordinate3 CoordinateAt(double[] row, int i) => new(row[i], row[i + 1], row[i + 2]);

    private static Point3d PointAt(double[] row, int i) => CoordinateConversion.Read(CoordinateAt(row, i));

    private static async Task Near(double actual, double expected, double relativeTolerance = 3e-10) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(relativeTolerance * Math.Max(1, Math.Abs(expected)));
}
