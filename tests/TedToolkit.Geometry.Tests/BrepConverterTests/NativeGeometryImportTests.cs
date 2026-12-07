using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeGeometryImportTests
{
    private const string Fixture = "native_geometry_import";
    private const string Reference = "TEDTOOLKIT_NATIVE_GEOMETRY_IMPORT_REFERENCE";
    private const string ExactFixture = "native_exact_analytic";
    private const string ExactReference = "TEDTOOLKIT_NATIVE_EXACT_ANALYTIC_REFERENCE";
    private const string CanalFixture = "native_exact_canal";
    private const string CanalReference = "TEDTOOLKIT_NATIVE_EXACT_CANAL_REFERENCE";

    [Test]
    [Arguments("sphere")]
    [Arguments("cone")]
    [Arguments("torus")]
    public async Task Should_preserve_authored_spline_charts_and_solid_volumes(string name)
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"{name}-body");

        var record = BrepConverter.FromSolidCoreRecord(solid);
        var body = BrepConverter.ToKernel(record, validateTopology: true);

        var expected = native[name];
        await Assert.That(record.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(record.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(record.Vertices.Length).IsEqualTo((int)expected[2]);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(BrepOperations.Measure(record, relativeTolerance: 1e-8).Volume).IsEqualTo(expected[3]).Within(2e-7);
        await Assert.That(record.Faces.Any(face => name switch
        {
            "sphere" => face.SurfaceLabel is SphereSurfaceRecord,
            "cone" => face.SurfaceLabel is ConeSurfaceRecord,
            _ => face.SurfaceLabel is TorusSurfaceRecord,
        })).IsTrue();

        var rawEdges = solid.GetProperty("edges");
        for (var e = 0; e < record.Edges.Length; e++)
        {
            var raw = rawEdges[e].GetProperty("uses").EnumerateArray().Select(use =>
            {
                var f = use.GetProperty("face").GetInt32();
                var l = use.GetProperty("loop").GetInt32();
                var nativePosition = use.GetProperty("position").GetInt32();
                var trims = record.Loops[record.Faces[f].Loops[l]].Trims;
                var position = Enumerable.Range(0, trims.Length).Where(i => trims[i].Edge.HasValue).ElementAt(nativePosition);
                return new EdgeUseReferenceRecord(f, l, position, use.GetProperty("upper").GetBoolean());
            }).ToHashSet();
            await Assert.That(raw.SetEquals(record.Edges[e].Uses!.Value)).IsTrue();
        }
        for (var f = 0; f < record.Faces.Length; f++)
        {
            var loops = solid.GetProperty("faces")[f].GetProperty("loops");
            for (var l = 0; l < loops.GetArrayLength(); l++)
            {
                if (!loops[l].TryGetProperty("edges", out var uses))
                    continue;
                var managed = record.Loops[record.Faces[f].Loops[l]].Trims.Where(trim => trim.Edge.HasValue).ToArray();
                for (var t = 0; t < managed.Length; t++)
                {
                    var pcurve = (UvCurveRecord)managed[t].ParameterCurve;
                    var knots = pcurve is SplineCurve2dRecord polynomial ? polynomial.Knots : ((HomogeneousSplineCurve2dRecord)pcurve).Knots;
                    await Assert.That(knots.SequenceEqual(uses[t].GetProperty("pcurve").GetProperty("knots")
                        .EnumerateArray().Select(knot => knot.GetDouble()))).IsTrue();
                }
            }
        }
        if (name == "sphere")
        {
            var poles = record.Loops.SelectMany(loop => loop.Trims).Where(trim => trim.SingularVertex.HasValue).ToArray();
            await Assert.That(poles.Length).IsEqualTo(2);
            await Assert.That(poles.Select(trim => trim.SingularVertex).Distinct().Count()).IsEqualTo(2);
            await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(16 * Math.PI).Within(2e-7);
            var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02, maximumEdgeLength: .45)
            {
                RefineSurfaceInterior = true,
            });
            await Assert.That(mesh.Triangles.Length).IsGreaterThan(0);
            var measured = HollowCylinderTests.MeasureMesh(mesh);
            await Assert.That(measured.OpenEdges).IsEqualTo(0);
            await Assert.That(measured.Volume).IsEqualTo(expected[3]).Within(.5);
        }
    }

    [Test]
    public async Task Should_use_native_revolution_placement_and_axis_order()
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "placed-body");
        var expected = native["placed"];

        var record = BrepConverter.FromSolidCoreRecord(solid);
        var label = (PlacedRevolutionSurfaceRecord)record.Faces[(int)expected[0]].SurfaceLabel!;
        var at = SurfaceConverter.ToKernel(label).Evaluate(0, .25);

        await Assert.That(label.ProfileParameterFirst).IsFalse();
        await CheckPoint(at, expected.AsSpan(1, 3).ToArray());
        await Assert.That(BrepOperations.Measure(record).Volume).IsEqualTo(expected[4]).Within(1e-8);
    }

    [Test]
    [Arguments("ellipse")]
    [Arguments("intersection")]
    [Arguments("intersection-zero")]
    public async Task Should_map_native_wire_curves_and_their_parameterization(string name)
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"{name}-body");

        var record = BrepConverter.FromSolidCoreRecord(solid);
        var restored = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        var edge = body.GetEdge(new(0));

        await Assert.That(record.Shells.Single().WireEdges.Single()).IsEqualTo(0);
        await Assert.That(edge.CurveLabel is Ellipse3d).IsEqualTo(name == "ellipse");
        await Assert.That(edge.Curve is SurfaceIntersectionCurve3d).IsEqualTo(name != "ellipse");
        if (edge.Curve is SurfaceIntersectionCurve3d trace)
            await Assert.That(trace.Tolerance).IsEqualTo(name == "intersection-zero" ? 0d : 1e-7);
        await CheckPoint(edge.Curve.Evaluate(.5), native[name]);
    }

    [Test]
    public async Task Should_adopt_the_certified_native_rim_round()
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "rim-round-body");
        var expected = native["rim-round"];
        var record = BrepConverter.FromSolidCoreRecord(solid);
        var round = (ExactRoundSurfaceRecord)record.Faces[(int)expected[0]].SurfaceLabel!;

        await Assert.That(round.Class).IsEqualTo(ExactRoundClassRecord.Circle);
        await Assert.That(round.NetKind).IsEqualTo(ExactRoundNetKindRecord.Revolution);
        await Assert.That(round.Radius).IsEqualTo(2.5);
        await Assert.That(BrepOperations.GetExactRoundDefinitions(record).Count(item => item is not null)).IsEqualTo(1);
        await Assert.That(BrepOperations.Measure(record, relativeTolerance: 1e-8).Volume).IsEqualTo(expected[1]).Within(1e-6);
    }

    [Test]
    public async Task Should_refuse_a_rim_round_whose_form_disagrees_with_the_definition()
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "rim-round-bad");

        await Assert.That(native["rim-round-refused"][0]).IsEqualTo(1d);
        await Assert.That(() => BrepConverter.FromSolidCoreRecord(solid)).Throws<InvalidDataException>();
    }

    [Test]
    [Arguments("procedural-chamfer", 0)]
    [Arguments("procedural-equal-area", 2)]
    [Arguments("procedural-radius-law", 1)]
    public async Task Should_recertify_a_native_procedural_definition_and_preserve_its_jets(string name, int order)
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"{name}-body");
        var record = BrepConverter.FromSolidCoreRecord(solid);
        var definition = record.Faces.Single().ProceduralBlend!.Definition;
        await Assert.That(definition.SectionOrder).IsEqualTo(order);
        await Assert.That(definition.Chamfer is SetbackChamferRecord).IsEqualTo(order == 0);
        await Assert.That(definition.Thumbweight).IsNull();
        await Assert.That(definition.RadiusLaw is { Weights.IsEmpty: false }).IsEqualTo(order == 1);

        var reopened = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        var body = BrepConverter.ToKernel(reopened, validateTopology: true);
        var surface = body.GetFace(new(0)).ProceduralBlend!;
        var rows = native[name];
        foreach (var sample in rows.Chunk(11))
        {
            var (point, du, dv) = surface.EvaluateWithDerivatives(sample[0], sample[1]);
            await Assert.That(point.OffsetFrom(new(sample[2], sample[3], sample[4])).Length).IsLessThan(2e-8);
            await Assert.That(du.Subtract(new(sample[5], sample[6], sample[7])).Length).IsLessThan(2e-7);
            await Assert.That(dv.Subtract(new(sample[8], sample[9], sample[10])).Length).IsLessThan(2e-7);
        }
    }

    [Test]
    public async Task Should_refuse_a_native_procedural_map_that_does_not_certify_the_form()
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, "procedural-chamfer-bad");

        await Assert.That(native["procedural-chamfer-refused"][0]).IsEqualTo(1d);
        await Assert.That(() => BrepConverter.FromSolidCoreRecord(solid)).Throws<InvalidDataException>();
    }

    [Test]
    [Arguments("line", ExactRoundClassRecord.Line, ExactRoundNetKindRecord.Cylinder)]
    [Arguments("chord", ExactRoundClassRecord.Chord, ExactRoundNetKindRecord.Plane)]
    [Arguments("point", ExactRoundClassRecord.Point, ExactRoundNetKindRecord.Sphere)]
    public async Task Should_reclassify_and_certify_a_native_analytic_round(string name, ExactRoundClassRecord spine,
        ExactRoundNetKindRecord net)
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(ExactFixture, ExactReference, $"{name}-body");
        var record = BrepConverter.FromSolidCoreRecord(solid);
        var definition = (ExactRoundSurfaceRecord)record.Faces[0].SurfaceLabel!;
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var expected = native[name];

        await Assert.That(definition.Class).IsEqualTo(spine);
        await Assert.That(definition.NetKind).IsEqualTo(net);
        await Assert.That(record.Faces.Length).IsEqualTo((int)expected[0]);
        await CheckPoint(body.GetFace(new(0)).Surface.Evaluate(expected[1], expected[2]), expected[3..]);

        var (wrongForm, _) = await SolidCoreReference.ReadRecord(ExactFixture, ExactReference, $"{name}-bad");
        await Assert.That(native[$"{name}-refused"][0]).IsEqualTo(1d);
        await Assert.That(() => BrepConverter.FromSolidCoreRecord(wrongForm)).Throws<InvalidDataException>();
    }

    [Test]
    public async Task Should_extend_the_nodal_round_and_cut_both_ribs_on_the_native_cap()
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(CanalFixture, CanalReference, "nodal-quartic-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var edge = new BrepEdgeId((int)native["nodal-quartic-ridge"].Single());
        var cap = body.GetFace(new(5));
        await Assert.That(ExactRoundBuilder.TryPrepareNodalRoundEnds(body, edge, cap, cap, .5, 2e-5, out var ends)).IsTrue();
        var patch = ends!.Patch;
        await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(patch.Definition, patch.Surface)).IsTrue();

        var ribs = new[] { ends.Start, ends.End }.OrderBy(rib => rib.Curve.Evaluate(.5).Z).ToArray();
        var nativePoints = native["nodal-quartic-cap-ribs"].Chunk(3).Select(v => new Point3d(v[0], v[1], v[2])).ToArray();
        for (var i = 0; i < ribs.Length; i++)
        {
            var rib = ribs[i];
            foreach (var point in nativePoints.Skip(5 * i).Take(5))
                await Assert.That(rib.Curve.DropPoint(point).Solution?.Distance ?? double.PositiveInfinity).IsLessThan(3e-6);
            foreach (var t in new[] { 0d, .18, .49, .77, 1d })
            {
                var uv = rib.FirstTrim.Evaluate(t);
                var other = rib.SecondTrim.Evaluate(t);
                var point = rib.Curve.Evaluate(t);
                await Assert.That(patch.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThan(3e-6);
                await Assert.That(cap.Plane!.Evaluate(other.X, other.Y).OffsetFrom(point).Length).IsLessThan(1e-10);
            }
        }
    }

    [Test]
    public async Task Should_insert_the_nodal_round_with_both_ribs_on_the_same_cap()
    {
        const double tolerance = 2e-5;
        var (solid, native) = await SolidCoreReference.ReadRecord(CanalFixture, CanalReference, "nodal-quartic-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var edge = new BrepEdgeId((int)native["nodal-quartic-ridge"].Single());
        await Assert.That(ExactRoundBuilder.TryInsertExactNodalRound(body, edge, .5, out var inserted, tolerance)).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(inserted!);
        var reopened = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        var rebuilt = BrepConverter.ToKernel(reopened, validateTopology: true);
        var expected = native["nodal-quartic-inserted"];
        await Assert.That(rebuilt.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(rebuilt.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(rebuilt.Vertices.Length).IsEqualTo((int)expected[2]);
        await Assert.That(rebuilt.IsManifoldSolid).IsEqualTo(expected[4] == 1);
        await Assert.That(Enumerable.Range(0, rebuilt.Edges.Length).Count(i => rebuilt.GetRadialEdgeUses(new(i)).Length != 2))
            .IsEqualTo((int)expected[3]);
        var round = rebuilt.GetFace(new(body.Faces.Length));
        await Assert.That(((ExactRoundFaceLabel)round.SurfaceLabel!).Class).IsEqualTo(ExactRoundClass.NodalQuartic);
        var boundary = rebuilt.GetLoop(round.Loops[0]).Edges.ToArray();
        var endFaces = new[] { boundary[1].Edge, boundary[3].Edge }.Select(id => rebuilt.GetRadialEdgeUses(id).ToArray()
            .Single(use => use.Face.Index < body.Faces.Length).Face).ToArray();
        await Assert.That(endFaces[0]).IsEqualTo(endFaces[1]);

        var validation = rebuilt.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(", ", validation.Findings.ToArray()));
        var measured = BrepOperations.Measure(reopened, relativeTolerance: 1e-7);
        await Assert.That(measured.Volume).IsEqualTo(expected[5]).Within(0.003);
        await Assert.That(measured.SurfaceArea).IsEqualTo(expected[6]).Within(0.003);

        var mesh = BrepTessellator.TessellateAll(reopened, new BrepTessellationOptions(.06, maximumEdgeLength: 2)
        {
            RefineSurfaceInterior = true,
            MaximumInteriorPointsPerFace = 2048,
        });
        var topology = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(0);
        await Assert.That(topology.OpenEdges).IsEqualTo(0);
        await Assert.That(topology.InvalidEdges).IsEqualTo(0);
        await Assert.That(topology.Euler).IsEqualTo(2);
    }

    [Test]
    [Arguments("conic", ExactRoundClassRecord.Conic)]
    [Arguments("conic-swapped", ExactRoundClassRecord.Conic)]
    [Arguments("conic-pair", ExactRoundClassRecord.ConicPair)]
    [Arguments("nodal-quartic", ExactRoundClassRecord.NodalQuartic)]
    public async Task Should_reclassify_and_certify_a_native_rational_canal(string name, ExactRoundClassRecord spine)
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(CanalFixture, CanalReference, $"{name}-body");
        var record = BrepConverter.FromSolidCoreRecord(solid);
        var reopened = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        var definition = BrepOperations.GetExactRoundDefinitions(reopened).Single()!;
        var adopted = BrepOperations.AdoptExactRoundDefinitions(reopened, [(new(0), definition)]);
        var face = BrepConverter.ToKernel(adopted, validateTopology: true).GetFace(new(0));

        await Assert.That(definition.Class).IsEqualTo(spine);
        foreach (var sample in native[name].Chunk(5))
            await CheckPoint(face.Surface.Evaluate(sample[0], sample[1]), sample[2..]);

        var (movedSupport, _) = await SolidCoreReference.ReadRecord(CanalFixture, CanalReference, $"{name}-bad");
        await Assert.That(native[$"{name}-refused"][0]).IsEqualTo(1d);
        await Assert.That(() => BrepConverter.FromSolidCoreRecord(movedSupport)).Throws<InvalidDataException>();

        var altered = JsonNode.Parse(solid.GetRawText())!;
        var control = altered["faces"]![0]!["nurbs"]!["homogeneous"]![1]![1]!;
        control[0] = control[0]!.GetValue<double>() + 0.0125;
        var bent = JsonSerializer.SerializeToElement(altered);
        await Assert.That(native[$"{name}-form-refused"][0]).IsEqualTo(1d);
        await Assert.That(() => BrepConverter.FromSolidCoreRecord(bent)).Throws<InvalidDataException>();
    }

    /// <summary>Verifies signed normal offsets of the native slanted conic round at both rails and through its interior.</summary>
    [Test]
    [Arguments("conic")]
    [Arguments("conic-swapped")]
    public async Task Should_offset_a_native_slanted_conic_round_in_its_authored_chart(string name)
    {
        var (solid, _) = await SolidCoreReference.ReadRecord(CanalFixture, CanalReference, $"{name}-body");
        var face = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true).GetFace(new(0));
        var definition = (ExactRoundFaceLabel)face.SurfaceLabel!;
        var form = face.NurbsForm;
        var bounds = form.ActiveSurfaceBounds;
        var map = definition.LeaderMap;
        var alongV = map.Axis == SurfaceParameterAxis.V;
        var along = alongV ? bounds.V : bounds.U;
        var across = alongV ? bounds.U : bounds.V;
        var midpoint = bounds.Midpoint;
        var (point, du, dv) = form.EvaluateWithDerivatives(midpoint.X, midpoint.Y);
        var radiusSign = Math.Sign(point.OffsetFrom(CenterAt(midpoint)).Dot(du.Cross(dv)));
        await Assert.That(Math.Abs(radiusSign)).IsEqualTo(1);
        await Assert.That(ReferenceEquals(ExactRoundBuilder.CreateExactRoundOffsetSurface(definition, form, 0), form)).IsTrue();
        await Assert.That(ExactRoundBuilder.CreateExactRoundOffsetSurface(definition, form, -radiusSign * definition.Radius)).IsNull();
        await Assert.That(() => ExactRoundBuilder.CreateExactRoundOffsetSurface(definition with { Radius = definition.Radius + .1 }, form, .25))
            .Throws<ArithmeticException>();
        await Assert.That(() => ExactRoundBuilder.CreateExactRoundOffset(definition, form, .25))
            .Throws<NotSupportedException>();

        // The reference peg has radius 3 and is tilted 30 degrees about X through the origin.
        // Its plate is the Z = 0 plane. The centers are above the plate and outside the cylinder.
        var cylinderAxis = new Vector3d(0, -.5, Math.Sqrt(3) * .5);
        foreach (var radiusChange in new[] { -.25, .25 })
        {
            var offset = ExactRoundBuilder.CreateExactRoundOffsetSurface(definition, form, radiusSign * radiusChange)!;
            var movedRadius = definition.Radius + radiusChange;
            var planeZ = -radiusChange;
            var cylinderRadius = 3 - radiusChange;
            foreach (var fraction in new[] { .13, .43, .81 })
            {
                var station = along.Evaluate(fraction);
                var first = await CheckOffsetPoint(ToUv(station, across.Min));
                var second = await CheckOffsetPoint(ToUv(station, across.Max));
                await CheckOffsetPoint(ToUv(station, across.Evaluate(.38)));

                var firstIsPlane = Math.Abs(first.Z - planeZ) < Math.Abs(second.Z - planeZ);
                var planar = firstIsPlane ? first : second;
                var cylindrical = (firstIsPlane ? second : first).OffsetFrom(default);
                var radial = cylindrical.Subtract(cylinderAxis.Scale(cylindrical.Dot(cylinderAxis)));
                await Assert.That(planar.Z).IsEqualTo(planeZ).Within(1e-8);
                await Assert.That(radial.Length).IsEqualTo(cylinderRadius).Within(1e-8);
            }

            async Task<Point3d> CheckOffsetPoint(Point2d uv)
            {
                var center = CenterAt(uv);
                var ray = form.Evaluate(uv.X, uv.Y).OffsetFrom(center);
                var expected = center.Along(ray, movedRadius / definition.Radius);
                var actual = offset.Evaluate(uv.X, uv.Y);
                await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-8);
                return actual;
            }
        }

        Point2d ToUv(double station, double section) => alongV ? new(section, station) : new(station, section);
        Point3d CenterAt(Point2d uv) => definition.Leader!.Evaluate(map.Offset + map.Scale * (alongV ? uv.Y : uv.X));
    }

    [Test]
    public async Task Should_prove_offset_membership_independent_of_the_axial_anchor()
    {
        var native = await SolidCoreReference.ReadObservations(CanalFixture, CanalReference);
        var expected = native["offset-axis-anchor"];
        var cylinder = new CanalQuadric(BlendSupportKind.Cylinder, new(0, 0, 1e12), new(0, 0, 1), 1, 0);
        var plane = new CanalQuadric(BlendSupportKind.Plane, default, new(0, 1, 0), 0, 0);

        await Assert.That(ExactCanalCertificate.LiesOnOffsets(Lead(1), cylinder, plane)).IsEqualTo(expected[0] == 1d);
        await Assert.That(ExactCanalCertificate.LiesOnOffsets(Lead(2), cylinder, plane)).IsEqualTo(expected[1] == 1d);

        static HomogeneousBSplineCurve Lead(double radius) => new(1,
            [new(new(radius, 0, 0), 1), new(new(radius, 0, 1), 1)], [0, 0, 1, 1]);
    }

    [Test]
    [Arguments("conic")]
    [Arguments("conic-swapped")]
    [Arguments("conic-pair")]
    [Arguments("nodal-quartic")]
    public async Task Should_construct_a_certified_round_from_the_native_exact_spine(string name)
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(CanalFixture, CanalReference, $"{name}-body");
        var record = BrepConverter.FromSolidCoreRecord(solid);
        var reference = BrepConverter.ToKernel(record, validateTopology: true).GetFace(new(0));
        var definition = (ExactRoundFaceLabel)reference.SurfaceLabel!;

        await Assert.That(ExactRoundBuilder.TryCreateRationalRound(definition, out var patch)).IsTrue();
        var sheet = BrepConverter.ToRecordWithRadialUses(patch!.ToBrep());
        await Assert.That(sheet.Faces.Length).IsEqualTo(record.Faces.Length);
        await Assert.That(sheet.Edges.Length).IsEqualTo(record.Edges.Length);
        await Assert.That(sheet.Vertices.Length).IsEqualTo(record.Vertices.Length);
        var reopened = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(sheet))!;
        var rebuilt = BrepConverter.ToKernel(reopened, validateTopology: true);
        var face = rebuilt.GetFace(new(0));
        await Assert.That(rebuilt.IsManifoldSolid).IsFalse();
        await Assert.That(((ExactRoundFaceLabel)face.SurfaceLabel!).Class).IsEqualTo(definition.Class);
        var actual = (BSplineSurface)face.Surface;
        await Assert.That(actual.DegreeV).IsEqualTo(2);
        await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(patch.Definition, actual)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryCreateRationalRound(definition with { Radius = definition.Radius + 0.1 }, out _)).IsFalse();
        var firstRail = patch.CreateFirstRail();
        var secondRail = patch.CreateSecondRail();
        var (u0, u1) = actual.DomainU;
        foreach (var u in new[] { u0, double.Lerp(u0, u1, .4), u1 })
        {
            await Assert.That(rebuilt.GetEdge(new(0)).Curve.Evaluate(u).OffsetFrom(firstRail.Evaluate(u)).Length).IsLessThan(1e-10);
            await Assert.That(rebuilt.GetEdge(new(2)).Curve.Evaluate(u0 + (u1 - u)).OffsetFrom(secondRail.Evaluate(u)).Length).IsLessThan(1e-10);
        }
        var alongV = definition.LeaderMap.Axis == SurfaceParameterAxis.V;
        var across = alongV ? reference.Surface.ActiveSurfaceBounds.U : reference.Surface.ActiveSurfaceBounds.V;

        foreach (var sample in native[name].Chunk(5))
        {
            var authoredAlong = alongV ? sample[1] : sample[0];
            var authoredAcross = alongV ? sample[0] : sample[1];
            var u = definition.LeaderMap.Offset + definition.LeaderMap.Scale * authoredAlong;
            var first = firstRail.Evaluate(u);
            var second = secondRail.Evaluate(u);
            var authoredFirst = alongV ? reference.Surface.Evaluate(across.Min, authoredAlong) : reference.Surface.Evaluate(authoredAlong, across.Min);
            var forward = first.OffsetFrom(authoredFirst).Length <= second.OffsetFrom(authoredFirst).Length;
            await Assert.That((forward ? first : second).OffsetFrom(authoredFirst).Length).IsLessThan(1e-9);
            var fraction = (authoredAcross - across.Min) / across.Length;
            var v = actual.DomainV.End * (forward ? fraction : 1 - fraction);
            await CheckPoint(actual.Evaluate(u, v), sample[2..]);
        }

        var mesh = BrepTessellator.TessellateAll(reopened, new BrepTessellationOptions(.03) { RefineSurfaceInterior = true });
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(0);
        await Assert.That(measured.InvalidEdges).IsEqualTo(0);
        await Assert.That(measured.Euler).IsEqualTo(1);
        await Assert.That(measured.OpenEdges).IsEqualTo(mesh.EdgeVertices.Sum(edge => edge.Length - 1));
    }

    [Test]
    [Arguments("conic", ExactRoundClass.Conic, 1d)]
    [Arguments("conic-pair", ExactRoundClass.ConicPair, 1d)]
    [Arguments("nodal-quartic", ExactRoundClass.NodalQuartic, 0.5d)]
    public async Task Should_construct_the_exact_rational_rounds_from_unrounded_edges(string name, ExactRoundClass kind, double radius)
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(CanalFixture, CanalReference, $"{name}-source");
        var kernel = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var patches = new List<RationalRoundPatch>();

        foreach (var edge in native[$"{name}-ridge"])
        {
            var built = kernel.TryCreateExactRationalRound(new((int)edge), radius, out var patch, tolerance: 2e-5);
            await Assert.That(built).IsTrue().Because($"Native edge {edge} has an exact round.");
            await Assert.That(patch!.Definition.Class).IsEqualTo(kind);
            await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(patch.Definition, patch.Surface)).IsTrue();
            patches.Add(patch);
        }

        var projectors = patches.Select(patch => new SurfaceProjector(patch.Surface)).ToArray();
        foreach (var row in native[name].Chunk(5))
        {
            var expected = new Point3d(row[2], row[3], row[4]);
            await Assert.That(projectors.Any(projector => projector.TryProject(expected, out _, 2e-6))).IsTrue();
        }
    }

    [Test]
    [Arguments("conic", ExactRoundClassRecord.Conic)]
    [Arguments("conic-pair", ExactRoundClassRecord.ConicPair)]
    public async Task Should_insert_the_exact_conic_rim_from_the_native_sharp_solid(string name, ExactRoundClassRecord kind)
    {
        const double radius = 1;
        const double tolerance = 2e-5;
        var (solid, native) = await SolidCoreReference.ReadRecord(CanalFixture, CanalReference, $"{name}-source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true);
        var rim = Array.ConvertAll(native[$"{name}-ridge"], index => new BrepEdgeId((int)index));
        await Assert.That(ExactRoundBuilder.TryInsertExactConicRim(body, rim.AsSpan(0, 1), radius, out _, tolerance)).IsFalse();
        Array.Reverse(rim);
        await Assert.That(ExactRoundBuilder.TryInsertExactConicRim(body, rim, radius, out var rounded, tolerance)).IsTrue();

        var expected = native[$"{name}-inserted"];
        var record = BrepConverter.ToRecordWithRadialUses(rounded!);
        var reopened = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        var rebuilt = BrepConverter.ToKernel(reopened, validateTopology: true);
        var validation = rebuilt.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(", ", validation.Findings.ToArray()));
        await Assert.That(rebuilt.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(rebuilt.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(rebuilt.Vertices.Length).IsEqualTo((int)expected[2]);
        await Assert.That(rebuilt.IsManifoldSolid).IsEqualTo(expected[4] == 1);
        await Assert.That(Enumerable.Range(0, rebuilt.Edges.Length).Count(i => rebuilt.GetRadialEdgeUses(new(i)).Length != 2))
            .IsEqualTo((int)expected[3]);
        var exact = BrepOperations.GetExactRoundDefinitions(reopened).OfType<ExactRoundSurfaceRecord>().ToArray();
        await Assert.That(exact.Length).IsEqualTo(rim.Length);
        await Assert.That(exact.All(definition => definition.Class == kind)).IsTrue();
        for (var i = body.Faces.Length; i < rebuilt.Faces.Length; i++)
        {
            var face = rebuilt.GetFace(new(i));
            var uses = rebuilt.GetLoop(face.Loops[0]).Edges.ToArray();
            foreach (var edgeUse in new[] { uses[0], uses[2] })
            {
                var edge = rebuilt.GetEdge(edgeUse.Edge);
                var supportUse = rebuilt.GetRadialEdgeUses(edgeUse.Edge).ToArray().Single(use => use.Face.Index != i);
                var support = rebuilt.GetFace(supportUse.Face);
                var trim = rebuilt.GetLoop(support.Loops[supportUse.LoopIndex]).GetTrim(supportUse.TrimIndex).ParameterCurve;
                foreach (var f in new[] { 0d, .125, .25, .5, .75, .875, 1d })
                {
                    var t = edge.Interval.Evaluate(f);
                    var uv = trim.Evaluate(t);
                    var error = support.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(edge.Curve.Evaluate(t)).Length;
                    await Assert.That(error).IsLessThan(tolerance / 4);
                }
            }
        }
        var properties = BrepOperations.Measure(reopened, relativeTolerance: 1e-7);
        await Assert.That(properties.Volume).IsEqualTo(expected[5]).Within(0.003);
        await Assert.That(properties.SurfaceArea).IsEqualTo(expected[6]).Within(0.003);

        var mesh = BrepTessellator.TessellateAll(reopened, new BrepTessellationOptions(.10, maximumEdgeLength: 4)
        {
            RefineSurfaceInterior = true,
            MaximumInteriorPointsPerFace = 2048,
        });
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(0);
        await Assert.That(measured.OpenEdges).IsEqualTo(0);
        await Assert.That(measured.InvalidEdges).IsEqualTo(0);
        await Assert.That(measured.Euler).IsEqualTo(2);
    }

    [Test]
    public async Task Should_import_cavities_islands_and_owned_lower_dimensional_shells()
    {
        var (nested, measured) = await SolidCoreReference.ReadRecord("material_parts", "TEDTOOLKIT_MATERIAL_PARTS_REFERENCE", "nested-body");
        var (mixed, _) = await SolidCoreReference.ReadRecord("material_parts", "TEDTOOLKIT_MATERIAL_PARTS_REFERENCE", "owned-body");

        var shell = BrepConverter.FromSolidCoreRecord(nested);
        var lower = BrepConverter.FromSolidCoreRecord(mixed);

        await Assert.That(shell.GetMaterialRegionIndices().Length).IsEqualTo(2);
        await Assert.That(shell.Regions.Single(region => region.IsVoid).Shells.Length).IsEqualTo(2);
        await Assert.That(BrepOperations.Measure(shell).Volume).IsEqualTo(measured["nested"][^1]).Within(1e-8);
        await Assert.That(lower.Shells.Count(part => !part.WireEdges.IsEmpty)).IsEqualTo(1);
        await Assert.That(lower.Shells.Count(part => part.Vertex.HasValue)).IsEqualTo(1);
        await Assert.That(lower.Shells.Count(part => part.Faces.Length == 2 && part.Faces[0].Face == part.Faces[1].Face))
            .IsEqualTo(1);
        BrepConverter.ToKernel(lower, validateTopology: true);
    }

    [Test]
    [Arguments("radial", 0)]
    [Arguments("vertex", 1)]
    [Arguments("weight", 2)]
    [Arguments("pcurve", 3)]
    [Arguments("schema", 4)]
    [Arguments("order", 5)]
    public async Task Should_refuse_the_same_invalid_native_records(string name, int index)
    {
        var (solid, native) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"{name}-bad");
        await Assert.That(native["invalid-geometry"][index]).IsEqualTo(1d);
        await Assert.That(() => BrepConverter.FromSolidCoreRecord(solid)).Throws<InvalidDataException>();
    }

    private static async Task CheckPoint(Point3d point, double[] coordinates)
    {
        await Assert.That(point.X).IsEqualTo(coordinates[0]).Within(1e-9);
        await Assert.That(point.Y).IsEqualTo(coordinates[1]).Within(1e-9);
        await Assert.That(point.Z).IsEqualTo(coordinates[2]).Within(1e-9);
    }
}
