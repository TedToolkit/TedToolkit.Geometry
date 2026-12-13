using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepBandReaderTests
{
    [Test]
    public async Task Should_heal_an_inconsistent_planar_cap_before_orienting_the_closed_shell()
    {
        var reader = Reader(Source());
        var record = reader.ReadSolid(651);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var expected = reader.ReadSolid(645);
        var repairedCap = record.Faces[2];
        await Assert.That(repairedCap.FirstSideIsReversed).IsFalse();
        await Assert.That(JsonSerializer.Serialize(record.Loops[repairedCap.Loops.Single()]))
            .IsEqualTo(JsonSerializer.Serialize(expected.Loops[expected.Faces[2].Loops.Single()]));
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Compare(record, "quarter-grid-cap-sense", 6 * Math.PI, 2 * Math.PI);
    }

    [Test]
    public async Task Should_align_two_step_cylinders_and_their_shared_circle_to_one_quarter_grid()
    {
        var record = Reader(Source()).ReadSolid(645);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var phase = (await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE"))
            ["quarter-grid-phase"];
        var cylinders = record.Faces.Where(face => face.SurfaceLabel is CylinderSurfaceRecord).ToArray();
        await Assert.That(cylinders.Length).IsEqualTo(2);
        for (var i = 0; i < cylinders.Length; i++)
        {
            var face = cylinders[i];
            var axis = ((CylinderSurfaceRecord)face.SurfaceLabel!).Frame.XAxis;
            await Assert.That(axis.X).IsEqualTo(phase[2 * i]).Within(1e-12);
            await Assert.That(axis.Y).IsEqualTo(phase[2 * i + 1]).Within(1e-12);
            await Assert.That(axis.X).IsEqualTo(Math.Sqrt(.5)).Within(1e-12);
            await Assert.That(axis.Y).IsEqualTo(Math.Sqrt(.5)).Within(1e-12);
            var knots = face.Surface!.KnotsU;
            await Assert.That(knots[^1] - knots[0]).IsEqualTo(4d).Within(1e-12);
        }
        var sides = cylinders.Select(face => record.Loops[face.Loops.Single()].Trims).ToArray();
        var common = sides[0].Select(trim => trim.Edge).Intersect(sides[1].Select(trim => trim.Edge)).Single()!.Value;
        var circle = (CircleRecord)record.Edges[common].CurveLabel!;
        await Assert.That(circle.XAxis.X).IsEqualTo(Math.Sqrt(.5)).Within(1e-12);
        await Assert.That(circle.XAxis.Y).IsEqualTo(Math.Sqrt(.5)).Within(1e-12);
        foreach (var side in sides)
        {
            var use = side.Single(trim => trim.Edge == common);
            var curve = UvCurveConverter.ToKernel((UvCurveRecord)use.ParameterCurve);
            var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            var first = curve.Evaluate(range.Min);
            var last = curve.Evaluate(range.Max);
            await Assert.That(Math.Abs(last.X - first.X)).IsEqualTo(4d).Within(1e-10);
            foreach (var station in new[] { .125, .375, .625, .875 })
            {
                var sample = curve.Evaluate(range.Evaluate(station));
                await Assert.That(sample.X).IsEqualTo(first.X + station * (last.X - first.X)).Within(1e-9);
                await Assert.That(sample.Y).IsEqualTo(first.Y).Within(1e-9);
            }
        }
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await Compare(record, "quarter-grid", 6 * Math.PI, 2 * Math.PI);
    }

    [Test]
    [Arguments(101, "tube", 2)]
    [Arguments(103, "caps-first", 2)]
    [Arguments(101, "aligned", 1)]
    public async Task Should_insert_meridians_and_share_split_rims_with_the_annular_caps(int id, string key, int expectedCuts)
    {
        var source = Source();
        if (key == "aligned")
            source = source.Replace("#35=EDGE_CURVE('',#31,#31,#234,.T.);",
                """
                #35=EDGE_CURVE('',#111,#111,#112,.T.);
                #110=CARTESIAN_POINT('',(5.,0.,4.));
                #111=VERTEX_POINT('',#110);
                #112=CIRCLE('',#6,5.);
                """, StringComparison.Ordinal);
        var record = Reader(source).ReadSolid((ulong)id);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.ClassifyPoint(new(0, 0, 2), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(0));
        await Assert.That(body.ClassifyPoint(new(4, 0, 2), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));

        var caps = record.Faces.Where(face => face.Plane is not null)
            .SelectMany(face => face.Loops.SelectMany(index => record.Loops[index].Trims)).ToArray();
        foreach (var wall in record.Faces.Where(face => face.SurfaceLabel is CylinderSurfaceRecord))
        {
            var trims = record.Loops[wall.Loops.Single()].Trims;
            var seam = trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
            await Assert.That(seam.Count(trim => trim.IsReversed)).IsEqualTo(1);
            await Assert.That(caps.Any(trim => trim.Edge == seam.Key)).IsFalse();
            foreach (var rim in trims.Where(trim => trim.Edge != seam.Key))
                await Assert.That(caps.Count(trim => trim.Edge == rim.Edge)).IsEqualTo(1);
        }
        await Assert.That(record.Vertices.Length - 4).IsEqualTo(expectedCuts);
        await Compare(record, key, 96 * Math.PI, 64 * Math.PI);
    }

    [Test]
    public async Task Should_restrict_an_authored_parameter_curve_to_both_shared_edge_pieces()
    {
        var reader = Reader(Source());
        var record = reader.ReadSolid(242);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var cap = record.Faces.Single(face => face.Surface is not null && face.SurfaceLabel is null);
        var authored = reader.ReadParameterCurve(263);
        var outer = record.Loops[cap.Loops[0]].Trims;
        await Assert.That(outer.Length).IsEqualTo(2);
        foreach (var trim in outer)
        {
            await Assert.That(trim.ParameterCurve).IsTypeOf<HomogeneousSplineCurve2dRecord>();
            var uv = UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve);
            for (var sample = 0; sample <= 8; sample++)
            {
                var t = uv.DomainStart + (uv.DomainEnd - uv.DomainStart) * (sample / 8d);
                var expected = authored.Evaluate(7 + t);
                var observed = uv.Evaluate(t);
                await GeometryAssert.Close(observed.X, expected.X, "split authored U");
                await GeometryAssert.Close(observed.Y, expected.Y, "split authored V");
            }
        }
        await Compare(record, "caps-first", 96 * Math.PI, 64 * Math.PI);
    }

    [Test]
    [Arguments(105, "sheet")]
    [Arguments(147, "cone")]
    [Arguments(187, "sphere")]
    public async Task Should_close_the_chart_of_an_open_axial_band(int id, string key)
    {
        var reader = Reader(Source());
        var sheet = id == 105 ? reader.ReadSurfaceModel((ulong)id).Single() : reader.ReadShell((ulong)id);
        var trims = sheet.Loops[sheet.Faces.Single().Loops.Single()].Trims;
        var seam = trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(seam.Count(trim => trim.IsReversed)).IsEqualTo(1);
        await Assert.That(sheet.Regions.Length).IsEqualTo(1);
        var area = key switch
        {
            "cone" => 12 * Math.PI * Math.Sqrt(20),
            "sphere" => 60 * Math.PI,
            _ => 40 * Math.PI,
        };
        await Compare(sheet, key, area, 0);
    }

    [Test]
    public async Task Should_split_both_spherical_rims_where_the_seam_clears_the_window()
    {
        var reader = Reader(Source());
        var record = reader.ReadSurfaceModel(450).Single();
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var raw = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(raw)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(raw);
        var face = record.Faces.Single();
        await Assert.That(face.Loops.Length).IsEqualTo(2);
        var ring = record.Loops[face.Loops[0]];
        var hole = record.Loops[face.Loops[1]];
        await Assert.That(ring.Trims.Length).IsEqualTo(6);
        await Assert.That(hole.Trims.Length).IsEqualTo(4);
        var seam = ring.Trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(seam.Count(trim => trim.IsReversed)).IsEqualTo(1);
        await Assert.That(hole.Trims.Select(trim => trim.Edge).Distinct().Count()).IsEqualTo(4);
        await Assert.That(hole.Trims.Any(trim => ring.Trims.Any(outer => outer.Edge == trim.Edge))).IsFalse();
        var edge = record.Edges[seam.Key!.Value];
        var start = record.Vertices[edge.StartVertex!.Value].Point;
        var finish = record.Vertices[edge.EndVertex!.Value].Point;
        var longitude = Math.Atan2(start.Y, start.X);
        await Assert.That(Math.Abs(longitude)).IsGreaterThan(Math.PI / 18);
        await Assert.That(finish.Z).IsEqualTo(4d).Within(1e-9);
        var observations = await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE");
        var expected = observations["dome-window-seam"];
        await Assert.That(start.X).IsEqualTo(expected[0]).Within(1e-8);
        await Assert.That(start.Y).IsEqualTo(expected[1]).Within(1e-8);
        await Assert.That(start.Z).IsEqualTo(expected[2]).Within(1e-8);
        var area = 40 * Math.PI - 25 * (Math.PI / 9) * (Math.Sin(2 * Math.PI / 9) - Math.Sin(Math.PI / 9));
        await Compare(record, "dome-window", area, 0);
    }

    [Test]
    public async Task Should_split_the_cone_at_a_longitude_its_rim_passes_once()
    {
        var reader = Reader(Source());
        var record = reader.ReadSurfaceModel(556).Single();
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        await Assert.That(face.SurfaceLabel).IsTypeOf<ConeSurfaceRecord>();
        await Assert.That(((ConeSurfaceRecord)face.SurfaceLabel!).HalfAngleRadians).IsEqualTo(Math.PI / 4);
        var trims = record.Loops[face.Loops.Single()].Trims;
        var apex = trims.Single(trim => trim.SingularVertex.HasValue).SingularVertex;
        await Assert.That(record.Vertices[apex!.Value].Point).IsEqualTo(new Coordinate3(0, 0, -2.5));
        var seam = trims.Where(trim => trim.Edge.HasValue).GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(seam.Count(trim => trim.IsReversed)).IsEqualTo(1);
        var edge = record.Edges[seam.Key!.Value];
        await Assert.That(edge.StartVertex).IsEqualTo(apex);
        var foot = record.Vertices[edge.EndVertex!.Value].Point;
        var angle = Math.Atan2(foot.Y, foot.X);
        if (angle < 0)
            angle += Math.Tau;
        await Assert.That(angle).IsGreaterThan(Math.PI / 9);
        await Assert.That(angle).IsLessThan(35 * Math.PI / 18);
        await Assert.That(foot.Z).IsEqualTo(0d).Within(1e-9);
        var observations = await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE");
        var expected = observations["cone-backtracking-seam"];
        await Assert.That(double.Hypot(foot.X - expected[0], foot.Y - expected[1])).IsLessThan(.002);
        var area = Math.Sqrt(2) * Math.PI / 360 * (2.5 * 2.5 * 340 + 1.5 * 1.5 * 30 - 2 * 2 * 10);
        await Compare(record, "cone-backtracking", area, 0);
    }

    [Test]
    [Arguments(152, -.001, "wound-before")]
    [Arguments(252, .001, "wound-after")]
    public async Task Should_accept_a_wound_seam_next_to_a_helical_knot(int id, double offset, string key)
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_wound_bands.stp")), 12);
        var record = reader.ReadSurfaceModel((ulong)id).Single();
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        var modeled = face.ModeledDomain!.Value;
        await Assert.That(modeled.UEnd - modeled.UStart).IsGreaterThan(4d);
        var trims = record.Loops[face.Loops.Single()].Trims;
        var pair = trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(pair.Count(trim => trim.IsReversed)).IsEqualTo(1);
        var seam = record.Edges[pair.Key!.Value];
        var bottom = record.Vertices[seam.StartVertex!.Value].Point;
        var contact = record.Vertices[seam.EndVertex!.Value].Point;
        await Assert.That(bottom).IsEqualTo(new Coordinate3(5, 0, 0));
        await Assert.That(contact.X).IsEqualTo(5d).Within(1e-9);
        await Assert.That(contact.Y).IsEqualTo(0d).Within(1e-9);
        await Assert.That(contact.Z).IsEqualTo(4 - offset / 2).Within(1e-5);
        var reference = await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE");
        await Assert.That(contact.Z).IsEqualTo(reference[$"{key}-seam"][2]).Within(1e-8);
        await CompareWound(record, reference, key, 66.25 * Math.PI);
    }

    [Test]
    public async Task Should_keep_an_authored_boundary_shared_by_two_wound_strips()
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_wound_bands.stp")), 12);
        var record = reader.ReadSurfaceModel(474).Single();
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Faces.Length).IsEqualTo(2);
        foreach (var face in record.Faces)
        {
            var domain = face.ModeledDomain!.Value;
            await Assert.That(domain.UEnd - domain.UStart).IsEqualTo(8d).Within(1e-7);
        }
        var trims = record.Loops.SelectMany(loop => loop.Trims);
        var shared = trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(shared.Count(trim => trim.IsReversed)).IsEqualTo(1);
        var edge = record.Edges[shared.Key!.Value];
        await Assert.That(edge.Start).IsEqualTo(0d);
        await Assert.That(edge.End).IsEqualTo(8d);
        var reference = await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE");
        await CompareWound(record, reference, "wound-strips", 40 * Math.PI);
    }

    private static async Task CompareWound(BrepRecord record, IReadOnlyDictionary<string, double[]> reference, string key,
        double area)
    {
        var expected = reference[key];
        await Assert.That(record.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(record.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(record.Faces.Length).IsEqualTo((int)expected[2]);
        await Assert.That(record.Shells.Length).IsEqualTo((int)expected[3]);
        await Assert.That(record.Regions.Length).IsEqualTo((int)expected[4]);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        var measured = BrepOperations.Measure(record, 1e-7);
        await Assert.That(measured.SurfaceArea).IsEqualTo(area).Within(.001 * area);
        await Assert.That(measured.SurfaceArea).IsEqualTo(expected[5]).Within(.001 * area);
        await Assert.That(measured.Volume).IsEqualTo(0d);
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.015) { RefineSurfaceInterior = true });
        var stats = HollowCylinderTests.MeasureMesh(mesh);
        var native = reference[$"{key}-mesh"];
        await Assert.That(stats.Euler).IsEqualTo((int)native[4]);
        await Assert.That(stats.InvalidEdges).IsEqualTo((int)native[3]);
        var expectedOpenEdges = record.Loops.SelectMany(loop => loop.Trims).GroupBy(trim => trim.Edge!.Value)
            .Where(uses => uses.Count() == 1).Sum(uses => mesh.EdgeVertices[uses.Key].Length - 1);
        await Assert.That(stats.OpenEdges).IsEqualTo(expectedOpenEdges);
        await Assert.That(stats.Area).IsEqualTo(native[5]).Within(.01 * area);
    }

    [Test]
    [Arguments("elbow", false)]
    [Arguments("split-elbow", true)]
    public async Task Should_seam_a_closed_quarter_elbow_around_its_axis(string key, bool splitRim)
    {
        var source = Source();
        if (splitRim)
            source = source.Replace("#314=EDGE_CURVE('',#310,#310,#312,.T.);",
                "#314=EDGE_CURVE('',#337,#337,#339,.T.);", StringComparison.Ordinal);
        var record = Reader(source).ReadSolid(335);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);

        var trims = record.Loops[record.Faces.Single(face => face.SurfaceLabel is TorusSurfaceRecord).Loops.Single()].Trims;
        var seam = trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(seam.Count(trim => trim.IsReversed)).IsEqualTo(1);
        var seamRecord = record.Edges[seam.Key!.Value];
        var seamCurve = body.GetEdge(new(seam.Key.Value)).Curve;
        var start = seamCurve.Evaluate(seamRecord.Start);
        var finish = seamCurve.Evaluate(seamRecord.End);
        var middle = seamCurve.Evaluate(new ParameterInterval(seamRecord.Start, seamRecord.End).Midpoint);
        var sweep = Math.Atan2(finish.Y, finish.X) - Math.Atan2(start.Y, start.X);
        await Assert.That(sweep).IsEqualTo(Math.PI / 2).Within(1e-9);
        await Assert.That(Math.Atan2(middle.Y, middle.X)).IsEqualTo(Math.PI / 4).Within(1e-9);
        await Assert.That(double.Hypot(middle.X, middle.Y)).IsEqualTo(double.Hypot(start.X, start.Y)).Within(1e-9);
        await Assert.That(middle.Z).IsEqualTo(start.Z).Within(1e-9);

        var capEdges = record.Faces.Where(face => face.Plane is not null)
            .SelectMany(face => face.Loops.SelectMany(index => record.Loops[index].Trims)).Select(trim => trim.Edge).ToArray();
        await Assert.That(capEdges.Order()).IsEquivalentTo(trims.Where(trim => trim.Edge != seam.Key).Select(trim => trim.Edge));
        await Assert.That(record.Vertices.Length).IsEqualTo(splitRim ? 3 : 2);
        await Compare(record, key, 100 * Math.PI * Math.PI + 50 * Math.PI, 250 * Math.PI * Math.PI);
    }

    [Test]
    [Arguments(369, "torus-outer", 1)]
    [Arguments(373, "torus-inner", -1)]
    public async Task Should_seam_a_torus_band_around_its_tube_on_the_boundary_selected_side(int id, string key, int side)
    {
        var sheet = Reader(Source()).ReadShell((ulong)id);
        sheet.ValidateTopology(requireMatchingTrimParameters: true);
        var trims = sheet.Loops[sheet.Faces.Single().Loops.Single()].Trims;
        var seam = trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(seam.Count(trim => trim.IsReversed)).IsEqualTo(1);
        var seamRecord = sheet.Edges[seam.Key!.Value];
        var seamCurve = BrepConverter.ToKernel(sheet, validateTopology: true).GetEdge(new(seam.Key.Value)).Curve;
        var middle = seamCurve.Evaluate(new ParameterInterval(seamRecord.Start, seamRecord.End).Midpoint);
        await Assert.That(double.Hypot(middle.X, middle.Y)).IsEqualTo(20 + side * 5d).Within(1e-9);
        await Assert.That(middle.Z).IsEqualTo(0d).Within(1e-9);
        await Compare(sheet, key, 10 * Math.PI * (20 * Math.PI + side * 10), 0);
    }

    [Test]
    public async Task Should_close_a_half_torus_with_its_shared_annulus()
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_toroidal_seams.stp")), 6);
        var record = reader.ReadSolid(1327);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var face = record.Faces.Single(face => face.SurfaceLabel is TorusSurfaceRecord);
        var torus = record.Loops[face.Loops.Single()];
        var seam = torus.Trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        var edge = body.GetEdge(new(seam.Key!.Value));
        var middle = edge.Curve.Evaluate(edge.Interval.Midpoint);
        await Assert.That(middle.X).IsEqualTo(20d).Within(1e-9);
        await Assert.That(middle.Z).IsEqualTo(5d).Within(1e-9);
        await Assert.That(body.GetEdgeLength(new(seam.Key.Value), 1e-9)).IsEqualTo(5 * Math.PI).Within(1e-7);
        var annulus = record.Faces.Single(other => other.Plane is not null);
        var rimEdges = annulus.Loops.SelectMany(index => record.Loops[index].Trims).Select(trim => trim.Edge);
        await Assert.That(rimEdges).IsEquivalentTo(torus.Trims.Where(trim => trim.Edge != seam.Key).Select(trim => trim.Edge));
        await Compare(record, "half-torus", 200 * Math.PI * Math.PI + 400 * Math.PI, 500 * Math.PI * Math.PI);
    }

    [Test]
    [Arguments(149, "spindle-band", .84455, 1.905)]
    [Arguments(249, "spindle-band-near", 40d, 60d)]
    public async Task Should_cut_a_spindle_band_at_the_profile_quarter_line(int id, string key, double major, double minor)
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_toroidal_seams.stp")), 6);
        var record = reader.ReadSolid((ulong)id);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var face = record.Faces.Single(face => face.SurfaceLabel is PlacedRevolutionSurfaceRecord);
        var loop = record.Loops[face.Loops.Single()];
        var seam = loop.Trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(seam.Count(trim => trim.IsReversed)).IsEqualTo(1);
        var use = record.Edges[seam.Key!.Value];
        foreach (var endpoint in new[] { use.StartVertex!.Value, use.EndVertex!.Value })
        {
            var point = record.Vertices[endpoint].Point;
            await Assert.That(point.Y).IsEqualTo(0d).Within(1e-9);
            await Assert.That(point.X).IsGreaterThan(0d);
        }
        var capEdges = record.Faces.Where(other => other.Plane is not null).SelectMany(other => other.Loops)
            .SelectMany(index => record.Loops[index].Trims).Select(trim => trim.Edge).ToArray();
        await Assert.That(capEdges.Length).IsEqualTo(4);
        await Assert.That(capEdges).IsEquivalentTo(loop.Trims.Where(trim => trim.Edge != seam.Key).Select(trim => trim.Edge));
        if (id == 249)
        {
            var small = capEdges.Min(edge => body.GetEdgeLength(new(edge!.Value), 1e-12));
            await Assert.That(small).IsEqualTo(5e-7).Within(1e-12);
        }
        var (area, volume) = ToroidalMeasures(major, minor, -Math.PI / 3, 0, disks: 2);
        await Compare(record, key, area, volume);
    }

    [Test]
    public async Task Should_use_the_negative_radial_branch_bounded_by_the_rims()
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_toroidal_seams.stp")), 6);
        var record = reader.ReadSolid(1428);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single(face => face.SurfaceLabel is PlacedRevolutionSurfaceRecord);
        var pair = record.Loops[face.Loops.Single()].Trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(pair.Count(trim => trim.IsReversed)).IsEqualTo(1);
        var seam = record.Edges[pair.Key!.Value];
        var a = record.Vertices[seam.StartVertex!.Value].Point;
        var b = record.Vertices[seam.EndVertex!.Value].Point;
        await Assert.That(a.X).IsEqualTo(1 - Math.Sqrt(3)).Within(1e-9);
        await Assert.That(b.X).IsEqualTo(-1d).Within(1e-9);
        await Assert.That(a.Z).IsEqualTo(1d).Within(1e-9);
        await Assert.That(b.Z).IsEqualTo(0d).Within(1e-9);
        var (area, volume) = ToroidalMeasures(1, 2, 5 * Math.PI / 6, Math.PI, disks: 2);
        await Compare(record, "spindle-inner", area, volume);
    }

    [Test]
    public async Task Should_move_the_spindle_seam_to_the_next_clear_quarter_line()
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_toroidal_seams.stp")), 6);
        var record = reader.ReadSurfaceModel(1536).Single();
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        var domain = face.ModeledDomain!.Value;
        await Assert.That(domain.UStart).IsEqualTo(1d);
        await Assert.That(domain.UEnd).IsEqualTo(5d);
        await Assert.That(face.Loops.Length).IsEqualTo(2);
        var exterior = record.Loops[face.Loops[0]].Trims;
        var hole = record.Loops[face.Loops[1]].Trims;
        await Assert.That(hole.Length).IsEqualTo(4);
        await Assert.That(hole.Any(trim => exterior.Any(outer => outer.Edge == trim.Edge))).IsFalse();
        var pair = exterior.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(pair.Count(trim => trim.IsReversed)).IsEqualTo(1);
        var upper = record.Vertices[record.Edges[pair.Key!.Value].EndVertex!.Value].Point;
        var reference = await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE");
        var native = reference["spindle-window-seam"];
        await Assert.That(upper.X).IsEqualTo(native[0]).Within(1e-9);
        await Assert.That(upper.Y).IsEqualTo(native[1]).Within(1e-9);
        await Assert.That(upper.Z).IsEqualTo(native[2]).Within(1e-9);

        const double major = .84455, minor = 1.905;
        var area = Math.Tau * minor * (major * Math.PI / 3 + minor * Math.Sin(Math.PI / 3));
        var window = Math.PI / 9 * minor * (major * Math.PI / 6 + minor * (Math.Sin(Math.PI / 4) - Math.Sin(Math.PI / 12)));
        await Compare(record, "spindle-window", area - window, 0);
    }

    [Test]
    [Arguments(323, "horn-0", 0d, 0d, 0d, false)]
    [Arguments(423, "horn-1", 137.3, 23.7, 17.9, false)]
    [Arguments(523, "horn-2", 44.58, -23.18, 17.91, false)]
    [Arguments(623, "horn-3", 3.3, 3.3, 3.3, false)]
    [Arguments(723, "horn-4", 1000d, 1000d, 1000d, false)]
    [Arguments(823, "horn-5", 0d, 0d, 1e6, false)]
    [Arguments(923, "near-horn-0", 0d, 0d, 0d, true)]
    [Arguments(1023, "near-horn-1", 137.3, 23.7, 17.9, true)]
    [Arguments(1123, "near-horn-2", 0d, 0d, 1e4, true)]
    public async Task Should_end_the_toroidal_form_exactly_at_its_pole(int id, string key, double x, double y, double z, bool spindle)
    {
        const double major = 1.3;
        var minor = spindle ? major + 1e-9 : major;
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_toroidal_seams.stp")), 6);
        var record = reader.ReadSolid((ulong)id);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single(face => face.SurfaceLabel is PlacedRevolutionSurfaceRecord);
        var domain = face.ModeledDomain!.Value;
        await Assert.That(domain.VStart).IsEqualTo(face.Surface!.KnotsV[0]);
        var loop = record.Loops[face.Loops.Single()];
        var apex = loop.Trims.Single(trim => trim.SingularVertex.HasValue);
        var point = record.Vertices[apex.SingularVertex!.Value].Point;
        var expected = new Point3d(x, y, z - Math.Sqrt((minor - major) * (minor + major)));
        await Assert.That(point.X).IsEqualTo(expected.X);
        await Assert.That(point.Y).IsEqualTo(expected.Y);
        await Assert.That(point.Z).IsEqualTo(expected.Z).Within(1e-10);
        var support = SurfaceConverter.ToKernel(face.Surface);
        for (var i = 0; i <= 8; i++)
        {
            var u = double.Lerp(domain.UStart, domain.UEnd, i / 8d);
            var lifted = support.Evaluate(u, domain.VStart);
            await Assert.That(lifted.OffsetFrom(expected).Length).IsLessThan(1e-10);
        }
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var (area, volume) = ToroidalMeasures(major, minor, -Math.Acos(-major / minor), -Math.PI / 2, disks: 1);
        if (!spindle)
            await Assert.That(volume).IsEqualTo(Math.PI * Math.Pow(major, 3) * (5d / 3 - Math.PI / 2)).Within(1e-12);
        await Compare(record, key, area, volume);
    }

    private static (double Area, double Volume) ToroidalMeasures(double major, double minor, double lo, double hi, int disks)
    {
        var area = Math.Tau * minor * Math.Abs(major * (hi - lo) + minor * (Math.Sin(hi) - Math.Sin(lo)));
        var upperRadius = major + minor * Math.Cos(hi);
        area += Math.PI * upperRadius * upperRadius;
        if (disks == 2)
        {
            var lowerRadius = major + minor * Math.Cos(lo);
            area += Math.PI * lowerRadius * lowerRadius;
        }
        return (area, Math.PI * minor * Math.Abs(Primitive(hi) - Primitive(lo)));

        double Primitive(double angle)
        {
            var sine = Math.Sin(angle);
            return major * major * sine + major * minor * (angle + sine * Math.Cos(angle)) +
                minor * minor * (sine - sine * sine * sine / 3);
        }
    }

    [Test]
    [Arguments(2335, 2304, "spindle-patch-outer", "spindle-patch-outer", 0d, 60d, 30d, false, false)]
    [Arguments(2337, 2305, "spindle-patch-negative-major", "spindle-patch-outer", 0d, 60d, 150d, true, false)]
    [Arguments(2375, 2350, "spindle-patch-inner", "spindle-patch-inner", 150d, 180d, 165d, false, false)]
    [Arguments(2418, 2400, "spindle-patch-pole", "spindle-patch-pole", 90d, 120d, 105d, false, true)]
    [Arguments(2456, 2432, "horn-patch-pole", "horn-patch-pole", 90d, 180d, 135d, false, true)]
    public async Task Should_bound_a_toroidal_patch_on_its_authored_side(int shellId, int surfaceId, string key, string cppKey,
        double lower, double upper, double sampleAngle, bool reverseFace, bool hasPole)
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_toroidal_seams.stp")), 6);
        var record = reader.ReadShell((ulong)shellId);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        var face = record.Faces.Single();
        await Assert.That(face.SurfaceLabel).IsTypeOf<PlacedRevolutionSurfaceRecord>();
        await Assert.That(face.FirstSideIsReversed).IsEqualTo(reverseFace);
        var placed = (PlacedRevolutionSurface3d)SurfaceConverter.ToKernel(face.SurfaceLabel!);
        var authored = (ToroidalSurface3d)reader.ReadSurface((ulong)surfaceId);
        var major = Math.Abs(authored.MajorRadius);
        var minor = authored.MinorRadius;
        var height = Math.Sqrt((minor - major) * (minor + major));
        foreach (var end in new[] { placed.ProfileDomain.Min, placed.ProfileDomain.Max })
        {
            var pole = placed.Profile.Evaluate(end);
            await Assert.That(double.Hypot(pole.X, pole.Y)).IsEqualTo(0d).Within(1e-15);
            await Assert.That(Math.Abs(pole.Z)).IsEqualTo(height).Within(1e-14);
        }

        var u = reverseFace ? Math.PI + .4 : .4;
        var v = sampleAngle * Math.PI / 180;
        var (point, du, dv) = authored.EvaluateWithDerivatives(u, v);
        var (actual, tangentU, tangentV) = placed.EvaluateWithDerivatives(u, ConicSplineForm.ParameterAtAngle(v));
        await Assert.That(actual.OffsetFrom(point).Length).IsLessThan(1e-12);
        await Assert.That(tangentU.Subtract(du).Length).IsLessThan(1e-12);
        await Assert.That(tangentV.Cross(dv).Length).IsLessThan(1e-11);
        await Assert.That(tangentV.Dot(dv)).IsGreaterThan(0d);

        var trims = record.Loops[face.Loops.Single()].Trims;
        await Assert.That(trims.Count(trim => trim.Edge.HasValue)).IsEqualTo(hasPole ? 3 : 4);
        await Assert.That(trims.Count(trim => trim.SingularVertex.HasValue)).IsEqualTo(hasPole ? 1 : 0);
        if (hasPole)
        {
            var vertex = trims.Single(trim => trim.SingularVertex.HasValue).SingularVertex!.Value;
            var pole = authored.Frame.Origin.Along(authored.Frame.ZAxis, height);
            await Assert.That(record.Vertices[vertex].Point).IsEqualTo(new Coordinate3(pole.X, pole.Y, pole.Z));
        }

        var lo = lower * Math.PI / 180;
        var hi = upper * Math.PI / 180;
        var area = Math.PI / 2 * minor * Math.Abs(major * (hi - lo) + minor * (Math.Sin(hi) - Math.Sin(lo)));
        await Compare(record, key, area, 0);
    }

    [Test]
    public async Task Should_reject_a_toroidal_patch_with_bounds_on_both_branches()
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_toroidal_seams.stp")), 6);
        Action read = () => reader.ReadShell(2462);
        await Assert.That(read).Throws<StepGeometryException>();
        var reference = await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE");
        await Assert.That(reference["spindle-patch-mixed-branches"][0]).IsEqualTo(1d);
    }

    [Test]
    [Arguments(2504, 2500, "signed-ring-patch", true, false)]
    [Arguments(2505, 2501, "hinted-ring-patch", false, false)]
    [Arguments(2559, 2500, "signed-quarter-patch", true, true)]
    [Arguments(2560, 2501, "hinted-quarter-patch", false, true)]
    public async Task Should_assemble_a_ring_patch_from_a_signed_toroidal_chart(int shellId, int supportId, string key, bool negative,
        bool quarterGrid)
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_toroidal_seams.stp")), 6);
        var authored = (ToroidalSurface3d)reader.ReadSurface((ulong)supportId);
        await Assert.That(authored.MajorRadius).IsEqualTo(negative ? -5d : 5d);
        if (!negative)
            await Assert.That(authored.SelectOuter).IsFalse();

        var record = reader.ReadShell((ulong)shellId);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        var face = record.Faces.Single();
        await Assert.That(face.FirstSideIsReversed).IsFalse();
        await Assert.That(face.SurfaceLabel).IsTypeOf<TorusSurfaceRecord>();
        var ring = (TorusSurface3d)SurfaceConverter.ToKernel(face.SurfaceLabel!);
        await Assert.That(ring.MajorRadius).IsEqualTo(5d);
        await Assert.That(ring.MinorRadius).IsEqualTo(1d);

        var (point, du, dv) = authored.EvaluateWithDerivatives(negative ? Math.PI + .4 : .4, negative ? Math.PI - .2 : .2);
        var local = ring.Frame.ToLocal(point);
        var u = Math.Atan2(local.Y, local.X);
        var v = Math.Atan2(local.Z, double.Hypot(local.X, local.Y) - ring.MajorRadius) - ring.TubeStartRadians;
        var (normalized, tangentU, tangentV) = ring.EvaluateWithDerivatives(u, v);
        await Assert.That(point.OffsetFrom(normalized).Length).IsLessThan(1e-12);
        await Assert.That(du.Subtract(tangentU).Length).IsLessThan(1e-12);
        await Assert.That(dv.Subtract(tangentV.Scale(negative ? -1 : 1)).Length).IsLessThan(1e-12);

        var trims = record.Loops[face.Loops.Single()].Trims;
        await Assert.That(trims.Length).IsEqualTo(4);
        await Assert.That(trims.Where(trim => trim.Edge.HasValue).Select(trim => trim.Edge).Distinct().Count()).IsEqualTo(4);
        var lower = quarterGrid ? 0 : -20 * Math.PI / 180;
        var upper = quarterGrid ? Math.PI / 2 : 37 * Math.PI / 180;
        var width = quarterGrid ? Math.PI / 2 : 55 * Math.PI / 180;
        var area = width * (5 * (upper - lower) + Math.Sin(upper) - Math.Sin(lower));
        if (!quarterGrid)
        {
            var reference = await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE");
            await Assert.That(reference[$"{key}-native-limitation"][0]).IsEqualTo(1d);
        }
        await Compare(record, quarterGrid ? key : "canonical-ring-patch", area, 0);
    }

    [Test]
    [Arguments(2516, "signed-half-ring")]
    [Arguments(2517, "hinted-half-ring")]
    public async Task Should_close_a_signed_ring_band_against_its_annulus(int solidId, string key)
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_toroidal_seams.stp")), 6);
        var record = reader.ReadSolid((ulong)solidId);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.ClassifyPoint(new(20, 0, 1), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));
        await Assert.That(body.ClassifyPoint(new(20, 0, -1), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(0));
        var torus = record.Faces.Single(face => face.SurfaceLabel is TorusSurfaceRecord);
        var trimUses = record.Loops[torus.Loops.Single()].Trims;
        var seam = trimUses.GroupBy(use => use.Edge).Single(uses => uses.Count() == 2);
        await Assert.That(seam.Count(use => use.IsReversed)).IsEqualTo(1);
        await Assert.That(body.GetEdgeLength(new(seam.Key!.Value), 1e-9)).IsEqualTo(5 * Math.PI).Within(1e-7);
        var reference = await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE");
        await Assert.That(reference[$"{key}-native-limitation"][0]).IsEqualTo(1d);
        await Compare(record, "half-torus", 200 * Math.PI * Math.PI + 400 * Math.PI, 500 * Math.PI * Math.PI);
    }

    [Test]
    public async Task Should_refuse_an_offset_of_the_signed_ring_before_normalizing_its_chart()
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_toroidal_seams.stp")), 6);
        await Assert.That(reader.ReadSurface(2520)).IsTypeOf<StepOffsetSurface>();
        Action read = () => reader.ReadShell(2522);
        await Assert.That(read).Throws<NotSupportedException>();
        var reference = await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE");
        await Assert.That(reference["signed-ring-offset-refused"][0]).IsEqualTo(1d);
    }

    [Test]
    [Arguments(2097, "torus-complement", 1, false)]
    [Arguments(2100, "torus-complement-two", 2, false)]
    [Arguments(2123, "torus-authored-seams", 1, true)]
    public async Task Should_close_the_ring_torus_outside_its_patches(int id, string key, int patches, bool authored)
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_toroidal_seams.stp")), 6);
        var record = reader.ReadSolid((ulong)id);
        var outside = record.Faces.Single(face => face.Loops.Length == patches + 1);
        var outer = record.Loops[outside.Loops[0]].Trims;
        await Assert.That(outer.Length).IsEqualTo(4);
        var seams = outer.GroupBy(use => use.Edge!.Value).ToArray();
        await Assert.That(seams.Length).IsEqualTo(2);
        foreach (var seam in seams)
        {
            await Assert.That(seam.Count()).IsEqualTo(2);
            await Assert.That(seam.Count(use => use.IsReversed)).IsEqualTo(1);
            var edge = record.Edges[seam.Key];
            await Assert.That(edge.StartVertex).IsEqualTo(edge.EndVertex);
            await Assert.That(edge.CurveLabel is CircleRecord).IsEqualTo(authored);
        }
        var corner = record.Edges[seams[0].Key].StartVertex!.Value;
        await Assert.That(record.Edges[seams[1].Key].StartVertex).IsEqualTo(corner);
        var point = record.Vertices[corner].Point;
        var reference = await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE");
        var xyz = reference[$"{key}-corner"];
        await Assert.That(new Point3d(point.X, point.Y, point.Z).OffsetFrom(new(xyz[0], xyz[1], xyz[2])).Length).IsLessThan(1e-7);

        var label = (TorusSurfaceRecord)outside.SurfaceLabel!;
        var surface = SurfaceConverter.ToKernel(label);
        await Assert.That(surface.Evaluate(0, 0).OffsetFrom(new(point.X, point.Y, point.Z)).Length).IsLessThan(1e-7);
        var chart = outside.ModeledDomain!.Value;
        await Assert.That(chart.UEnd - chart.UStart).IsEqualTo(4).Within(1e-10);
        await Assert.That(chart.VEnd - chart.VStart).IsEqualTo(4).Within(1e-10);
        var patchArea = PatchArea(55, -20, 37);
        var extraArea = patches == 2 ? PatchArea(33, 109, 148) : 0;
        const double tolerance = 1e-7;
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        var holes = outside.Loops.Skip(1).SelectMany(i => record.Loops[i].Trims).ToDictionary(trim => trim.Edge!.Value);
        await Assert.That(holes.Count).IsEqualTo(4 * patches);
        var actualPatchAreas = new List<double>();
        for (var i = 0; i < record.Faces.Length; i++)
        {
            var face = record.Faces[i];
            var area = body.GetFaceArea(new(i), tolerance);
            if (face == outside)
                await Assert.That(area).IsEqualTo(20 * Math.PI * Math.PI - patchArea - extraArea).Within(1e-5);
            else
            {
                actualPatchAreas.Add(area);
                var border = record.Loops[face.Loops.Single()].Trims;
                await Assert.That(border.Length).IsEqualTo(4);
                foreach (var use in border)
                    await Assert.That(holes[use.Edge!.Value].IsReversed).IsNotEqualTo(use.IsReversed);
            }
        }
        await Assert.That(actualPatchAreas.Max()).IsEqualTo(patchArea).Within(1e-6);
        if (patches == 2)
            await Assert.That(actualPatchAreas.Min()).IsEqualTo(extraArea).Within(1e-6);
        await Compare(record, key, 20 * Math.PI * Math.PI, 10 * Math.PI * Math.PI);

        static double PatchArea(double sweep, double low, double high)
        {
            const double radians = Math.PI / 180;
            return sweep * radians * (5 * (high - low) * radians + Math.Sin(high * radians) - Math.Sin(low * radians));
        }
    }

    [Test]
    [Arguments(2145, "torus-ring-slit", 2138, 2)]
    [Arguments(2165, "torus-tube-slit", 2158, 2)]
    [Arguments(2174, "torus-closed-slit", 2108, 1)]
    public async Task Should_close_a_ring_torus_around_an_authored_slit(int id, string key, int edgeId, int vertices)
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_toroidal_seams.stp")), 6);
        var record = reader.ReadSolid((ulong)id);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Vertices.Length).IsEqualTo(vertices);
        await Assert.That(record.Edges.Length).IsEqualTo(vertices + 1);
        var face = record.Faces.Single();
        await Assert.That(face.SurfaceLabel).IsTypeOf<TorusSurfaceRecord>();
        var trims = record.Loops[face.Loops.Single()].Trims;
        await Assert.That(trims.Length).IsEqualTo(2 * record.Edges.Length);
        foreach (var uses in trims.GroupBy(trim => trim.Edge!.Value))
        {
            await Assert.That(uses.Count()).IsEqualTo(2);
            await Assert.That(uses.Count(use => use.IsReversed)).IsEqualTo(1);
        }

        var original = reader.ReadEdge((ulong)edgeId);
        var circle = (Circle3d)original.Curve;
        var x = circle.Frame.XAxis;
        var y = circle.Frame.YAxis;
        var label = new CircleRecord(new(circle.Center.X, circle.Center.Y, circle.Center.Z),
            new(x.X, x.Y, x.Z), new(y.X, y.Y, y.Z), circle.Radius);
        var form = BrepConverter.WithAnalyticEdgeForm(new EdgeRecord(label, original.Interval.Min, original.Interval.Max,
            null, null, false, null));
        var retained = record.Edges.Single(edge => edge.CurveLabel == label && edge.Start == form.Start && edge.End == form.End);
        await Assert.That(record.Vertices[retained.StartVertex!.Value].Point)
            .IsEqualTo(new Coordinate3(original.Start.Point.X, original.Start.Point.Y, original.Start.Point.Z));
        await Assert.That(record.Vertices[retained.EndVertex!.Value].Point)
            .IsEqualTo(new Coordinate3(original.End.Point.X, original.End.Point.Y, original.End.Point.Z));

        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.ClassifyPoint(new(0, 0, 0), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(0));
        await Assert.That(body.ClassifyPoint(new(5, 0, 0), includeBoundary: false).Region).IsEqualTo(new BrepRegionId(1));
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await Compare(record, key, 20 * Math.PI * Math.PI, 10 * Math.PI * Math.PI);
    }

    [Test]
    [Arguments(2214, "revolved-circle-torus", 2208, 1)]
    [Arguments(2215, "revolved-circle-torus-reversed", 2209, -1)]
    [Arguments(2221, "revolved-circle-torus-offset", 2218, -1)]
    public async Task Should_canonicalize_revolved_circles_and_their_offsets(int id, string key, int support, int normalSign)
    {
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_toroidal_seams.stp")), 6);
        var original = reader.ReadSurface((ulong)support);
        if (id == 2221)
            await Assert.That(original).IsTypeOf<StepOffsetSurface>();
        else
            await Assert.That(original).IsTypeOf<PlacedRevolutionSurface3d>();
        var (_, du, dv) = original.EvaluateWithDerivatives(0, 0);
        await Assert.That(Math.Sign(du.Cross(dv).X)).IsEqualTo(normalSign);
        var record = reader.ReadSolid((ulong)id);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        await Assert.That(face.FirstSideIsReversed).IsFalse();
        var torus = (TorusSurfaceRecord)face.SurfaceLabel!;
        var native = (await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE"))
            [$"{key}-support"];
        await Assert.That(torus.MajorRadius).IsEqualTo(native[0]).Within(1e-12);
        await Assert.That(torus.MinorRadius).IsEqualTo(native[1]).Within(1e-12);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await Compare(record, key, 20 * Math.PI * Math.PI, 10 * Math.PI * Math.PI);
    }

    [Test]
    public async Task Should_reject_a_ring_torus_offset_that_crosses_the_axis()
    {
        var native = await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE");
        await Assert.That(native["torus-offset-axis"][0]).IsEqualTo(1d);
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_toroidal_seams.stp")), 6);
        Action read = () => reader.ReadShell(2224);
        await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*crosses its axis*");
    }

    [Test]
    public async Task Should_reject_a_torus_slit_that_runs_off_both_seam_circles()
    {
        var reference = await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE");
        await Assert.That(reference["torus-off-circle-slit"][0]).IsEqualTo(1d);
        var reader = new StepGeometryReader(StepPart21.Parse(Source("step_toroidal_seams.stp")), 6);
        Action read = () => reader.ReadSolid(2190);
        await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*does not lie on a ring or tube circle*");
    }

    [Test]
    public async Task Should_clamp_and_seam_a_uniform_spline_prism_closed_in_v()
    {
        var reader = Reader(Source("step_spline_bands.stp"));
        var record = reader.ReadSolid(74);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single(face => face.Surface is not null);
        var knots = face.Surface!.KnotsV;
        await Assert.That(knots.Take(4)).IsEquivalentTo(new[] { 3d, 3d, 3d, 3d });
        await Assert.That(knots.TakeLast(4)).IsEquivalentTo(new[] { 11d, 11d, 11d, 11d });
        await CheckSplineSeam(record, face, SurfaceParameterAxis.V, new(3, 11), new(0, 1));
        await Assert.That(BrepConverter.ToKernel(record, validateTopology: true).IsManifoldSolid).IsTrue();

        var rim = (BSplineCurve)reader.ReadCurve(41);
        // Three Gauss stations integrate the degree-five planar area integrand exactly on each cubic knot span.
        var flux = 0d;
        var offset = Math.Sqrt(3d / 5) / 2;
        for (var knot = 3; knot < 11; knot++)
        {
            var middle = knot + .5;
            flux += (5 * Cross(middle - offset) + 8 * Cross(middle) + 5 * Cross(middle + offset)) / 18;
        }
        await Compare(record, "spline-v", flux + 4 * rim.GetArcLength(), 2 * flux);

        double Cross(double t)
        {
            var (point, tangent) = rim.EvaluateWithDerivative(t);
            return point.X * tangent.Y - point.Y * tangent.X;
        }
    }

    [Test]
    [Arguments(1218, 1217, "spline-u", 2)]
    [Arguments(1214, 1213, "spline-u-split", 3)]
    public async Task Should_cut_a_rational_band_at_the_original_u_boundary(int shellId, int faceId, string key, int vertices)
    {
        var reader = Reader(Source("step_spline_seam.stp"));
        var record = reader.ReadShell((ulong)shellId);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Vertices.Length).IsEqualTo(vertices);
        await CheckSplineSeam(record, record.Faces.Single(), SurfaceParameterAxis.U, new(0, 4), new(0, 2));
        var expectedLoops = JsonSerializer.Serialize(record.Loops);
        await Assert.That(JsonSerializer.Serialize(reader.ReadSplineFace((ulong)faceId).Loops)).IsEqualTo(expectedLoops);
        await Assert.That(JsonSerializer.Serialize(reader.ReadSplineShell((ulong)shellId).Loops)).IsEqualTo(expectedLoops);
        if (vertices == 3)
        {
            var lowerRim = record.Loops.Single().Trims.Where(trim =>
                trim.ParameterCurve is SplineCurve2dRecord uv && uv.Controls.All(point => point.Y == 0)).ToArray();
            await Assert.That(lowerRim.Length).IsEqualTo(2);
            foreach (var use in lowerRim)
            {
                var uv = UvCurveConverter.ToKernel((UvCurveRecord)use.ParameterCurve);
                var t = new ParameterInterval(uv.DomainStart, uv.DomainEnd).Midpoint;
                await Assert.That(uv.Evaluate(t).X).IsEqualTo(t < 4 ? t : t - 4).Within(1e-9);
            }
        }
        await Compare(record, key, 4 * Math.PI, 0);
    }

    [Test]
    [Arguments(1525, 1524, "spline-restart-patch", 1.75, .375)]
    [Arguments(1540, 1539, "spline-restart-band", 1, 1)]
    [Arguments(1557, 1556, "spline-seam-touch", 0, .25)]
    public async Task Should_place_the_closed_spline_chart_around_its_face(int shellId, int faceId, string key,
        double expectedStart, double areaFraction)
    {
        var reader = Reader(Source("step_spline_seam.stp"));
        var record = reader.ReadShell((ulong)shellId);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        var original = (BSplineSurface)reader.ReadSurface(20);
        var moved = (BSplineSurface)SurfaceConverter.ToKernel(face.Surface!);
        var native = (await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE"))[$"{key}-knots"];
        var (start, end) = moved.DomainU;
        await Assert.That(start).IsEqualTo(expectedStart).Within(1e-7);
        await Assert.That(start).IsEqualTo(native[0]).Within(1e-7);
        await Assert.That(end).IsEqualTo(native[1]).Within(1e-7);
        await Assert.That(end - start).IsEqualTo(4d).Within(1e-12);
        await Assert.That(moved.KnotsV.ToArray()).IsEquivalentTo(original.KnotsV.ToArray());
        for (var i = 0; i < 24; i++)
        {
            var u = start + (i + .37) / 6;
            var v = (i + .64) / 12;
            var before = original.EvaluateWithDerivatives(u >= 4 ? u - 4 : u, v);
            var after = moved.EvaluateWithDerivatives(u, v);
            await Assert.That(after.Point.OffsetFrom(before.Point).Length).IsLessThanOrEqualTo(1e-11);
            await Assert.That(after.DerivativeU.Subtract(before.DerivativeU).Length).IsLessThanOrEqualTo(1e-10);
            await Assert.That(after.DerivativeV.Subtract(before.DerivativeV).Length).IsLessThanOrEqualTo(1e-10);
        }
        var trims = record.Loops[face.Loops.Single()].Trims;
        foreach (var trim in trims)
        {
            var curve = UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve);
            for (var i = 0; i <= 16; i++)
            {
                var u = curve.Evaluate(new ParameterInterval(curve.DomainStart, curve.DomainEnd).Evaluate(i / 16d)).X;
                await Assert.That(u).IsGreaterThanOrEqualTo(start - 1e-7);
                await Assert.That(u).IsLessThanOrEqualTo(end + 1e-7);
            }
        }
        if (shellId == 1525)
        {
            var authored = trims.Select(trim => trim.ParameterCurve).OfType<SplineCurve2dRecord>()
                .Single(curve => curve.Degree == 2 && curve.Controls.Length == 3);
            await Assert.That(authored.Controls.All(control => control.X == 4.5)).IsTrue();
        }
        if (shellId == 1540)
        {
            var uses = trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2).ToArray();
            var starts = uses.Select(use =>
            {
                var curve = UvCurveConverter.ToKernel((UvCurveRecord)use.ParameterCurve);
                return curve.Evaluate(curve.DomainStart).X;
            }).Order().ToArray();
            await Assert.That(starts[0]).IsEqualTo(start).Within(1e-7);
            await Assert.That(starts[1]).IsEqualTo(end).Within(1e-7);
        }
        var json = JsonSerializer.Serialize(record);
        await Assert.That(JsonSerializer.Serialize(reader.ReadSplineFace((ulong)faceId))).IsEqualTo(json);
        await Assert.That(JsonSerializer.Serialize(reader.ReadSplineShell((ulong)shellId))).IsEqualTo(json);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(BrepConverter.ToKernel(record, validateTopology: true))))
            .IsEqualTo(json);
        await Compare(record, key, areaFraction * 4 * Math.PI, 0);
    }

    [Test]
    [Arguments(93, "spline-v-cone", 4d)]
    [Arguments(100, "spline-v-cone-point", 4.00000002)]
    public async Task Should_join_a_cubic_rim_to_its_collapsed_v_row(int id, string key, double apexZ)
    {
        var reader = Reader(Source("step_spline_bands.stp"));
        var record = reader.ReadSolid((ulong)id);
        await CheckSplineCone(record, SurfaceParameterAxis.V, new(3, 11), new(0, 1), atMinimum: true, apexZ, expectedRimPieces: 1);
        var rim = (BSplineCurve)reader.ReadCurve(41);
        // Integrate the ruled cone Jacobian over the planar rim. The radial fraction integrates to one half.
        var flux = 0d;
        var slant = 0d;
        const int panelsPerSpan = 32;
        for (var i = 0; i < 8 * panelsPerSpan; i++)
        {
            var low = 3 + i / (double)panelsPerSpan;
            var (a, al) = Integrands(low);
            var (b, bl) = Integrands(low + .5 / panelsPerSpan);
            var (c, cl) = Integrands(low + 1d / panelsPerSpan);
            flux += (a + 4 * b + c) / (6 * panelsPerSpan);
            slant += (al + 4 * bl + cl) / (6 * panelsPerSpan);
        }
        await Compare(record, key, (flux + slant) / 2, 2 * flux / 3);

        (double Cross, double Slant) Integrands(double t)
        {
            var (point, tangent) = rim.EvaluateWithDerivative(t);
            var cross = point.X * tangent.Y - point.Y * tangent.X;
            return (cross, double.Hypot(4 * tangent.Length, cross));
        }
    }

    [Test]
    public async Task Should_split_a_rational_rim_at_the_knot_and_continue_the_seam_to_its_u_pole()
    {
        var reader = Reader(Source("step_spline_seam.stp"));
        var record = reader.ReadSolid(1319);
        await CheckSplineCone(record, SurfaceParameterAxis.U, new(0, 4), new(0, 2), atMinimum: false, 2, expectedRimPieces: 2);
        var shellLoops = JsonSerializer.Serialize(reader.ReadShell(1320).Loops);
        await Assert.That(JsonSerializer.Serialize(reader.ReadSplineFace(1308).Loops)).IsEqualTo(shellLoops);
        await Assert.That(JsonSerializer.Serialize(reader.ReadSplineShell(1320).Loops)).IsEqualTo(shellLoops);
        await Compare(record, "spline-u-cone", Math.PI * (1 + Math.Sqrt(5)), 2 * Math.PI / 3);
    }

    [Test]
    public async Task Should_close_the_rational_support_before_inserting_the_shared_seam()
    {
        const string key = "spline-closure";
        var source = Source("step_spline_seam.stp");
        var exchange = StepPart21.Parse(source);
        var reader = new StepGeometryReader(exchange, 1433);
        var authored = (BSplineSurface)reader.ReadSurface(1404);
        await Assert.That(new PeriodicSplineSurface3d(authored).IsPeriodicU).IsFalse();
        var record = reader.ReadSolid(1429);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);

        var face = record.Faces.Single(face => face.Surface is not null);
        await CheckSplineSeam(record, face, SurfaceParameterAxis.U, new(0, 4), new(0, 2));
        var closed = (BSplineSurface)SurfaceConverter.ToKernel(face.Surface!);
        await Assert.That(new PeriodicSplineSurface3d(closed).IsPeriodicU).IsTrue();
        await Assert.That(closed.ControlPoints[2..^2].ToArray()).IsEquivalentTo(authored.ControlPoints[2..^2].ToArray());
        await Assert.That(closed.Weights.ToArray()).IsEquivalentTo(authored.Weights.ToArray());
        var ends = (await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE"))[$"{key}-ends"];
        var controls = new[] { closed.ControlPoints[0], closed.ControlPoints[1], closed.ControlPoints[^2], closed.ControlPoints[^1] };
        await Assert.That(ends.Length).IsEqualTo(controls.Length * 4);
        for (var i = 0; i < controls.Length; i++)
        {
            var expected = new Point3d(ends[4 * i], ends[4 * i + 1], ends[4 * i + 2]);
            await Assert.That(controls[i].OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-13);
            await Assert.That(ends[4 * i + 3]).IsEqualTo(1d);
        }
        var sheet = reader.ReadSplineFace(1417);
        await Assert.That(JsonSerializer.Serialize(sheet.Faces.Single().Surface)).IsEqualTo(JsonSerializer.Serialize(face.Surface));
        var shell = reader.ReadSplineShell(1430);
        await Assert.That(JsonSerializer.Serialize(shell)).IsEqualTo(JsonSerializer.Serialize(sheet));
        await Compare(record, key, 6 * Math.PI, 2 * Math.PI);

        var missingUncertainty = new StepGeometryReader(exchange).ReadSolid(1429);
        await Assert.That(JsonSerializer.Serialize(missingUncertainty)).IsEqualTo(json);

        var tightSource = source.Replace("LENGTH_MEASURE(0.001)", "LENGTH_MEASURE(0.0000001)", StringComparison.Ordinal);
        var strict = new StepGeometryReader(StepPart21.Parse(tightSource), 1433);
        Action open = () => strict.ReadSolid(1429);
        await Assert.That(open).Throws<StepGeometryException>();
    }

    [Test]
    public async Task Should_keep_the_existing_seam_on_a_wavy_closed_spline_prism()
    {
        var source = Source("step_wavy_prism.stp");
        var reader = new StepGeometryReader(StepPart21.Parse(source), 437);
        var record = reader.ReadSolid(434);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(record.Vertices.Length).IsEqualTo(2);
        await Assert.That(record.Edges.Length).IsEqualTo(3);
        var face = record.Faces.Single(face => face.Surface is not null);
        var trims = record.Loops[face.Loops.Single()].Trims;
        await Assert.That(trims.Length).IsEqualTo(4);
        var pair = trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(pair.Count(trim => trim.IsReversed)).IsEqualTo(1);
        var chartBranches = new List<double>();
        foreach (var trim in pair)
        {
            var curve = UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve);
            var mid = curve.Evaluate(.5);
            await Assert.That(mid.Y).IsEqualTo(2.5d).Within(1e-8);
            chartBranches.Add(mid.X);
        }
        await Assert.That(chartBranches.Order().First()).IsEqualTo(0d).Within(1e-8);
        await Assert.That(chartBranches.Order().Last()).IsEqualTo(1d).Within(1e-8);

        var rim = (BSplineCurve)reader.ReadCurve(400);
        var flux = 0d;
        const int panels = 116 * 64;
        for (var i = 0; i < panels; i++)
        {
            var start = i / (double)panels;
            var end = (i + 1d) / panels;
            flux += (Cross(start) + 4 * Cross((start + end) / 2) + Cross(end)) / (6 * panels);
        }
        await Compare(record, "spline-wavy", flux + 5 * rim.GetArcLength(), 2.5 * flux);

        double Cross(double t)
        {
            var (point, tangent) = rim.EvaluateWithDerivative(t);
            return point.X * tangent.Y - point.Y * tangent.X;
        }
    }

    private static async Task CheckSplineCone(BrepRecord record, SurfaceParameterAxis axis, ParameterInterval wrap,
        ParameterInterval across, bool atMinimum, double apexZ, int expectedRimPieces)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        var side = record.Faces.Single(face => face.Surface is not null);
        var ring = record.Loops[side.Loops.Single()];
        var singular = ring.Trims.Single(trim => trim.SingularVertex.HasValue);
        var apex = record.Vertices[singular.SingularVertex!.Value];
        await Assert.That(apex.Point).IsEqualTo(new Coordinate3(0, 0, apexZ));
        if (apexZ > 4)
            await Assert.That(apex.Tolerance).IsGreaterThanOrEqualTo(apexZ - 4);

        var seam = ring.Trims.Where(trim => trim.Edge.HasValue).GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(seam.Count(trim => trim.IsReversed)).IsEqualTo(1);
        var edge = record.Edges[seam.Key!.Value];
        await Assert.That(atMinimum ? edge.StartVertex : edge.EndVertex).IsEqualTo(singular.SingularVertex);
        var otherVertex = (atMinimum ? edge.EndVertex : edge.StartVertex)!.Value;
        var rim = record.Vertices[otherVertex].Point;
        var curve = body.GetEdge(new(seam.Key.Value)).Curve;
        var middle = curve.Evaluate(across.Midpoint);
        await Assert.That(middle.X).IsEqualTo(rim.X / 2).Within(1e-9);
        await Assert.That(middle.Y).IsEqualTo(rim.Y / 2).Within(1e-9);
        await Assert.That(middle.Z).IsEqualTo(apexZ > 2 ? 2d : 1d).Within(1e-9);

        var coordinates = (SplineCurve2dRecord)singular.ParameterCurve;
        var acrossPole = atMinimum ? across.Min : across.Max;
        var start = axis == SurfaceParameterAxis.U ? new Coordinate2(wrap.Max, acrossPole) : new(acrossPole, wrap.Max);
        var end = axis == SurfaceParameterAxis.U ? new Coordinate2(wrap.Min, acrossPole) : new(acrossPole, wrap.Min);
        await Assert.That(coordinates.Controls[0]).IsEqualTo(start);
        await Assert.That(coordinates.Controls[^1]).IsEqualTo(end);
        var cap = record.Faces.Single(face => face.Plane is not null);
        var capEdges = record.Loops[cap.Loops.Single()].Trims.Select(trim => trim.Edge).ToArray();
        await Assert.That(capEdges.Length).IsEqualTo(expectedRimPieces);
        await Assert.That(capEdges).IsEquivalentTo(ring.Trims.Where(trim => trim.Edge.HasValue && trim.Edge != seam.Key).Select(trim => trim.Edge));
    }

    private static async Task CheckSplineSeam(BrepRecord record, FaceRecord face, SurfaceParameterAxis axis,
        ParameterInterval along, ParameterInterval across)
    {
        var loop = record.Loops[face.Loops.Single()];
        var pair = loop.Trims.GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(pair.Count(trim => trim.IsReversed)).IsEqualTo(1);
        var uv = pair.Select(trim => UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve)).ToArray();
        var first = uv[0].Evaluate(across.Midpoint);
        var second = uv[1].Evaluate(across.Midpoint);
        var fixedCoordinates = axis == SurfaceParameterAxis.U ? new[] { first.X, second.X } : new[] { first.Y, second.Y };
        await Assert.That(fixedCoordinates).IsEquivalentTo(new[] { along.Min, along.Max });
        var curve = BrepConverter.ToKernel(record, validateTopology: true).GetEdge(new(pair.Key!.Value)).Curve;
        var seam = curve.Evaluate(across.Midpoint);
        var basePoint = record.Vertices[record.Edges[pair.Key.Value].StartVertex!.Value].Point;
        await Assert.That(seam.X).IsEqualTo(basePoint.X).Within(1e-9);
        await Assert.That(seam.Y).IsEqualTo(basePoint.Y).Within(1e-9);
        await Assert.That(seam.Z).IsEqualTo(axis == SurfaceParameterAxis.U ? 1d : 2d).Within(1e-9);
    }

    private static async Task Compare(BrepRecord record, string key, double area, double volume)
    {
        var rust = await SolidCoreReference.ReadObservations("step_bands", "TEDTOOLKIT_STEP_BANDS_SOLIDCORE_REFERENCE");
        var expected = rust[key];
        await Assert.That(record.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(record.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(record.Faces.Length).IsEqualTo((int)expected[2]);
        await Assert.That(record.Shells.Length).IsEqualTo((int)expected[3]);
        await Assert.That(record.Regions.Length).IsEqualTo((int)expected[4]);
        var measure = BrepOperations.Measure(record, 1e-7);
        await Assert.That(measure.SurfaceArea).IsEqualTo(area).Within(1e-6 * area);
        await Assert.That(measure.Volume).IsEqualTo(volume).Within(1e-6 * Math.Max(1, volume));
        await Assert.That(measure.SurfaceArea).IsEqualTo(expected[5]).Within(1e-6 * area);
        await Assert.That(measure.Volume).IsEqualTo(expected[6]).Within(1e-6 * Math.Max(1, volume));
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.015) { RefineSurfaceInterior = true });
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        var native = rust[$"{key}-mesh"];
        await Assert.That(measured.Euler).IsEqualTo((int)native[4]);
        await Assert.That(measured.InvalidEdges).IsEqualTo((int)native[3]);
        if (volume != 0)
        {
            await Assert.That(measured.OpenEdges).IsEqualTo((int)native[2]);
            await Assert.That(measured.Volume).IsEqualTo(native[6]).Within(.01 * volume);
        }
        else
        {
            var boundarySamples = record.Edges.Select((_, edge) => edge)
                .Where(edge => record.Loops.SelectMany(loop => loop.Trims).Count(trim => trim.Edge == edge) == 1)
                .Sum(edge => mesh.EdgeVertices[edge].Length - 1);
            await Assert.That(measured.OpenEdges).IsEqualTo(boundarySamples);
        }
        await Assert.That(measured.Area).IsEqualTo(native[5]).Within(.01 * area);
    }

    private static StepGeometryReader Reader(string source) => new(StepPart21.Parse(source));

    private static string Source(string name = "step_bands.stp") =>
        File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", name));
}
