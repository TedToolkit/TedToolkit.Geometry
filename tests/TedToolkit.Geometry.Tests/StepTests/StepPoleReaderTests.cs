using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepPoleReaderTests
{
    [Test]
    [Arguments(22, "sphere")]
    [Arguments(25, "one-pole")]
    [Arguments(160, "authored-meridian")]
    [Arguments(170, "reversed-meridian")]
    [Arguments(474, "offset-sphere")]
    public async Task Should_join_the_sphere_poles_with_one_meridian(int id, string key)
    {
        var record = Reader().ReadSolid((ulong)id);
        var face = record.Faces.Single();
        await Assert.That(face.SurfaceLabel).IsTypeOf<SphereSurfaceRecord>();
        var trims = record.Loops[face.Loops.Single()].Trims;
        await Assert.That(trims.Count(trim => trim.Edge == 0)).IsEqualTo(2);
        await Assert.That(trims.Count(trim => trim.SingularVertex.HasValue)).IsEqualTo(2);
        await Assert.That(record.Vertices.Select(v => v.Point.Z).Order().ToArray()).IsEquivalentTo(new[] { -5d, 5d });
        if (id == 474)
            await Assert.That(((SphereSurfaceRecord)face.SurfaceLabel!).Radius).IsEqualTo((await Rust())["offset-sphere-radius"][0]).Within(1e-12);
        await CompareGeometry(record, key, 100 * Math.PI, 500 * Math.PI / 3);
    }

    [Test]
    public async Task Should_clip_a_revolved_half_circle_to_both_poles()
    {
        var reader = Reader();
        var authored = (PlacedRevolutionSurface3d)reader.ReadSurface(486);
        await Assert.That(authored.Profile).IsTypeOf<StepTrimmedCurve>();
        var record = reader.ReadSolid(489);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        var revolution = (PlacedRevolutionSurfaceRecord)face.SurfaceLabel!;
        var profile = (SplineCurveRecord)revolution.Profile;
        var native = (await Rust())["revolved-sphere-profile"];
        await Assert.That(profile.Knots[0]).IsEqualTo(native[0]).Within(1e-12);
        await Assert.That(profile.Knots[^1]).IsEqualTo(native[1]).Within(1e-12);
        await Assert.That(revolution.ProfileParameterFirst).IsEqualTo(native[2] == 1);
        await Assert.That(profile.Weights.Length).IsEqualTo(5);
        var restored = (PlacedRevolutionSurface3d)SurfaceConverter.ToKernel(revolution);
        await Assert.That(restored.Evaluate(0, profile.Knots[0]).OffsetFrom(new(0, 0, 5)).Length).IsLessThanOrEqualTo(1e-12);
        await Assert.That(restored.Evaluate(0, profile.Knots[^1]).OffsetFrom(new(0, 0, -5)).Length).IsLessThanOrEqualTo(1e-12);
        var trims = record.Loops[face.Loops.Single()].Trims;
        await Assert.That(trims.Count(trim => trim.Edge == 0)).IsEqualTo(2);
        await Assert.That(trims.Count(trim => trim.SingularVertex.HasValue)).IsEqualTo(2);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await CompareGeometry(record, "revolved-sphere", 100 * Math.PI, 500 * Math.PI / 3);
    }

    [Test]
    [Arguments(496, "revolved-cone-cap", 10d)]
    [Arguments(499, "revolved-sphere-cap", 5d)]
    public async Task Should_close_a_revolved_rim_at_its_clipped_pole(int id, string key, double height)
    {
        var record = Reader().ReadSolid((ulong)id);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single(candidate => candidate.SurfaceLabel is PlacedRevolutionSurfaceRecord);
        var meridian = (SplineCurveRecord)((PlacedRevolutionSurfaceRecord)face.SurfaceLabel!).Profile;
        var native = (await Rust())[$"{key}-profile"];
        await Assert.That(meridian.Knots[0]).IsEqualTo(native[0]).Within(1e-12);
        await Assert.That(meridian.Knots[^1]).IsEqualTo(native[1]).Within(1e-12);
        var trims = record.Loops[face.Loops.Single()].Trims;
        var apex = trims.Single(trim => trim.SingularVertex.HasValue).SingularVertex!.Value;
        var point = record.Vertices[apex].Point;
        await Assert.That(point.X).IsEqualTo(0d).Within(1e-12);
        await Assert.That(point.Y).IsEqualTo(0d).Within(1e-12);
        await Assert.That(point.Z).IsEqualTo(height).Within(1e-12);
        var seam = trims.Where(trim => trim.Edge.HasValue).GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(seam.Count(trim => trim.IsReversed)).IsEqualTo(1);
        var measured = id == 496 ? 25 * Math.PI * (1 + Math.Sqrt(5)) : 75 * Math.PI;
        await CompareGeometry(record, key, measured, 250 * Math.PI / 3);
    }

    [Test]
    [Arguments(347, "meridian-slit", false)]
    [Arguments(360, "reseated-slit", true)]
    public async Task Should_extend_an_authored_spherical_slit_to_both_poles(int id, string key, bool reseated)
    {
        var reader = Reader();
        var record = reader.ReadSolid((ulong)id);
        var face = record.Faces.Single();
        await Assert.That(face.SurfaceLabel).IsTypeOf<SphereSurfaceRecord>();
        var trims = record.Loops[face.Loops.Single()].Trims;
        var poles = trims.Where(trim => trim.SingularVertex.HasValue)
            .Select(trim => record.Vertices[trim.SingularVertex!.Value].Point).ToArray();
        var expectedPoles = reseated
            ? new Coordinate3[] { new(-5, 0, 0), new(5, 0, 0) }
            : [new(0, 0, -5), new(0, 0, 5)];
        await Assert.That(poles).IsEquivalentTo(expectedPoles);
        foreach (var edge in trims.Where(trim => trim.Edge.HasValue).GroupBy(trim => trim.Edge))
        {
            await Assert.That(edge.Count()).IsEqualTo(2);
            await Assert.That(edge.Count(trim => trim.IsReversed)).IsEqualTo(1);
        }

        foreach (var edgeId in reseated ? new ulong[] { 353 } : [337, 338])
        {
            var original = reader.ReadEdge(edgeId);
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
        }
        await CompareGeometry(record, key, 100 * Math.PI, 500 * Math.PI / 3);
    }

    [Test]
    public async Task Should_reject_a_spherical_slit_on_a_small_circle()
    {
        await Assert.That((await Rust())["off-meridian-slit"][0]).IsEqualTo(1d);
        Action read = () => Reader().ReadSolid(373);
        await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*does not lie on a meridian*");
    }

    [Test]
    [Arguments(434, "revolved-polar-slit", 427, true)]
    [Arguments(450, "spline-polar-slit", 413, false)]
    public async Task Should_extend_a_meridian_slit_on_a_double_cone(int id, string key, int edgeId, bool revolution)
    {
        var reader = Reader();
        var record = reader.ReadSolid((ulong)id);
        var face = record.Faces.Single();
        if (revolution)
            await Assert.That(face.SurfaceLabel).IsTypeOf<PlacedRevolutionSurfaceRecord>();
        else
            await Assert.That(face.SurfaceLabel).IsNull();
        var trims = record.Loops[face.Loops.Single()].Trims;
        var poles = trims.Where(trim => trim.SingularVertex.HasValue)
            .Select(trim => record.Vertices[trim.SingularVertex!.Value].Point).ToArray();
        await Assert.That(poles).IsEquivalentTo(new Coordinate3[] { new(0, 0, -10), new(0, 0, 10) });
        await Assert.That(record.Edges.Length).IsEqualTo(3);
        foreach (var uses in trims.Where(trim => trim.Edge.HasValue).GroupBy(trim => trim.Edge))
        {
            await Assert.That(uses.Count()).IsEqualTo(2);
            await Assert.That(uses.Count(trim => trim.IsReversed)).IsEqualTo(1);
        }
        var original = reader.ReadEdge((ulong)edgeId);
        var retained = record.Edges.Single(edge => edge.Curve is SegmentRecord);
        await Assert.That(record.Vertices[retained.StartVertex!.Value].Point)
            .IsEqualTo(new Coordinate3(original.Start.Point.X, original.Start.Point.Y, original.Start.Point.Z));
        await Assert.That(record.Vertices[retained.EndVertex!.Value].Point)
            .IsEqualTo(new Coordinate3(original.End.Point.X, original.End.Point.Y, original.End.Point.Z));

        if (!revolution)
        {
            var loops = JsonSerializer.Serialize(record.Loops);
            foreach (var shell in new[] { reader.ReadSplineFace(448), reader.ReadSplineShell(451), reader.ReadShell(451) })
            {
                await Assert.That(JsonSerializer.Serialize(shell.Loops)).IsEqualTo(loops);
                await Assert.That(BrepConverter.ToKernel(shell, validateTopology: true).IsManifoldSolid).IsTrue();
            }
        }
        await CompareGeometry(record, key, 50 * Math.PI * Math.Sqrt(5), 500 * Math.PI / 3);
    }

    [Test]
    [Arguments(454, "off-spline-seam-slit")]
    [Arguments(464, "off-revolution-seam-slit")]
    public async Task Should_reject_a_polar_slit_off_its_meridian(int id, string key)
    {
        await Assert.That((await Rust())[key][0]).IsEqualTo(1d);
        Action read = () => Reader().ReadSolid((ulong)id);
        await Assert.That(read).Throws<StepGeometryException>().WithMessageMatching("*does not lie on the support's meridian seam*");
    }

    [Test]
    [Arguments(57, "cone", false)]
    [Arguments(479, "offset-cone", false)]
    [Arguments(67, "rounded", true)]
    [Arguments(102, "rotated", false)]
    public async Task Should_join_a_cone_rim_to_its_model_pole(int id, string key, bool rounded)
    {
        var record = Reader(rounded ? 72UL : null).ReadSolid((ulong)id);
        var side = record.Faces.Single(face => face.SurfaceLabel is ConeSurfaceRecord);
        var trims = record.Loops[side.Loops.Single()].Trims;
        var poleTrim = trims.Single(trim => trim.SingularVertex.HasValue);
        var apex = record.Vertices[poleTrim.SingularVertex!.Value];
        await Assert.That(apex.Point).IsEqualTo(rounded ? new Coordinate3(.0000006, .0000008, 10) : new(0, 0, 10));
        if (rounded)
            await Assert.That(apex.Tolerance).IsGreaterThanOrEqualTo(1e-6);
        var seam = trims.Where(trim => trim.Edge.HasValue).GroupBy(trim => trim.Edge).Single(group => group.Count() == 2);
        await Assert.That(seam.Count(trim => trim.IsReversed)).IsEqualTo(1);
        if (id == 479)
        {
            var cone = record.Faces.Select(face => face.SurfaceLabel).OfType<ConeSurfaceRecord>().Single();
            await Assert.That(cone.RadiusAtOrigin).IsEqualTo((await Rust())["offset-cone-radius"][0]).Within(1e-12);
        }
        await CompareGeometry(record, key, 25 * Math.PI * (1 + Math.Sqrt(5)), 250 * Math.PI / 3);
    }

    [Test]
    [Arguments(83, "hemisphere")]
    [Arguments(105, "no-pole")]
    public async Task Should_close_a_hemisphere_from_its_equator(int id, string key)
    {
        var record = Reader().ReadSolid((ulong)id);
        var face = record.Faces.Single(face => face.SurfaceLabel is SphereSurfaceRecord);
        var trims = record.Loops[face.Loops.Single()].Trims;
        var pole = trims.Single(trim => trim.SingularVertex.HasValue).SingularVertex!.Value;
        await Assert.That(record.Vertices[pole].Point).IsEqualTo(new Coordinate3(0, 0, 5));
        await CompareGeometry(record, key, 75 * Math.PI, 250 * Math.PI / 3);
    }

    [Test]
    [Arguments(134, "dome-through-poles", 0d, -5d)]
    [Arguments(138, "equatorial-dome", 0d, 0d)]
    [Arguments(146, "dome-through-poles", -3d, -4d)]
    public async Task Should_close_a_spherical_dome_along_its_shared_rim(int id, string key, double poleX, double poleY)
    {
        var record = Reader().ReadSolid((ulong)id);
        var dome = record.Faces.Single(face => face.SurfaceLabel is SphereSurfaceRecord);
        var wall = record.Faces.Single(face => face.SurfaceLabel is CylinderSurfaceRecord);
        var domeTrims = record.Loops[dome.Loops.Single()].Trims;
        var wallTrims = record.Loops[wall.Loops.Single()].Trims;
        var poles = domeTrims.Where(trim => trim.SingularVertex.HasValue)
            .Select(trim => record.Vertices[trim.SingularVertex!.Value].Point).ToArray();
        var shared = domeTrims.Where(trim => trim.Edge.HasValue && wallTrims.Any(other => other.Edge == trim.Edge)).ToArray();
        if (poleY != 0)
        {
            var ordered = poles.OrderBy(point => point.Y).ToArray();
            await Assert.That(ordered.Length).IsEqualTo(2);
            await Assert.That(ordered[0].X).IsEqualTo(poleX).Within(1e-12);
            await Assert.That(ordered[0].Y).IsEqualTo(poleY).Within(1e-12);
            await Assert.That(ordered[1].X).IsEqualTo(-poleX).Within(1e-12);
            await Assert.That(ordered[1].Y).IsEqualTo(-poleY).Within(1e-12);
            await Assert.That(shared.Length).IsEqualTo(3);
            await Assert.That(shared.All(trim => wallTrims.Single(other => other.Edge == trim.Edge).IsReversed != trim.IsReversed)).IsTrue();
        }
        else
            await Assert.That(poles).IsEquivalentTo(new[] { new Coordinate3(0, 0, 15) });
        if (id == 146)
            await Assert.That((await Rust())["oblique-dome-pcurve-error"][0]).IsEqualTo(1);
        await CompareGeometry(record, key, 175 * Math.PI, 1000 * Math.PI / 3);
    }

    [Test]
    [Arguments(317, "sphere-complement", 0)]
    [Arguments(322, "sphere-complement-wrap", 1)]
    [Arguments(326, "sphere-complement-reversed", 0)]
    public async Task Should_complete_the_sphere_outside_a_shared_cap(int id, string key, int cap)
    {
        var record = Reader().ReadSolid((ulong)id);
        var first = record.Loops[record.Faces[cap].Loops.Single()].Trims;
        var second = record.Loops[record.Faces[1 - cap].Loops.Single()].Trims;
        var shared = first.Single(trim => trim.Edge.HasValue && second.Any(other => other.Edge == trim.Edge));
        await Assert.That(second.Single(trim => trim.Edge == shared.Edge).IsReversed).IsNotEqualTo(shared.IsReversed);
        var north = record.Vertices[first.Single(trim => trim.SingularVertex.HasValue).SingularVertex!.Value].Point;
        var south = record.Vertices[second.Single(trim => trim.SingularVertex.HasValue).SingularVertex!.Value].Point;
        await Assert.That(north.Y).IsEqualTo(5).Within(1e-12);
        await Assert.That(south.Y).IsEqualTo(-5).Within(1e-12);
        foreach (var rim in new[] { first, second })
        {
            var seam = rim.Where(trim => trim.Edge.HasValue && trim.Edge != shared.Edge).ToArray();
            await Assert.That(seam.Length).IsEqualTo(2);
            await Assert.That(seam[0].Edge).IsEqualTo(seam[1].Edge);
            await Assert.That(seam[0].IsReversed).IsNotEqualTo(seam[1].IsReversed);
        }
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var smaller = body.GetFaceArea(new(cap), 1e-7);
        var larger = body.GetFaceArea(new(1 - cap), 1e-7);
        var rust = (await Rust())[$"{key}-areas"];
        foreach (var (capArea, complementArea) in new[] { (20 * Math.PI, 80 * Math.PI), (rust[0], rust[1]) })
        {
            await Assert.That(smaller).IsEqualTo(capArea).Within(1e-6 * capArea);
            await Assert.That(larger).IsEqualTo(complementArea).Within(1e-6 * complementArea);
        }
        await CompareGeometry(record, key, 100 * Math.PI, 500 * Math.PI / 3, nativeInwardOrientation: id == 326);
    }

    [Test]
    [Arguments(265, 261, 256, "spline-pole")]
    [Arguments(266, 262, 257, "rational-spline-pole")]
    public async Task Should_place_a_spline_pole_on_its_incident_vertex(int id, int faceId, int surfaceId, string key)
    {
        var reader = Reader(268);
        var record = reader.ReadSolid((ulong)id);
        var face = record.Faces[^1];
        var authored = (BSplineSurface)reader.ReadSurface((ulong)surfaceId);
        var spline = (BSplineSurface)SurfaceConverter.ToKernel(face.Surface!);
        await Assert.That(authored.ControlPoints[1].X).IsEqualTo(.0002);
        await Assert.That(spline.Weights.ToArray()).IsEquivalentTo(authored.Weights.ToArray());
        await Assert.That(spline.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, 1, out var collapsed) && collapsed).IsTrue();
        var trim = record.Loops[face.Loops.Single()].Trims.Single(trim => trim.SingularVertex.HasValue);
        var apex = record.Vertices[trim.SingularVertex!.Value].Point;
        await Assert.That(apex).IsEqualTo(new Coordinate3(0, 0, 10));
        var trimCurve = UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve);
        var middle = trimCurve.Evaluate(.5);
        await Assert.That(spline.Evaluate(middle.X, middle.Y).OffsetFrom(new(0, 0, 10)).Length).IsLessThan(1e-12);

        var shape = (await Rust())[$"{key}-controls"];
        var grid = spline.ControlPoints.ToArray();
        var weights = spline.Weights.ToArray();
        await Assert.That(shape.Length).IsEqualTo(grid.Length * 4);
        for (var i = 0; i < grid.Length; i++)
        {
            await Assert.That(grid[i]).IsEqualTo(new Point3d(shape[4 * i], shape[4 * i + 1], shape[4 * i + 2]));
            await Assert.That(weights.Length == 0 ? 1d : weights[i]).IsEqualTo(shape[4 * i + 3]);
        }
        var sheet = reader.ReadSplineFace((ulong)faceId);
        await Assert.That(JsonSerializer.Serialize(sheet.Faces.Single().Surface)).IsEqualTo(JsonSerializer.Serialize(face.Surface));
        var area = 150 + 50 * Math.Sqrt(3);
        const double volume = 1000d / 6;
        await CompareGeometry(record, key, area, volume);

        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.TessellateAll(record));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
        await GeometryAssert.Close(mesh.Area, area, $"{key} uniform mesh area");
        await GeometryAssert.Close(mesh.Volume, volume, $"{key} uniform mesh volume");
    }

    [Test]
    public async Task Should_preserve_a_vertex_loop_on_a_plane_and_reject_a_nonpolar_sphere_loop()
    {
        var reader = Reader();
        var planar = reader.ReadPlanarFace(74);
        var point = planar.Loops[planar.Faces[0].Loops[1]];
        await Assert.That(point.Vertex).IsNotNull();
        await Assert.That(planar.Vertices[point.Vertex!.Value].Point).IsEqualTo(new Coordinate3(5, 0, 0));
        await Assert.That(point.Trims.IsEmpty).IsTrue();
        var mesh = BrepTessellator.TessellateAll(planar);
        await Assert.That(mesh.TopologicalVertices[point.Vertex.Value]).IsNotNull();

        var errors = (await Rust())["invalid"];
        await Assert.That(errors[0]).IsEqualTo(1);
        Action invalid = () => reader.ReadSolid(32);
        await Assert.That(invalid).Throws<StepGeometryException>().WithMessageMatching("*outside both pole tolerances*");
    }

    [Test]
    public async Task Should_use_native_uncertainty_for_a_rounded_cone_without_an_explicit_context()
    {
        var reader = Reader();
        await Assert.That(reader.Context.DistanceUncertaintyMillimeters).IsNull();
        await Assert.That((await Rust())["invalid"][1]).IsEqualTo(0d);
        var record = reader.ReadSolid(67);
        await CompareGeometry(record, "rounded", 25 * Math.PI * (1 + Math.Sqrt(5)), 250 * Math.PI / 3);
    }

    [Test]
    public async Task Should_keep_the_authored_vertex_loop_when_the_apex_is_outside_its_declared_uncertainty()
    {
        var source = ReadFixture().Replace("#71=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.00001),",
            "#71=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.0000001),", StringComparison.Ordinal);
        var tight = new StepGeometryReader(StepPart21.Parse(source), 72);
        await Assert.That(tight.Context.DistanceUncertaintyMillimeters).IsEqualTo(1e-7);

        // The pinned pole_seam creates an exact apex and leaves the off-pole point bound in place.
        var record = tight.ReadSolid(67);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((record.Vertices.Length, record.Edges.Length, record.Faces.Length, record.Shells.Length,
            record.Regions.Length)).IsEqualTo((3, 2, 2, 1, 2));
        var cone = record.Faces.Single(face => face.SurfaceLabel is ConeSurfaceRecord);
        var loops = cone.Loops.Select(index => record.Loops[index]).ToArray();
        var point = record.Vertices[loops.Single(loop => loop.Vertex.HasValue).Vertex!.Value];
        await Assert.That(point.Point).IsEqualTo(new Coordinate3(.0000006, .0000008, 10));
        await Assert.That(point.Tolerance).IsEqualTo(1.3416407864998739e-6).Within(1e-12);
        var apex = record.Vertices[loops.SelectMany(loop => loop.Trims).Single(trim => trim.SingularVertex.HasValue).SingularVertex!.Value];
        await Assert.That(apex.Point.X).IsEqualTo(0);
        await Assert.That(apex.Point.Y).IsEqualTo(0);
        await Assert.That(apex.Point.Z).IsEqualTo(10).Within(1e-12);
    }

    private static async Task CompareGeometry(BrepRecord record, string key, double area, double volume, bool nativeInwardOrientation = false)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Tolerance).IsEqualTo(record.Tolerance ?? Brep.DefaultTolerance);
        // The portable writer omits an explicitly stored allowance equal to the kernel default.
        var canonical = record.Tolerance == Brep.DefaultTolerance ? record with { Tolerance = null } : record;
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(JsonSerializer.Serialize(canonical));

        var native = await Rust();
        var shape = native[key];
        await Assert.That(record.Vertices.Length).IsEqualTo((int)shape[0]);
        await Assert.That(record.Edges.Length).IsEqualTo((int)shape[1]);
        await Assert.That(record.Faces.Length).IsEqualTo((int)shape[2]);
        await Assert.That(record.Shells.Length).IsEqualTo((int)shape[3]);
        await Assert.That(record.Regions.Length).IsEqualTo((int)shape[4]);
        var nativeVolumeSign = nativeInwardOrientation ? -1 : 1;
        var measured = BrepOperations.Measure(record, 1e-7);
        foreach (var (expectedArea, expectedVolume) in new[] { (area, volume), (shape[5], nativeVolumeSign * shape[6]) })
        {
            await Assert.That(measured.SurfaceArea).IsEqualTo(expectedArea).Within(1e-6 * area);
            await Assert.That(measured.Volume).IsEqualTo(expectedVolume).Within(1e-6 * volume);
        }

        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02) { RefineSurfaceInterior = true });
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        var expected = native[$"{key}-mesh"];
        await Assert.That(observed.OpenEdges).IsEqualTo((int)expected[2]);
        await Assert.That(observed.InvalidEdges).IsEqualTo((int)expected[3]);
        await Assert.That(observed.Euler).IsEqualTo((int)expected[4]);
        await Assert.That(observed.Area).IsEqualTo(expected[5]).Within(.015 * area);
        await Assert.That(observed.Volume).IsEqualTo(nativeVolumeSign * expected[6]).Within(.015 * volume);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Rust() =>
        SolidCoreReference.ReadObservations("step_poles", "TEDTOOLKIT_STEP_POLES_SOLIDCORE_REFERENCE");

    private static StepGeometryReader Reader(ulong? context = null) => new(StepPart21.Parse(ReadFixture()), context);

    private static string ReadFixture() =>
        File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_poles.stp"));
}
