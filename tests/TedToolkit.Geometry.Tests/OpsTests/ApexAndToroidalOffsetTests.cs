using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class ApexAndToroidalOffsetTests
{
    private static readonly Frame3d Frame = Frame3d.Identity.Translate(new(2, -3, 4));
    private static readonly BrepFaceId Face = new(0);

    [Test]
    [Arguments("frustum-start", 1d, 2d, -1.2d)]
    [Arguments("frustum-end", 2d, 1d, -1.2d)]
    [Arguments("cap-start", 0d, 2d, .5d)]
    [Arguments("cap-end", 2d, 0d, .5d)]
    [Arguments("sector-shrink", 1d, 2d, -1.2d)]
    [Arguments("sector-shrink-end", 2d, 1d, -1.2d)]
    [Arguments("sector-shrink-swapped", 1d, 2d, 1.2d)]
    [Arguments("sector-shrink-sparse", 1d, 2d, -1.2d)]
    [Arguments("sector-open", 2d, 0d, -.5d)]
    public async Task Should_copy_the_pinned_entity_values_when_a_conical_offset_changes_its_boundary(string scenario,
        double baseRadius, double topRadius, double distance)
    {
        var native = await SolidCoreReference.ReadObservations("brep_provenance", "TEDTOOLKIT_BREP_PROVENANCE_REFERENCE");
        var body = BrepPrimitives.CreateCone(Frame, baseRadius, topRadius, 3);
        if (scenario.StartsWith("sector-", StringComparison.Ordinal))
        {
            var full = body.GetFace(Face).Surface;
            var domain = full.ActiveSurfaceBounds;
            var sector = full.Extract(new(domain.Min.X, domain.Min.Y, domain.U.Evaluate(.5), domain.Max.Y));
            if (scenario is "sector-shrink-swapped" or "sector-open")
                sector = sector.SwapUV();
            body = scenario == "sector-open" ? BrepPrimitives.CreateRoundEnvelopeSheet(sector, null) :
                BrepPrimitives.CreateRectangularSplineSheet(sector, null);
        }

        var source = TagApexSource(body, skipFirstVertex: scenario == "sector-shrink-sparse");

        var (result, closed) = source.OffsetSurfaces([Face], distance, .001);
        var key = $"apex-{scenario}";
        await Assert.That(native[$"{key}-status"].SequenceEqual([1d, closed ? 1d : 0d])).IsTrue();
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        await CheckTrimLifts(result.Body);
        await CheckApexTags(native, key, result, coneSource: false);
        await CheckApexTags(native, $"{key}-source", source, coneSource: true);
    }

    [Test]
    [Arguments("oblique", 1.2d, false, false)]
    [Arguments("oblique-swapped", 1.2d, false, true)]
    [Arguments("twice-on-one-trim", .54d, false, false)]
    [Arguments("opened-hole", 1.12d, true, false)]
    [Arguments("enclosed-hole", .75d, true, false)]
    [Arguments("upper", 1.8d, false, false)]
    [Arguments("upper-swapped", 1.8d, false, true)]
    [Arguments("split-lobes", 1.35d, false, false)]
    public async Task Should_match_the_pinned_value_copies_on_recut_conical_trim_loops(string scenario, double cut, bool hole, bool swapped)
    {
        var native = await SolidCoreReference.ReadObservations("brep_provenance", "TEDTOOLKIT_BREP_PROVENANCE_REFERENCE");
        var narrowing = scenario.StartsWith("upper", StringComparison.Ordinal);
        var body = TrimmedAnalyticOffsetTests.CreateSheet(toroidal: false, coneHole: hole, narrowing: narrowing,
            splitLobes: scenario == "split-lobes");
        if (swapped)
            body = BrepStitcher.FlipFaces(body, [Face]);
        var source = TagApexSource(body);
        var radius = narrowing ? 4 - cut * (2d / 3) : 2 + cut * (2d / 3);
        var distance = radius * Math.Sqrt(13) / 3 * (swapped ? 1 : -1);
        var key = $"trim-apex-{scenario}";

        var (result, closed) = source.OffsetSurfaces([Face], distance, .001);

        await Assert.That(native[$"{key}-status"].SequenceEqual([1d, closed ? 1d : 0d])).IsTrue();
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        await CheckApexTags(native, key, result, coneSource: false, tolerance: 1e-6);
        await CheckApexTags(native, $"{key}-source", source, coneSource: true, tolerance: 1e-6);
        foreach (var sample in native[$"{key}-edge-samples"].Chunk(4))
        {
            var point = new Point3d(sample[0], sample[1], sample[2]);
            var matches = Enumerable.Range(0, result.Body.Edges.Length).Select(i => new BrepEdgeId(i))
                .Where(id => result.Body.ClosestPointOnEdge(id, point) is { Distance: < 1e-6 }).ToArray();
            await Assert.That(matches.Length).IsEqualTo(1).Because($"the pinned edge sample at {point} identifies one curve");
            await Assert.That(result.GetEdge<ApexTag>(matches[0])?.Value ?? 0).IsEqualTo((int)sample[3]);
        }
    }

    /// <summary>Preserves the surviving meridian interval and replaces the collapsed rim with a pole.</summary>
    [Test]
    [Arguments("apex-start", false, false)]
    [Arguments("apex-end", true, false)]
    [Arguments("apex-swapped", false, true)]
    public async Task Should_clip_the_frustum_at_the_new_apex(string key, bool collapseTop, bool swapped)
    {
        var solid = BrepPrimitives.CreateCone(Frame, collapseTop ? 2 : 1, collapseTop ? 1 : 2, 3);
        if (swapped)
            solid = BrepStitcher.FlipFaces(solid, [Face]);
        var original = solid.GetFace(Face).Surface;
        var distance = swapped ? 1.2 : -1.2;
        var input = BrepConverter.ToRecord(solid);
        var captured = BrepOperations.OffsetSurfacesWithHistory(input, [Face], distance, .001);
        var result = captured.Sewn;
        var moved = ReadResult(result);
        var native = (await Reference())[key];
        await CompareBody(result, moved, native);
        captured.History.ValidateCounts(new(result.Body.Faces.Length, result.Body.Edges.Length), [new(input.Faces.Length, input.Edges.Length)]);
        await Assert.That(captured.History.Faces.Single().Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Offset(0, 0));
        await Assert.That(captured.History.Edges.All(edge => edge.Origins.Length == 1)).IsTrue();
        var inputEdges = input.Loops[input.Faces[0].Loops[0]].Trims.Where(trim => trim.Edge.HasValue).Select(trim => trim.Edge!.Value).ToHashSet();
        var retained = captured.History.Edges.Select(edge => ((BrepHistoryEdgeOrigin.Edge)edge.Origins.Single()).EdgeIndex).ToArray();
        await Assert.That(retained.All(inputEdges.Contains)).IsTrue();
        await Assert.That(inputEdges.Except(retained).Count()).IsEqualTo(1);
        var form = moved.GetFace(Face).Surface;
        var oldMeridian = swapped ? original.ActiveSurfaceBounds.U : original.ActiveSurfaceBounds.V;
        var newMeridian = swapped ? form.ActiveSurfaceBounds.U : form.ActiveSurfaceBounds.V;
        var keptRadius = 2 - 1.2 * 3 / Math.Sqrt(10);
        await Assert.That(newMeridian.Length / oldMeridian.Length).IsEqualTo(keptRadius).Within(1e-12);
        await Assert.That(collapseTop ? newMeridian.Min : newMeridian.Max)
            .IsEqualTo(collapseTop ? oldMeridian.Min : oldMeridian.Max);

        var loop = moved.GetLoop(moved.GetFace(Face).Loops[0]);
        var poles = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).Where(trim => trim.SingularVertex.HasValue).ToArray();
        await Assert.That(poles.Length).IsEqualTo(1);
        var point = moved.GetVertex(poles[0].SingularVertex!.Value).Point;
        var expectedZ = collapseTop ? native[11] : native[8];
        await Assert.That(point.OffsetFrom(new(2, -3, expectedZ)).Length).IsLessThan(1e-9);
        var apexLabel = (ConeFaceLabel)moved.GetFace(Face).SurfaceLabel!;
        await Assert.That(apexLabel.RadiusAtOrigin).IsEqualTo(0);
        await Assert.That(apexLabel.Frame.Origin.OffsetFrom(point).Length).IsLessThan(1e-10);
        await CheckDisplacement(original, form, distance, transpose: false);
        await CheckTrimLifts(moved);
    }

    /// <summary>Joins the two endpoints of a regular rim when a nonperiodic face acquires an apex.</summary>
    [Test]
    public async Task Should_merge_the_two_rim_vertices_for_a_nonperiodic_frustum()
    {
        var full = BrepPrimitives.CreateCone(Frame, 1, 2, 3).GetFace(Face).Surface;
        var domain = full.ActiveSurfaceBounds;
        var patch = full.Extract(new(domain.Min.X, domain.Min.Y, domain.U.Evaluate(.5), domain.Max.Y));
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(patch, null);
        var result = BrepOperations.OffsetSurfaces(BrepConverter.ToRecord(sheet), [Face], -1.2, .001);
        var offset = ReadResult(result);
        await Assert.That(offset.Vertices.Length).IsEqualTo(3);
        await Assert.That(offset.Edges.Length).IsEqualTo(3);
        await Assert.That(result.OpenEdges.Length).IsEqualTo(3);
        await Assert.That(result.IsClosed).IsFalse();
        await Assert.That(offset.Vertices.ToArray().Count(vertex => vertex.Point.X == 2 && vertex.Point.Y == -3)).IsEqualTo(1);
        await CheckTrimLifts(offset);
    }

    [Test]
    [Arguments("start-inward", false, -.5d)]
    [Arguments("end-inward", true, -.5d)]
    [Arguments("start-outward", false, .5d)]
    [Arguments("end-outward", true, .5d)]
    public async Task Should_offset_an_existing_apex_and_cap_an_opened_periodic_rim(string key, bool topApex, double distance)
    {
        var source = BrepPrimitives.CreateCone(Frame, topApex ? 2 : 0, topApex ? 0 : 2, 3);
        var record = BrepConverter.ToRecord(source);
        var captured = BrepOperations.OffsetSurfacesWithHistory(record, [Face], distance, .001);
        var result = captured.Sewn;
        var sheet = ReadResult(result);
        var native = await ReadApexAndBallReference();
        await CompareBody(result, sheet, native[key + "-sheet"]);
        captured.History.ValidateCounts(new(result.Body.Faces.Length, result.Body.Edges.Length), [new(record.Faces.Length, record.Edges.Length)]);
        await Assert.That(captured.History.Faces[0].Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Offset(0, 0));
        await Assert.That(captured.History.Faces.Count(face => face.Origins.IsEmpty)).IsEqualTo(distance > 0 ? 1 : 0);
        await Assert.That(captured.History.Edges.Count(edge => edge.Origins.IsEmpty)).IsEqualTo(distance > 0 ? 2 : 0);
        await Assert.That(native[key][0]).IsEqualTo(1);

        var wall = sheet.GetFace(Face);
        var form = wall.Surface;
        var bounds = form.ActiveSurfaceBounds;
        await Assert.That(bounds.Min.Y).IsEqualTo(native[key][2]).Within(1e-11);
        await Assert.That(bounds.Max.Y).IsEqualTo(native[key][4]).Within(1e-11);
        var origin = Frame.Origin;
        var column = 5;
        foreach (var fraction in new[] { 0d, .4d, 1d })
        {
            var point = form.Evaluate(bounds.Min.X, bounds.V.Evaluate(fraction));
            var expected = native[key];
            await Assert.That(point.Z).IsEqualTo(expected[column + 2]).Within(1e-11);
            await Assert.That(double.Hypot(point.X - origin.X, point.Y - origin.Y))
                .IsEqualTo(double.Hypot(expected[column] - origin.X, expected[column + 1] - origin.Y)).Within(1e-11);
            column += 3;
        }
        var wallLoop = sheet.GetLoop(wall.Loops[0]);
        await Assert.That(Enumerable.Range(0, wallLoop.TrimCount).Select(wallLoop.GetTrim)
            .Count(trim => trim.SingularVertex.HasValue)).IsEqualTo(distance < 0 ? 1 : 0);
        await CheckDisplacement(source.GetFace(Face).Surface, form, distance, transpose: false);
        await CheckTrimLifts(sheet);
        if (distance > 0)
        {
            var capId = new BrepFaceId(1);
            var cap = sheet.GetFace(capId);
            var label = (SphereFaceLabel)cap.SurfaceLabel!;
            var apex = origin.Along(Frame.ZAxis, topApex ? 3 : 0);
            await Assert.That(label.Frame.Origin.OffsetFrom(apex).Length).IsLessThan(1e-12);
            await Assert.That(label.Radius).IsEqualTo(distance);
            var capDomain = cap.Surface.ActiveSurfaceBounds;
            var point = cap.Surface.Evaluate(capDomain.U.Evaluate(.69), capDomain.V.Evaluate(.37));
            await Assert.That(point.OffsetFrom(apex).Length).IsEqualTo(distance).Within(1e-12);
            await CheckTrimLifts(sheet, capId);
        }
    }

    [Test]
    public async Task Should_split_a_sector_apex_into_two_distinct_rim_endpoints()
    {
        var full = BrepPrimitives.CreateCone(Frame, 2, 0, 3).GetFace(Face).Surface;
        var domain = full.ActiveSurfaceBounds;
        var sector = full.Extract(new(domain.Min.X, domain.Min.Y, domain.U.Evaluate(.5), domain.Max.Y)).SwapUV();
        var sheet = BrepPrimitives.CreateRoundEnvelopeSheet(sector, null);
        await Assert.That(sheet.Vertices.Length).IsEqualTo(3);

        var result = BrepOperations.OffsetSurfaces(BrepConverter.ToRecord(sheet), [Face], -.5, .001);
        var moved = ReadResult(result);
        await Assert.That(moved.Faces.Length).IsEqualTo(1);
        await Assert.That(moved.Vertices.Length).IsEqualTo(4);
        await Assert.That(moved.Edges.Length).IsEqualTo(4);
        await Assert.That(result.OpenEdges.Length).IsEqualTo(4);
        await CheckDisplacement(sector, moved.GetFace(Face).Surface, -.5, transpose: false);
        await CheckTrimLifts(moved);
    }

    [Test]
    [Arguments("ball-outward", false, 2.5d)]
    [Arguments("ball-inward", true, 1.5d)]
    public async Task Should_offset_a_stereographic_ball_sheet_and_keep_its_trims(string key, bool inward, double radius)
    {
        var spline = CreateBallSpline();
        if (inward)
            spline = spline.ReverseU();
        var source = BrepPrimitives.CreateRectangularSplineSheet(spline, new BallPatchLabel(Frame.Origin, 2));
        var record = BrepConverter.ToRecord(source);
        var result = BrepOperations.OffsetSurfaces(record, [Face], .5, .001);
        var output = ReadResult(result);
        var native = await ReadApexAndBallReference();
        await CompareBody(result, output, native[key]);
        var face = output.GetFace(Face);
        await Assert.That(face.TryGetBallPatch(out var patch)).IsTrue();
        await Assert.That(patch!.Label.Center.OffsetFrom(Frame.Origin).Length).IsLessThan(1e-12);
        await Assert.That(patch.Label.Radius).IsEqualTo(radius).Within(1e-12);
        await CheckDisplacement(spline, face.Surface, .5, transpose: false);
        await CheckTrimLifts(output);
        if (inward)
        {
            await Assert.That(native["ball-collapse"][0]).IsEqualTo(1);
            await Assert.That(() => BrepOperations.OffsetSurfaces(record, [Face], 2, .001)).Throws<InvalidOperationException>();
        }
    }

    private static BSplineSurface CreateBallSpline()
    {
        var points = new Point3d[9];
        var weights = new double[points.Length];
        for (var i = 0; i < 3; i++)
            for (var j = 0; j < 3; j++)
            {
                var q = (i == 2 ? .36 : 0) + (j == 2 ? .16 : 0);
                var weight = 1 + q;
                var index = i * 3 + j;
                weights[index] = weight;
                points[index] = Frame.Origin.Along(new(1 - q, .6 * i, .4 * j), 2 / weight);
            }
        return new(2, 2, points, [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1], weights);
    }

    /// <summary>Retains both toroidal seams and the exact positive rational form after a minor-radius offset.</summary>
    [Test]
    [Arguments("torus-expand", .75d, false, 2.75d)]
    [Arguments("torus-contract", -1d, false, 1d)]
    [Arguments("torus-swapped", .75d, true, 2.75d)]
    public async Task Should_offset_the_minor_radius_and_keep_both_seams(string key, double distance, bool swapped, double radius)
    {
        var source = BrepPrimitives.CreateTorus(Frame, 8, 2);
        if (swapped)
            source = BrepStitcher.FlipFaces(source, [Face]);
        var original = source.GetFace(Face).Surface;
        var result = BrepOperations.OffsetSurfaces(BrepConverter.ToRecord(source), [Face], distance, .001);
        var closed = ReadResult(result);
        await CompareBody(result, closed, (await Reference())[key]);
        await Assert.That(closed.IsManifoldSolid).IsTrue();
        await Assert.That(closed.Vertices.Length).IsEqualTo(1);
        foreach (var edge in Enumerable.Range(0, closed.Edges.Length))
            await Assert.That(closed.GetRadialEdgeUses(new(edge)).Length).IsEqualTo(2);

        var face = closed.GetFace(Face);
        var label = (TorusFaceLabel)face.SurfaceLabel!;
        await Assert.That(label.MajorRadius).IsEqualTo(8).Within(1e-12);
        await Assert.That(label.MinorRadius).IsEqualTo(radius).Within(1e-12);
        var domain = original.ActiveSurfaceBounds;
        var probe = new Point2d(domain.U.Evaluate(.17), domain.V.Evaluate(.38));
        var chartDistance = swapped ? -distance : distance;
        var shifted = ShiftedPoint(original, probe.X, probe.Y, chartDistance);
        var transposed = face.Surface.Evaluate(probe.Y, probe.X).OffsetFrom(shifted).Length <
            face.Surface.Evaluate(probe.X, probe.Y).OffsetFrom(shifted).Length;
        await CheckDisplacement(original, face.Surface, chartDistance, transposed);
        await CheckTrimLifts(closed);
    }

    /// <summary>Uses the exterior of a closed island when its natural chart faces inward.</summary>
    [Test]
    public async Task Should_expand_a_closed_sphere_whose_axes_were_swapped()
    {
        var sphere = BrepStitcher.FlipFaces(BrepPrimitives.CreateSphere(Frame, 5), [Face]);
        var result = BrepOperations.OffsetSurfaces(BrepConverter.ToRecord(sphere), [Face], 1, .001);
        var closed = ReadResult(result);
        await CompareBody(result, closed, (await Reference())["sphere-swapped"]);
        await Assert.That(((SphereFaceLabel)closed.GetFace(Face).SurfaceLabel!).Radius).IsEqualTo(6).Within(1e-12);
        await CheckTrimLifts(closed);
    }

    [Test]
    public async Task Should_refuse_an_offset_that_collapses_the_minor_circle()
    {
        var source = BrepConverter.ToRecord(BrepPrimitives.CreateTorus(Frame, 8, 2));
        await Assert.That((await Reference())["torus-collapse"][0]).IsEqualTo(1);
        await Assert.That(() => BrepOperations.OffsetSurfaces(source, [Face], -2.5, .001)).Throws<InvalidOperationException>();
    }

    [Test]
    [Arguments("ring-horn", 2d)]
    [Arguments("ring-spindle", 3d)]
    [Arguments("below-collapse-limit", -1 + MinimumTubeRadius / 2)]
    [Arguments("at-collapse-limit", -1 + MinimumTubeRadius)]
    public async Task Should_offset_a_toroidal_support_through_the_axis_or_to_the_minimum_radius(string key, double distance)
    {
        var native = (await ReadToroidalLimits())[key];
        var source = SurfaceOfRevolution3d.CreateTorus(Frame, 3, 1);
        var success = source.TryOffsetToroidal(distance, MinimumTubeRadius, out var offset);
        await Assert.That(success).IsEqualTo(native[0] == 0);
        if (!success)
            return;

        await Assert.That(offset!.StepDomain).IsEqualTo(source.StepDomain);
        await Assert.That(offset.SplineDomain).IsEqualTo(source.SplineDomain);
        var form = offset.ToBSplineSurface();
        var domain = offset.SplineDomain;
        for (var i = 0; i <= 4; i++)
        {
            var point = form.Evaluate(domain.Min.X, domain.V.Evaluate(i / 4d)).OffsetFrom(Frame.Origin);
            await Assert.That(point.Subtract(new(native[3 + 3 * i], native[4 + 3 * i], native[5 + 3 * i])).Length)
                .IsLessThan(2e-12);
        }
        await CheckDisplacement(source.ToBSplineSurface(), form, distance, transpose: false);
    }

    [Test]
    public async Task Should_preserve_toroidal_spline_parameters_when_only_the_meridian_is_restricted()
    {
        var source = SurfaceOfRevolution3d.CreateTorus(Frame, 3, 1).WithStepDomain(new(0, 60, 360, 175));
        await Assert.That(source.TryOffsetToroidal(3, MinimumTubeRadius, out var offset)).IsTrue();
        await Assert.That(offset!.StepDomain).IsEqualTo(source.StepDomain);
        await Assert.That(offset.SplineDomain).IsEqualTo(source.SplineDomain);
        await CheckDisplacement(source.ToBSplineSurface(), offset.ToBSplineSurface(), 3, transpose: false);
    }

    [Test]
    [Arguments(3d, 25d, 105d, .5d)]
    [Arguments(4d, 250d, 330d, -2d)]
    [Arguments(4d, 65d, 115d, -4d + MinimumTubeRadius)]
    public async Task Should_offset_nonring_torus_charts_with_outward_control_rows(double sourceRadius, double lower,
        double upper, double distance)
    {
        var bounds = new Bounds2d(15, lower, 95, upper);
        var source = SurfaceOfRevolution3d.CreateTorus(Frame, 3, sourceRadius).WithStepDomain(bounds);
        await Assert.That(source.TryOffsetToroidal(distance, MinimumTubeRadius, out var offset)).IsTrue();
        await Assert.That(offset!.StepDomain).IsEqualTo(bounds);
        await Assert.That(offset.SplineDomain).IsEqualTo(source.SplineDomain);
        await Assert.That(offset.Frame).IsEqualTo(source.Frame);
        await CheckDisplacement(source.ToBSplineSurface(), offset.ToBSplineSurface(), distance, transpose: false);

        const double u = 35;
        var v = (lower + upper) / 2;
        var (sweepSin, sweepCos) = Math.SinCos(u * Math.PI / 180);
        var (tubeSin, tubeCos) = Math.SinCos(v * Math.PI / 180);
        var radius = sourceRadius + distance;
        var expected = Frame.ToWorld(new Point3d((3 + radius * tubeCos) * sweepCos,
            (3 + radius * tubeCos) * sweepSin, radius * tubeSin));
        await Assert.That(offset.EvaluateStep(u, v).OffsetFrom(expected).Length).IsLessThan(1e-12);
        await Assert.That(source.TryOffsetToroidal(0, MinimumTubeRadius, out var unchanged)).IsTrue();
        await Assert.That(ReferenceEquals(source, unchanged)).IsTrue();
    }

    [Test]
    [Arguments(3d, 150d, 210d)]
    [Arguments(4d, 160d, 200d)]
    [Arguments(4d, 110d, 150d)]
    public async Task Should_decline_nonring_source_rows_on_or_past_the_axis(double radius, double lower, double upper)
    {
        var full = SurfaceOfRevolution3d.CreateTorus(Frame, 3, radius);
        var source = full.WithStepDomain(new(15, lower, 95, upper));
        await Assert.That(source.TryOffsetToroidal(.5, MinimumTubeRadius, out var offset)).IsFalse();
        await Assert.That(offset).IsNull();
        await Assert.That(full.TryOffsetToroidal(.5, MinimumTubeRadius, out _)).IsFalse();
    }

    /// <summary>Rejects a world placement that changes the native radial divisor of an otherwise well-resolved spindle patch.</summary>
    [Test]
    [Arguments(52, 4d)]
    [Arguments(60, 0d)]
    public async Task Should_decline_spindle_offset_when_world_placement_changes_its_radial_rows(int exponent, double divisor)
    {
        var bounds = new Bounds2d(0, 75, 45, 85);
        var ordinary = SurfaceOfRevolution3d.CreateTorus(Frame3d.Identity, 3, 4).WithStepDomain(bounds);
        await Assert.That(ordinary.TryOffsetToroidal(4, MinimumTubeRadius, out var ordinaryOffset)).IsTrue();
        await CheckDisplacement(ordinary.ToBSplineSurface(), ordinaryOffset!.ToBSplineSurface(), 4, transpose: false);

        var origin = Math.ScaleB(1, exponent);
        var placed = SurfaceOfRevolution3d.CreateTorus(Frame3d.Identity.Translate(new(origin, 0, 0)), 3, 4)
            .WithStepDomain(bounds);
        var originalRadius = 3 + 4 * Math.Cos(75 * Math.PI / 180);
        var first = placed.ToBSplineSurface().ControlPoints[0];
        await Assert.That(first.X - origin).IsEqualTo(divisor);
        await Assert.That(first.Y).IsEqualTo(0d);
        await Assert.That(Math.Abs(divisor - originalRadius)).IsGreaterThan(.03);
        await Assert.That(placed.TryOffsetToroidal(4, MinimumTubeRadius, out var offset)).IsFalse();
        await Assert.That(offset).IsNull();
    }

    [Test]
    [Arguments("outer-patch", 0d, 60d, 3d, false)]
    [Arguments("outer-patch-swapped", 0d, 60d, 3d, true)]
    [Arguments("inner-regular-patch", 96d, 108d, 3d, false)]
    [Arguments("axis-patch", 100d, 150d, 3d, false)]
    [Arguments("axis-end-patch", 90d, 120d, 5d, false)]
    [Arguments("horn-patch", 150d, 210d, 2d, false)]
    public async Task Should_keep_a_nonperiodic_toroidal_offset_sheet_at_or_across_the_axis(
        string key, double tubeFrom, double tubeTo, double growth, bool swapped)
    {
        var source = SurfaceOfRevolution3d.CreateTorus(Frame, 3, 1).WithStepDomain(new(15, tubeFrom, 85, tubeTo));
        var form = source.ToBSplineSurface();
        if (swapped)
            form = form.SwapUV();
        var input = BrepPrimitives.CreateRectangularSplineSheet(form, new TorusFaceLabel(Frame, 3, 1, 0));
        var distance = swapped ? -growth : growth;
        var result = BrepOperations.OffsetSurfaces(BrepConverter.ToRecord(input), [Face], distance, .001);
        var sheet = ReadResult(result);
        var face = sheet.GetFace(Face);
        await CompareBody(result, sheet, (await ReadToroidalLimits())[key]);
        var label = (TorusFaceLabel)face.SurfaceLabel!;
        await Assert.That(label.MajorRadius).IsEqualTo(3).Within(1e-11);
        await Assert.That(label.MinorRadius).IsEqualTo(1 + growth).Within(1e-11);
        var loop = sheet.GetLoop(face.Loops[0]);
        var poles = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim)
            .Where(trim => trim.SingularVertex.HasValue).Select(trim => trim.SingularVertex!.Value).ToArray();
        await Assert.That(poles.Length).IsEqualTo(key == "axis-end-patch" ? 1 : 0);
        if (poles.Length == 1)
        {
            var apex = sheet.GetVertex(poles[0]).Point;
            await Assert.That(apex.OffsetFrom(Frame.Origin.Along(Frame.ZAxis, 3 * Math.Sqrt(3))).Length).IsLessThan(2e-10);
        }
        await CheckDisplacement(form, face.Surface, distance, transpose: false);
        await CheckTrimLifts(sheet);
    }

    [Test]
    public async Task Should_keep_the_seam_of_a_periodic_toroidal_band_that_stays_outside_the_axis()
    {
        var surface = SurfaceOfRevolution3d.CreateTorus(Frame, 3, 1).WithStepDomain(new(0, 0, 360, 60)).ToBSplineSurface()
            .Reparameterize(new(0, 0, 1, 1));
        var input = BrepPrimitives.CreateCircularRoundSheet(surface, new TorusFaceLabel(Frame, 3, 1, 0));
        var result = BrepOperations.OffsetSurfaces(BrepConverter.ToRecord(input), [Face], 3, .001);
        var sheet = ReadResult(result);
        await CompareBody(result, sheet, (await ReadToroidalLimits())["outer-periodic-patch"]);
        await CheckDisplacement(surface, sheet.GetFace(Face).Surface, 3, transpose: false);
        await CheckTrimLifts(sheet);
    }

    [Test]
    public async Task Should_refuse_a_trimmed_toroidal_offset_with_two_collapsed_rims()
    {
        var surface = SurfaceOfRevolution3d.CreateTorus(Frame, 3, 1).WithStepDomain(new(15, 120, 85, 240)).ToBSplineSurface();
        var input = BrepPrimitives.CreateRectangularSplineSheet(surface, new TorusFaceLabel(Frame, 3, 1, 0));
        await Assert.That((await ReadToroidalLimits())["axis-ends-patch"][0]).IsEqualTo(-1);
        await Assert.That(() => BrepOperations.OffsetSurfaces(BrepConverter.ToRecord(input), [Face], 5, .001))
            .Throws<NotSupportedException>();
    }

    [Test]
    [Arguments("ring-horn-body", 2d, false)]
    [Arguments("ring-spindle-body", 3d, false)]
    [Arguments("ring-spindle-swapped-body", 3d, true)]
    public async Task Should_refuse_to_sew_a_complete_torus_offset_that_touches_or_crosses_its_axis(
        string key, double distance, bool swapped)
    {
        var source = BrepPrimitives.CreateTorus(Frame, 3, 1);
        if (swapped)
            source = BrepStitcher.FlipFaces(source, [Face]);
        var record = BrepConverter.ToRecord(source);
        await Assert.That((await ReadToroidalLimits())[key][0]).IsEqualTo(0);
        await Assert.That(() => BrepOperations.OffsetSurfaces(record, [Face], distance, .001)).Throws<NotSupportedException>();
    }

    private static Brep ReadResult(BrepSewResult result)
    {
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result.Body))!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(portable);
    }

    private static async Task CompareBody(BrepSewResult result, Brep body, double[] native)
    {
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.OpenEdges.Length).IsEqualTo((int)native[2]);
        await Assert.That(result.IsClosed).IsEqualTo(native[3] == 1);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[4]).Within(1e-5);
        if (result.IsClosed)
            await Assert.That(body.GetVolume(1e-8)).IsEqualTo(native[5]).Within(1e-5);
    }

    private static async Task CheckDisplacement(BSplineSurface original, BSplineSurface offset, double distance, bool transpose)
    {
        var sample = transpose ? offset.ActiveSurfaceBounds.Transpose() : offset.ActiveSurfaceBounds;
        foreach (var u in new[] { .17, .31, .64 })
            foreach (var v in new[] { .22, .49, .81 })
            {
                var s = sample.U.Evaluate(u);
                var t = sample.V.Evaluate(v);
                var expected = ShiftedPoint(original, s, t, distance);
                var actual = transpose ? offset.Evaluate(t, s) : offset.Evaluate(s, t);
                await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(2e-10);
            }
    }

    private static Point3d ShiftedPoint(BSplineSurface shape, double u, double v, double distance)
    {
        var (point, du, dv) = shape.EvaluateWithDerivatives(u, v);
        if (!du.Cross(dv).TryUnitize(out var normal))
            throw new InvalidOperationException("The chosen sample is singular.");
        return point.Along(normal, distance);
    }

    private static async Task CheckTrimLifts(Brep body, BrepFaceId id = default)
    {
        var face = body.GetFace(id);
        var loop = body.GetLoop(face.Loops[0]);
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            var curve = trim.ParameterCurve;
            foreach (var fraction in new[] { 0d, .27, .67, 1d })
            {
                var uv = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, fraction));
                var fromSurface = face.Surface.Evaluate(uv.X, uv.Y);
                var point = trim.Edge is { } edge ? body.GetEdge(edge).Curve.Evaluate(body.GetEdge(edge).Interval.Evaluate(fraction)) :
                    body.GetVertex(trim.SingularVertex!.Value).Point;
                await Assert.That(point.OffsetFrom(fromSurface).Length).IsLessThan(2e-10);
            }
        }
    }

    private static BrepProvenance TagApexSource(Brep body, bool skipFirstVertex = false)
    {
        var source = new BrepProvenance(body).WithFace(Face, new ApexTag(21));
        var vertices = Enumerable.Range(0, body.Vertices.Length).OrderBy(i => PointKey(body.GetVertex(new(i)).Point)).ToArray();
        var edges = Enumerable.Range(0, body.Edges.Length).OrderBy(i => EndpointKey(Endpoints(body, i))).ToArray();
        for (var i = skipFirstVertex ? 1 : 0; i < vertices.Length; i++)
            source = source.WithVertex(new(vertices[i]), new ApexTag(i + 1));
        for (var i = 0; i < edges.Length; i++)
            source = source.WithEdge(new(edges[i]), new ApexTag(i + 1));
        return source;
    }

    private static async Task CheckApexTags(IReadOnlyDictionary<string, double[]> native, string key,
        BrepProvenance snapshot, bool coneSource, double tolerance = 1e-7)
    {
        var body = snapshot.Body;
        var faces = Enumerable.Range(0, body.Faces.Length).Select(i =>
        {
            var id = new BrepFaceId(i);
            var kind = body.GetFace(id).SurfaceLabel switch
            {
                ConeFaceLabel => 1,
                SphereFaceLabel => 2,
                _ => coneSource && id == Face ? 1 : 0,
            };
            return (kind, Value: snapshot.GetFace<ApexTag>(id)?.Value ?? 0);
        }).Order().SelectMany(row => new double[] { row.kind, row.Value }).ToArray();
        var vertices = Enumerable.Range(0, body.Vertices.Length)
            .Select(i => (Point: body.GetVertex(new(i)).Point, Value: snapshot.GetVertex<ApexTag>(new(i))?.Value ?? 0))
            .OrderBy(row => PointKey(row.Point)).ThenBy(row => row.Value)
            .SelectMany(row => new[] { row.Point.X, row.Point.Y, row.Point.Z, row.Value }).ToArray();
        var edges = Enumerable.Range(0, body.Edges.Length)
            .Select(i => (Points: Endpoints(body, i), Value: snapshot.GetEdge<ApexTag>(new(i))?.Value ?? 0))
            .OrderBy(row => EndpointKey(row.Points)).ThenBy(row => row.Value).SelectMany(row =>
            {
                var (a, b) = row.Points;
                return new[] { a.X, a.Y, a.Z, b.X, b.Y, b.Z, row.Value };
            }).ToArray();
        foreach (var (entity, actual) in new[] { ("faces", faces), ("vertices", vertices), ("edges", edges) })
        {
            var expected = native[$"{key}-{entity}"];
            await Assert.That(actual.Length).IsEqualTo(expected.Length).Because($"{key} {entity}");
            for (var i = 0; i < expected.Length; i++)
                await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(tolerance).Because($"{key} {entity} value {i}");
        }
    }

    private static (double Z, double X, double Y) PointKey(Point3d point) =>
        (Math.Round(point.Z, 8), Math.Round(point.X, 8), Math.Round(point.Y, 8));

    private static ((double Z, double X, double Y), (double Z, double X, double Y)) EndpointKey((Point3d First, Point3d Last) points) =>
        (PointKey(points.First), PointKey(points.Last));

    private static (Point3d First, Point3d Last) Endpoints(Brep body, int index)
    {
        var edge = body.GetEdge(new(index));
        var start = body.GetVertex(edge.StartVertex!.Value).Point;
        var end = body.GetVertex(edge.EndVertex!.Value).Point;
        return PointKey(start).CompareTo(PointKey(end)) <= 0 ? (start, end) : (end, start);
    }

    private sealed record ApexTag(int Value) : IBrepProvenance<ApexTag>
    {
        public static ulong Id => BrepProvenance.FirstApplicationId + 56;
        public ApexTag Split(ApexTag? child) => new(Value * 10 + (child?.Value ?? 0));
        public ApexTag Merge(ApexTag? survivor) => new((survivor?.Value ?? 0) * 100 + Value);
        public ApexTag Coincident(ApexTag? survivor) => new((survivor?.Value ?? 0) * 1000 + Value);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() => SolidCoreReference.ReadObservations(
        "conical_apex_and_torus_offset", "TEDTOOLKIT_CONICAL_APEX_AND_TORUS_OFFSET_REFERENCE");

    private static Task<IReadOnlyDictionary<string, double[]>> ReadApexAndBallReference() => SolidCoreReference.ReadObservations(
        "existing_apex_and_ball_offset", "TEDTOOLKIT_EXISTING_APEX_AND_BALL_OFFSET_REFERENCE");

    private const double MinimumTubeRadius = 1d / 1048576;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadToroidalLimits() => SolidCoreReference.ReadObservations(
        "toroidal_offset_limits", "TEDTOOLKIT_TOROIDAL_OFFSET_LIMITS_REFERENCE");
}
