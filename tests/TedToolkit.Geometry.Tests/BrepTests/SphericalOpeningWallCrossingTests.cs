using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class SphericalOpeningWallCrossingTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_bound_the_circular_crossing_of_an_inset_wall_and_a_tangent_hemisphere(bool transform)
    {
        var (source, face, rim) = CreateOpening();
        if (transform)
            source = source.Transform(new(new(10, -7, 4), new(0, 1, 0), new(0, 0, 1)));
        var record = BrepConverter.ToRecordWithRadialUses(source);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record);

        await Assert.That(body.IsManifoldSolid).IsTrue();
        var reach = body.GetSphericalOpeningWallCrossing(face, rim, 1);
        await Assert.That(reach).IsNotNull();
        await Assert.That(reach!.Value).IsGreaterThanOrEqualTo(Math.Sqrt(10));
        await Assert.That(reach.Value).IsEqualTo(Math.Sqrt(10)).Within(1e-8);
        await Assert.That(body.GetSphericalOpeningWallCrossing(face, rim, 5)).IsNull();
        await Assert.That(body.GetSphericalOpeningWallCrossing(face, rim, Brep.DefaultTolerance / 2)).IsNull();
    }

    [Test]
    public async Task Should_bound_a_conical_wall_meeting_a_spherical_cap_at_a_nonequatorial_rim()
    {
        var (source, opening, rim) = CreateOpening(conical: true);
        var record = BrepConverter.ToRecordWithRadialUses(source);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record);
        var reach = BrepOperations.GetSphericalOpeningWallCrossing(record, opening, rim, 1);

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(reach).IsNotNull();
        await Assert.That(reach!.Value).IsGreaterThanOrEqualTo(Math.Sqrt(10));
        await Assert.That(reach.Value).IsEqualTo(Math.Sqrt(10)).Within(1e-8);
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_extend_the_assembled_shell_to_the_spherical_crossing_and_report_its_faces(bool transform, bool conical)
    {
        var (source, opening, rim) = CreateOpening(conical);
        if (transform)
            source = source.Transform(new(new(10, -7, 4), new(0, 1, 0), new(0, 0, 1)));
        var originalWall = source.GetRadialEdgeUses(rim).ToArray().Single(use => use.Face != opening).Face;
        var input = BrepConverter.ToRecordWithRadialUses(source);
        var result = BrepOperations.ShellWithHistory(input, -1, [opening]);
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result.Body);
        result.History.ValidateCounts(new(body.Faces.Length, body.Edges.Length), [new(source.Faces.Length, source.Edges.Length)]);

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(body.Faces.Length).IsEqualTo(5);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo((conical ? 37.375 : 61) * Math.PI).Within(1e-5);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo((conical ? 95.25 : 141) * Math.PI).Within(1e-5);
        var openingOrigin = BrepHistoryFaceOrigin.Face(0, opening.Index);
        await Assert.That(result.History.Faces.Count(face => face.Origins.Contains(openingOrigin))).IsEqualTo(1);
        var continued = Array.FindIndex(result.History.Faces.ToArray(), face =>
            face.Origins.Contains(BrepHistoryFaceOrigin.Offset(0, originalWall.Index)));
        await Assert.That(continued).IsGreaterThanOrEqualTo(0);
        if (conical)
        {
            var innerWall = (ConeFaceLabel)body.GetFace(new(continued)).SurfaceLabel!;
            await Assert.That(innerWall.RadiusAtOrigin).IsEqualTo(1.25).Within(1e-9);
        }
        else
        {
            var innerWall = (CylinderFaceLabel)body.GetFace(new(continued)).SurfaceLabel!;
            await Assert.That(innerWall.Radius).IsEqualTo(4).Within(1e-9);
        }
        var sphere = (SphereFaceLabel)source.GetFace(opening).SurfaceLabel!;
        var circularEdges = body.GetFaceEdgeIds(new(continued)).Select(body.GetEdge).Where(edge => edge.StartVertex == edge.EndVertex);
        var furthest = circularEdges.Max(edge => edge.Curve.Evaluate(edge.Interval.Min).OffsetFrom(sphere.Frame.Origin).Dot(sphere.Frame.ZAxis));
        await Assert.That(furthest).IsEqualTo(conical ? 0 : 3).Within(1e-8);
        if (!transform || conical)
        {
            var tessellation = BrepTessellator.TessellateAll(result.Body, new BrepTessellationOptions(.03, maximumEdgeLength: 2));
            var mesh = HollowCylinderTests.MeasureMesh(tessellation);
            await Assert.That(mesh.OpenEdges).IsEqualTo(0);
            await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
            await Assert.That(mesh.Volume).IsGreaterThan(0);

            var corners = new HashSet<int>();
            var sides = new HashSet<(int Low, int High)>();
            foreach (var triangle in tessellation.Triangles)
            {
                corners.Add(triangle.A);
                corners.Add(triangle.B);
                corners.Add(triangle.C);
                sides.Add(OrderedSide(triangle.A, triangle.B));
                sides.Add(OrderedSide(triangle.B, triangle.C));
                sides.Add(OrderedSide(triangle.C, triangle.A));
            }
            await Assert.That(corners.Count - sides.Count + tessellation.Triangles.Length).IsEqualTo(2);
            for (var edge = 0; edge < tessellation.EdgeVertices.Length; edge++)
            {
                var samples = tessellation.EdgeVertices[edge];
                for (var i = 1; i < samples.Length; i++)
                    await Assert.That(sides.Contains(OrderedSide(samples[i - 1], samples[i]))).IsTrue().Because($"edge {edge}, span {i - 1}");
            }
        }

        static (int Low, int High) OrderedSide(int a, int b) => a < b ? (a, b) : (b, a);
    }

    [Test]
    public async Task Should_refuse_the_disk_base_shell_path_for_a_body_with_two_rounded_ends()
    {
        var (source, opening, rim) = CreateOpening(roundedBase: true);

        await Assert.That(source.GetSphericalOpeningWallCrossing(opening, rim, 1)).IsNotNull();
        await Assert.That(() => source.Shell(-1, [opening])).Throws<NotSupportedException>();
    }

    [Test]
    [Arguments(2d, false)]
    [Arguments(4d, true)]
    public async Task Should_require_room_before_the_other_rim_of_a_truncated_spherical_opening(double top, bool clears)
    {
        var (body, opening, rim) = CreateOpening(topLevel: top);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();

        var reach = BrepOperations.GetSphericalOpeningWallCrossing(record, opening, rim, 1);
        if (clears)
            await Assert.That(reach ?? double.NaN).IsEqualTo(Math.Sqrt(10)).Within(1e-8);
        else
            await Assert.That(reach).IsNull();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_bridge_a_split_spherical_opening_where_its_first_band_ends_before_the_crossing(bool reversed)
    {
        var (source, band, rim) = CreateOpening(depth: 10, splitLevel: 2);
        var cap = FindUpperDome(source, band);
        source = source.Translate(new(0, 0, 10));
        var input = BrepConverter.ToRecordWithRadialUses(source);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(source.GetSphericalOpeningWallCrossing(band, rim, 1)).IsNull();
        await Assert.That(source.Faces.Length).IsEqualTo(4);
        BrepFaceId[] openings = reversed ? [cap, band] : [band, cap];
        var record = BrepOperations.Shell(input, -1, openings);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var shell = BrepConverter.ToKernel(record, validateTopology: true);

        await Assert.That(shell.IsManifoldSolid).IsTrue();
        await Assert.That(shell.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((shell.Faces.Length, shell.Edges.Length, shell.Vertices.Length)).IsEqualTo((5, 6, 4));
        await Assert.That(shell.GetVolume(1e-8)).IsEqualTo(106 * Math.PI).Within(1e-6);
        await Assert.That(shell.GetSurfaceArea(1e-8)).IsEqualTo(222 * Math.PI).Within(1e-6);
        var faces = shell.Faces.ToArray();
        await Assert.That(faces.Count(face => face.Surface.RecognizeAnalyticSupport(0) is CylinderSurface3d)).IsEqualTo(2);
        var bridge = faces.Single(face => face.Loops.Length == 2);
        var bridgePlane = bridge.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(bridge.Surface, relativeTolerance: 0);
        await Assert.That(bridgePlane).IsNotNull();
        await Assert.That(bridgePlane!.Origin.Z).IsEqualTo(10d).Within(1e-9);
        var radii = new List<double>();
        foreach (var loop in bridge.Loops.ToArray())
        {
            var use = shell.GetLoop(loop).Edges[0];
            var edge = shell.GetEdge(use.Edge);
            await Assert.That(edge.StartVertex).IsEqualTo(edge.EndVertex);
            var sample = edge.Curve.Evaluate(edge.Interval.Evaluate(.34));
            radii.Add(double.Hypot(sample.X, sample.Y));
        }
        await Assert.That(radii.Max()).IsEqualTo(5d).Within(1e-9);
        await Assert.That(radii.Min()).IsEqualTo(4d).Within(1e-9);

        double[] fractions = [.23, .68];
        foreach (var face in faces)
            foreach (var loop in face.Loops.ToArray())
                foreach (var use in shell.GetLoop(loop).Edges.ToArray())
                {
                    var edge = shell.GetEdge(use.Edge);
                    foreach (var fraction in fractions)
                    {
                        var t = edge.Interval.Evaluate(fraction);
                        var uv = use.ParameterCurve.Evaluate(t);
                        var distance = face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(edge.Curve.Evaluate(t)).Length;
                        await Assert.That(distance).IsLessThan(1e-8);
                    }
                }
        if (!reversed)
        {
            // The archived plain cylinder has the same retained wall and flat opening rim.
            var reference = await SolidCoreReference.ReadObservations("round_solid_shell", "TEDTOOLKIT_ROUND_SOLID_SHELL_REFERENCE");
            var cylinder = reference["cylinder-top-inward"];
            await Assert.That(shell.GetVolume(1e-8)).IsEqualTo(cylinder[5]).Within(1e-6);
            await Assert.That(shell.GetSurfaceArea(1e-8)).IsEqualTo(cylinder[6]).Within(1e-6);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_the_flat_bridge_as_generated_along_the_original_equator(bool reversed)
    {
        var (source, band, equator) = CreateOpening(depth: 10, splitLevel: 2);
        var cap = FindUpperDome(source, band);
        source = source.Translate(new(0, 0, 10));
        var wall = source.GetRadialEdgeUses(equator).ToArray().Single(use => use.Face != band).Face;
        var wallEdges = source.GetFaceEdgeIds(wall);
        var wallSeam = wallEdges.Single(edge => source.GetRadialEdgeUses(edge).ToArray().All(use => use.Face == wall));
        var bottomRim = wallEdges.Single(edge => edge != wallSeam && edge != equator);
        var bottom = source.GetRadialEdgeUses(bottomRim).ToArray().Single(use => use.Face != wall).Face;
        BrepFaceId[] openings = reversed ? [cap, band] : [band, cap];
        var input = BrepConverter.ToRecordWithRadialUses(source);
        var result = BrepOperations.ShellWithHistory(input, -1, openings);
        result.History.ValidateCounts(new(result.Body.Faces.Length, result.Body.Edges.Length),
            [new(input.Faces.Length, input.Edges.Length)]);
        await Assert.That(JsonSerializer.Serialize(result.Body))
            .IsEqualTo(JsonSerializer.Serialize(BrepOperations.Shell(input, -1, openings)));

        var shell = BrepConverter.ToKernel(result.Body, validateTopology: true);
        var bridge = Array.FindIndex(shell.Faces.ToArray(), face => face.Loops.Length == 2);
        await Assert.That(bridge).IsGreaterThanOrEqualTo(0);
        for (var i = 0; i < result.History.Faces.Length; i++)
        {
            var face = shell.GetFace(new(i));
            var ancestry = result.History.Faces[i];
            BrepHistoryFaceOrigin expected;
            BrepHistoryChange change;
            if (i == bridge)
            {
                expected = BrepHistoryFaceOrigin.Edge(0, equator.Index);
                change = BrepHistoryChange.Generated;
            }
            else
            {
                var surface = face.Surface.RecognizeAnalyticSupport(0);
                var cylinder = surface as CylinderSurface3d;
                var offset = cylinder is not null ? cylinder.Radius < 4.5 : face.NurbsForm.ControlPoints[0].Z > .5;
                var original = cylinder is not null ? wall.Index : bottom.Index;
                expected = offset ? BrepHistoryFaceOrigin.Offset(0, original) : BrepHistoryFaceOrigin.Face(0, original);
                change = offset ? BrepHistoryChange.Generated : BrepHistoryChange.Kept;
            }
            await Assert.That(ancestry.Change).IsEqualTo(change);
            await Assert.That(ancestry.Origins.Single()).IsEqualTo(expected);
        }

        var rails = shell.GetFaceEdgeIds(new(bridge));
        await Assert.That(rails.Length).IsEqualTo(2);
        for (var i = 0; i < result.History.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = shell.GetEdge(id);
            var expected = edge.StartVertex != edge.EndVertex ? wallSeam : rails.Contains(id) ? equator : bottomRim;
            await Assert.That(result.History.Edges[i].Origins.Single()).IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, expected.Index));
        }
        foreach (var edge in new[] { equator, bottomRim, wallSeam })
            await Assert.That(result.History.Edges.Count(history => history.Origins.Contains(new BrepHistoryEdgeOrigin.Edge(0, edge.Index))))
                .IsEqualTo(2);
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_require_both_parts_of_the_split_spherical_opening(bool nearPart)
    {
        var (source, band, _) = CreateOpening(depth: 10, splitLevel: 2);
        var opening = nearPart ? band : FindUpperDome(source, band);
        var input = BrepConverter.ToRecordWithRadialUses(source);
        await Assert.That(() => BrepOperations.Shell(input, -1, [opening])).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_not_bridge_when_the_near_spherical_band_contains_the_crossing()
    {
        var (source, band, rim) = CreateOpening(depth: 10, splitLevel: 4);
        var cap = FindUpperDome(source, band);
        var input = BrepConverter.ToRecordWithRadialUses(source);
        await Assert.That(source.GetSphericalOpeningWallCrossing(band, rim, 1)).IsNotNull();
        await Assert.That(() => BrepOperations.Shell(input, -1, [band, cap])).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_keep_the_spherical_zone_when_the_hemisphere_is_one_open_face()
    {
        var (source, dome, _) = CreateOpening(depth: 10);
        var input = BrepConverter.ToRecordWithRadialUses(source);
        var record = BrepOperations.Shell(input, -1, [dome]);
        var shell = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(shell.GetVolume(1e-8)).IsEqualTo(124 * Math.PI).Within(1e-6);
        await Assert.That(shell.GetSurfaceArea(1e-8)).IsEqualTo(267 * Math.PI).Within(1e-6);
        await Assert.That(shell.Faces.ToArray().Count(face => face.SurfaceLabel is SphereFaceLabel)).IsEqualTo(1);
    }

    private static BrepFaceId FindUpperDome(Brep body, BrepFaceId nearBand) =>
        new(Enumerable.Range(0, body.Faces.Length).Single(i => i != nearBand.Index && body.GetFace(new(i)).SurfaceLabel is SphereFaceLabel));

    private static (Brep Body, BrepFaceId Dome, BrepEdgeId Rim) CreateOpening(bool conical = false, bool roundedBase = false,
        double? topLevel = null, double depth = 3, double? splitLevel = null)
    {
        const double radius = 5;
        var level = conical ? -3 : 0;
        var cap = (splitLevel ?? topLevel) is { } top
            ? BrepPrimitives.CreateSphericalBandCell(Frame3d.Identity, radius, level, top, Brep.DefaultTolerance)
            : BrepPrimitives.CreateSphericalCapCell(Frame3d.Identity, radius, level, Brep.DefaultTolerance);
        var baseFrame = Frame3d.Identity.Translate(new(0, 0, level - depth));
        var wall = conical ? BrepPrimitives.CreateCone(baseFrame, 1.75, 4, depth) : BrepPrimitives.CreateCylinder(baseFrame, radius, depth);
        var dome = BrepStitcher.KeepFaces(cap, cap.Faces.ToArray().Select(face => face.SurfaceLabel is SphereFaceLabel ||
            topLevel.HasValue && face.NurbsForm.ControlPoints[0].Z > level).ToArray());
        var flankAndBase = BrepStitcher.KeepFaces(wall, wall.Faces.ToArray()
            .Select(face => face.SurfaceLabel is CylinderFaceLabel or ConeFaceLabel ||
                !roundedBase && face.NurbsForm.ControlPoints[0].Z < level - depth / 2)
            .ToArray());
        var parts = new List<Brep> { flankAndBase, dome };
        if (splitLevel is { } split)
        {
            var upperCap = BrepPrimitives.CreateSphericalCapCell(Frame3d.Identity, radius, split, Brep.DefaultTolerance);
            parts.Add(BrepStitcher.KeepFaces(upperCap, upperCap.Faces.ToArray().Select(face => face.SurfaceLabel is SphereFaceLabel).ToArray()));
        }
        if (roundedBase)
        {
            if (!Frame3d.TryCreateFromStep(baseFrame.Origin, new(0, 0, -1), new(1, 0, 0), out var inverted))
                throw new InvalidOperationException("The lower dome frame is invalid.");
            var bottomCap = BrepPrimitives.CreateSphericalCapCell(inverted, radius, 0, Brep.DefaultTolerance);
            parts.Add(BrepStitcher.KeepFaces(bottomCap, bottomCap.Faces.ToArray().Select(face => face.SurfaceLabel is SphereFaceLabel).ToArray()));
        }
        var (joined, _) = BrepStitcher.StitchAtTolerance(BrepStitcher.Gather([.. parts]), Brep.DefaultTolerance);
        var center = new Point3d(0, 0, level - depth / 2);
        var exterior = Enumerable.Range(0, joined.Faces.Length).Select(i =>
        {
            var id = new BrepFaceId(i);
            if (!joined.TryGetFaceInteriorPoint(id, out var site) ||
                !joined.GetFace(id).Surface.TryEvaluateNormal(site.SurfaceParameters.X, site.SurfaceParameters.Y, out var normal))
                throw new InvalidOperationException("The tangent test body has no regular face sample.");
            return new BrepFaceUse(id, normal.Dot(site.Point.OffsetFrom(center)) < 0);
        }).ToArray();
        var interior = Array.ConvertAll(exterior, use => use with { IsReversed = !use.IsReversed });
        var body = new Brep(joined.Vertices.ToArray(), joined.Edges.ToArray(), joined.Loops.ToArray(), joined.Faces.ToArray(),
            [new(new(0), exterior), new(new(1), interior)], [new(true, [new(0)]), new(false, [new(1)])])
            .MatchSewnTrimIntervals(0, CancellationToken.None, makePortable: true);
        var openings = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Where(face => body.GetFace(face).SurfaceLabel is SphereFaceLabel label && Math.Abs(label.Frame.Origin.Z) <= Brep.DefaultTolerance);
        var opening = openings.SelectMany(face => body.GetFaceEdgeIds(face)
            .Where(edge => body.GetRadialEdgeUses(edge).ToArray().Any(use => body.GetFace(use.Face).SurfaceLabel is CylinderFaceLabel or ConeFaceLabel))
            .Select(edge => (Face: face, Rim: edge))).Single();
        return (body, opening.Face, opening.Rim);
    }
}
