namespace TedToolkit.Geometry.Tests;

internal sealed class BrepSpatialLoopOrientationTests
{
    private static readonly BrepFaceId Face = new(0);

    /// <summary>Replays SolidCore's projected orientation on a curved face and its tiny-hole regression on a large planar face.</summary>
    [Test]
    [Arguments("bowl")]
    [Arguments("tiny-hole")]
    public async Task Should_match_solidcore_spatial_orientation_and_bounds(string fixture)
    {
        var body = fixture == "bowl" ? TrimmedFaceSilhouetteTests.HoledBowl() : TinyHolePlate();
        var loops = body.GetFace(Face).Loops.ToArray();
        var native = (await CurvatureSampleReference.Read())[$"spatial-loop-winding-{fixture}"];
        var extentTolerance = fixture == "bowl" ? 3e-5 : 1e-9;

        await Assert.That(loops.Length * 3).IsEqualTo(native.Length);
        for (var i = 0; i < loops.Length; i++)
        {
            var orientation = body.GetFaceLoopOrientation(Face, loops[i], out var bounds, useSpatialEdges: true);

            await Assert.That(orientation).IsEqualTo(Sign(native[3 * i]));
            await Assert.That(bounds.Width).IsEqualTo(native[3 * i + 1]).Within(extentTolerance);
            await Assert.That(bounds.Height).IsEqualTo(native[3 * i + 2]).Within(extentTolerance);
            await Assert.That(body.GetFaceLoopOrientation(Face, loops[i])).IsEqualTo(orientation);
        }
    }

    /// <summary>Follows the opposite chart representatives around a cylinder wall and detects an unclosed lift of one rim.</summary>
    [Test]
    public async Task Should_keep_a_closed_cylinder_wall_and_refuse_a_single_winding()
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 1, 2);
        var wall = new BrepFaceId(Enumerable.Range(0, body.Faces.Length).Single(i => body.Faces[i].SurfaceLabel is CylinderFaceLabel));
        var face = body.GetFace(wall);
        var loopId = face.Loops[0];
        var native = (await CurvatureSampleReference.Read())["spatial-loop-winding-cylinder"];

        var full = body.GetFaceLoopOrientation(wall, loopId, out var bounds, useSpatialEdges: true);

        var domain = face.Surface.ActiveSurfaceBounds;
        await Assert.That(full).IsEqualTo(Sign(native[0]));
        await Assert.That(bounds.Width / domain.Width).IsEqualTo(native[1] / Math.Tau).Within(2e-5);
        await Assert.That(bounds.Height / domain.Height).IsEqualTo(native[2] / 2).Within(2e-5);
        var rim = body.GetLoop(loopId).GetTrim(0);
        var openLift = new Brep(body.Vertices.ToArray(), body.Edges.ToArray(), [new(new[] { rim })],
            [face.WithLoops([new(0)])], [new(new(0), [new(Face, false), new(Face, true)])], [new(true, [new(0)])]);

        var winding = openLift.GetFaceLoopOrientation(Face, new(0), out var windingBounds, useSpatialEdges: true);

        await Assert.That(winding).IsEqualTo(BrepLoopOrientation.Undetermined);
        await Assert.That(windingBounds.Width / domain.Width).IsEqualTo(1).Within(2e-5);
    }

    /// <summary>Uses the defining edges on request and after the UV trims fail the junction checks.</summary>
    [Test]
    public async Task Should_use_the_spatial_edges_when_uv_trims_do_not_join()
    {
        var body = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), new Bounds2d(0, 0, 2, 1));
        var loop = body.GetLoop(new(0));
        var trims = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
        var first = trims[0];
        var low = first.ParameterCurve.Evaluate(first.ParameterCurve.DomainStart);
        var high = first.ParameterCurve.Evaluate(first.ParameterCurve.DomainEnd);
        var move = new Vector3d(4, 3, 0);
        trims[0] = first with { ParameterCurve = new LineSegment3d(low.Along(move, 1), high.Along(move, 1)) };
        var disconnected = new Brep(body.Vertices.ToArray(), body.Edges.ToArray(), [new(trims)], body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray());

        var fallback = disconnected.GetFaceLoopOrientation(Face, new(0), out var bounds);

        await Assert.That(fallback).IsEqualTo(BrepLoopOrientation.Counterclockwise);
        await Assert.That(bounds.Min).IsEqualTo(new Point2d(0, 0));
        await Assert.That(bounds.Max).IsEqualTo(new Point2d(2, 1));
        var forced = disconnected.GetFaceLoopOrientation(Face, new(0), out var forcedBounds, useSpatialEdges: true);
        await Assert.That(forced).IsEqualTo(fallback);
        await Assert.That(forcedBounds).IsEqualTo(bounds);
        await Assert.That(() => disconnected.GetFaceLoopOrientation(Face, new(0), out _, useSpatialEdges: true, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    /// <summary>Matches SolidCore's seam threshold in either direction and in both axes.</summary>
    [Test]
    [Arguments("u-forward", 5.9, -.5, 2.1, -.4, 4, 0)]
    [Arguments("u-reverse", 2.1, -.4, 5.9, -.5, 4, 0)]
    [Arguments("both", 5.9, -2.9, 2.1, .9, 4, 4)]
    [Arguments("interior", 2.2, -.5, 5.7, -.4, 4, 4)]
    public async Task Should_apply_the_period_only_on_a_seam_crossing(string name, double previousU, double previousV, double nextU,
        double nextV, double periodU, double periodV)
    {
        var native = (await CurvatureSampleReference.Read())[$"spatial-loop-seam-{name}"];
        var previous = new Point2d(previousU, previousV);
        var raw = new Point2d(nextU, nextV);

        var continued = PeriodicParameterMath.ContinueAcrossSeams(raw, previous, previous, periodU, periodV);

        await Assert.That(continued.X).IsEqualTo(native[1]).Within(1e-14);
        await Assert.That(continued.Y).IsEqualTo(native[2]).Within(1e-14);
        await Assert.That(double.Hypot(continued.X - raw.X, continued.Y - raw.Y) > 1e-14).IsEqualTo(native[0] == 1);
    }

    private static BrepLoopOrientation Sign(double sign) => sign > 0 ? BrepLoopOrientation.Counterclockwise :
        sign < 0 ? BrepLoopOrientation.Clockwise : BrepLoopOrientation.Undetermined;

    private static Brep TinyHolePlate()
    {
        var plane = new PlanarSurface3d(new(0, 0, 10), new(1, 0, 0), new(0, 1, 0));
        var sheet = BrepPrimitives.CreatePlanarRectangle(plane, new Bounds2d(0, 0, 3000, 1000));
        var spatial = new Circle3d(Frame3d.Identity.Translate(new(1500, 500, 10)), .002).ToBSplineCurve();
        var uv = new Circle3d(Frame3d.Identity.Translate(new(1500, 500, 0)), .002).ToBSplineCurve();
        var vertex = new BrepVertexId(sheet.Vertices.Length);
        var edge = new BrepEdgeId(sheet.Edges.Length);
        return new([.. sheet.Vertices, new(spatial.Evaluate(spatial.DomainStart))],
            [.. sheet.Edges, new(spatial, new(spatial.DomainStart, spatial.DomainEnd), vertex, vertex)],
            [.. sheet.Loops, new(new BrepEdgeUse[] { new(edge, true, uv) })],
            [sheet.GetFace(Face).WithLoops([new(0), new(1)])], sheet.Shells.ToArray(), sheet.Regions.ToArray());
    }
}
