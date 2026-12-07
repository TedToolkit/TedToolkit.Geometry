using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class FaceInteriorSilhouetteTests
{
    [Test]
    [Arguments("box", 0)]
    [Arguments("cylinder-side", 2)]
    [Arguments("cylinder-end", 0)]
    [Arguments("cylinder-oblique", 2)]
    [Arguments("cone-side", 2)]
    [Arguments("cone-end", 0)]
    [Arguments("frustum-oblique", 2)]
    [Arguments("sphere-translated", 1)]
    [Arguments("cylinder-sector", 1)]
    [Arguments("sphere-sector", 1)]
    [Arguments("sphere-patches", 1)]
    public async Task Should_match_the_trimmed_analytic_tracks_in_the_pinned_kernel(string name, int count)
    {
        var diagonal = 1 / Math.Sqrt(2);
        Frame3d.TryCreate(default, new(1, 0, 0), new(0, 0, 1), out var side);
        Frame3d.TryCreate(default, new(1, 0, 0), new(0, diagonal, -diagonal), out var tilted);
        Frame3d.TryCreate(default, new(diagonal, diagonal, 0), new(0, 0, 1), out var sector);

        var world = Frame3d.Identity;
        var (body, frame) = name switch
        {
            "box" => (BrepPrimitives.CreateBox(world, 3, 4, 5), tilted),
            "cylinder-side" => (BrepPrimitives.CreateCylinder(world, 3, 7), side),
            "cylinder-end" => (BrepPrimitives.CreateCylinder(world, 3, 7), world),
            "cylinder-oblique" => (BrepPrimitives.CreateCylinder(world, 3, 7), tilted),
            "cone-side" => (BrepPrimitives.CreateCone(world, 5, 0, 7), side),
            "cone-end" => (BrepPrimitives.CreateCone(world, 5, 0, 7), world),
            "frustum-oblique" => (BrepPrimitives.CreateCone(world, 2, 5, 7), tilted),
            "sphere-translated" => (BrepPrimitives.CreateSphere(world.Translate(new(2, -3, 4)), 6), tilted),
            "cylinder-sector" => (BrepPrimitives.CreateCylinder(world, 3, 7, 10, 100), sector),
            "sphere-sector" => (BrepPrimitives.CreateSphere(world, 6, 10, 65), world),
            _ => (BrepPrimitives.CreateSphereWithoutPoles(world, 6), tilted),
        };
        var expected = (await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE"))
            [$"face-silhouette-{name}"];
        var kernel = body.ProjectFaceSilhouettes(frame);
        await Assert.That(kernel.UnsupportedFaces.Length).IsEqualTo(0);
        await Assert.That(kernel.Curves.Length).IsEqualTo((int)expected[0]);
        await Assert.That(kernel.Curves.Length).IsEqualTo(count);
        if (name != "sphere-patches")
        {
            var portable = BrepOperations.ProjectFaceSilhouettes(BrepConverter.ToRecord(body), FrameConverter.ToRecord(frame));
            await Assert.That(portable.UnsupportedFaces.SequenceEqual(kernel.UnsupportedFaces)).IsTrue();
            await Assert.That(portable.Curves.Select(track => new BrepProjectedFaceSilhouette(track.Face,
                PlanarProfileConverter.ToKernel(track.Geometry))).SequenceEqual(kernel.Curves)).IsTrue();
        }
        var remaining = expected.Skip(1).Chunk(8).ToList();
        foreach (var track in kernel.Curves)
        {
            var geometry = track.Geometry;
            var match = remaining.FindIndex(reference => Matches(geometry, reference));
            await Assert.That(match).IsGreaterThanOrEqualTo(0)
                .Because($"{name}: {geometry} vs. {string.Join("; ", remaining.Select(row => string.Join(", ", row)))}");
            remaining.RemoveAt(match);
            await Assert.That(body.GetFace(track.Face).Surface.IsPlanar()).IsFalse();
        }
        if (name == "sphere-patches")
            await Assert.That(kernel.Curves.Single().Face.Index).IsEqualTo(0);
        if (name == "sphere-sector")
        {
            var arc = (PlanarCurvePiece.Arc)kernel.Curves.Single().Geometry;
            await Assert.That(NearPoint(arc.Start, 6 * Math.Cos(10 * Math.PI / 180), 6 * Math.Sin(10 * Math.PI / 180))).IsTrue();
            await Assert.That(NearPoint(arc.End, 6 * Math.Cos(65 * Math.PI / 180), 6 * Math.Sin(65 * Math.PI / 180))).IsTrue();
        }
    }

    [Test]
    public async Task Should_apply_frame_origin_and_report_excluded_curved_faces()
    {
        var frame = Frame3d.Identity.Translate(new(9, -5, 7));
        var ball = BrepPrimitives.CreateSphere(Frame3d.Identity, 3);
        var result = ball.ProjectFaceSilhouettes(frame);
        var circle = (PlanarCurvePiece.Circle)result.Curves.Single().Geometry;
        await Assert.That(circle).IsEqualTo(new(new(-9, 5), 3));

        var torus = BrepPrimitives.CreateTorus(Frame3d.Identity, 9, 9);
        var unsupported = torus.ProjectFaceSilhouettes(frame);
        await Assert.That(unsupported.Curves.Length).IsEqualTo(0);
        await Assert.That(unsupported.UnsupportedFaces.Length).IsEqualTo(torus.Faces.Length);
        await Assert.That(() => torus.ProjectFaceSilhouettes(frame, new(true))).Throws<OperationCanceledException>();
    }

    private static bool Matches(PlanarCurvePiece geometry, double[] row) => geometry switch
    {
        PlanarCurvePiece.Segment { Geometry: ProfileLine line } when row[0] == 1 =>
            NearPoint(line.Start, row[1], row[2]) && NearPoint(line.End, row[3], row[4]) ||
            NearPoint(line.End, row[1], row[2]) && NearPoint(line.Start, row[3], row[4]),
        PlanarCurvePiece.Circle circle when row[0] == 2 =>
            NearPoint(circle.Center, row[1], row[2]) && Near(circle.Radius, row[3]) && Near(Math.Tau, row[4]),
        PlanarCurvePiece.Arc arc when row[0] == 2 => MatchesArc(arc, row),
        _ => false,
    };

    private static bool MatchesArc(PlanarCurvePiece.Arc arc, double[] row)
    {
        var start = arc.Start.OffsetFrom(arc.Center);
        var end = arc.End.OffsetFrom(arc.Center);
        var sweep = Math.Atan2(start.Cross(end), start.Dot(end));
        if (sweep < 0)
            sweep += Math.Tau;
        var mid = Math.Atan2(start.Y, start.X) + sweep / 2;
        // Rust uses the spatial trim chords' error as a boundary allowance.
        return NearPoint(arc.Center, row[1], row[2]) && Near(start.Length, row[3]) &&
            Math.Abs(sweep - row[4]) < 3e-5 && Near(Math.Cos(mid), row[5]) && Near(Math.Sin(mid), row[6]);
    }

    private static bool NearPoint(Point2d point, double x, double y) => Near(point.X, x) && Near(point.Y, y);

    private static bool Near(double actual, double expected) => Math.Abs(actual - expected) < 5e-6;
}
