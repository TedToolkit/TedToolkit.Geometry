using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class ToroidalSilhouetteTests
{
    [Test]
    [Arguments("axis", 2)]
    [Arguments("axis-reversed", 2)]
    [Arguments("side", 4)]
    [Arguments("oblique", 0)]
    [Arguments("near-axis", 0)]
    [Arguments("sector-axis", 2)]
    [Arguments("sector-oblique", 0)]
    public async Task Should_cover_the_native_ring_torus_tracks(string name, int analyticCount)
    {
        var expected = (await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE"))
            [$"torus-silhouette-{name}"];
        var tracks = expected.Skip(7).Chunk(36).ToArray();
        await Assert.That(tracks.Length).IsEqualTo((int)expected[6]);
        var frameOk = Frame3d.TryCreate(default, new(expected[0], expected[1], expected[2]),
            new(expected[3], expected[4], expected[5]), out var frame);
        await Assert.That(frameOk).IsTrue();
        var body = name switch
        {
            "axis-reversed" => BrepPrimitives.CreateTorus(Frame3d.Identity.Translate(new(4, -3, 2)), 20, 5),
            "sector-axis" or "sector-oblique" => BrepPrimitives.CreateTorus(Frame3d.Identity, 20, 5, 10, 100),
            _ => BrepPrimitives.CreateTorus(Frame3d.Identity, 20, 5),
        };
        var result = BrepOperations.ProjectFaceSilhouettes(BrepConverter.ToRecord(body), FrameConverter.ToRecord(frame));
        var curves = result.Curves.Select(track => PlanarProfileConverter.ToKernel(track.Geometry)).ToArray();
        await Assert.That(result.UnsupportedFaces.Length).IsEqualTo(0);
        await Assert.That(result.Curves.Length).IsEqualTo(tracks.Length)
            .Because($"{name} projected {string.Join(", ", curves.Select(curve => curve.ToString()))}");
        await Assert.That(result.Curves.Count(track => !track.MaximumSampledDeviation.HasValue)).IsEqualTo(analyticCount);
        foreach (var track in result.Curves)
            if (track.MaximumSampledDeviation is { } measured)
                await Assert.That(measured is > 0 and <= 4e-6).IsTrue();

        foreach (var track in tracks)
        {
            // The pinned trim chords widen the inside ranges slightly at the planar cuts.
            var tolerance = name.StartsWith("sector", StringComparison.Ordinal) ? 2e-3 : 2e-5;
            var distance = track.Skip(2).Chunk(2).Max(pair => curves.Min(curve => Distance(curve, new(pair[0], pair[1]))));
            await Assert.That(distance).IsLessThan(tolerance).Because($"{name} must cover the pinned track");
        }
        if (name is "axis" or "axis-reversed")
        {
            var circles = curves.OfType<PlanarCurvePiece.Circle>().OrderBy(circle => circle.Radius).ToArray();
            await Assert.That(circles.Length).IsEqualTo(2);
            await Assert.That(circles[0].Radius).IsEqualTo(15d);
            await Assert.That(circles[1].Radius).IsEqualTo(25d);
        }
    }

    [Test]
    [Arguments(.0001, 0d, 1d)]
    [Arguments(1d, 2d, 3d)]
    [Arguments(1d, 0d, .0001)]
    public async Task Should_follow_each_tangent_branch_at_independent_azimuths(double x, double y, double z)
    {
        var raw = new Vector3d(x, y, z);
        var normal = raw.Divide(raw.Length);
        var up = new Vector3d(0, 1, 0);
        var right = up.Cross(normal);
        Frame3d.TryCreate(default, right, normal.Cross(right), out var frame);
        var torus = new TorusSurface3d(Frame3d.Identity, 20, 5);
        var result = BrepPrimitives.CreateTorus(Frame3d.Identity, 20, 5).ProjectFaceSilhouettes(frame);
        await Assert.That(result.UnsupportedFaces.Length).IsEqualTo(0);
        var error = 0d;
        for (var i = 0; i < 79; i++)
        {
            var u = Math.Tau * i / 79;
            var v = Math.Atan2(-(normal.X * Math.Cos(u) + normal.Y * Math.Sin(u)), normal.Z);
            foreach (var angle in new[] { v, v + Math.PI })
            {
                var local = frame.ToLocal(torus.Evaluate(u, angle));
                error = Math.Max(error, result.Curves.Min(track => Distance(track.Geometry, new(local.X, local.Y))));
            }
        }
        await Assert.That(error).IsLessThan(1e-5);
    }

    private static double Distance(PlanarCurvePiece curve, Point2d point) => curve switch
    {
        PlanarCurvePiece.Circle circle => Math.Abs(point.DistanceTo(circle.Center) - circle.Radius),
        PlanarCurvePiece.Arc arc => ArcDistance(arc, point),
        PlanarCurvePiece.Segment { Geometry: ProfileLine line } => LineDistance(line.Start, line.End, point),
        PlanarCurvePiece.Spline { Degree: 1 } spline => ChordDistance(spline, point),
        _ => throw new InvalidOperationException($"Unexpected silhouette curve {curve.GetType().Name}."),
    };

    private static double ArcDistance(PlanarCurvePiece.Arc arc, Point2d point)
    {
        var radial = point.OffsetFrom(arc.Center);
        var from = arc.Start.OffsetFrom(arc.Center);
        var to = arc.End.OffsetFrom(arc.Center);
        var sweep = Wrap(Math.Atan2(from.Cross(to), from.Dot(to)));
        var angle = Wrap(Math.Atan2(from.Cross(radial), from.Dot(radial)));
        return angle <= sweep ? Math.Abs(radial.Length - from.Length) : Math.Min(point.DistanceTo(arc.Start), point.DistanceTo(arc.End));
    }

    private static double Wrap(double angle) => angle < 0 ? angle + Math.Tau : angle;

    private static double ChordDistance(PlanarCurvePiece.Spline spline, Point2d point)
    {
        var distance = double.PositiveInfinity;
        for (var i = 0; i + 1 < spline.Controls.Length; i++)
            distance = Math.Min(distance, LineDistance(spline.Controls[i], spline.Controls[i + 1], point));
        return distance;
    }

    private static double LineDistance(Point2d first, Point2d last, Point2d point)
    {
        var direction = last.OffsetFrom(first);
        var offset = point.OffsetFrom(first);
        if (direction.LengthSquared == 0)
            return offset.Length;
        var fraction = Math.Clamp(offset.Dot(direction) / direction.LengthSquared, 0, 1);
        return (offset - direction * fraction).Length;
    }
}
