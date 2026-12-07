using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class FreeformProjectedSilhouetteTests
{
    [Test]
    [Arguments("hole", 2)]
    [Arguments("full", 1)]
    [Arguments("weighted-chart", 2)]
    [Arguments("closed", 1)]
    [Arguments("no-contour", 0)]
    public async Task Should_match_pinned_freeform_contours_through_the_portable_entry_point(string name, int count)
    {
        var expected = (await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE"))
            [$"freeform-silhouette-{name}"];
        await Assert.That(Frame3d.TryCreate(default, new(expected[0], expected[1], expected[2]),
            new(expected[3], expected[4], expected[5]), out var frame)).IsTrue();
        var body = name switch
        {
            "closed" => CreateInteriorLoop(),
            "weighted-chart" => TrimmedFaceSilhouetteTests.HoledBowl(remapChart: true, projectiveChart: true),
            _ => TrimmedFaceSilhouetteTests.HoledBowl(withHole: name == "hole"),
        };
        var record = BrepConverter.ToRecord(body);
        var plane = FrameConverter.ToRecord(frame);
        var omitted = BrepOperations.ProjectFaceSilhouettes(record, plane);
        await Assert.That(omitted.Curves.Length).IsEqualTo((int)expected[6]);
        await Assert.That(omitted.UnsupportedFaces.Single()).IsEqualTo(new BrepFaceId(0));

        var result = BrepOperations.ProjectFaceSilhouettes(record, plane, includeFreeform: true, cancellationToken: default);
        await Assert.That(result.UnsupportedFaces.Length).IsEqualTo(0);
        await Assert.That(result.Curves.Length).IsEqualTo((int)expected[7]);
        await Assert.That(result.Curves.Length).IsEqualTo(count);
        var curves = result.Curves.Select(track => (Track: track,
            Curve: (PlanarCurvePiece.Spline)PlanarProfileConverter.ToKernel(track.Geometry))).ToArray();
        var unmatched = curves.ToList();
        foreach (var row in expected.Skip(8).Chunk(100))
        {
            var points = row.Skip(2).Chunk(2).Select(pair => new Point2d(pair[0], pair[1])).ToArray();
            var index = unmatched.FindIndex(candidate => candidate.Track.Face.Index == row[0] &&
                points.Max(point => Distance(candidate.Curve, point)) <= Math.Max(4e-5, 3 * row[1]));
            await Assert.That(index).IsGreaterThanOrEqualTo(0).Because($"{name} must cover the pinned sampled track");
            var (track, curve) = unmatched[index];
            await Assert.That(curve.Degree).IsEqualTo(1);
            await Assert.That(track.MaximumSampledDeviation is >= 0 && track.MaximumSampledDeviation <= 2 * row[1] + 1e-8).IsTrue();
            unmatched.RemoveAt(index);
        }

        if (name is "hole" or "weighted-chart")
        {
            var gap = frame.ToLocal(new Point3d(.5, .5, .5));
            await Assert.That(curves.Min(track => Distance(track.Curve, new(gap.X, gap.Y)))).IsGreaterThan(.06);
        }
        if (name == "closed")
        {
            var curve = curves.Single().Curve;
            await Assert.That(curve.Controls[0]).IsEqualTo(curve.Controls[^1]);
            var deviation = 0d;
            for (var i = 0; i < 73; i++)
            {
                var (sin, cos) = Math.SinCos(Math.Tau * i / 73);
                var u = .6 * cos;
                deviation = Math.Max(deviation, Distance(curve, new(.6 * sin, -(2d / 3) * u * u * u)));
            }
            await Assert.That(deviation).IsLessThan(2e-4);
        }
    }

    [Test]
    public async Task Should_honor_cancellation_when_freeform_is_enabled()
    {
        var body = CreateInteriorLoop();
        await Assert.That(() => body.ProjectFaceSilhouettes(Frame3d.Identity, includeFreeform: true,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static Brep CreateInteriorLoop()
    {
        double[] linear = [-1, -1d / 3, 1d / 3, 1];
        double[] cubic = [-1, 1, -1, 1];
        double[] square = [1, -1, 1];
        var controls = new Point3d[12];
        for (var i = 0; i < linear.Length; i++)
        for (var j = 0; j < square.Length; j++)
            controls[i * square.Length + j] = new(linear[i], j - 1, cubic[i] / 3 + linear[i] * (square[j] - .36));
        var surface = new BSplineSurface(3, 2, controls, [0, 0, 0, 0, 1, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
        return BrepPrimitives.CreateRectangularSplineSheet(surface, null);
    }

    private static double Distance(PlanarCurvePiece.Spline curve, Point2d point)
    {
        var distance = double.PositiveInfinity;
        for (var i = 0; i + 1 < curve.Controls.Length; i++)
        {
            var first = curve.Controls[i];
            var line = curve.Controls[i + 1].OffsetFrom(first);
            var offset = point.OffsetFrom(first);
            var fraction = line.LengthSquared == 0 ? 0 : Math.Clamp(offset.Dot(line) / line.LengthSquared, 0, 1);
            distance = Math.Min(distance, (offset - line * fraction).Length);
        }
        return distance;
    }
}
