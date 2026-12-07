using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class MultiRailLoftTests
{
    private static readonly Point3d[] Corners = [new(-2, -2, 0), new(2, -2, 0), new(2, 2, 0), new(-2, 2, 0)];

    [Test]
    [Arguments(3)]
    [Arguments(4)]
    public async Task Should_certify_noncollinear_guide_rails_through_the_portable_loft(int railCount)
    {
        var deviations = new Vector3d[] { new(-.5, .1, 0), new(.2, -.1, 0), new(.15, .25, 0), new(-.55, .8, 0) };
        var rails = Corners.Take(railCount).Select((start, index) => new BSplineCurve(2,
            [start, start.Along(deviations[index], 1).Along(new(0, 0, 1), 5), start.Along(new(0, 0, 1), 10)],
            [0, 0, 0, 1, 1, 1])).ToArray();
        const double tolerance = .003;
        var record = BrepOperations.CreateRailLoft([Section(0), Section(10)], rails.Select(CurveConverter.ToRecord).ToArray(),
            new(tolerance, Closed: true, CapEnds: true, MaximumWires: 65));
        var body = BrepConverter.ToKernel(record.Body, validateTopology: true);

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(record.RailBounds.Length).IsEqualTo(railCount);
        await Assert.That(record.RailBounds.All(bound => bound >= 0 && bound <= tolerance)).IsTrue();
        for (var r = 0; r < rails.Length; r++)
        for (var i = 0; i <= 8; i++)
        {
            var point = rails[r].Evaluate(i / 8d);
            var smallest = double.PositiveInfinity;
            foreach (var face in body.Faces.ToArray())
                if (face.Surface.TryDropPoint(point, out var foot))
                    smallest = Math.Min(smallest, foot.Distance);
            await Assert.That(smallest).IsLessThanOrEqualTo(record.RailBounds[r] + 1e-8);
        }
    }

    [Test]
    public async Task Should_certify_sixteen_distinct_rails_and_refuse_a_seventeenth()
    {
        var sixteen = Enumerable.Range(0, 16).Select(i =>
        {
            var side = i / 4;
            var corner = Corners[side];
            var point = corner.Along(Corners[(side + 1) % Corners.Length].OffsetFrom(corner), (i % 4) / 4d);
            return CurveConverter.ToRecord(new LineSegment3d(point, new(point.X, point.Y, 10)));
        }).ToArray();
        RailLoftSectionRecord[] sections = [Section(0), Section(10)];
        RailSkinOptions settings = new(.003, Closed: true, CapEnds: true);
        var result = BrepOperations.CreateRailLoft(sections, sixteen, settings);

        await Assert.That(BrepConverter.ToKernel(result.Body, validateTopology: true).IsManifoldSolid).IsTrue();
        await Assert.That(result.RailBounds.Length).IsEqualTo(16);
        await Assert.That(result.RailBounds.All(bound => bound >= 0 && bound <= settings.Tolerance)).IsTrue();
        var extra = CurveConverter.ToRecord(new LineSegment3d(new(-1.5, -2, 0), new(-1.5, -2, 10)));
        await Assert.That(() => BrepOperations.CreateRailLoft(sections, [.. sixteen, extra], settings))
            .Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_refuse_three_distinct_guides_that_are_collinear_in_the_section()
    {
        var rails = new[] { -1d, 0, 1 }.Select(x => CurveConverter.ToRecord(new LineSegment3d(new(x, -2, 0), new(x, -2, 10))))
            .ToArray();
        await Assert.That(() => BrepOperations.CreateRailLoft([Section(0), Section(10)], rails, new(.003, Closed: true)))
            .Throws<ArgumentException>();
    }

    private static RailLoftSectionRecord Section(double z)
    {
        var curves = Enumerable.Range(0, Corners.Length).Select(i =>
        {
            var a = Corners[i];
            var b = Corners[(i + 1) % Corners.Length];
            return CurveConverter.ToRecord(new LineSegment3d(new(a.X, a.Y, z), new(b.X, b.Y, z)));
        });
        return new(new(0, 0, z), new(0, 0, 1), [.. curves]);
    }
}
