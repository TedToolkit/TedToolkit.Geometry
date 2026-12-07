using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class LoftSectionRunMatchingTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_propagate_a_smooth_side_subdivision_without_adding_a_run_boundary(bool reversed)
    {
        Point2d a = new(-2, -2), b = new(2, -2), c = new(2, 2), d = new(-2, 2), middle = new(0, -2);
        var first = reversed
            ? new PlanarLoftRunSection(Lines(0, a, d, c, b, middle), [false, false, false, false, true])
            : new PlanarLoftRunSection(Lines(0, a, middle, b, c, d), [false, true, false, false, false]);
        var second = new PlanarLoftRunSection(Lines(5, a, b, c, d));
        var input = new[] { first, second }.Select(section => new PlanarLoftRunSectionRecord(
            new(FrameConverter.ToSketchPlaneRecord(section.Section.Plane), PlanarProfileConverter.ToRecord(section.Section.Loop)),
            section.ContinuesPrevious)).ToArray();
        var matched = BrepOperations.MatchLoftSectionRuns(input, 24);
        await Assert.That(matched.HasValue).IsTrue();
        await Assert.That(BrepOperations.MatchLoftSectionRuns(input, 4).HasValue).IsFalse();

        var sections = matched!.Value;
        await Assert.That(sections.All(section => section.ContinuesPrevious.SequenceEqual([false, true, false, false, false]))).IsTrue();
        foreach (var section in sections)
            await Assert.That(PlanarProfileConverter.ToKernel(section.Loop).Segments[1].Start.DistanceTo(middle)).IsLessThan(1e-12);
        await Assert.That(sections[1].SourceSegments[0].SequenceEqual([0])).IsTrue();
        await Assert.That(sections[1].SourceSegments[1].SequenceEqual([0])).IsTrue();

        var profiles = sections.Select((section, i) => MakeRunSection(section, i == 0 ? first.Section.Plane : second.Section.Plane)).ToArray();
        var runs = BrepOperations.PrepareLoftRuns(profiles, closed: true);
        await Assert.That(runs.All(section => section.Length == 4)).IsTrue();
        await Assert.That(runs[1][0].SourcePieces.SequenceEqual([0, 1])).IsTrue();
    }

    [Test]
    public async Task Should_start_a_smooth_noncircular_run_nearest_the_previous_sections_start()
    {
        var first = new PlanarLoftRunSection(Ellipse(0, first: 0), [true, true, true, true]);
        var later = new PlanarLoftRunSection(Ellipse(5, first: 2), [true, true, true, true]);
        var matched = LoftSectionMatching.MatchRuns([first, later], 32);

        await Assert.That(matched.HasValue).IsTrue();
        var sections = matched!.Value;
        foreach (var section in sections)
        {
            await Assert.That(section.Loop.IsClosed(1e-12)).IsTrue();
            await Assert.That(section.Loop.Segments[0].Start.DistanceTo(new(4, 0))).IsLessThan(1e-10);
            await Assert.That(section.ContinuesPrevious.Count(flag => !flag)).IsEqualTo(1);
        }
        await Assert.That(sections[1].SourceSegments[0].SequenceEqual([2])).IsTrue();
    }

    private static LoftRunSectionRecord MakeRunSection(MatchedLoftRunSectionRecord section, Frame3d frame)
    {
        var segments = PlanarProfileConverter.ToKernel(section.Loop).Segments;
        var curves = segments.Select(segment => new LineSegment3d(frame.EvaluatePlane(segment.Start),
            frame.EvaluatePlane(segment.End)).ToBSplineCurve());
        return new([.. curves.Select(curve => (SplineCurveRecord)CurveConverter.ToRecord(curve))], section.ContinuesPrevious);
    }

    private static PlanarLoftSection Lines(double z, params Point2d[] vertices) =>
        At(z, [.. Enumerable.Range(0, vertices.Length).Select(i => new ProfileLine(vertices[i], vertices[(i + 1) % vertices.Length]))]);

    private static PlanarLoftSection Ellipse(double z, int first)
    {
        const double weight = .7071067811865475244;
        Point2d[] points = [new(4, 0), new(0, 2), new(-4, 0), new(0, -2)];
        Point2d[] controls = [new(4, 2), new(-4, 2), new(-4, -2), new(4, -2)];
        var curves = Enumerable.Range(first, 4).Select(i => new ProfileConic(points[i % 4], controls[i % 4], points[(i + 1) % 4], weight));
        return At(z, [.. curves]);
    }

    private static PlanarLoftSection At(double z, ImmutableArray<PlanarProfileSegment> segments) =>
        new(Frame3d.Identity.Translate(new(0, 0, z)), new(segments));
}
