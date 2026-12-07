using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarBoundarySpurTests
{
    [Test]
    public async Task Should_remove_a_partial_backtrack_from_a_shifted_parameter_interval()
    {
        var sheet = Create([new(0, 0), new(6, 0), new(4, 0), new(4, 3), new(0, 3)]);

        await Assert.That(sheet.TryRemovePlanarBoundarySpur(out var repaired)).IsTrue();
        await Assert.That(repaired.CheckTopology()).IsEmpty();
        await Assert.That(repaired.Edges.Length).IsEqualTo(4);
        var trimmed = repaired.Edges.ToArray().Single(edge => edge.Interval.Min == 10);
        await Assert.That(trimmed.Interval.Max).IsEqualTo(14);
        await Assert.That(repaired.GetFaceArea(new(0), 1e-9)).IsEqualTo(12).Within(1e-9);
        var record = BrepConverter.ToRecordWithRadialUses(repaired);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var original = BrepConverter.ToRecordWithRadialUses(sheet);
        await Assert.That(BrepOperations.TryRemovePlanarBoundarySpur(original, out var portable)).IsTrue();
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var exchanged = BrepConverter.ToKernel(portable);
        await Assert.That(exchanged.GetFaceArea(new(0), 1e-9)).IsEqualTo(12).Within(1e-9);
    }

    [Test]
    public async Task Should_keep_a_rational_boundary_span_and_its_interval_when_removing_the_backtrack()
    {
        var sheet = Create([new(0, 0), new(6, 0), new(4, 0), new(4, 3), new(0, 3)], curved: true);
        var source = sheet.GetEdge(new(2));
        await Assert.That(sheet.TryRemovePlanarBoundarySpur(out var repaired)).IsTrue();
        var retained = repaired.Edges.ToArray().Single(edge => edge.Interval == source.Interval);
        await Assert.That(ReferenceEquals(retained.Curve, source.Curve)).IsTrue();
        await Assert.That(repaired.GetFaceArea(new(0), 1e-9)).IsEqualTo(12 + 1.125 * Math.PI).Within(1e-8);
        var record = BrepConverter.ToRecordWithRadialUses(repaired);
        record.ValidateTopology(requireMatchingTrimParameters: true);
    }

    [Test]
    [Arguments("nearby-lines")]
    [Arguments("multiple-pairs")]
    [Arguments("crossed-cycle")]
    [Arguments("misaligned-trim")]
    public async Task Should_keep_the_input_when_the_remaining_loop_cannot_be_certified(string scenario)
    {
        var sheet = scenario switch
        {
            "nearby-lines" => Create([new(0, 0), new(6, 0), new(6, 1e-7), new(4, 1e-7), new(4, 3), new(0, 3)]),
            "multiple-pairs" => Create([new(0, 0), new(6, 0), new(4, 0), new(4, 3), new(-2, 3), new(0, 3)]),
            "crossed-cycle" => Create([new(0, 0), new(6, 0), new(4, 0), new(0, 4), new(4, 4)]),
            "misaligned-trim" => Create([new(0, 0), new(6, 0), new(4, 0), new(4, 3), new(0, 3)], misalign: true),
            _ => throw new ArgumentOutOfRangeException(nameof(scenario)),
        };

        await Assert.That(sheet.TryRemovePlanarBoundarySpur(out var repaired)).IsFalse();
        await Assert.That(ReferenceEquals(sheet, repaired)).IsTrue();
    }

    private static Brep Create(Point2d[] points, bool misalign = false, bool curved = false)
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var bounds = Bounds2d.Empty;
        var vertices = new BrepVertex[points.Length];
        var edges = new BrepEdge[points.Length];
        var uses = new BrepEdgeUse[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var j = (i + 1) % points.Length;
            var a = new Point3d(points[i].X, points[i].Y, 0);
            var b = new Point3d(points[j].X, points[j].Y, 0);
            bounds = bounds.Include(points[i]);
            vertices[i] = new(a);
            var start = 10 + 10 * i;
            var range = new ParameterInterval(start, start + 6);
            var line = new LineSegment3d(a, b);
            var curve = curved && i == 2
                ? new CircularArc3d(new(Frame3d.Identity.Translate(new(4, 1.5, 0)), 1.5), -Math.PI / 2, Math.PI / 2).ToBSplineCurve()
                : line.ToBSplineCurve();
            curve = curve.Reparameterize(range);
            edges[i] = new(curve, range, new(i), new(j));
            ICurve3d trim = misalign && i == 0 ? line : curve;
            uses[i] = new(new(i), false, trim);
        }
        return new(vertices, edges, [new(uses)], [new(plane, bounds, [new(0)])],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])]);
    }
}
