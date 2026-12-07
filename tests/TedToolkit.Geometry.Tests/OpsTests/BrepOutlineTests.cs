using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class BrepOutlineTests
{
    [Test]
    [Arguments("box-top", 0d, 0d, 1d, 4)]
    [Arguments("box-bottom", 0d, 0d, -1d, 4)]
    [Arguments("box-diagonal", 1d, 1d, 1d, 6)]
    [Arguments("box-opposite", -1d, -1d, -1d, 6)]
    public async Task Should_find_the_same_whole_box_edges_as_the_pinned_query(string name, double x, double y, double z, int count)
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 3, 2);
        var view = new Vector3d(x, y, z).Divide(Math.Sqrt(x * x + y * y + z * z));
        var output = BrepOperations.GetOutlineStretches(BrepConverter.ToRecord(body), view, 6);
        var expected = (await ReadSolidCore())[$"outline-stretch-{name}"];
        await Compare(Canonical(output), expected, 1e-12);
        await Assert.That(output.Length).IsEqualTo(count);
        await Assert.That(output.All(stretch => stretch.IsWholeEdge && stretch.Interval == body.GetEdge(stretch.Edge).Interval))
            .IsTrue();
        if (name is "box-top" or "box-bottom")
            await Assert.That(output.All(stretch => stretch.Start.Z == (z > 0 ? 2 : 0) && stretch.End.Z == stretch.Start.Z)).IsTrue();
    }

    [Test]
    public async Task Should_apply_an_open_sheets_face_orientation_and_keep_source_intervals_in_projection()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        var expected = await ReadSolidCore();
        await Compare(Canonical(sheet.GetOutlineStretches(new(0, 0, -1), 2)), expected["outline-stretch-sheet-front"], 1e-12);
        await Compare(Canonical(sheet.GetOutlineStretches(new(0, 0, 1), 2)), expected["outline-stretch-sheet-back"], 1e-12);

        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 3, 2);
        var frame = Frame3d.Identity.Translate(new(8, -4, 7));
        var pieces = BrepOperations.ProjectOutlineEdges(BrepConverter.ToRecord(box), FrameConverter.ToRecord(frame), 6);
        await Assert.That(pieces.Length).IsEqualTo(4);
        foreach (var group in pieces)
        {
            await Assert.That(group.Source.IsWholeEdge).IsTrue();
            var line = (ProfileLine)((PlanarCurvePiece.Segment)PlanarProfileConverter.ToKernel(group.Pieces.Single())).Geometry;
            var min = frame.ToLocal(group.Source.Start);
            var max = frame.ToLocal(group.Source.End);
            await Assert.That(line.Start).IsEqualTo(new(min.X, min.Y));
            await Assert.That(line.End).IsEqualTo(new(max.X, max.Y));
        }
    }

    [Test]
    public async Task Should_bisect_partial_edges_in_the_source_curve_parameterization()
    {
        var spline = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 1)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(spline, null);
        var view = new Vector3d(2, 0, 1).Divide(Math.Sqrt(5));
        var result = sheet.GetOutlineStretches(view, 2);
        var values = new List<double> { result.Length };
        var previous = -1;
        foreach (var s in result)
        {
            values.AddRange([s.Edge.Index, s.IsWholeEdge ? 1 : 0, s.Interval.Min, s.Interval.Max,
                s.Start.X, s.Start.Y, s.Start.Z, s.End.X, s.End.Y, s.End.Z]);
            var edge = sheet.GetEdge(s.Edge);
            await Assert.That(s.Edge.Index).IsGreaterThan(previous);
            await Assert.That(s.Start).IsEqualTo(edge.Curve.Evaluate(s.Interval.Min));
            await Assert.That(s.End).IsEqualTo(edge.Curve.Evaluate(s.Interval.Max));
            previous = s.Edge.Index;
        }
        var expected = (await ReadSolidCore())["outline-stretch-saddle"];
        await Compare(values, expected, 5e-6);
        await Assert.That(result.Count(s => !s.IsWholeEdge)).IsEqualTo(2);
        foreach (var s in result.Where(s => !s.IsWholeEdge))
            await Assert.That(Math.Min(Math.Abs(s.Start.Y - .5), Math.Abs(s.End.Y - .5))).IsLessThan(1e-5);

        var y = new Vector3d(0, 1, 0);
        await Assert.That(Frame3d.TryCreate(default, y.Cross(view), y, out var frame)).IsTrue();
        var projected = sheet.ProjectOutlineEdges(frame, 2);
        await Assert.That(projected.Length).IsEqualTo(result.Length);
        for (var i = 0; i < projected.Length; i++)
        {
            await Assert.That(projected[i].Source.Edge).IsEqualTo(result[i].Edge);
            await Assert.That(projected[i].Source.Interval.Min).IsEqualTo(result[i].Interval.Min).Within(1e-10);
            await Assert.That(projected[i].Source.Interval.Max).IsEqualTo(result[i].Interval.Max).Within(1e-10);
        }
    }

    [Test]
    public async Task Should_select_only_the_two_visible_rim_stretches_of_a_cylinder_viewed_from_the_side()
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 12);
        var result = body.GetOutlineStretches(new(0, 1, 0), 16);
        var expected = (await ReadSolidCore())["outline-stretch-cylinder"];
        double[] measured =
        [
            Turn(0), Turn(12), result.Count(stretch => stretch.IsWholeEdge),
            result.SelectMany(s => new[] { Math.Abs(s.Start.Y), Math.Abs(s.End.Y) }).DefaultIfEmpty().Max(),
        ];
        await Compare(measured, expected, 5e-5);
        await Assert.That(result.All(s => Math.Abs(s.Start.Z - s.End.Z) < 1e-9)).IsTrue();
        await Assert.That(result.All(s => body.GetEdge(s.Edge).Curve.Evaluate(s.Interval.Midpoint).Y >= 0)).IsTrue();

        double Turn(double height) => result.Where(s => Math.Abs(s.Start.Z - height) < 1e-7).Sum(s =>
        {
            var mid = body.GetEdge(s.Edge).Curve.Evaluate(s.Interval.Midpoint);
            return Angle(s.Start, mid) + Angle(mid, s.End);
        });
        static double Angle(Point3d a, Point3d b) => Math.Acos(Math.Clamp((a.X * b.X + a.Y * b.Y) / 25, -1, 1));
    }

    [Test]
    public async Task Should_skip_wires_and_seams_and_refuse_ambiguous_incidence()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        var uses = sheet.Loops[0].Edges.ToArray();
        var one = sheet.Faces[0];
        var special = new Brep(sheet.Vertices.ToArray(), sheet.Edges.ToArray(),
            [new BrepLoop([uses[1], uses[1], uses[2], uses[3]])], [one], sheet.Shells.ToArray(), sheet.Regions.ToArray());
        var result = special.GetOutlineStretches(new(0, 0, -1), 2);
        var expected = (await ReadSolidCore())["outline-stretch-special"];
        await Assert.That(result.Length).IsEqualTo((int)expected[0]);
        await Assert.That(result.Select(s => s.Edge.Index).SequenceEqual([2, 3])).IsTrue();

        var ambiguous = new Brep(sheet.Vertices.ToArray(), sheet.Edges.ToArray(), sheet.Loops.ToArray(), [one, one, one],
            [new(new(0), [new(new(0), false), new(new(1), false), new(new(2), false)])], sheet.Regions.ToArray());
        await Assert.That(expected.Skip(1).All(value => value == 1)).IsTrue();
        await Assert.That(() => ambiguous.GetOutlineStretches(new(0, 0, 1), 2)).Throws<NotSupportedException>();
        await Assert.That(() => sheet.GetOutlineStretches(new(0, 0, 2), 2)).Throws<ArgumentException>();
        await Assert.That(() => sheet.GetOutlineStretches(new(0, 0, 1), 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => sheet.GetOutlineStretches(new(0, 0, 1), 2, new(true))).Throws<OperationCanceledException>();
    }

    private static double[] Canonical(IEnumerable<BrepOutlineStretch> outline)
    {
        var entries = outline.Select(s =>
        {
            var a = Key(s.Start);
            var b = Key(s.End);
            return a.CompareTo(b) <= 0 ? (A: a, B: b, s.IsWholeEdge) : (A: b, B: a, s.IsWholeEdge);
        }).OrderBy(s => s.A).ThenBy(s => s.B).ToArray();
        return [entries.Length, .. entries.SelectMany(s => new[] { s.IsWholeEdge ? 1d : 0,
            s.A.X / 1e8, s.A.Y / 1e8, s.A.Z / 1e8, s.B.X / 1e8, s.B.Y / 1e8, s.B.Z / 1e8 })];

        static (long X, long Y, long Z) Key(Point3d p) => ((long)Math.Round(p.X * 1e8), (long)Math.Round(p.Y * 1e8),
            (long)Math.Round(p.Z * 1e8));
    }

    private static async Task Compare(IReadOnlyList<double> actual, double[] expected, double tolerance)
    {
        await Assert.That(actual.Count).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Count; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(tolerance).Because($"entry {i}");
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
