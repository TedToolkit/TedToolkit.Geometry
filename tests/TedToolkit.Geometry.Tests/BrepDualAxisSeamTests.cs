using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepDualAxisSeamTests
{
    private static readonly BrepFaceId Face = new(0);

    [Test]
    [Arguments(false, false, false, false)]
    [Arguments(true, false, true, false)]
    [Arguments(true, true, false, false)]
    [Arguments(false, false, false, true)]
    [Arguments(true, false, true, true)]
    public Task Should_match_native_torus_partition(bool negativeU, bool negativeV, bool swap, bool staggered) =>
        AssertPartition(TorusPatch(negativeU, negativeV, swap, staggered: staggered), staggered ? "-staggered" : "");

    [Test]
    [Arguments(SurfaceSeamDirections.V, false, false, false)]
    [Arguments(SurfaceSeamDirections.Both, false, true, false)]
    [Arguments(SurfaceSeamDirections.U, true, false, false)]
    [Arguments(SurfaceSeamDirections.Both, true, true, false)]
    [Arguments(SurfaceSeamDirections.Both, false, false, true)]
    public Task Should_lift_wrapped_trims_without_changing_the_native_partition(
        SurfaceSeamDirections wrapped, bool swap, bool atVertices, bool holed) =>
        AssertPartition(TorusPatch(negativeU: false, negativeV: false, swap, wrapped: wrapped,
            atVertices: atVertices, rotate: true, holed: holed), holed ? "-holed" : "");

    private static async Task AssertPartition(Brep source, string suffix)
    {
        var reference = await CurvatureSampleReference.Read();
        var native = reference[$"periodic-face-seams-both-axes{suffix}"];
        var geometry = reference[$"periodic-face-seams-both-axes-geometry{suffix}"];
        var original = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(source));

        var found = original.TryPartitionFaceAtPeriodicSeams(Face, out var cut, out var newFaces);

        await Assert.That(found).IsTrue();
        await Assert.That(newFaces.Length).IsEqualTo((int)native[2]);
        await Assert.That(newFaces.Select(id => id.Index).SequenceEqual(Enumerable.Range(1, newFaces.Length))).IsTrue();
        await Assert.That(cut.Faces.Length).IsEqualTo((int)native[3]);
        await Assert.That(cut.Vertices.Length).IsEqualTo((int)native[4]);
        await Assert.That(cut.Edges.Length).IsEqualTo((int)native[5]);
        var record = BrepConverter.ToRecordWithRadialUses(cut);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var seams = Enumerable.Range(0, restored.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(id => restored.GetRadialEdgeUses(id).Length == 2).ToArray();
        await Assert.That(seams.Length).IsEqualTo((int)geometry[1]);
        var incidence = new int[restored.Vertices.Length];
        foreach (var id in seams)
        {
            var edge = restored.GetEdge(id);
            incidence[edge.StartVertex!.Value.Index]++;
            incidence[edge.EndVertex!.Value.Index]++;
            var uses = restored.GetRadialEdgeUses(id).ToArray();
            await Assert.That(uses[0].Face).IsNotEqualTo(uses[1].Face);
            await Assert.That(uses[0].IsUpper).IsNotEqualTo(uses[1].IsUpper);
        }
        await Assert.That(incidence.Max()).IsEqualTo((int)geometry[0]);
        if (geometry[0] == 4)
        {
            var corner = Enumerable.Range(0, incidence.Length).Single(i => incidence[i] == (int)geometry[0]);
            var position = restored.GetVertex(new(corner)).Point;
            await Assert.That(position.OffsetFrom(new(6, 0, 0)).Length).IsEqualTo(0).Within(1e-9);
        }
        var lengths = seams.Select(id => restored.GetEdgeLength(id, accuracy: 1e-9)).Order().ToArray();
        for (var i = 0; i < lengths.Length; i++)
            await Assert.That(lengths[i]).IsEqualTo(geometry[i + 2]).Within(1e-8);
        var area = Math.PI / 2 * (5 * Math.PI / 2 + Math.Sqrt(2));
        if (suffix == "-staggered")
            area -= Math.PI / 3 * (5 * Math.PI / 3 + Math.Sin(Math.PI / 12) + Math.Sqrt(.5));
        if (suffix == "-holed")
        {
            area -= Math.PI / 12 * (5 * Math.PI / 12 + Math.Sin(Math.PI / 6) - Math.Sin(Math.PI / 12));
            var counts = restored.Faces.ToArray().Select(face => face.Loops.Length).Order();
            await Assert.That(counts.SequenceEqual(native.Skip(6).Select(n => (int)n))).IsTrue();
            var owner = Array.FindIndex(restored.Faces.ToArray(), face => face.Loops.Length == 2);
            await Assert.That(restored.GetFaceLoopUvOrientation(new(owner), new(1))).IsEqualTo(BrepLoopOrientation.Clockwise);
        }
        await Assert.That(restored.GetSurfaceArea(relativeTolerance: 1e-8)).IsEqualTo(area).Within(1e-7);
    }

    [Test]
    public async Task Should_keep_the_source_if_only_the_first_seam_crosses()
    {
        var source = TorusPatch(negativeU: false, negativeV: false, swap: false, crossV: false);
        await Assert.That(source.TryPartitionFaceAtPeriodicSeam(Face, SurfaceParameterAxis.U, out _, out _)).IsTrue();

        var found = source.TryPartitionFaceAtPeriodicSeams(Face, out var body, out var faces);

        await Assert.That(found).IsFalse();
        await Assert.That(ReferenceEquals(body, source)).IsTrue();
        await Assert.That(faces.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_leave_a_nonperiodic_trim_gap_unchanged()
    {
        var source = TorusPatch(negativeU: false, negativeV: false, swap: false, wrapped: SurfaceSeamDirections.Both);
        var loop = source.Loops[0];
        var uses = loop.Edges.ToArray();
        var spline = (BSplineCurve)uses[0].ParameterCurve;
        var controls = spline.ControlPoints.ToArray();
        controls[0] = controls[0].Along(new(0, .125, 0), 1);
        uses[0] = uses[0] with { ParameterCurve = BSplineCurve.FromControlNet(spline.Degree, controls, spline.Knots, spline.Weights) };
        var gapped = new Brep(source.Vertices.ToArray(), source.Edges.ToArray(), [new(uses)], source.Faces.ToArray(),
            source.Shells.ToArray(), source.Regions.ToArray());

        var found = gapped.TryPartitionFaceAtPeriodicSeams(Face, out var body, out var faces);

        await Assert.That(found).IsFalse();
        await Assert.That(ReferenceEquals(body, gapped)).IsTrue();
        await Assert.That(faces.Length).IsEqualTo(0);
    }

    internal static Brep TorusPatch(bool negativeU, bool negativeV, bool swap, bool crossV = true, bool staggered = false,
        SurfaceSeamDirections wrapped = SurfaceSeamDirections.None, bool atVertices = false, bool rotate = false, bool holed = false)
    {
        var support = SurfaceOfRevolution3d.CreateTorus(Frame3d.Identity, 5, 1).ToBSplineSurface();
        var natural = support.ActiveSurfaceBounds;
        var u = Crossing(natural.U, negativeU);
        var v = crossV ? Crossing(natural.V, negativeV) : new(natural.V.Evaluate(.125), natural.V.Evaluate(.375));
        var uNotch = AngularParameter(natural.U, -Math.PI / 12, negativeU);
        var vNotch = AngularParameter(natural.V, Math.PI / 12, negativeV);
        Point2d[] corners = staggered
            ? [new(u.Min, v.Min), new(uNotch, v.Min), new(uNotch, vNotch), new(u.Max, vNotch), new(u.Max, v.Max), new(u.Min, v.Max)]
            : [new(u.Min, v.Min), new(u.Max, v.Min), new(u.Max, v.Max), new(u.Min, v.Max)];
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        AddLoop(corners);
        if (holed)
        {
            var a = AngularParameter(natural.U, Math.PI / 12, negativeU);
            var b = AngularParameter(natural.U, Math.PI / 6, negativeU);
            var c = AngularParameter(natural.V, Math.PI / 12, negativeV);
            var d = AngularParameter(natural.V, Math.PI / 6, negativeV);
            AddLoop([new(a, c), new(a, d), new(b, d), new(b, c)]);
        }
        var loopIds = Enumerable.Range(0, loops.Count).Select(i => new BrepLoopId(i)).ToArray();
        return new(vertices.ToArray(), edges.ToArray(), loops.ToArray(), [new(swap ? support.SwapUV() : support, loopIds)],
            [new(new(0), [new(Face, false), new(Face, true)])], [new(true, [new(0)])]);

        void AddLoop(Point2d[] outline)
        {
            if (atVertices)
            {
                var points = new List<Point2d>();
                for (var i = 0; i < outline.Length; i++)
                {
                    var current = outline[i];
                    var next = outline[(i + 1) % outline.Length];
                    var variesU = current.Y == next.Y;
                    var range = variesU ? new ParameterInterval(current.X, next.X) : new(current.Y, next.Y);
                    var seam = NextSeam(range, variesU ? natural.U : natural.V);
                    points.Add(current);
                    if (range.Min < seam && seam < range.Max)
                        points.Add(variesU ? new(seam, current.Y) : new(current.X, seam));
                }
                outline = points.ToArray();
            }

            var vertexOffset = vertices.Count;
            vertices.AddRange(outline.Select(point => new BrepVertex(support.Evaluate(
                PeriodicParameterMath.WrapInto(point.X, natural.U), PeriodicParameterMath.WrapInto(point.Y, natural.V)))));
            var uses = new BrepEdgeUse[outline.Length];
            for (var i = 0; i < outline.Length; i++)
            {
                var next = (i + 1) % outline.Length;
                var start = outline[i];
                var end = outline[next];
                var variesU = start.Y == end.Y;
                var from = variesU ? start.X : start.Y;
                var to = variesU ? end.X : end.Y;
                var reversed = from > to;
                var path = new ParameterInterval(from, to);
                var chart = variesU ? natural.U : natural.V;
                var iso = variesU
                    ? support.CreateIsoCurveAtV(PeriodicParameterMath.WrapInto(start.Y, natural.V))
                    : support.CreateIsoCurveAtU(PeriodicParameterMath.WrapInto(start.X, natural.U));
                var spatial = JoinAcross(iso, chart, path);
                uses[i] = new(new(edges.Count), reversed != swap, Trim(path, chart, variesU, variesU ? start.Y : start.X));
                edges.Add(new(spatial, path, new(vertexOffset + (reversed ? next : i)), new(vertexOffset + (reversed ? i : next))));
            }
            if (swap)
                Array.Reverse(uses);
            loops.Add(new(rotate ? [.. uses.AsSpan(1), uses[0]] : uses));
        }

        BSplineCurve Trim(ParameterInterval path, ParameterInterval chart, bool variesU, double fixedValue)
        {
            var fixedFlag = variesU ? SurfaceSeamDirections.V : SurfaceSeamDirections.U;
            if ((wrapped & fixedFlag) != 0)
                fixedValue = PeriodicParameterMath.WrapInto(fixedValue, variesU ? natural.V : natural.U);
            var variableFlag = variesU ? SurfaceSeamDirections.U : SurfaceSeamDirections.V;
            if ((wrapped & variableFlag) == 0)
                return Line(path.Min, path.Max);
            var seam = NextSeam(path, chart);
            var shift = seam - chart.Max;
            if (path.Max <= seam)
                return Line(path.Min - shift, path.Max - shift);
            return BSplineCurve.FromControlNet(1,
                [Point(path.Min - shift), Point(chart.Max), Point(chart.Min), Point(path.Max - shift - chart.Length)],
                [path.Min, path.Min, seam, seam, path.Max, path.Max]);

            BSplineCurve Line(double first, double last) =>
                new(1, [Point(first), Point(last)], [path.Min, path.Min, path.Max, path.Max]);
            Point3d Point(double varying) => variesU != swap ? new(varying, fixedValue, 0) : new(fixedValue, varying, 0);
        }

        static double NextSeam(ParameterInterval path, ParameterInterval chart) =>
            chart.Max + Math.Floor((path.Min - chart.Min) / chart.Length) * chart.Length;

        static ParameterInterval Crossing(ParameterInterval chart, bool negative) => new(
            chart.Evaluate(.875) - (negative ? chart.Length : 0),
            chart.Evaluate(.125) + (negative ? 0 : chart.Length));

        static double AngularParameter(ParameterInterval chart, double angle, bool negative) =>
            chart.Min + chart.Length / 4 * ConicSplineForm.ParameterAtAngle(angle + (negative ? 0 : Math.Tau));

        static BSplineCurve JoinAcross(BSplineCurve iso, ParameterInterval chart, ParameterInterval path)
        {
            var offset = Math.Floor((path.Min - chart.Min) / chart.Length) * chart.Length;
            var seam = chart.Max + offset;
            if (path.Max <= seam)
                return offset == 0 ? iso : iso.Extract(path.Translate(-offset)).Reparameterize(path);
            var beginning = PeriodicParameterMath.WrapInto(path.Min, chart);
            var end = PeriodicParameterMath.WrapInto(path.Max, chart);
            var left = iso.Extract(new(beginning, chart.Max)).Reparameterize(new(path.Min, seam));
            var right = iso.Extract(new(chart.Min, end)).Reparameterize(new(seam, path.Max));
            return BSplineCurve.FromControlNet(iso.Degree, [.. left.ControlPoints, .. right.ControlPoints],
                [.. left.Knots, .. right.Knots[(iso.Degree + 1)..]], [.. left.Weights, .. right.Weights]);
        }
    }
}
