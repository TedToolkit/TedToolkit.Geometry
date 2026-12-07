using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class BoundedCurveProjectionTests
{
    private static readonly ParameterInterval Interval = new(.2, .85);
    private static readonly Frame3d Target = Frame3d.Identity.Translate(new(1, -2, .5));
    private static readonly double[] Fractions = [0, .2, .5, .8, 1];

    /// <summary>Compares exact projection of a rational trim in each traversal direction.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_selected_rational_trim_and_traversal(bool reversed)
    {
        var curve = ReadSpline(flat: false);
        var source = CurveConverter.ToRecord(curve);
        var fixture = reversed ? "reverse" : "forward";
        var native = (await CurvatureSampleReference.Read())[$"bounded-projection-{fixture}"];
        var endpoints = (ReadPoint(native, 0), ReadPoint(native, 3));
        var found = CurveOperations.TryProjectCurveOntoPlane(source, Interval, Target, out var portable,
            new(Reversed: reversed), endpoints);
        await Assert.That(found).IsTrue();
        await Assert.That(portable!.KeepsSourceParameters).IsTrue();
        await Assert.That(portable.SourceInterval).IsEqualTo(Interval);
        await Assert.That(portable.IsReversed).IsEqualTo(reversed);
        var image = UvCurveConverter.ToKernel(portable.Image.Spline);
        await Assert.That(image.DomainStart).IsEqualTo(Interval.Min);
        await Assert.That(image.DomainEnd).IsEqualTo(Interval.Max);
        await CompareStations(image, native, 6);
        foreach (var t in Fractions)
        {
            var mapped = Target.DropToPlane(curve.Evaluate(Interval.Evaluate(reversed ? 1 - t : t)));
            await Assert.That(image.Evaluate(Interval.Evaluate(t)).DistanceTo(mapped)).IsLessThan(3e-12);
        }
        await Assert.That(CurveOperations.TryProjectCurveOntoPlane(source, Interval, Target, out _, new(Reversed: reversed),
            (endpoints.Item1, endpoints.Item2.Along(new(1, 0, 0), 1)))).IsFalse();
    }

    /// <summary>Replays ordered portable edge selections, including a duplicate, an invalid ID, and a failed endpoint check.</summary>
    [Test]
    public async Task Should_read_only_the_selected_curves_and_their_endpoints()
    {
        var references = await CurvatureSampleReference.Read();
        var native = references["bounded-projection-edge-batch"];
        var body = CreatePartialRecord();
        BrepEdgeId[] edges = [new(1), new(99), new(0), new(1), new(2)];
        var selected = BrepOperations.ProjectEdgesOntoPlane(body, edges, Target, tolerance: 1e-6);
        await Assert.That(selected.Length).IsEqualTo(5);
        var offset = selected.Length;
        for (var i = 0; i < selected.Length; i++)
        {
            var image = selected[i];
            await Assert.That(image is not null).IsEqualTo(native[i] == 1);
            if (image is not null)
            {
                await CompareStations(UvCurveConverter.ToKernel(image.Image.Spline), native, offset);
                offset += 2 * Fractions.Length;
            }
        }
        await Assert.That(offset).IsEqualTo(native.Length);
        var eligible = BrepOperations.ProjectEdgesOntoPlane(body, [new(0), new(1), new(99)], Target,
            requireParallel: true, tolerance: 1e-6);
        var expected = references["bounded-projection-eligibility"];
        for (var i = 0; i < eligible.Length; i++)
            await Assert.That(eligible[i] is not null).IsEqualTo(expected[i] == 1);
    }

    /// <summary>Checks that the in-memory B-rep uses its stored spatial vertex coordinates.</summary>
    [Test]
    public async Task Should_project_the_kernel_edge_selection_in_order()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var edge = box.GetEdge(new(0));
        var images = box.ProjectEdgesOntoPlane([new(-1), new(0), new(0)], Target);
        await Assert.That(images[0]).IsNull();
        var projection = images[1]!.Image.Spline;
        await Assert.That(projection.Evaluate(projection.DomainStart)).IsEqualTo(Target.DropToPlane(box.GetVertex(edge.StartVertex!.Value).Point));
        await Assert.That(projection.Evaluate(projection.DomainEnd)).IsEqualTo(Target.DropToPlane(box.GetVertex(edge.EndVertex!.Value).Point));
        await Assert.That(images[2]!.Image.Spline.Evaluate(projection.DomainEnd)).IsEqualTo(projection.Evaluate(projection.DomainEnd));
    }

    /// <summary>Compares the full-rank analytic ellipse and confirms that the spline lies on it.</summary>
    [Test]
    public async Task Should_classify_the_projected_full_ellipse()
    {
        var source = new Ellipse3d(TiltedFrame(), 2, 5);
        var native = (await CurvatureSampleReference.Read())["bounded-projection-ellipse"];
        var available = CurveOperations.TryProjectCurveOntoPlane(CurveConverter.ToRecord(source), new(0, Math.Tau), Target, out var image);
        await Assert.That(available).IsTrue();
        var ellipse = image!.FullEllipse!.Value;
        await Assert.That(ellipse.Center.DistanceTo(new(native[0], native[1]))).IsLessThan(2e-12);
        var major = new Vector2d(native[2], native[3]);
        await Assert.That(ellipse.MajorSemiAxis.Length).IsEqualTo(major.Length).Within(2e-12);
        await Assert.That(Math.Abs(ellipse.MajorSemiAxis.Dot(major))).IsEqualTo(major.LengthSquared).Within(2e-11);
        await Assert.That(ellipse.MinorRadius).IsEqualTo(native[4]).Within(2e-12);
        await Assert.That(image.KeepsSourceParameters).IsFalse();
        var curve = UvCurveConverter.ToKernel(image.Image.Spline);
        var axis = ellipse.MajorSemiAxis;
        foreach (var fraction in Fractions)
        {
            var offset = curve.Evaluate(curve.DomainStart + fraction * (curve.DomainEnd - curve.DomainStart)).OffsetFrom(ellipse.Center);
            var x = offset.Dot(axis) / axis.LengthSquared;
            var y = axis.Cross(offset) / (axis.Length * ellipse.MinorRadius);
            await Assert.That(x * x + y * y).IsEqualTo(1d).Within(2e-12);
        }
    }

    /// <summary>Compares rational controls on a partial projected circle and the collapsed extent of a full edge-on circle.</summary>
    [Test]
    public async Task Should_keep_the_exact_rational_arc_and_the_edge_on_extent()
    {
        var native = await CurvatureSampleReference.Read();
        ICurve3d circle = new Circle3d(TiltedFrame(), 2);
        await Assert.That(circle.TryProjectOntoPlane(new(.25, 1.1), Target, out var projection)).IsTrue();
        await Assert.That(projection!.FullEllipse).IsNull();
        var spline = (HomogeneousBSplineCurve2d)projection.Image.Spline;
        await Assert.That(spline.ControlPoints.Length).IsEqualTo(3);
        var arc = native["bounded-projection-circle-arc"];
        for (var i = 0; i < 3; i++)
        {
            var control = spline.ControlPoints[i];
            var point = new Point2d(control.Numerator.X / control.Weight, control.Numerator.Y / control.Weight);
            await Assert.That(point.DistanceTo(new(arc[2 * i], arc[2 * i + 1]))).IsLessThan(2e-12);
        }
        await Assert.That(spline.ControlPoints[1].Weight).IsEqualTo(arc[6]).Within(2e-12);

        Frame3d.TryCreate(default, new(1, 0, 0), new(0, 0, -1), out var front);
        ICurve3d sideCircle = new Circle3d(front, 2);
        await Assert.That(sideCircle.TryProjectOntoPlane(new(0, Math.Tau), Frame3d.Identity, out var edgeOn)).IsTrue();
        await Assert.That(edgeOn!.FullEllipse).IsNull();
        var range = edgeOn.Image.LinearExtent!.Value;
        var line = native["bounded-projection-edge-on"];
        await Assert.That(Math.Min(range.Start.X, range.End.X)).IsEqualTo(line[0]).Within(8e-10);
        await Assert.That(Math.Max(range.Start.X, range.End.X)).IsEqualTo(line[1]).Within(8e-10);
        await Assert.That(range.Start.Y).IsEqualTo(line[2]).Within(2e-12);
        await Assert.That(range.End.Y).IsEqualTo(line[3]).Within(2e-12);
    }

    /// <summary>Accepts a complete shifted turn whose two endpoints round slightly outward.</summary>
    [Test]
    public async Task Should_project_a_shifted_closed_turn()
    {
        const double start = 2.7;
        var end = Math.BitIncrement(start + Math.Tau);
        ICurve3d circle = new Circle3d(TiltedFrame(), 2);
        await Assert.That(circle.TryProjectOntoPlane(new(start, end), Target, out var result)).IsTrue();
        await Assert.That(result!.FullEllipse.HasValue).IsTrue();
        var spline = result.Image.Spline;
        await Assert.That(spline.Evaluate(spline.DomainStart).DistanceTo(Target.DropToPlane(circle.Evaluate(start)))).IsLessThan(2e-12);
        await Assert.That(spline.Evaluate(spline.DomainEnd).DistanceTo(Target.DropToPlane(circle.Evaluate(end)))).IsLessThan(2e-12);
    }

    private static async Task CompareStations(ICurve2d image, double[] native, int offset)
    {
        var domain = new ParameterInterval(image.DomainStart, image.DomainEnd);
        foreach (var f in Fractions)
        {
            var point = image.Evaluate(domain.Evaluate(f));
            await Assert.That(point.DistanceTo(new(native[offset], native[offset + 1]))).IsLessThan(3e-11);
            offset += 2;
        }
    }

    private static Frame3d TiltedFrame()
    {
        Frame3d.TryCreate(new(4, -3, 1), new(1, 0, 0), new(0, .8, .6), out var frame);
        return frame;
    }

    private static BSplineCurve ReadSpline(bool flat) => new(3,
        [new(0, 0, 2), new(1, 3, flat ? 2 : 4), new(4, -2, flat ? 2 : 0), new(7, 2, 2)],
        [0, 0, 0, 0, 1, 1, 1, 1], [1, 2, .8, 1.5]);

    private static BrepRecord CreatePartialRecord()
    {
        var vertices = new List<VertexRecord>();
        var edges = new List<EdgeRecord>();
        AddEdge(ReadSpline(flat: false));
        AddEdge(ReadSpline(flat: true));
        AddEdge(ReadSpline(flat: false), damagedEndpoint: true);
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [], [new(null, [99], false, null)], [], []);

        void AddEdge(BSplineCurve curve, bool damagedEndpoint = false)
        {
            var a = curve.Evaluate(Interval.Min);
            var b = curve.Evaluate(Interval.Max);
            var first = vertices.Count;
            vertices.Add(new(new(a.X, a.Y, a.Z), null));
            vertices.Add(new(new(b.X + (damagedEndpoint ? 1 : 0), b.Y, b.Z), null));
            edges.Add(new(CurveConverter.ToRecord(curve), Interval.Min, Interval.Max, first, first + 1, false, null));
        }
    }

    private static Point3d ReadPoint(double[] data, int offset) => new(data[offset], data[offset + 1], data[offset + 2]);
}
