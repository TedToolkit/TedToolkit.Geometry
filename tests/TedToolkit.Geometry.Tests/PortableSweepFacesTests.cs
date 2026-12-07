using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class PortableSweepFacesTests
{
    [Test]
    [Arguments("square", 200d)]
    [Arguments("below-reversed", 700d / 3)]
    [Arguments("concave-tilted", 45d)]
    [Arguments("small-gap", 200d)]
    public async Task Should_make_an_oriented_pyramid_with_shared_edge_topology(string key, double volume)
    {
        var (section, apex) = Pyramid(key);
        var native = (await LoftCircleMatchingTests.ReadNative())["loft-apex-" + key];
        var record = BrepOperations.LoftToPoint(section, apex);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var mesh = BrepTessellator.Tessellate(record);
        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(face => face)).IsTrue();
        await Assert.That(record.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(record.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(record.Vertices.Length).IsEqualTo((int)native[2]);
        var measures = BrepOperations.Measure(record, 1e-8);
        await Assert.That(measures.Volume).IsEqualTo(native[3]).Within(1e-7);
        await Assert.That(measures.Volume).IsEqualTo(volume).Within(1e-7);
        await Assert.That(measures.SurfaceArea).IsEqualTo(native[4]).Within(1e-7);
        var reopened = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(reopened.IsManifoldSolid).IsTrue();
        foreach (var vertex in record.Vertices)
        {
            var expected = Enumerable.Range(0, record.Vertices.Length).Select(i => Sample(native, 5 + 3 * i));
            await Assert.That(expected.Any(point => point.OffsetFrom(Point(vertex.Point)).Length <= 1e-8)).IsTrue();
        }
        var radialUses = BrepConverter.ToRecordWithRadialUses(reopened);
        radialUses.ValidateTopology(requireMatchingTrimParameters: true);
        for (var i = 0; i < reopened.Edges.Length; i++)
            await Assert.That(reopened.GetRadialEdgeUses(new(i)).Length).IsEqualTo(2);
    }

    [Test]
    public async Task Should_refuse_an_open_or_nonplanar_base_and_an_unproved_apex()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["loft-apex-refusals"];
        var (baseLoop, apex) = Pyramid("square");
        var (warped, _) = Pyramid("nonplanar");
        await Assert.That(native.SequenceEqual([1d, 1d, 1d, 1d, 1d])).IsTrue();
        await Assert.That(() => BrepOperations.LoftToPoint(baseLoop.AsSpan(0, 3), apex)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.LoftToPoint(baseLoop, new(5, 5, 0))).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.LoftToPoint(baseLoop, new(5, 5, 5e-9))).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.LoftToPoint(warped, apex)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.LoftToPoint(baseLoop, new(1.1e9, 0, 6))).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    [Arguments("box-section")]
    [Arguments("box-project-down")]
    [Arguments("box-project-up")]
    public async Task Should_recover_only_curves_attributed_to_each_selected_box_face(string key)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var record = BrepConverter.ToRecord(box);
        var projection = key != "box-section";
        var result = new List<SplineCurveRecord>();
        for (var i = 0; i < record.Faces.Length; i++)
        {
            var face = new BrepFaceId(i);
            var curves = projection ? BrepOperations.ProjectCurvesOnFace(record, face,
                [new SegmentRecord(new(2, 3, 20), new(8, 3, 20))], new(0, 0, key == "box-project-up" ? 3 : -3)) :
                BrepOperations.GetFacePlaneSections(record, face, new(new(0, 0, 5), new(0, 0, 2)));
            var chart = box.GetFace(face).Surface;
            foreach (var item in curves)
            {
                var curve = CurveConverter.ToKernel(item);
                var u = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                foreach (var parameter in new[] { u.Min, u.Midpoint, u.Max })
                {
                    var point = curve.Evaluate(parameter);
                    await Assert.That(chart.TryDropPoint(point, out _, mode: SurfacePointDropMode.OnSurface, distanceTolerance: 1e-7)).IsTrue();
                }
            }
            result.AddRange(curves);
        }
        await CompareCurves(key, result);
    }

    [Test]
    [Arguments("hole-project")]
    [Arguments("hole-section")]
    [Arguments("hole-drop")]
    [Arguments("inside-hole-project")]
    [Arguments("inside-hole-drop")]
    public async Task Should_use_the_trimmed_face_or_its_rectangle_as_requested(string key)
    {
        var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 6, 4);
        var hole = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(2, 1, 0)), 2, 2);
        var record = BrepConverter.ToRecord(Brep.BooleanPlanar(body, hole, PlanarBooleanOperation.Difference));
        var source = key.StartsWith("inside-", StringComparison.Ordinal) ?
            new SegmentRecord(new(2.25, 2, 3), new(3.75, 2, 3)) : new(new(-2, 2, 3), new(8, 2, 3));
        var curves = key switch
        {
            "hole-section" => BrepOperations.GetFacePlaneSections(record, new(0), new(new(0, 2, 0), new(0, 3, 0))),
            "hole-drop" or "inside-hole-drop" => BrepOperations.DropCurvesOnFace(record, new(0), [source]),
            _ => BrepOperations.ProjectCurvesOnFace(record, new(0), [source], new(0, 0, -2)),
        };
        await CompareCurves(key, curves);
        var expected = key switch { "inside-hole-project" => 0, "hole-drop" or "inside-hole-drop" => 1, _ => 2 };
        await Assert.That(curves.Length).IsEqualTo(expected);
    }

    [Test]
    public async Task Should_lift_the_normal_drop_onto_the_cylinders_spatial_axis_line()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 6);
        var side = cylinder.ClassifyPoint(new(0, 2, 3)).Boundary!.Value.Face!.Value;
        var results = BrepOperations.DropCurvesOnFace(BrepConverter.ToRecord(cylinder), side,
            [new SegmentRecord(new(0, 5, 1), new(0, 5, 4))]);
        await CompareCurves("cylinder-drop", results);
        await Assert.That(results.Length).IsEqualTo(1);
        var curve = CurveConverter.ToKernel(results[0]);
        var midpoint = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .5));
        await Assert.That(midpoint.OffsetFrom(new(0, 2, 2.5)).Length).IsLessThanOrEqualTo(1e-6);
    }

    [Test]
    public async Task Should_reject_bad_record_indices_tolerances_and_directions()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["face-sweep-refusals"];
        await Assert.That(native.SequenceEqual([1d, 1d, 1d, 1d, 1d, 1d])).IsTrue();
        var body = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10));
        var plane = new Plane3d(default, new(0, 0, 2));
        CurveRecord[] lines = [new SegmentRecord(new(2, 3, 20), new(8, 3, 20))];
        await Assert.That(() => BrepOperations.GetFacePlaneSections(body, new(6), plane)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.GetFacePlaneSections(body, new(0), default)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.ProjectCurvesOnFace(body, new(6), lines, new(0, 0, 2))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.ProjectCurvesOnFace(body, new(0), lines, default)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.DropCurvesOnFace(body, new(6), lines)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.DropCurvesOnFace(body, new(0), lines, 1000)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.DropCurvesOnFace(body, new(0), lines,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static async Task CompareCurves(string key, IReadOnlyList<SplineCurveRecord> curves)
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["face-sweep-" + key];
        await Assert.That(curves.Count).IsEqualTo((int)native[0]);
        var expected = Enumerable.Range(0, (int)native[0]).Select(i =>
            (Start: Sample(native, 1 + i * 9), Middle: Sample(native, 4 + i * 9), End: Sample(native, 7 + i * 9))).ToList();
        foreach (var item in curves)
        {
            var curve = CurveConverter.ToKernel(item);
            var first = curve.Evaluate(curve.DomainStart);
            var last = curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
            var middle = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .5));
            var match = expected.FindIndex(x => (Near(first, x.Start) && Near(last, x.End) || Near(first, x.End) && Near(last, x.Start)) && Near(middle, x.Middle));
            await Assert.That(match).IsGreaterThanOrEqualTo(0).Because(key);
            expected.RemoveAt(match);
        }

        static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length <= 1e-6;
    }

    private static (SegmentRecord[] Section, Point3d Apex) Pyramid(string key)
    {
        Coordinate3[] corners = [default, new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)];
        var apex = new Point3d(5, 5, 6);
        if (key == "below-reversed")
        {
            Array.Reverse(corners);
            apex = new(8, 1, -7);
        }
        else if (key == "concave-tilted")
        {
            corners = [new(1, 0, 0), new(7, 0, 0), new(7, 3, 0), new(4, 3, 0), new(4, 6, 0), new(1, 6, 0)];
            corners = Array.ConvertAll(corners, Tilt);
            apex = Point(Tilt(new(10, 8, 5)));
        }
        else if (key == "nonplanar")
            corners[2] = corners[2] with { Z = 1 };

        var section = corners.Select((a, i) => new SegmentRecord(a, corners[(i + 1) % corners.Length])).ToArray();
        if (key == "small-gap")
            section[0] = section[0] with { End = new(10 - 3e-7, 0, 0) };
        return (section, apex);

        static Coordinate3 Tilt(Coordinate3 p) => new(p.X + 6, p.Y * .8 - p.Z * .6 - 3, p.Y * .6 + p.Z * .8 + 9);
    }

    private static Point3d Point(Coordinate3 p) => new(p.X, p.Y, p.Z);
    private static Point3d Sample(double[] values, int i) => new(values[i], values[i + 1], values[i + 2]);
}
