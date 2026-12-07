using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class EditableControlSheetTests
{
    private static readonly BrepFaceId FirstFace = new(0);

    [Test]
    [Arguments("sphere", 2, 1)]
    [Arguments("torus", 1, 2)]
    [Arguments("cylinder", 2, 3)]
    [Arguments("cone", 2, 2)]
    public async Task Should_isolate_a_full_analytic_face_with_its_exact_control_net(string name, int vertices, int edges)
    {
        var body = name switch
        {
            "sphere" => BrepPrimitives.CreateSphere(Frame3d.Identity, 5),
            "torus" => BrepPrimitives.CreateTorus(Frame3d.Identity, 10, 3),
            "cylinder" => BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 8),
            "cone" => BrepPrimitives.CreateCone(Frame3d.Identity, 5, 0, 8),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var original = BrepConverter.ToRecord(body);
        var prepared = BrepOperations.CreateEditableControlSheet(original, FirstFace);
        var sheet = BrepConverter.ToKernel(prepared);
        var spline = sheet.GetSplineSheetControlSurface();
        var reference = await CurvatureSampleReference.Read();
        await CheckNet(spline, reference[name == "sphere" ? "surface-cv-sphere-original" : $"editable-control-{name}"]);
        await Assert.That(sheet.Faces.Length).IsEqualTo(1);
        await Assert.That(sheet.IsManifoldSolid).IsFalse();
        await Assert.That(sheet.Faces[0].SurfaceLabel).IsNull();
        await Assert.That(sheet.Vertices.Length).IsEqualTo(vertices);
        await Assert.That(sheet.Edges.Length).IsEqualTo(edges);
        await Assert.That(sheet.GetLoop(sheet.Faces[0].Loops[0]).TrimCount).IsEqualTo(4);
        await Assert.That(BrepConverter.ToKernel(original).IsManifoldSolid).IsTrue();

        var after = BrepOperations.MoveSplineSheetControlLines(prepared, SurfaceParameterAxis.U, [0], new(0, 0, .125));
        var moved = BrepConverter.ToKernel(after).GetSplineSheetControlSurface();
        await Assert.That(moved.ControlPoints[0].Z).IsEqualTo(spline.ControlPoints[0].Z + .125).Within(1e-12);
        await Assert.That(moved.Weights.SequenceEqual(spline.Weights)).IsTrue();
        await Assert.That(BrepConverter.ToKernel(after).Edges.Length).IsEqualTo(edges);
    }

    [Test]
    public async Task Should_accept_an_analytic_one_face_body_through_the_existing_edit_entry_point()
    {
        var sphere = BrepConverter.ToRecord(BrepPrimitives.CreateSphere(Frame3d.Identity, 5));
        var moved = BrepOperations.SetSplineSheetControlPoints(sphere,
            [new(new(0, 0), new(0, 0, -4)), new(new(3, 0), new(.125, -.25, -5))]);
        var spline = BrepConverter.ToKernel(moved).GetSplineSheetControlSurface();
        await CheckNet(spline, (await CurvatureSampleReference.Read())["surface-cv-sphere-absolute"]);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_make_a_planar_coons_net_with_a_singular_side_for_triangles(bool triangle)
    {
        var source = triangle ? Polygon(default, new(4, 0, 0), new(0, 3, 0)) :
            Polygon(default, new(4, 0, 0), new(4, 3, 0), new(0, 3, 0));
        var sourceRecord = BrepConverter.ToRecord(source);
        var converted = BrepConverter.ToKernel(BrepOperations.CreateEditableControlSheet(sourceRecord, FirstFace));
        var spline = converted.GetSplineSheetControlSurface();
        await CheckNet(spline, (await CurvatureSampleReference.Read())[triangle ? "editable-control-triangle" : "editable-control-quad"]);
        await Assert.That(converted.Edges.Length).IsEqualTo(triangle ? 3 : 4);
        await Assert.That(converted.Faces[0].Plane).IsNull();
        var edited = BrepConverter.ToKernel(BrepOperations.SetSplineSheetControlPoints(sourceRecord, [new(new(0, 0), new(0, 0, 1))]));
        var editable = edited.GetSplineSheetControlSurface();
        var (u0, _) = editable.DomainU;
        var (v0, v1) = editable.DomainV;
        await Assert.That(editable.Evaluate(u0, v0)).IsEqualTo(new Point3d(0, 0, 1));
        if (triangle)
            await Assert.That(editable.Evaluate(u0, v1)).IsEqualTo(new Point3d(0, 0, 1));
    }

    [Test]
    public async Task Should_crown_a_curved_planar_coons_patch_while_keeping_its_borders()
    {
        Point3d a = default, b = new(4, 0, 0), c = new(4, 3, 0), d = new(0, 3, 0);
        var source = Shape(
            new(3, [a, new(1, -.25, 0), new(3, .125, 0), b], [0, 0, 0, 0, 1, 1, 1, 1]),
            new(2, [b, new(4.125, 1.5, 0), c], [0, 0, 0, 1, 1, 1]),
            new(3, [c, new(3, 3.25, 0), new(1, 2.875, 0), d], [0, 0, 0, 0, 1, 1, 1, 1]),
            new(2, [d, new(-.125, 1.5, 0), a], [0, 0, 0, 1, 1, 1]));
        var original = source.CreateEditableControlSheet(FirstFace);
        var spline = original.GetSplineSheetControlSurface();
        var control = spline.ControlPoints[spline.ControlPointCountV + 1] with { Z = 2 };
        var record = BrepOperations.SetSplineSheetControlPoints(BrepConverter.ToRecord(source), [new(new(1, 1), control)]);
        var moved = BrepConverter.ToKernel(record);
        var support = moved.GetSplineSheetControlSurface();
        await Assert.That(support.Evaluate(.4, .6).Z).IsGreaterThan(0d);
        for (var edge = 0; edge < 4; edge++)
            for (var i = 0; i <= 8; i++)
            {
                var actual = moved.Edges[edge].Curve.Evaluate(i / 8d);
                await Assert.That(actual.OffsetFrom(source.Edges[edge].Curve.Evaluate(i / 8d)).Length).IsLessThan(1e-12);
            }
    }

    [Test]
    public async Task Should_refuse_folding_polygons_disks_and_invalid_face_ids()
    {
        var reference = (await CurvatureSampleReference.Read())["editable-control-refusals"];
        await SurfaceControlNetEditTests.CheckValues(reference, [1, 1, 1], 0);
        var dart = Polygon(default, new(4, 0, 0), new(1, .5, 0), new(0, 3, 0));
        var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 5);
        await Assert.That(() => dart.CreateEditableControlSheet(FirstFace)).Throws<NotSupportedException>();
        await Assert.That(() => disk.CreateEditableControlSheet(FirstFace)).Throws<NotSupportedException>();
        await Assert.That(() => disk.CreateEditableControlSheet(new(1))).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task CheckNet(BSplineSurface surface, double[] expected)
    {
        var count = surface.ControlPoints.Length;
        await Assert.That(surface.ControlPointCountU).IsEqualTo((int)expected[0]);
        await Assert.That(surface.ControlPointCountV).IsEqualTo((int)expected[1]);
        await Assert.That(surface.Weights.Length).IsEqualTo((int)expected[2]);
        var weightStart = 3 + 3 * count;
        var weights = surface.Weights.ToArray();
        var controls = surface.ControlPoints.ToArray();
        var matched = new bool[count];
        for (var i = 0; i < count; i++)
        {
            var position = new Point3d(expected[3 + i * 3], expected[4 + i * 3], expected[5 + i * 3]);
            var found = false;
            for (var j = 0; j < count; j++)
            {
                if (matched[j] || controls[j].OffsetFrom(position).Length >= 2e-12 ||
                    (weights.Length != 0 && Math.Abs(weights[j] - expected[weightStart + i]) >= 2e-12))
                    continue;
                found = matched[j] = true;
                break;
            }
            await Assert.That(found).IsTrue().Because($"pinned control {i} at {position}");
        }
        var remaining = weightStart + weights.Length;
        var groups = new double[(int)expected[remaining++]];
        for (var i = 0; i < groups.Length; i++)
        {
            groups[i] = expected[remaining];
            remaining += 1 + 2 * (int)groups[i];
        }
        await SurfaceControlNetEditTests.CheckValues(
            [.. surface.GetTiedControlPoints().Select(group => (double)group.Length).Order()], [.. groups.Order()], 0);
    }

    internal static Brep Polygon(params Point3d[] corners) =>
        Shape([.. corners.Select((corner, index) => new LineSegment3d(corner, corners[(index + 1) % corners.Length]).ToBSplineCurve())]);

    private static Brep Shape(params BSplineCurve[] sides)
    {
        var vertices = new BrepVertex[sides.Length];
        var edges = new BrepEdge[sides.Length];
        var uses = new BrepEdgeUse[sides.Length];
        for (var i = 0; i < sides.Length; i++)
        {
            var curve = sides[i];
            vertices[i] = new(curve.Evaluate(curve.DomainStart));
            edges[i] = new(curve, new(curve.DomainStart, curve.DomainEnd), new(i), new((i + 1) % sides.Length));
            uses[i] = new(new(i), false, curve);
        }
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        return new(vertices, edges, [new(uses)], [new(plane, new(-1, -1, 5, 4), [new(0)])],
            [new(new(0), [new(FirstFace, false), new(FirstFace, true)])], [new(true, [new(0)])]);
    }
}
