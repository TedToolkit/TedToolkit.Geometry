using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormControlCageTests
{
    private static readonly FormCageOptions Defaults = new(new(8, 10, 12), (1, 1, 1), 5, 2);
    private static readonly Vector3d Lift = new(0, 0, 2);
    private static readonly Point3d[] FitSelection =
    [
        new(3, -3, -2), new(11, -3, 6), new(8, -3, 1), new(6, -3, 3), new(7, 0, 2), new(7, -6, 2),
    ];

    [Test]
    [Arguments("box", FormCagePrimitive.Box, 2, 1, 2)]
    [Arguments("plane", FormCagePrimitive.Plane, 2, 3, 1)]
    [Arguments("quadball", FormCagePrimitive.Quadball, 2, 1, 1)]
    [Arguments("cylinder", FormCagePrimitive.Cylinder, 1, 2, 1)]
    [Arguments("sphere", FormCagePrimitive.Sphere, 1, 2, 1)]
    [Arguments("torus", FormCagePrimitive.Torus, 2, 1, 1)]
    [Arguments("tube", FormCagePrimitive.Tube, 2, 2, 1)]
    [Arguments("pipe-default", FormCagePrimitive.Pipe, 1, 2, 1)]
    public async Task Should_match_every_native_primitive_control_and_face(string name, FormCagePrimitive kind, int x, int y, int z)
    {
        var native = await ReadNative();
        await Assert.That(FormCageOperations.TryCreatePrimitive(kind, Defaults with { Segments = (x, y, z) }, out var portable)).IsTrue();
        var cage = FormCageConverter.ToKernel(portable!);
        await MatchCage(cage, native[name], name);
        var (edges, boundary, balanced) = InspectEdges(cage);
        var open = kind == FormCagePrimitive.Plane;
        var expectedEuler = kind is FormCagePrimitive.Torus or FormCagePrimitive.Tube ? 0 : open ? 1 : 2;
        await Assert.That(cage.Controls.Length - edges + cage.Faces.Length).IsEqualTo(expectedEuler);
        await Assert.That(boundary > 0).IsEqualTo(open);
        await Assert.That(balanced).IsTrue();
        if (kind is FormCagePrimitive.Quadball or FormCagePrimitive.Sphere)
            await Assert.That(cage.Controls.ToArray().All(point => Math.Abs(point.OffsetFrom(default).Length - 4) < 1e-12)).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_native_radial_box_indices_and_vary_the_pipe_frame_continuously()
    {
        var native = await ReadNative();
        await Assert.That(FormControlCage3d.TryCreateRadialBox(8, 3, out var radial)).IsTrue();
        await MatchCage(radial!, native["radial-box"], "radial cube");
        await Assert.That(FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Box, new(new(8, 8, 8), (3, 3, 3)), out var cube)).IsTrue();
        await Assert.That(radial!.Faces.SequenceEqual(cube!.Faces)).IsTrue();
        await Assert.That(radial.Controls.ToArray().All(point => Math.Abs(point.OffsetFrom(default).Length - 4) < 1e-12)).IsTrue();

        Point3d[] path = [default, new(0, 0, 10), new(0, 10, 10), new(0, 10, 0)];
        var options = new FormCageOptions(new(.4, .4, 30), (1, 3, 1));
        await Assert.That(FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Pipe, options, out var initial, path)).IsTrue();
        await MatchCage(initial!, native["pipe-bent"], "near-singular transport");
        foreach (var shift in new[] { -1e-4, -1e-6, 1e-6, 1e-4 })
        {
            path[^1] = new(shift, 10, 0);
            await Assert.That(FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Pipe, options, out var changed, path)).IsTrue();
            await Assert.That(changed!.Faces.SequenceEqual(initial!.Faces)).IsTrue();
            var max = 0d;
            for (var i = 0; i < initial.Controls.Length; i++)
                max = Math.Max(max, initial.Controls[i].OffsetFrom(changed.Controls[i]).Length);
            await Assert.That(max).IsLessThan(4 * Math.Abs(shift));
        }
    }

    [Test]
    public async Task Should_enforce_the_native_primitive_and_pipe_budgets()
    {
        var native = await ReadNative();
        var many = Enumerable.Range(0, 17).Select(i => new Point3d(0, 0, i)).ToArray();
        await Assert.That(FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Pipe, Defaults with { Segments = (16, 13, 1) },
            out var withinBudget, many)).IsTrue();
        await SplineSpaceTests.Match([
            Refusal(!Build(FormCagePrimitive.Plane, Defaults with { Dimensions = new(double.NaN, 10, 10) })),
            Refusal(!Build(FormCagePrimitive.Box, Defaults with { Segments = (0, 1, 1) })),
            Refusal(!Build(FormCagePrimitive.Torus, Defaults with { OuterRadius = 2, InnerRadius = 2 })),
            Refusal(!Build(FormCagePrimitive.Tube, Defaults with { OuterRadius = 2, InnerRadius = 0 })),
            Refusal(!Build(FormCagePrimitive.Pipe, Defaults, [default, new(1, 0, 0), default])),
            Refusal(!Build(FormCagePrimitive.Pipe, Defaults, [default, default])),
            Refusal(!Build(FormCagePrimitive.Pipe, Defaults with { Segments = (16, 16, 1) }, many)),
            Refusal(!FormControlCage3d.IsValidPrimitiveMetadata(Defaults, [new(100_001, 0, 0)])),
            Refusal(!FormControlCage3d.TryCreateRadialBox(8, 5, out _)), withinBudget!.Faces.Length,
        ], native["primitive-refusals"], "size and budget refusals");

        static bool Build(FormCagePrimitive primitive, FormCageOptions options, ReadOnlySpan<Point3d> path = default) =>
            FormControlCage3d.TryCreatePrimitive(primitive, options, out _, path);
    }

    [Test]
    public async Task Should_keep_native_face_slots_cap_indices_and_wall_order_in_portable_extrusions()
    {
        var native = await ReadNative();
        await Assert.That(FormCageOperations.TryCreatePrimitive(FormCagePrimitive.Plane, Defaults with { Segments = (2, 2, 1) },
            out var portable)).IsTrue();
        var record = portable!;
        await Assert.That(FormCageOperations.TryExtrudeFaces(record, [3, 1, 0, 2], new(0, 0, 2), out var cap)).IsTrue();
        await MatchExtrusion(cap!, native["face-extrusion"], "whole cap");
        await Assert.That(cap!.CapControls[2]).IsEqualTo(2);
        await Assert.That(cap.Walls.Length).IsEqualTo(8);
        await Assert.That(cap.Cage.Controls[2].Z).IsEqualTo(2);
        await Assert.That(record.Controls[2].Z).IsEqualTo(0);

        await Assert.That(FormCageOperations.TryExtrudeBoundary(record, [new(1, 0), new(4, 1)], new(0, 0, 2), out var edge)).IsTrue();
        await MatchExtrusion(edge!, native["boundary-extrusion"], "free edges");
        await Assert.That(edge!.Cage.Faces.AsSpan()[..record.Faces.Length].SequenceEqual(record.Faces.AsSpan())).IsTrue();
        await Assert.That(FormCageOperations.TryExtrudeFaces(record, [0], default, out var replay, allowZeroDisplacement: true)).IsTrue();
        await MatchExtrusion(replay!, native["zero-replay"], "influence replay");

        var kernel = FormCageConverter.ToKernel(record);
        await SplineSpaceTests.Match([
            Refusal(!kernel.TryExtrudeFaces([0], default, out _)),
            Refusal(!kernel.TryExtrudeFaces([0, 0], Lift, out _)),
            Refusal(!kernel.TryExtrudeFaces([0, 3], Lift, out _)),
            Refusal(!kernel.TryExtrudeBoundary([new(1, 2)], Lift, out _)),
            Refusal(!kernel.TryExtrudeBoundary([new(0, 1), new(1, 0)], Lift, out _)),
            Refusal(!FormControlCage3d.TryDisplaceControl(new(100_000, 0, 0), new(1, 0, 0), out _)),
        ], native["extrusion-refusals"], "extrusion refusals");
    }

    [Test]
    public async Task Should_offset_controls_by_native_area_weighted_normals_and_preserve_the_original_faces()
    {
        var native = await ReadNative();
        await Assert.That(FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Box, Defaults, out var box)).IsTrue();
        await Assert.That(box!.TryOffsetControls(-.25, out var offset)).IsTrue();
        await SplineSpaceTests.Match(PointValues(offset!.Controls), native["control-offset"], "offset controls");
        await Assert.That(offset.Faces.SequenceEqual(box.Faces)).IsTrue();
        var maxError = 0d;
        for (var i = 0; i < box.Controls.Length; i++)
            maxError = Math.Max(maxError, Math.Abs(box.Controls[i].OffsetFrom(offset.Controls[i]).Length - .25));
        await Assert.That(maxError).IsLessThan(1e-14);
        var isolated = new FormControlCage3d([default], []);
        await Assert.That(isolated.TryOffsetControls(1, out _)).IsFalse();
    }

    [Test]
    public async Task Should_match_native_principal_or_authored_projection_and_reject_ambiguous_axes()
    {
        var native = await ReadNative();
        await Assert.That(FormControlCage3d.TryProjectControls(FitSelection.AsSpan(0, 4), FormCageProjection.Line, out var line)).IsTrue();
        await SplineSpaceTests.Match(PointValues(line), native["fitted-line"], "principal line");
        await Assert.That(FormControlCage3d.TryProjectControls(FitSelection, FormCageProjection.Plane, out var plane)).IsTrue();
        await SplineSpaceTests.Match(PointValues(plane), native["fitted-plane"], "principal plane");
        var points = FitSelection.Select(point => new Coordinate3(point.X, point.Y, point.Z)).ToArray();
        await Assert.That(FormCageOperations.TryProjectControls(points, FormCageProjection.Plane, out var authored, new(0, 0, 1), new(0, 0, 5))).IsTrue();
        var values = authored.SelectMany(point => new[] { point.X, point.Y, point.Z }).ToArray();
        await SplineSpaceTests.Match(values, native["authored-plane"], "explicit plane");
        await Assert.That(authored.All(point => point.Z == 5)).IsTrue();

        await SplineSpaceTests.Match([
            Refusal(!FormControlCage3d.TryProjectControls([default, default], FormCageProjection.Line, out _)),
            Refusal(!FormControlCage3d.TryProjectControls([new(1, 0, 0), new(-1, 0, 0), new(0, 1, 0), new(0, -1, 0)],
                FormCageProjection.Line, out _)),
            Refusal(!FormControlCage3d.TryProjectControls([default, new(1, 0, 0), new(2, 0, 0)],
                FormCageProjection.Plane, out _)),
            Refusal(!FormControlCage3d.TryProjectControls([default, new(1, 0, 0), new(0, 1, 0)],
                FormCageProjection.Plane, out _, new Vector3d())),
        ], native["projection-refusals"], "ambiguous and invalid projections");
    }

    [Test]
    public async Task Should_extrude_a_native_ruled_row_and_preserve_the_seam_parameters()
    {
        var native = await ReadNative();
        var seam = new HomogeneousBSplineCurve(2, [new(default, 1), new(new(2, 3, 0), 2), new(new(4, 0, 0), 1)],
            [2, 2, 2, 5, 5, 5]);
        await Assert.That(FormControlCage3d.TryCreateRuledStrip(seam, Lift, out var strip)).IsTrue();
        var values = strip!.ControlPoints.ToArray().SelectMany(value =>
            new[] { value.Numerator.X, value.Numerator.Y, value.Numerator.Z, value.Weight }).ToArray();
        await SplineSpaceTests.Match(values, native["ruled-strip"], "homogeneous ruled rows");
        await Assert.That(strip.KnotsV.SequenceEqual(seam.Knots)).IsTrue();
        await Assert.That(strip.Evaluate(.65, 3.5).OffsetFrom(strip.Evaluate(0, 3.5)).Subtract(Lift.Scale(.65)).Length).IsLessThan(1e-14);
        var reversed = new HomogeneousBSplineCurve(2, [new(default, 1), new(new(5, 0, 0), 1), new(new(4, 0, 0), 1)],
            [0, 0, 0, 1, 1, 1]);
        var zeroWeight = new HomogeneousBSplineCurve(1, [new(default, 1), new(new(1, 0, 0), 0)], [0, 0, 1, 1]);
        await SplineSpaceTests.Match([
            Refusal(!FormControlCage3d.TryCreateRuledStrip(seam, new(1, 0, 0), out _)),
            Refusal(!FormControlCage3d.TryCreateRuledStrip(reversed, Lift, out _)),
            Refusal(!FormControlCage3d.TryCreateRuledStrip(zeroWeight, Lift, out _)),
        ], native["ruled-refusals"], "ruled strip refusals");
    }

    private static Task MatchCage(FormControlCage3d cage, double[] expected, string name) =>
        SplineSpaceTests.Match(CageValues(cage), expected, name);

    private static Task MatchExtrusion(FormCageExtrusionRecord extrusion, double[] expected, string name)
    {
        var caps = extrusion.CapControls.SelectMany(pair => new double[] { pair.Key, pair.Value });
        var walls = extrusion.Walls.SelectMany(wall => new double[]
        {
            wall.Face, wall.BaseEdge.Start, wall.BaseEdge.End, wall.CapEdge.Start, wall.CapEdge.End,
        });
        return SplineSpaceTests.Match([
            .. CageValues(FormCageConverter.ToKernel(extrusion.Cage)), extrusion.CapControls.Count, extrusion.Walls.Length,
            .. caps, .. walls,
        ], expected, name);
    }

    private static double[] CageValues(FormControlCage3d cage) =>
    [
        cage.Controls.Length, cage.Faces.Length, .. PointValues(cage.Controls),
        .. cage.Faces.ToArray().SelectMany(face => new double[] { face.A, face.B, face.C, face.D }),
    ];

    private static double[] PointValues(ReadOnlySpan<Point3d> points) =>
        points.ToArray().SelectMany(point => new[] { point.X, point.Y, point.Z }).ToArray();

    internal static (int Edges, int Boundary, bool Balanced) InspectEdges(FormControlCage3d cage)
    {
        var edges = new Dictionary<(int, int), (int Count, int Sum)>();
        foreach (var face in cage.Faces)
            for (var i = 0; i < 4; i++)
            {
                var (a, b) = (face[i], face[(i + 1) % 4]);
                var key = (Math.Min(a, b), Math.Max(a, b));
                var incidence = edges.GetValueOrDefault(key);
                edges[key] = (incidence.Count + 1, incidence.Sum + Math.Sign(b - a));
            }
        return (edges.Count, edges.Values.Count(entry => entry.Count == 1),
            edges.Values.All(entry => entry.Count == 1 || (entry.Count == 2 && entry.Sum == 0)));
    }

    private static double Refusal(bool condition) => condition ? 1 : 0;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("form_control_cages", "TEDTOOLKIT_FORM_CONTROL_CAGES_REFERENCE");
}
