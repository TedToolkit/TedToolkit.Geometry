using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class RoundedBoxTests
{
    [Test]
    [Arguments("regular", 6d, 8d, 10d, 1.25)]
    [Arguments("shallow", 11d, 7d, 3d, .875)]
    public async Task Should_build_one_watertight_material_region_with_all_twelve_edges_rounded(
        string key, double length, double width, double height, double radius)
    {
        var reference = await SolidCoreReference.ReadObservations("rounded_boxes", "TEDTOOLKIT_ROUNDED_BOXES_SOLIDCORE_REFERENCE");
        var nativeOrigin = key == "regular" ? default : new Point3d(-13, 4, 8);
        var frame = Frame3d.Identity;
        if (key == "shallow")
            await Assert.That(Frame3d.TryCreate(nativeOrigin, new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var source = BrepPrimitives.CreateRoundedBox(frame, length, width, height, radius);
        var record = BrepConverter.ToRecord(source);
        var serialized = JsonSerializer.Serialize(record);
        var restored = JsonSerializer.Deserialize<BrepRecord>(serialized)!;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        var validation = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(" | ", validation.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(serialized);

        var native = reference[key];
        int[] counts = [body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Regions.Length];
        await Assert.That(native[..4].SequenceEqual(counts.Select(count => (double)count))).IsTrue();
        await Assert.That(counts.AsSpan().SequenceEqual([24, 48, 26, 2])).IsTrue();
        var faces = body.Faces.ToArray();
        await Assert.That(faces.Count(face => face.SurfaceLabel is null)).IsEqualTo((int)native[4]);
        await Assert.That(faces.Count(face => face.SurfaceLabel is CylinderFaceLabel c && c.Radius == radius)).IsEqualTo((int)native[5]);
        await Assert.That(faces.Count(face => face.SurfaceLabel is BallPatchLabel b && b.Radius == radius)).IsEqualTo((int)native[6]);
        await Assert.That(restored.Loops.Sum(loop => loop.Trims.Count(trim => trim.SingularVertex.HasValue))).IsEqualTo(8);
        await CheckSharedEdges(body);

        var a = length - 2 * radius;
        var b = width - 2 * radius;
        var c = height - 2 * radius;
        var planeArea = 2 * (a * b + b * c + c * a);
        var area = planeArea + Math.Tau * radius * (a + b + c) + 4 * Math.PI * radius * radius;
        var volume = a * b * c + planeArea * radius + Math.PI * radius * radius * (a + b + c) + 4d / 3 * Math.PI * Math.Pow(radius, 3);
        var measured = BrepOperations.Measure(restored, 1e-8);
        await Near(measured.SurfaceArea, area, 1e-7);
        await Near(measured.Volume, volume, 1e-7);
        await Near(measured.SurfaceArea, native[7], 1e-7);
        await Near(measured.Volume, native[8], 1e-7);

        var points = reference[$"{key}-samples"];
        await Assert.That(points.Length).IsEqualTo(3 * faces.Length);
        for (var i = 0; i < points.Length; i += 3)
        {
            var local = new Point3d(points[i] - nativeOrigin.X, points[i + 1] - nativeOrigin.Y, points[i + 2] - nativeOrigin.Z);
            var witness = body.ClosestPointTo(frame.ToWorld(local), 1e-7);
            await Assert.That(witness.HasValue).IsTrue();
            await Near(witness!.Value.Distance, 0, 1e-7);
        }

        var mesh = BrepTessellator.Tessellate(restored, new BrepTessellationOptions(.005) { RefineSurfaceInterior = true });
        var meshed = HollowCylinderTests.MeasureMesh(mesh);
        var nativeMesh = reference[$"{key}-mesh"];
        await Assert.That((meshed.OpenEdges, meshed.InvalidEdges, meshed.Euler)).IsEqualTo((0, 0, 2));
        await Assert.That(nativeMesh[2..5].SequenceEqual([meshed.OpenEdges, meshed.InvalidEdges, meshed.Euler])).IsTrue();
        await Assert.That(mesh.Triangles.Select(triangle => triangle.Face).Distinct().Count()).IsEqualTo(26);
        await Near(meshed.Area, nativeMesh[5], .003);
        await Near(meshed.Volume, nativeMesh[6], .003);

        var file = new StepPart21Writer();
        var items = new StepGeometryWriter(file).AddBrep(restored);
        var step = StepPart21.Parse(file.WriteFile("rounded-box.stp", "AUTOMOTIVE_DESIGN"));
        var imported = new StepGeometryReader(step).ReadSolid(items.Solids.Single());
        imported.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(imported, validateTopology: true).IsManifoldSolid).IsTrue();
        var exchanged = BrepOperations.Measure(imported, 1e-8);
        await Near(exchanged.SurfaceArea, area, 1e-7);
        await Near(exchanged.Volume, volume, 1e-7);
    }

    [Test]
    [Arguments(0d)]
    [Arguments(1.5)]
    [Arguments(2d)]
    [Arguments(double.NaN)]
    public async Task Should_refuse_a_radius_that_does_not_leave_three_positive_spans(double radius)
    {
        await Assert.That(() => BrepPrimitives.CreateRoundedBox(Frame3d.Identity, 11, 7, 3, radius))
            .Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_refuse_placement_that_collapses_the_rounded_contacts()
    {
        var frame = Frame3d.Identity.Translate(new(1e20, 1e20, 1e20));
        await Assert.That(() => BrepPrimitives.CreateRoundedBox(frame, 30, 20, 10, 3)).Throws<ArithmeticException>();
    }

    private static async Task CheckSharedEdges(Brep body)
    {
        var facesByEdge = new List<(BrepFace Face, BrepEdgeUse Use)>[body.Edges.Length];
        for (var i = 0; i < facesByEdge.Length; i++)
            facesByEdge[i] = [];
        foreach (var face in body.Faces.ToArray())
        foreach (var use in body.Loops[face.Loops[0].Index].Edges.ToArray())
            facesByEdge[use.Edge.Index].Add((face, use));

        foreach (var occurrences in facesByEdge)
        {
            await Assert.That(occurrences.Count).IsEqualTo(2);
            var (first, second) = (occurrences[0], occurrences[1]);
            await Assert.That(first.Use.IsReversed).IsNotEqualTo(second.Use.IsReversed);
            var edge = body.Edges[first.Use.Edge.Index];
            foreach (var fraction in new[] { .19, .5, .78 })
            {
                var point = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
                var (a, u0, v0) = Lift(first, fraction);
                var (b, u1, v1) = Lift(second, fraction);
                await Near(a.OffsetFrom(point).Length, 0, 1e-9);
                await Near(b.OffsetFrom(point).Length, 0, 1e-9);
                await Assert.That(u0.Cross(v0).TryNormalizeDirection(out var n0)).IsTrue();
                await Assert.That(u1.Cross(v1).TryNormalizeDirection(out var n1)).IsTrue();
                await Near(n0.Subtract(n1).Length, 0, 1e-9);
            }
        }

        static (Point3d Point, Vector3d Du, Vector3d Dv) Lift((BrepFace Face, BrepEdgeUse Use) item, double fraction)
        {
            var uv = item.Use.ParameterCurve.Evaluate(fraction);
            return item.Face.Surface.EvaluateWithDerivatives(uv.X, uv.Y);
        }
    }

    private static async Task Near(double actual, double expected, double relativeTolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(relativeTolerance * Math.Max(1, Math.Abs(expected)));
}
