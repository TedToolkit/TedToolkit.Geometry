using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tests.BSplineSurfaceTests;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class FreeformFaceOffsetTests
{
    private const double Tolerance = 1e-5;
    private static readonly BrepFaceId Face = new(0);

    /// <summary>Compares selected spline sheet offsets through the Record and Ops entry points.</summary>
    [Test]
    [Arguments("natural-inward", 2d)]
    [Arguments("natural-outward", -2d)]
    [Arguments("two-spans", 5d)]
    [Arguments("trimmed-hole", -2d)]
    public async Task Should_export_a_certified_freeform_sheet_offset(string scenario, double distance)
    {
        var basis = ReadParabola(scenario == "two-spans");
        var source = scenario == "trimmed-hole"
            ? TrimmedAnalyticOffsetTests.CreateTrimmedSheet(basis, hole: true)
            : BrepPrimitives.CreateSurfaceSheet(basis);
        var result = BrepOperations.OffsetSurfaces(BrepConverter.ToRecord(source), [Face], distance, Tolerance);
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result.Body))!;
        exchanged.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(exchanged);
        var face = body.GetFace(Face);
        var expected = (await ReadReference())[scenario];
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(result.OpenEdges.Length).IsEqualTo((int)expected[2]);
        await Assert.That(result.IsClosed).IsEqualTo(expected[3] != 0);
        await Assert.That(face.Loops.Length).IsEqualTo((int)expected[4]);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(expected[5]).Within(3e-4);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[6]);
        await Assert.That(face.Surface.DegreeU).IsEqualTo(3);
        await Assert.That(face.Surface.DegreeV).IsEqualTo(3);

        var vertices = body.Vertices.ToArray();
        for (var i = 7; i < expected.Length; i += 3)
        {
            var point = new Point3d(expected[i], expected[i + 1], expected[i + 2]);
            await Assert.That(vertices.Min(vertex => vertex.Point.OffsetFrom(point).Length)).IsLessThan(Tolerance);
        }

        var exact = new OffsetSurface3d(basis, distance);
        foreach (var loopId in face.Loops.ToArray())
        foreach (var trim in body.GetLoop(loopId).Edges.ToArray())
        {
            var edge = body.GetEdge(trim.Edge);
            foreach (var fraction in new[] { 0d, .19, .63, 1 })
            {
                var t = edge.Interval.Evaluate(fraction);
                var uv = trim.ParameterCurve.Evaluate(t);
                var placed = edge.Curve.Evaluate(t);
                await Assert.That(placed.OffsetFrom(face.Surface.Evaluate(uv.X, uv.Y)).Length).IsLessThan(Tolerance);
                await Assert.That(placed.OffsetFrom(exact.Evaluate(uv.X, uv.Y)).Length).IsLessThan(Tolerance);
            }
        }
    }

    /// <summary>Checks that the public offset path refuses a fold before replacing the source face.</summary>
    [Test]
    public async Task Should_refuse_a_fold_past_the_apex_radius()
    {
        var source = BrepPrimitives.CreateSurfaceSheet(ReadParabola(false));
        var record = BrepConverter.ToRecord(source);
        await Assert.That((await ReadReference())["fold-refusal"][0]).IsEqualTo(1d);
        await Assert.That(() => BrepOperations.OffsetSurfaces(record, [Face], 11, Tolerance))
            .Throws<InvalidOperationException>();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(source))).IsEqualTo(JsonSerializer.Serialize(record));
    }

    private static BSplineSurface ReadParabola(bool twoSpans) => twoSpans
        ? TryFindOffsetSingularityTests.Extrusion([new(-10, 0), new(-5, 5), new(5, 5), new(10, 0)], [0, 0, 0, .5, 1, 1, 1])
        : TryFindOffsetSingularityTests.Extrusion([new(-10, 0), new(0, 10), new(10, 0)], [0, 0, 0, 1, 1, 1]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("freeform_face_offsets", "TEDTOOLKIT_FREEFORM_FACE_OFFSETS_REFERENCE");
}
