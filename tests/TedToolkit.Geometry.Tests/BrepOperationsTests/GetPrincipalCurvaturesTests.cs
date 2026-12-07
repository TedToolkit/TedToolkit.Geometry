using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class GetPrincipalCurvaturesTests
{
    /// <summary>Checks selection of the cylinder wall, top, and bottom, while preserving the query input order.</summary>
    [Test]
    public async Task Should_match_native_nearest_face_selection()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 10));
        var result = BrepOperations.GetPrincipalCurvatures(record, [new(5, 2, 6), new(.25, .5, 12), new(.25, .5, -2)]);
        var reference = await CurvatureSampleReference.Read();
        await Assert.That(result.Length).IsEqualTo(3);
        string[] names = ["wall", "top", "bottom"];
        for (var i = 0; i < result.Length; i++)
        {
            await Assert.That(result[i]).IsNotNull();
            await FacePointGeometryReference.CheckCurvatures(result[i]!.Value, reference[$"ops-principal-{names[i]}"]);
        }
        await Assert.That(result[1]!.Value.Point.Z).IsEqualTo(10d).Within(1e-12);
        await Assert.That(result[2]!.Value.Point.Z).IsEqualTo(0d).Within(1e-12);
    }

    /// <summary>Checks curvature evaluated at a nearest trim witness when the untrimmed point foot is outside the face.</summary>
    [Test]
    public async Task Should_match_the_trimmed_saddle_witness()
    {
        var record = FacePointGeometryReference.TrimmedSaddleRecord();
        var result = BrepOperations.GetPrincipalCurvatures(record, [new(.8, .1, .1)]).Single();
        await Assert.That(result).IsNotNull();
        await FacePointGeometryReference.CheckCurvatures(result!.Value,
            (await CurvatureSampleReference.Read())["ops-principal-trimmed-saddle"]);
        await Assert.That(result.Value.SurfaceParameters.X).IsEqualTo(FacePointGeometryReference.TrimDomain.Max.X).Within(1e-7);
    }

    /// <summary>Checks empty input and rejects nonfinite or out-of-range coordinates as the native operation does.</summary>
    [Test]
    public async Task Should_validate_point_batches()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 10));
        await Assert.That((await CurvatureSampleReference.Read())["ops-principal-status"].All(status => status == 1)).IsTrue();
        await Assert.That(BrepOperations.GetPrincipalCurvatures(record, []).Length).IsEqualTo(0);
        Action nonfinite = () => BrepOperations.GetPrincipalCurvatures(record, [new(double.NaN, 0, 0)]);
        Action tooFar = () => BrepOperations.GetPrincipalCurvatures(record, [new(1e9 + 1, 0, 0)]);
        await Assert.That(nonfinite).Throws<ArgumentOutOfRangeException>();
        await Assert.That(tooFar).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Checks input ordering and one absent face result per point for a managed wire body.</summary>
    [Test]
    public async Task Should_return_absent_curvatures_for_a_wire_body()
    {
        var wire = PortableCurvatureGeometry.Edges();
        Coordinate3[] points = [default, new(1, 0, 0)];
        var result = BrepOperations.GetPrincipalCurvatures(wire, points);
        await Assert.That(result.Length).IsEqualTo(points.Length);
        await Assert.That(result.All(curvature => curvature is null)).IsTrue();
    }
}
