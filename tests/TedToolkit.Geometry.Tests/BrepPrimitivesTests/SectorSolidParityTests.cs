using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class SectorSolidParityTests
{
    private static Frame3d Placement => Frame3d.Identity.Translate(new(1, -2, .5));
    private static Vector2d LowerTilt => new(12, 10);
    private static Vector2d UpperTilt => new(16, -7);

    /// <summary>Compares sector topology, measures, trim lifts, and tessellation after a portable round trip.</summary>
    [Test]
    [Arguments("sphere")]
    [Arguments("quadrant-sphere")]
    [Arguments("cylinder")]
    [Arguments("cone")]
    [Arguments("top-apex")]
    [Arguments("base-apex")]
    [Arguments("torus")]
    [Arguments("horn")]
    [Arguments("full-cone")]
    [Arguments("near-full-cone")]
    [Arguments("hollow-quadrant")]
    [Arguments("hollow-reflex")]
    [Arguments("elliptic")]
    [Arguments("elliptic-open")]
    [Arguments("elliptic-apex")]
    public async Task Should_match_the_pinned_primitive_after_record_round_trip(string key)
    {
        var record = key switch
        {
            "sphere" => BrepOperations.CreateSphere(Placement, 4, -30, 120),
            "quadrant-sphere" => BrepOperations.CreateSphere(Placement, 5, 0, 90),
            "cylinder" => BrepOperations.CreateCylinder(Placement, 2.75, 4.5, -80, 155),
            "cone" => BrepOperations.CreateCone(Placement, 2.5, 1.2, 5, 15, 145),
            "top-apex" => BrepOperations.CreateCone(Placement, 3, 0, 5, 20, 150),
            "base-apex" => BrepOperations.CreateCone(Placement, 0, 3, 5, 20, 150),
            "torus" => BrepOperations.CreateTorus(Placement, 4, 1.5, 300, 430),
            "horn" => BrepOperations.CreateTorus(Placement, 3, 3, 20, 150),
            "full-cone" => BrepOperations.CreateCone(Placement, 3, 2, 5, 45, 405),
            "near-full-cone" => BrepOperations.CreateCone(Placement, 3, 2, 5, 45, 404.999995),
            "hollow-quadrant" => BrepOperations.CreateCylindricalBox(Placement, 4, 1, 2, 0, 90),
            "hollow-reflex" => BrepOperations.CreateCylindricalBox(Placement, 6, 2, 3, -50, 230),
            "elliptic" => BrepOperations.CreateConeWithEllipticEnds(Frame3d.Identity, 3, 2, 6, LowerTilt, UpperTilt),
            "elliptic-open" => BrepOperations.CreateConeWithEllipticEnds(Frame3d.Identity, 3, 3, 6, LowerTilt, UpperTilt, false),
            "elliptic-apex" => BrepOperations.CreateConeWithEllipticEnds(Frame3d.Identity, 3, 0, 6, LowerTilt, UpperTilt, false),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var native = (await Reference())[key];
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var restored = JsonSerializer.Deserialize<BrepRecord>(json)!;
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(native[3] == 1);
        var measures = BrepOperations.Measure(restored, 1e-7);
        await Assert.That(measures.SolidCount).IsEqualTo((int)native[3]);
        await Assert.That(measures.SurfaceArea).IsEqualTo(native[4]).Within(2e-4);
        await Assert.That(measures.Volume).IsEqualTo(native[5]).Within(2e-4);
        await CheckLifts(body);

        var mesh = BrepTessellator.TessellateAll(restored, new BrepTessellationOptions(.015, maximumEdgeLength: .35)
        {
            RefineSurfaceInterior = true,
        });
        await Assert.That(mesh.GetFacesWithTriangles(body.Faces.Length).All(covered => covered)).IsTrue();
        if (key != "horn" && body.IsManifoldSolid)
        {
            var observation = HollowCylinderTests.MeasureMesh(mesh);
            await Assert.That(observation.OpenEdges).IsEqualTo(0);
            await Assert.That(observation.InvalidEdges).IsEqualTo(0);
            await Assert.That(Math.Abs(observation.Volume)).IsEqualTo(native[5]).Within(.025 * native[5]);
        }
    }

    /// <summary>Checks the refusal cases and the managed analytic route for a full hollow cylinder.</summary>
    [Test]
    public async Task Should_preserve_typed_refusals_and_the_analytic_hollow_cylinder()
    {
        var flags = (await Reference())["refusals"];
        await Assert.That(flags.SequenceEqual([1d, 1, 1, 1, 1, 1, 1])).IsTrue();
        await Assert.That(() => BrepOperations.CreateSphere(Placement, -4, 15, 105)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.CreateCone(Placement, 1, 1, 0, 0, 90)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.CreateTorus(Placement, 2, 3, 20, 150)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.CreateConeWithEllipticEnds(Placement, 3, 0, 6, LowerTilt, UpperTilt))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.CreateCylindricalBox(Placement, 4, 2, 1, 0, 90)).Throws<ArgumentOutOfRangeException>();
        foreach (var end in new[] { 360d, 360.00001 })
        {
            var record = BrepOperations.CreateCylindricalBox(Placement, 4, 1, 2, 0, end);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var measures = BrepOperations.Measure(record);
            await Assert.That(measures.SolidCount).IsEqualTo(1);
            await Assert.That(measures.SurfaceArea).IsEqualTo(30 * Math.PI).Within(2e-5);
            await Assert.That(measures.Volume).IsEqualTo(12 * Math.PI).Within(2e-5);
        }
    }

    private static async Task CheckLifts(Brep body)
    {
        foreach (var face in body.Faces.ToArray())
            foreach (var loop in face.Loops.ToArray())
            {
                var boundary = body.GetLoop(loop);
                for (var i = 0; i < boundary.TrimCount; i++)
                {
                    var trim = boundary.GetTrim(i);
                    var domain = new ParameterInterval(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd);
                    for (var station = 0; station <= 8; station++)
                    {
                        var t = domain.Evaluate(station / 8d);
                        var uv = trim.ParameterCurve.Evaluate(t);
                        var point = trim.Edge is { } edge ? body.GetEdge(edge).Curve.Evaluate(t)
                            : body.GetVertex(trim.SingularVertex!.Value).Point;
                        await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThan(2e-8);
                    }
                }
            }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("sector_solids", "TEDTOOLKIT_SECTOR_SOLIDS_REFERENCE");
}
