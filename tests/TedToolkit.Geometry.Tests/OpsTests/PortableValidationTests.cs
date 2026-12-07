using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class PortableValidationTests
{
    /// <summary>Compares the operation's validity decision and reports defects through the managed check phases.</summary>
    [Test]
    [Arguments("box")]
    [Arguments("cylinder")]
    [Arguments("vertex-gap")]
    [Arguments("unowned-vertex")]
    public async Task Should_match_native_body_checks(string scenario)
    {
        var native = (await ReadReference())[scenario];
        var record = MakeRecord(scenario == "cylinder");
        if (scenario == "vertex-gap")
        {
            var vertex = record.Vertices[0];
            record = record with { Vertices = record.Vertices.SetItem(0, vertex with { Point = vertex.Point with { X = vertex.Point.X + .5 } }) };
        }
        if (scenario == "unowned-vertex")
            record = record with { Vertices = record.Vertices.Add(new(new(5, 5, 5), null)) };

        foreach (var level in Enum.GetValues<BrepValidationLevel>())
        {
            var index = 2 * (int)level;
            var report = BrepOperations.Check(record, level);
            await Assert.That(report.IsValid).IsEqualTo(native[index] != 0).Because($"{scenario}, {level}");
            if (scenario == "vertex-gap")
            {
                await Assert.That(report.GeometryChecked).IsTrue();
                await Assert.That(report.Findings.Any(finding => finding.Kind == BrepValidationKind.ToleranceGap)).IsTrue();
            }
            else
                await Assert.That(report.GeometryChecked).IsEqualTo(native[index + 1] != 0).Because($"{scenario}, {level}");
            if (scenario == "unowned-vertex")
                await Assert.That(report.TopologyIssues.Any(issue => issue.Entity == BrepTopologyEntity.Vertex)).IsTrue();
        }
    }

    /// <summary>Compares complete-record preflight, including invalid definitions that pass structure.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    [Arguments(7)]
    [Arguments(8)]
    public async Task Should_match_native_preflight_before_topology_conversion(int scenario)
    {
        var native = (await ReadReference())["record-preflight"];
        var record = MakeRecord(scenario >= 4);
        var cylinder = Array.FindIndex(record.Faces.ToArray(), face => face.SurfaceLabel is CylinderSurfaceRecord);
        switch (scenario)
        {
            case 1:
                record = record with { Shells = [] };
                break;
            case 2 or 3:
                var face = record.Faces[0];
                PlanarSurfaceRecord collapsed = scenario == 2
                    ? new PlaneSurfaceRecord(default, new(1, 0, 0), new(2, 0, 0))
                    : new PlaneThroughPointsRecord(default, new(1, 0, 0), new(2, 0, 0));
                record = record with
                {
                    Faces = record.Faces.SetItem(0, FaceRecord.FromPlane(collapsed, face.ModeledDomain ?? new(0, 0, 1, 1), face.Loops)),
                };
                break;
            case 4:
                var wall = record.Faces[cylinder];
                var label = (CylinderSurfaceRecord)wall.SurfaceLabel!;
                record = record with
                {
                    Faces = record.Faces.SetItem(cylinder, wall with { SurfaceLabel = label with { Frame = label.Frame with { XAxis = new(2, 0, 0) } } }),
                };
                break;
            case 5:
                var index = Array.FindIndex(record.Edges.ToArray(), edge => edge.Curve is SplineCurveRecord { Degree: 2 });
                var edge = record.Edges[index];
                var circle = new CircleRecord(default, new(1, 0, 0), new(1, 0, 0), 2);
                record = record with { Edges = record.Edges.SetItem(index, edge with { CurveLabel = circle }) };
                break;
            case 6 or 7 or 8:
                var revolution = new PlacedRevolutionSurfaceRecord(new SegmentRecord(new(2, 0, 0), new(2, 0, 3)), default,
                    new(0, 0, scenario == 7 ? 2 : 1),
                    [1, 0, 0, 0, 0, scenario == 8 ? 0 : 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1], false);
                record = record with { Faces = record.Faces.SetItem(cylinder, record.Faces[cylinder] with { SurfaceLabel = revolution }) };
                break;
        }

        var expectedStructure = native[3 * scenario] != 0;
        var expectedGeometry = native[3 * scenario + 1] != 0;
        await Assert.That(native[3 * scenario + 2] != 0).IsEqualTo(expectedGeometry);
        var structure = ReadFailure(() => record.ValidateTopology(requireMatchingTrimParameters: true));
        var validation = ReadFailure(() => BrepConverter.ValidateRecord(record));
        await Assert.That(structure is null).IsEqualTo(expectedStructure).Because(structure ?? string.Empty);
        await Assert.That(validation is null).IsEqualTo(expectedGeometry).Because(validation ?? string.Empty);
    }

    private static BrepRecord MakeRecord(bool cylinder) => BrepConverter.ToRecord(cylinder
        ? BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3)
        : BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4));

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("portable_validation", "TEDTOOLKIT_PORTABLE_VALIDATION_REFERENCE");

    private static string? ReadFailure(Action check)
    {
        try
        {
            check();
            return null;
        }
        catch (ArgumentException error)
        {
            return error.Message;
        }
    }
}
