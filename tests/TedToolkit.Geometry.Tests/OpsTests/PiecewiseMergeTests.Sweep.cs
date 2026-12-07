using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed partial class PiecewiseMergeTests
{
    [Test]
    [Arguments("whole-box")]
    [Arguments("whole-sheet")]
    [Arguments("whole-wire")]
    [Arguments("whole-point")]
    [Arguments("whole-cylinder-axis")]
    [Arguments("whole-cylinder-side")]
    [Arguments("whole-sphere-axis")]
    [Arguments("selected-edge")]
    [Arguments("selected-point")]
    [Arguments("selected-sheet")]
    [Arguments("selected-box-face")]
    [Arguments("revolve-edge")]
    [Arguments("revolve-point")]
    [Arguments("revolve-sheet")]
    public async Task Should_match_solidcore_swept_topology_with_piecewise_merge(string name)
    {
        var observations = await SolidCoreReference.ReadObservations("piecewise_merge", "TEDTOOLKIT_PIECEWISE_MERGE_SOLIDCORE_REFERENCE");
        var native = observations[$"piecewise-sweep-{name}"];
        var (source, selection) = SweepOperands(name);
        var direction = name.EndsWith("-side", StringComparison.Ordinal) ? new Vector3d(1, 0, 0) : new(0, 0, 1);
        if (selection is null)
        {
            var success = source.TrySweepBody(direction.Scale(4), merge: true, out var body);
            await Assert.That(success).IsEqualTo(native[0] >= 0);
            if (success)
                await Compare(BrepConverter.ToRecordWithRadialUses(body!), native, curved: name == "whole-sphere-axis");
            return;
        }

        var result = name.StartsWith("revolve-", StringComparison.Ordinal)
            ? BrepPrimitives.CreateNonManifoldRotationalSweep(source, selection, default, new(0, 1, 0), 60, BrepSweepJoin.Piecewise)
            : BrepPrimitives.CreateNonManifoldLinearSweep(source, selection, direction, 4, BrepSweepJoin.Piecewise);
        await Compare(BrepConverter.ToRecordWithRadialUses(result), native, curved: name.StartsWith("revolve-", StringComparison.Ordinal));
    }

    private static (Brep Source, BrepSweepSelection? Selection) SweepOperands(string name)
    {
        if (name == "whole-sphere-axis")
            return (BrepPrimitives.CreateSphere(Frame3d.Identity, 1.5), null);
        if (name.StartsWith("whole-cylinder-", StringComparison.Ordinal))
            return (BrepPrimitives.CreateCylinder(Frame3d.Identity, 1.5, 3), null);
        if (name == "whole-point")
            return (new([new(default)], [], [], [], [new(new(0), [], [], new(0))], [new(true, [new(0)])]), null);
        var end = new Point3d(3, 0, 0);
        if (name == "whole-wire")
            return (new([new(default), new(end)], [new(new LineSegment3d(default, end), new(0, 1), new(0), new(1))],
                [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]), null);
        if (name is "whole-box" or "selected-box-face")
        {
            var box = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 4, 2);
            if (name == "whole-box")
                return (box, null);
            var top = Enumerable.Range(0, box.Faces.Length).Select(i => new BrepFaceId(i))
                .Single(id => box.TryGetFaceInteriorPoint(id, out var point) && Math.Abs(point.Point.Z - 2) < 1e-8);
            return (box, new(box, faces: [top]));
        }

        var sheet = Sheet(default, new(3, 0, 0), new(0, 4, 0));
        if (name is "selected-point" or "revolve-point")
        {
            var vertex = Enumerable.Range(0, sheet.Vertices.Length).Select(i => new BrepVertexId(i))
                .Single(id => sheet.GetVertex(id).Point == end);
            return (sheet, new(sheet, vertices: [vertex]));
        }
        if (name is "selected-edge" or "revolve-edge")
        {
            var edge = Enumerable.Range(0, sheet.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
            {
                var e = sheet.GetEdge(id);
                return sheet.GetVertex(e.StartVertex!.Value).Point.Y == 0 && sheet.GetVertex(e.EndVertex!.Value).Point.Y == 0;
            });
            return (sheet, new(sheet, edges: [edge]));
        }
        return (sheet, name == "whole-sheet" ? null : new(sheet, faces: [new(0)]));
    }
}
