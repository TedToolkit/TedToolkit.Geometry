using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class RecordAgreementTests
{
    /// <summary>Replays SolidCore's record agreement checks through the portable C# API.</summary>
    [Test]
    [Arguments("box")]
    [Arguments("cylinder")]
    [Arguments("edge-start")]
    [Arguments("edge-end")]
    [Arguments("vertex-limit")]
    [Arguments("trim-start")]
    [Arguments("trim-middle")]
    [Arguments("trim-end")]
    [Arguments("clockwise")]
    [Arguments("two-outers")]
    [Arguments("point-loop")]
    [Arguments("period-jump")]
    [Arguments("empty")]
    public async Task Should_match_the_first_native_record_geometry_mismatch(string scenario)
    {
        var native = (await SolidCoreReference.ReadObservations("record_agreement", "TEDTOOLKIT_RECORD_AGREEMENT_REFERENCE"))[scenario];
        var record = WithDefect(CreateRecord(scenario is "cylinder" or "period-jump"), scenario);
        var mismatch = BrepConverter.CheckRecordGeometry(record);
        await Assert.That((int?)mismatch?.Issue ?? 0).IsEqualTo((int)native[0]).Because(mismatch?.ToString() ?? "No mismatch.");
        if (mismatch is not { } actual)
            return;

        if (native[1] >= 0)
            await Assert.That(actual.EdgeIndex).IsEqualTo((int)native[1]);
        if (scenario == "period-jump")
        {
            await Assert.That(record.Faces[actual.FaceIndex!.Value].SurfaceLabel is CylinderSurfaceRecord).IsTrue();
            await Assert.That(actual.Axis).IsEqualTo(SurfaceParameterAxis.U);
            await Assert.That(actual.Measured!.Value / (2 * actual.Limit!.Value)).IsEqualTo(native[5]).Within(1e-10);
        }
        else
            await Assert.That(actual.FaceIndex ?? -1).IsEqualTo((int)native[2]);
        await Assert.That(actual.LoopIndex ?? -1).IsEqualTo((int)native[3]);
        await Assert.That(actual.TrimIndex ?? -1).IsEqualTo((int)native[4]);
        if (scenario is "edge-start" or "edge-end" or "trim-start" or "trim-middle" or "trim-end" or "empty")
            await Assert.That(actual.Measured!.Value).IsEqualTo(native[5]).Within(1e-10);
    }

    /// <summary>Uses normalized correspondence for managed trims with independent parameter intervals.</summary>
    [Test]
    public async Task Should_check_a_legacy_normalized_cylinder_trim()
    {
        var record = CreateRecord(cylinder: true);
        var wall = record.Faces.Single(face => face.SurfaceLabel is CylinderSurfaceRecord);
        var loop = record.Loops[wall.Loops[0]];
        var trim = loop.Trims[0];
        var spline = (SplineCurveRecord)trim.ParameterCurve;
        var changed = trim with { ParameterCurve = new SegmentRecord(spline.Controls[0], spline.Controls[^1]) };
        record = record with { Loops = record.Loops.SetItem(wall.Loops[0], loop with { Trims = loop.Trims.SetItem(0, changed) }) };

        await Assert.That(BrepConverter.CheckRecordGeometry(record)).IsNull();
    }

    /// <summary>Accepts the periodic join of a managed cone at either collapsed boundary.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_allow_a_collapsed_trim_at_a_cone_apex(bool apexAtBase)
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateCone(Frame3d.Identity, apexAtBase ? 0 : 2, apexAtBase ? 2 : 0, 3));
        record = record with
        {
            Edges = [.. record.Edges.Select(edge => edge with { Tolerance = 1e-8 })],
            Vertices = [.. record.Vertices.Select(vertex => vertex with { Tolerance = 1e-8 })],
        };
        await Assert.That(record.Loops.SelectMany(loop => loop.Trims).Any(trim => trim.SingularVertex.HasValue)).IsTrue();
        await Assert.That(BrepConverter.CheckRecordGeometry(record)).IsNull();
    }

    private static BrepRecord CreateRecord(bool cylinder)
    {
        var record = BrepConverter.ToRecord(cylinder ? BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 3) :
            BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4));
        return record with { Edges = [.. record.Edges.Select(edge => edge with { Tolerance = 1e-8 })] };
    }

    private static BrepRecord WithDefect(BrepRecord record, string scenario)
    {
        var face = record.Faces[0];
        var loopIndex = face.Loops[0];
        var loop = record.Loops[loopIndex];
        switch (scenario)
        {
            case "edge-start" or "edge-end" or "vertex-limit":
                var edge = record.Edges[0];
                var index = (scenario == "edge-end" ? edge.EndVertex : edge.StartVertex)!.Value;
                var vertex = record.Vertices[index];
                return record with { Vertices = record.Vertices.SetItem(index, vertex with
                {
                    Point = vertex.Point with { X = vertex.Point.X + .25 },
                    Tolerance = scenario == "vertex-limit" ? .25 : vertex.Tolerance,
                }) };
            case "trim-start" or "trim-middle" or "trim-end":
                var line = (SegmentRecord)loop.Trims[0].ParameterCurve;
                var a = line.Start;
                var b = line.End;
                var m = new Coordinate3(double.Lerp(a.X, b.X, .5), double.Lerp(a.Y, b.Y, .5), 0);
                if (scenario == "trim-start")
                    a = a with { Y = a.Y + .25 };
                else if (scenario == "trim-middle")
                    m = m with { Y = m.Y + .5 };
                else
                {
                    b = b with { Y = b.Y + .25 };
                    m = m with { Y = m.Y - .125 };
                }
                var moved = loop.Trims[0] with { ParameterCurve = new SplineCurveRecord(2, [a, m, b], [0, 0, 0, 1, 1, 1], []) };
                return record with { Loops = record.Loops.SetItem(loopIndex, loop with { Trims = loop.Trims.SetItem(0, moved) }) };
            case "clockwise":
                return record with { Loops = record.Loops.SetItem(loopIndex,
                    new([.. loop.Trims.Reverse().Select(trim => trim with { IsReversed = !trim.IsReversed })])) };
            case "two-outers":
                return record with { Loops = record.Loops.Add(loop), Faces = record.Faces.SetItem(0, face with { Loops = face.Loops.Add(record.Loops.Length) }) };
            case "point-loop":
                return record with
                {
                    Vertices = record.Vertices.Add(new(new(7, 7, 7), null) { Tolerance = 1e-6 }),
                    Loops = record.Loops.Add(LoopRecord.FromVertex(record.Vertices.Length)),
                    Faces = record.Faces.SetItem(0, face with { Loops = face.Loops.Add(record.Loops.Length) }),
                };
            case "period-jump":
                var wall = record.Faces.Single(candidate => candidate.SurfaceLabel is CylinderSurfaceRecord);
                var form = wall.Surface!;
                var period = form.KnotsU[^1] - form.KnotsU[0];
                var wallIndex = wall.Loops[0];
                var wallLoop = record.Loops[wallIndex];
                var outer = wallLoop.Trims[0];
                var spline = (SplineCurveRecord)outer.ParameterCurve;
                var shifted = spline with { Controls = [.. spline.Controls.Select(point => point with { X = point.X + period })] };
                return record with { Loops = record.Loops.SetItem(wallIndex, wallLoop with
                {
                    Trims = wallLoop.Trims.SetItem(0, outer with { ParameterCurve = shifted }),
                }) };
            case "empty":
                var use = loop.Trims[0];
                return record with { Loops = record.Loops.SetItem(loopIndex, new([use, use with { IsReversed = !use.IsReversed }])) };
            default:
                return record;
        }
    }
}
