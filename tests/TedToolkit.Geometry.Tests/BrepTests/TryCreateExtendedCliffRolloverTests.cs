using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class TryCreateExtendedCliffRolloverTests
{
    private const double Tolerance = 1e-6;

    /// <summary>Compares sections, original rails, and assembled side areas with the pinned rollover stages.</summary>
    [Test]
    [Arguments("open-forward", false, false, false, .5)]
    [Arguments("open-reverse", false, true, false, .5)]
    [Arguments("closed-plane", true, false, false, .5)]
    [Arguments("closed-reverse", true, true, false, .5)]
    [Arguments("closed-quadratic", true, false, true, .5)]
    [Arguments("short-extension", true, false, false, .125)]
    public async Task Should_assemble_the_same_side_boundaries_as_the_pinned_rollover(
        string key, bool closed, bool reverse, bool curved, double distance)
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var y = reverse ? 2d : 0d;
        var first = CliffRolloverRailTests.FindTopUse(source, y);
        var blend = MakeBlend(curved);
        var ends = closed ? null : new CliffRolloverOpenEnds(TerminateAt(y), TerminateAt(2 - y));
        var native = (await SolidCoreReference.ReadObservations("extended_cliff_rollover", "TEDTOOLKIT_EXTENDED_CLIFF_ROLLOVER_REFERENCE"))[key];

        var built = source.TryCreateExtendedCliffRollover(blend, first, closed ? 4 : 3, distance,
            out var rollover, ends, reverse, Tolerance);

        await Assert.That(built).IsEqualTo(native[0] == 1).Because(key);
        if (!built)
        {
            await Assert.That(rollover).IsNull();
            return;
        }

        var result = rollover!;
        var record = BrepConverter.ToRecordWithRadialUses(result.Patches);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var patches = BrepConverter.ToKernel(record, validateTopology: true);
        var count = (int)native[1];
        await Assert.That(patches.Faces.Length).IsEqualTo(count + (closed ? 1 : 0));
        await Assert.That(patches.Shells.Length).IsEqualTo(1);
        await Assert.That(patches.Vertices.Length).IsEqualTo(8);
        await Assert.That(patches.Edges.Length).IsEqualTo(closed ? 12 : 10);
        await Assert.That(patches.CheckTopology()).IsEmpty();
        await Assert.That(result.Segments.Length).IsEqualTo(count);

        var index = 3;
        for (var i = 0; i < (int)native[2]; i++)
        {
            var id = FindEdge(patches, ReadPoint(native, index), ReadPoint(native, index + 12));
            var incidence = patches.GetRadialEdgeUses(id).Length;
            var boundary = !closed && (i == 0 || i == (int)native[2] - 1);
            await Assert.That(incidence).IsEqualTo(boundary ? 1 : 2);
            await AssertEdgeSamples(patches.GetEdge(id), native, index);
            index += 15;
        }
        for (var i = 0; i < count; i++)
        {
            var segment = result.Segments[i].Section;
            var railStart = ReadPoint(native, index);
            var railEnd = ReadPoint(native, index + 12);
            await AssertNear(segment.Curve.Evaluate(segment.Curve.DomainStart), railStart);
            await AssertNear(segment.Curve.Evaluate(segment.Curve.DomainEnd), railEnd);
            await AssertEdgeSamples(new(segment.Curve, new(segment.Curve.DomainStart, segment.Curve.DomainEnd), null, null), native, index);
            var upper = FindEdge(patches, railStart, railEnd);
            await Assert.That(patches.GetRadialEdgeUses(upper).Length).IsEqualTo(closed ? 2 : 1);
            index += 15;

            var original = FindEdge(patches, ReadPoint(native, index), ReadPoint(native, index + 12));
            var sideUse = patches.GetRadialEdgeUses(original).ToArray().Single();
            await AssertEdgeSamples(patches.GetEdge(original), native, index);
            index += 15;
            await Assert.That(patches.GetFaceEdgeIds(sideUse.Face)).Contains(upper);
            await Assert.That(patches.GetFaceArea(sideUse.Face, 1e-8)).IsEqualTo(native[index++]).Within(3 * Tolerance);
        }
        await Assert.That(index).IsEqualTo(native.Length);
    }

    /// <summary>Verifies that the closed run can replace the guide and retain a watertight solid after Record exchange.</summary>
    [Test]
    [Arguments(false, false, 7.5)]
    [Arguments(true, false, 7.5)]
    [Arguments(false, true, 7.38)]
    public async Task Should_insert_the_closed_run_and_preserve_solid_measurement(bool reverse, bool curved, double volume)
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 2, 1);
        var guide = CliffRolloverRailTests.FindTopUse(source, reverse ? 2 : 0);
        var blend = MakeBlend(curved);

        var inserted = source.TryReplaceGuideFaceWithCliffRollover(blend, guide, .5, out var solid, reverse, Tolerance);

        await Assert.That(inserted).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(solid!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.CheckTopology()).IsEmpty();
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        await Assert.That(BrepOperations.Measure(record, 1e-8).Volume).IsEqualTo(volume).Within(4 * Tolerance);
        await Assert.That(source.GetVolume()).IsEqualTo(6).Within(Tolerance);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
    }

    private static BSplineSurface MakeBlend(bool curved) => curved
        ? new(2, 1, [new(0, 0, 1.12), new(0, 2, 1.12), new(1.5, 0, 1.12),
            new(1.5, 2, 1.12), new(3, 0, 1.45), new(3, 2, 1.45)], [0, 0, 0, 3, 3, 3], [0, 0, 2, 2])
        : new PlanarSurface3d(new(0, 0, 1.25), new(1, 0, 0), new(0, 1, 0)).CreatePatch(new(0, 0, 3, 2));

    private static BSplineCurve TerminateAt(double y) => new LineSegment3d(new(0, y, 1), new(0, y, 1.25)).ToBSplineCurve();

    private static BrepEdgeId FindEdge(Brep body, Point3d start, Point3d end) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            return Near(a, start) && Near(b, end) || Near(a, end) && Near(b, start);
        });

    private static async Task AssertEdgeSamples(BrepEdge edge, double[] native, int index)
    {
        for (var i = 0; i < 5; i++)
        {
            var expected = ReadPoint(native, index + i * 3);
            var drop = edge.Curve.DropPoint(expected, new(CurvePointQuery.Intersect, Tolerance), edge.Interval).Solution;
            await Assert.That(drop).IsNotNull();
            await AssertNear(drop!.Value.Point, expected);
        }
    }

    private static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length <= 2 * Tolerance;
    private static Point3d ReadPoint(double[] values, int i) => new(values[i], values[i + 1], values[i + 2]);

    private static async Task AssertNear(Point3d actual, Point3d expected) =>
        await Assert.That(Near(actual, expected)).IsTrue().Because($"{actual} vs {expected}");
}
