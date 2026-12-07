using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed partial class PiecewiseMergeTests
{
    private static readonly Point3d[] Probes =
        [new(.5, .5, .5), new(3, 3, 3), new(4.5, 2, 2), new(5.5, 2, 2), new(2, 2, 1), new(2, 2, 3), new(-1, -1, -1), new(2, 2, -1)];

    [Test]
    [Arguments("disjoint-sheets", false)]
    [Arguments("disjoint-sheets", true)]
    [Arguments("cross", false)]
    [Arguments("cross", true)]
    [Arguments("tee", false)]
    [Arguments("tee", true)]
    [Arguments("slit", false)]
    [Arguments("slit", true)]
    [Arguments("overlap", false)]
    [Arguments("overlap", true)]
    [Arguments("same", false)]
    [Arguments("same", true)]
    [Arguments("opposed", false)]
    [Arguments("opposed", true)]
    [Arguments("touch", false)]
    [Arguments("touch", true)]
    [Arguments("outside-box", false)]
    [Arguments("outside-box", true)]
    [Arguments("inside-box", false)]
    [Arguments("inside-box", true)]
    [Arguments("through-box", false)]
    [Arguments("through-box", true)]
    [Arguments("boxes-disjoint", false)]
    [Arguments("boxes-disjoint", true)]
    [Arguments("boxes-overlap", false)]
    [Arguments("boxes-overlap", true)]
    [Arguments("boxes-touch", false)]
    [Arguments("boxes-touch", true)]
    [Arguments("multi-cross", false)]
    public async Task Should_match_solidcore_piecewise_merge_and_the_separate_imprint(string name, bool asSheets)
    {
        var (first, second) = Operands(name);
        await CompareNative(name, asSheets, first, second, curved: false);
    }

    [Test]
    [Arguments("sphere-separated", false)]
    [Arguments("sphere-separated", true)]
    [Arguments("sphere-vertical-offset", false)]
    [Arguments("sphere-vertical-offset", true)]
    [Arguments("sphere-inside", false)]
    [Arguments("sphere-inside", true)]
    [Arguments("sphere-tangent", false)]
    [Arguments("sphere-tangent", true)]
    [Arguments("cyl-vertical", false)]
    [Arguments("cyl-vertical", true)]
    [Arguments("cyl-horizontal", false)]
    [Arguments("cyl-horizontal", true)]
    [Arguments("cyl-between", false)]
    [Arguments("cyl-between", true)]
    [Arguments("cyl-disjoint", false)]
    [Arguments("cyl-disjoint", true)]
    [Arguments("cyl-two", false)]
    [Arguments("cyl-two", true)]
    [Arguments("disk-cross", false)]
    [Arguments("disk-cross", true)]
    [Arguments("disk-overlap", false)]
    [Arguments("disk-overlap", true)]
    public async Task Should_match_solidcore_piecewise_merge_on_curved_boundaries(string name, bool asSheets)
    {
        var (first, second) = CurvedOperands(name);
        await CompareNative(name, asSheets, first, second, curved: true);
    }

    private static async Task CompareNative(string name, bool asSheets, Brep first, Brep second, bool curved)
    {
        var observations = await SolidCoreReference.ReadObservations("piecewise_merge", "TEDTOOLKIT_PIECEWISE_MERGE_SOLIDCORE_REFERENCE");
        var a = BrepConverter.ToRecordWithRadialUses(first);
        var b = BrepConverter.ToRecordWithRadialUses(second);
        var (result, imprinted) = BrepOperations.MergePiecewise(a, b, asSheets);
        var mode = asSheets ? "sheets" : "material";
        await Compare(result, observations[$"{name}-{mode}-result"], curved);
        await Compare(imprinted, observations[$"{name}-{mode}-imprinted"], curved);
    }

    private static async Task Compare(BrepRecord record, double[] native, bool curved)
    {
        var body = BrepConverter.ToKernel(record, validateTopology: native[7] == 1);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Regions.Length).IsEqualTo((int)native[3]);
        await Assert.That(body.Shells.Length).IsEqualTo((int)native[4]);
        var measureTolerance = curved ? 2e-5 : 1e-7;
        await Assert.That(body.GetSurfaceArea()).IsEqualTo(native[5]).Within(measureTolerance);
        await Assert.That(body.GetVolume()).IsEqualTo(native[6]).Within(measureTolerance);
        var radial = new int[5];
        for (var i = 0; i < body.Edges.Length; i++)
            radial[Math.Min(4, body.GetRadialEdgeUses(new(i)).Length)]++;
        for (var i = 0; i < radial.Length; i++)
            await Assert.That(radial[i]).IsEqualTo((int)native[8 + i]).Because($"edge uses in group {i}");
        for (var i = 0; i < Probes.Length; i++)
        {
            var expected = (int)native[13 + i];
            if (expected < 0)
                continue;
            var contact = body.ClassifyPoint(Probes[i]);
            var actual = contact.Boundary.HasValue ? 2 : contact.Region is { } id ? body.GetRegion(id).IsVoid ? 0 : 1 : -1;
            await Assert.That(actual).IsEqualTo(expected).Because($"point {Probes[i]}");
        }
        var vertices = body.Vertices.ToArray().Select(vertex => vertex.Point).ToList();
        for (var i = 13 + Probes.Length; i < native.Length; i += 3)
        {
            Point3d point = new(native[i], native[i + 1], native[i + 2]);
            var match = vertices.FindIndex(vertex => vertex.OffsetFrom(point).Length <= measureTolerance);
            await Assert.That(match).IsGreaterThanOrEqualTo(0).Because($"vertex near {point}");
            vertices.RemoveAt(match);
        }
    }

    private static (Brep First, Brep Second) Operands(string name)
    {
        var x = new Vector3d(1, 0, 0);
        var y = new Vector3d(0, 1, 0);
        var z = new Vector3d(0, 0, 1);
        var first = name.EndsWith("-box", StringComparison.Ordinal) || name.StartsWith("boxes-", StringComparison.Ordinal)
            ? Box(default) : Sheet(default, x.Scale(4), y.Scale(4));
        var second = name switch
        {
            "disjoint-sheets" => Sheet(new(5, 0, 0), x.Scale(4), y.Scale(4)),
            "cross" => Sheet(new(2, 0, -2), y.Scale(4), z.Scale(4)),
            "tee" => Sheet(new(2, 0, 0), y.Scale(4), z.Scale(4)),
            "slit" => Sheet(new(2, 1, 0), y.Scale(2), z.Scale(3)),
            "overlap" => Sheet(new(2, 2, 0), x.Scale(4), y.Scale(4)),
            "same" => Sheet(default, x.Scale(4), y.Scale(4)),
            "opposed" => Sheet(default, y.Scale(4), x.Scale(4)),
            "touch" => Sheet(new(4, 0, 0), x.Scale(4), y.Scale(4)),
            "outside-box" => Sheet(new(0, 0, 5), x.Scale(4), y.Scale(4)),
            "inside-box" => Sheet(new(1, 1, 2), x.Scale(2), y.Scale(2)),
            "through-box" => Sheet(new(-1, -1, 2), x.Scale(6), y.Scale(6)),
            "boxes-disjoint" => Box(new(5, 1, 1)),
            "boxes-overlap" => Box(new(2, 2, 2)),
            "boxes-touch" => Box(new(4, 0, 0)),
            "multi-cross" => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(1, 1, -2)), 2, 2, 4),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        return (first, second);

        static Brep Box(Point3d origin) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin.OffsetFrom(default)), 4, 4, 4);
    }

    private static (Brep First, Brep Second) CurvedOperands(string name)
    {
        var x = new Vector3d(1, 0, 0);
        var y = new Vector3d(0, 1, 0);
        var z = new Vector3d(0, 0, 1);
        var first = name.StartsWith("sphere-", StringComparison.Ordinal) ? BrepPrimitives.CreateSphere(Frame3d.Identity, 1.5)
            : name.StartsWith("cyl-", StringComparison.Ordinal) ? BrepPrimitives.CreateCylinder(Frame3d.Identity, 1.5, 3)
            : BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 1.5);
        var second = name switch
        {
            "sphere-separated" => BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(new(4, 0, 0)), 1),
            // The native planar face chooses +Z as U and -X as V. U sets the closed section's seam.
            "sphere-vertical-offset" => Sheet(new(2, .5, -2), z.Scale(4), x.Scale(-4)),
            "sphere-inside" => Sheet(new(-.5, -.5, 0), x, y),
            "sphere-tangent" => Sheet(new(-2, -2, 1.5), x.Scale(4), y.Scale(4)),
            "cyl-vertical" => Sheet(new(-2, .5, -1), x.Scale(4), z.Scale(5)),
            "cyl-horizontal" => Sheet(new(-2, -2, 1), x.Scale(4), y.Scale(4)),
            "cyl-between" => Sheet(new(-2, .5, .5), x.Scale(4), z.Scale(2)),
            "cyl-disjoint" => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(3, 0, 0)), 1, 1, 1),
            "cyl-two" => BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(.7, .4, 1)), 1, 3),
            "disk-cross" => Sheet(new(-2, .5, -2), x.Scale(4), z.Scale(4)),
            "disk-overlap" => BrepPrimitives.CreatePlanarCircle(Frame3d.Identity.Translate(new(1, 0, 0)), 1.5),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        return (first, second);
    }

    private static Brep Sheet(Point3d origin, Vector3d u, Vector3d v)
    {
        if (!Frame3d.TryCreateFromStep(origin, u.Cross(v), u, out var frame))
            throw new ArgumentException("The fixture requires orthogonal sheet axes.");
        return BrepPrimitives.CreatePlanarRectangle(frame, u.Length, v.Length);
    }
}
