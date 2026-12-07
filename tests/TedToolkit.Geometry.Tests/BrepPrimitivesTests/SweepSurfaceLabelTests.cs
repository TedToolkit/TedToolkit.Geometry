using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class SweepSurfaceLabelTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("linear-cylinder")]
    [Arguments("bent-tube")]
    [Arguments("orbit-cylinder")]
    [Arguments("orbit-cone")]
    [Arguments("orbit-sphere")]
    [Arguments("orbit-torus")]
    [Arguments("orbit-free")]
    public async Task Should_preserve_certified_analytic_supports_through_record_exchange(string name)
    {
        var native = await CurvatureSampleReference.Read();
        var row = native["sweep-support-" + name];
        var (profile, path, cap) = CreateCase(name);
        var record = BrepConverter.ToRecord(BrepPrimitives.CreatePlacedSweep(profile, path, capEnds: cap).Body);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var names = new List<(int Kind, double First, double Second)>();
        for (var i = 0; i < record.Faces.Length; i++)
        {
            var label = record.Faces[i].SurfaceLabel;
            if (label is null)
                continue;
            var form = restored.GetFace(new(i)).NurbsForm;
            var support = SurfaceConverter.ToKernel(label);
            await Assert.That(form.LiesOnAnalyticSupport(support)).IsTrue();
            if (label is TorusSurfaceRecord torus && native.TryGetValue("sweep-support-witness-" + name, out var witness))
            {
                await Assert.That(witness[5]).IsLessThan(2e-12);
                await Assert.That(torus.MajorRadius).IsEqualTo(witness[3]).Within(1e-10);
                await Assert.That(torus.MinorRadius).IsEqualTo(witness[4]).Within(1e-10);
                var frame = ((TorusSurface3d)support).Frame;
                await Assert.That(frame.Origin.OffsetFrom(new(witness[0], witness[1], witness[2])).Length).IsLessThan(1e-10);
                await Assert.That(frame.ZAxis.Cross(Z).Length).IsLessThan(1e-10);
                var actualCorner = form.Evaluate(form.DomainU.Start, form.DomainV.Start);
                await Assert.That(support.Evaluate(0, 0).OffsetFrom(actualCorner).Length).IsLessThan(1e-10);
                continue;
            }
            names.Add(label switch
            {
                CylinderSurfaceRecord cylinder => (1, cylinder.Radius, 0),
                ConeSurfaceRecord cone => (2, cone.RadiusAtOrigin, Math.Abs(cone.HalfAngleRadians)),
                SphereSurfaceRecord sphere => (3, sphere.Radius, 0),
                TorusSurfaceRecord ring => (4, ring.MajorRadius, ring.MinorRadius),
                _ => throw new InvalidOperationException("Unexpected analytic sweep surface name."),
            });
        }
        var ordered = names.OrderBy(item => item.Kind).ThenBy(item => item.First).ToArray();
        await Assert.That(ordered.Length).IsEqualTo((int)row[0]);
        for (var i = 0; i < ordered.Length; i++)
        {
            await Assert.That(ordered[i].Kind).IsEqualTo((int)row[1 + 3 * i]);
            await Assert.That(ordered[i].First).IsEqualTo(row[2 + 3 * i]).Within(1e-10);
            await Assert.That(ordered[i].Second).IsEqualTo(row[3 + 3 * i]).Within(1e-10);
        }
        if (native.ContainsKey("sweep-support-witness-" + name))
            await Assert.That(record.Faces.Count(face => face.SurfaceLabel is TorusSurfaceRecord)).IsEqualTo(1);
    }

    private static (ICurve3d[] Section, ICurve3d[] Path, bool Cap) CreateCase(string name)
    {
        var orbit = Arc(default, Z, X, 4, 0, Math.PI / 2);
        var spine = new LineSegment3d(default, new(4, 0, 0));
        var disc = Arc(default, X, Y, .5, 0, Math.Tau);
        return name switch
        {
            "linear-cylinder" => ([disc], [spine], true),
            "bent-tube" => ([disc], [spine, Arc(new(4, 2, 0), Z, new(0, -1, 0), 2, 0, Math.PI / 2)], true),
            "orbit-cylinder" => ([new LineSegment3d(new(2, 0, 0), new(2, 0, 3))], [orbit], false),
            "orbit-cone" => ([new LineSegment3d(new(1.5, 0, 0), new(2.5, 0, 2))], [orbit], false),
            "orbit-sphere" => ([Arc(default, new(0, -1, 0), X, 1, -.5, .6)], [orbit], false),
            "orbit-torus" => ([Arc(new(3, 0, 0), new(0, -1, 0), X, .75, .2, 1.4)], [orbit], false),
            "orbit-free" => ([new BSplineCurve(3, [new(3, 0, 0), new(3.5, 0, .45), new(2.6, 0, .72), new(3.2, 0, 1.2)],
                [0, 0, 0, 0, 1, 1, 1, 1])], [orbit], false),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    private static CircularArc3d Arc(Point3d center, Vector3d axis, Vector3d reference, double radius, double start, double end) =>
        CircularArc3d.TryCreateFromAxis(center, axis, reference, radius, start, end, out var arc) ? arc :
            throw new InvalidOperationException("The fixture's circle axes are invalid.");
}
