using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class IntersectPlaneTests
{
    /// <summary>Verifies sections across the box, its coplanar face boundary, and its shared edge.</summary>
    [Test]
    [Arguments("mid")]
    [Arguments("coplanar")]
    [Arguments("edge")]
    [Arguments("miss")]
    public async Task Should_match_the_pinned_unoriented_box_sections(string scenario)
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var x = scenario switch { "mid" => 5, "miss" => 20, _ => 0 };
        var plane = new Plane3d(new(x, 0, 0), scenario == "edge" ? new(1, 1, 0) : new(2, 0, 0));
        var expected = (await CurvatureSampleReference.Read())[$"brep-planar-section-{scenario}"];
        var sections = BrepOperations.IntersectPlane(BrepConverter.ToRecordWithRadialUses(body), plane);
        await Assert.That(sections.Length).IsEqualTo((int)expected[0]);
        var unused = new HashSet<int>(Enumerable.Range(0, sections.Length));
        foreach (var section in sections)
        {
            var curve = await CheckTrace(body, section);
            var start = curve.Evaluate(curve.DomainStart);
            var end = curve.Evaluate(curve.DomainEnd);
            var matched = -1;
            foreach (var index in unused)
            {
                var offset = 1 + index * 6;
                Point3d a = new(expected[offset], expected[offset + 1], expected[offset + 2]);
                Point3d b = new(expected[offset + 3], expected[offset + 4], expected[offset + 5]);
                if (Matches(start, a) && Matches(end, b) || Matches(start, b) && Matches(end, a))
                {
                    matched = index;
                    break;
                }
            }
            await Assert.That(unused.Remove(matched)).IsTrue();
        }

        static bool Matches(Point3d first, Point3d second) => first.OffsetFrom(second).Length < 1e-8;
    }

    /// <summary>Verifies both closed circular sections of an annular body and the UV lift of each circle.</summary>
    [Test]
    public async Task Should_retain_the_two_closed_loops_of_a_hollow_cylinder()
    {
        var body = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 5, 1.5, 3, 0, 360);
        var expected = (await CurvatureSampleReference.Read())["brep-planar-section-annulus"];
        var sections = BrepOperations.IntersectPlane(BrepConverter.ToRecord(body), new(new(0, 0, 2), new(0, 0, 1)));
        await Assert.That(sections.Length).IsEqualTo((int)expected[0]);
        var rows = new List<double[]>();
        foreach (var section in sections)
        {
            var curve = await CheckTrace(body, section);
            var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            var a = curve.Evaluate(interval.Min);
            var m = curve.Evaluate(interval.Midpoint);
            var b = curve.Evaluate(interval.Max);
            rows.Add([double.Hypot(a.X, a.Y), a.Z, double.Hypot(m.X, m.Y), m.Z, double.Hypot(b.X, b.Y), b.Z,
                a.OffsetFrom(b).Length]);
        }
        double[] actual = [sections.Length, .. rows.OrderByDescending(row => row[0]).SelectMany(row => row)];
        await SurfaceControlNetEditTests.CheckValues(actual, expected, 1e-8);
    }

    /// <summary>Verifies that a zero plane normal and a nonpositive tolerance are rejected.</summary>
    [Test]
    public async Task Should_refuse_invalid_plane_arguments()
    {
        var body = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1));
        await Assert.That(() => BrepOperations.IntersectPlane(body, default)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.IntersectPlane(body, new(default, new(1, 0, 0)), 0)).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task<ICurve3d> CheckTrace(Brep body, BrepPlaneSectionRecord section)
    {
        var curve = CurveConverter.ToKernel(section.Curve);
        var trace = CurveConverter.ToKernel(section.FaceParameters);
        var face = body.GetFace(section.Face);
        await Assert.That(trace.DomainStart).IsEqualTo(curve.DomainStart);
        await Assert.That(trace.DomainEnd).IsEqualTo(curve.DomainEnd);
        var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
        {
            var parameter = interval.Evaluate(fraction);
            var uv = trace.Evaluate(parameter);
            var support = face.Surface.Evaluate(uv.X, uv.Y);
            await Assert.That(support.OffsetFrom(curve.Evaluate(parameter)).Length).IsLessThanOrEqualTo(1e-8);
        }
        return curve;
    }
}
