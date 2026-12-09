using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class RefinedPoleProbesTests
{
    private const double Chord = .1;
    private static readonly double[] Linear = [0, 0, 1, 1];
    private static readonly double[] Quadratic = [0, 0, 0, 1, 1, 1];

    /// <summary>Omits a collapsed angular coordinate from the error probes and retains a genuine mismatch on the adjacent regular surface.</summary>
    [Test]
    [Arguments(0d)]
    [Arguments(.125)]
    public async Task Should_measure_the_retained_facets_with_the_directional_pole_mean(double lowerScale)
    {
        var input = MakeSheet(lowerScale);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var settings = new BrepTessellationOptions(Chord)
        {
            RefineSurfaceInterior = true,
            MaximumInteriorPointsPerFace = 0,
        };
        var direct = BrepTessellator.TessellateAll(input, settings);
        var plan = BrepTessellator.Prepare(input, settings, includeOpenGeometry: true);
        var mesh = plan.Evaluate();
        await Assert.That(direct.Triangles.SequenceEqual(mesh.Triangles)).IsTrue();
        await Assert.That(direct.Vertices.SequenceEqual(mesh.Vertices)).IsTrue();
        await Assert.That(direct.FaceRefinementLimits.SequenceEqual(mesh.FaceRefinementLimits)).IsTrue();
        await Assert.That(direct.EdgeVertices.Zip(mesh.EdgeVertices).All(
            edges => edges.First.SequenceEqual(edges.Second))).IsTrue();
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(input.Edges.Length);
        await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo(1);
        await Assert.That(mesh.EdgeVertices.SelectMany(edge => edge).Distinct().Count()).IsEqualTo(mesh.Vertices.Length);
        await Assert.That(mesh.EdgeVertices[1].Length).IsEqualTo(5);

        var (ordinary, directional) = ProbeGaps(mesh, plan, lowerScale);
        await Assert.That(ordinary).IsGreaterThan(4 * Chord);
        if (lowerScale == 0)
        {
            // Ruling segments are exact. The remaining error is at most the upper parabola's unit-parameter
            // quadratic sag on four equal intervals, 4 * (.25)^2 / 4 = .0625.
            await Assert.That(directional).IsEqualTo(.0625).Within(1e-10);
            await Assert.That(mesh.FaceRefinementLimits).IsEmpty();
            await Assert.That(mesh.Vertices.Count(point => point == default)).IsEqualTo(1);
        }
        else
        {
            await Assert.That(directional).IsEqualTo(ordinary).Within(1e-12);
            var limit = mesh.FaceRefinementLimits.Single();
            await Assert.That(limit.Face).IsEqualTo(0);
            await Assert.That(limit.MaximumChordError).IsEqualTo(directional).Within(1e-10);
            await Assert.That(limit.IsWithinChordTolerance).IsFalse();
        }
    }

    /// <summary>Reports a directional sag residual when ordinary CDT probes do not request an insertion.</summary>
    [Test]
    public async Task Should_name_a_directional_residual_without_claiming_the_point_budget_was_reached()
    {
        var input = MakeDirectionalResidualSheet();
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var settings = new BrepTessellationOptions(Chord)
        {
            RefineSurfaceInterior = true,
            MaximumInteriorPointsPerFace = 16,
        };
        var mesh = BrepTessellator.TessellateAll(input, settings);
        var prepared = BrepTessellator.Prepare(input, settings, includeOpenGeometry: true).Evaluate();
        await Assert.That(mesh.Vertices.Length).IsEqualTo(3);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(1);
        await Assert.That(mesh.EdgeVertices.All(edge => edge.Length == 2)).IsTrue();
        await Assert.That(prepared.FaceRefinementLimits.SequenceEqual(mesh.FaceRefinementLimits)).IsTrue();

        // The retained triangle is ACD. Its pole-aware centroid is (.5, 2/3) in the chart and
        // its spatial chord centroid is (2/3, 1/3, .01/3).
        var expected = double.Hypot(2d / 9, .01 / 6);
        var report = mesh.FaceRefinementLimits.Single();
        await Assert.That(report.Face).IsEqualTo(0);
        await Assert.That(report.Reason).IsEqualTo(FaceRefinementLimitReason.ParameterResolution);
        await Assert.That(report.MaximumChordError).IsEqualTo(expected).Within(1e-12);
        await Assert.That(report.MaximumCriterionRatio).IsEqualTo(expected / Chord).Within(1e-11);
        await Assert.That(report.IsWithinChordTolerance).IsFalse();
    }

    private static BrepRecord MakeDirectionalResidualSheet()
    {
        // S(u,v) = (v, uv + 4u(1-u)v(1-v), .01u²v). The lower boundary is one point.
        // Moving its free first U to a makes the opposite corner B strictly outside the
        // circumcircle of ACD, so the CDT diagonal is AD independently of the metric axis scales.
        const double a = 1d / 64;
        var pole = default(Coordinate3);
        var d = new Coordinate3(1, 1, .01);
        var c = new Coordinate3(1, 0, 0);
        var surface = new SplineSurfaceRecord(2, 2,
            [pole, new(.5, 0, 0), c, pole, new(.5, 1.25, 0), new(1, .5, 0), pole, new(.5, .5, .005), d],
            [.. Quadratic], [.. Quadratic], []);

        // The left pcurve follows u = a(1-v). Compose its lift exactly in polynomial form
        // and convert the three non-end Bernstein controls of the quartic to Cartesian coordinates.
        var y1 = a * (5 - 4 * a);
        var y2 = a * (12 * a - 9);
        var y3 = 4 * a * (1 - 3 * a);
        var z1 = .01 * a * a;
        var left = new SplineCurveRecord(4,
            [pole, new(.25, y1 / 4, z1 / 4), new(.5, y1 / 2 + y2 / 6, z1 / 6),
                new(.75, 3 * y1 / 4 + y2 / 2 + y3 / 4, 0), c],
            [0, 0, 0, 0, 0, 1, 1, 1, 1, 1], []);
        EdgeRecord[] edges =
        [
            new(new SegmentRecord(pole, d), 0, 1, 0, 1, false, null),
            new(new SplineCurveRecord(2, [c, new(1, .5, 0), d], [.. Quadratic], []), 0, 1, 2, 1, false, null),
            new(left, 0, 1, 0, 2, false, null),
        ];
        TrimRecord[] trims =
        [
            new(null, 0, false, Uv(a, 0, 1, 0)),
            new(0, null, false, Uv(1, 0, 1, 1)),
            new(1, null, true, Uv(0, 1, 1, 1)),
            new(2, null, true, Uv(a, 0, 0, 1)),
        ];
        return new(BrepRecord.CurrentVersion, [new(pole, null), new(d, null), new(c, null)],
            [.. edges], [new([.. trims])], [new(surface, [0], false, null)], [new([new(0, false)], [])],
            [new(true, false, [new(0, false)])]);

        static SplineCurve2dRecord Uv(double u0, double v0, double u1, double v1) =>
            new(1, [new(u0, v0), new(u1, v1)], [.. Linear]);
    }

    private static (double Ordinary, double Directional) ProbeGaps(BrepMesh mesh, BrepTessellationPlan plan, double lowerScale)
    {
        var ordinary = 0d;
        var directional = 0d;
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var triangle = mesh.Triangles[i];
            var (a, b, c) = plan.GetCornerParameters(i);
            Measure([a, b, c], [triangle.A, triangle.B, triangle.C]);
            Measure([a, b], [triangle.A, triangle.B]);
            Measure([b, c], [triangle.B, triangle.C]);
            Measure([c, a], [triangle.C, triangle.A]);
        }
        return (ordinary, directional);

        void Measure(Point2d[] uv, int[] indexes)
        {
            var u = uv.Average(point => point.X);
            var v = uv.Average(point => point.Y);
            var regular = uv.Where(point => lowerScale != 0 || point.Y != 0).ToArray();
            var uFree = regular.Length == 0 ? u : regular.Average(point => point.X);
            ordinary = Math.Max(ordinary, Gap(u, v));
            directional = Math.Max(directional, Gap(uFree, v));

            double Gap(double probeU, double probeV)
            {
                var on = Point(lowerScale, probeU, probeV);
                var x = indexes.Average(index => mesh.Vertices[index].X);
                var y = indexes.Average(index => mesh.Vertices[index].Y);
                var z = indexes.Average(index => mesh.Vertices[index].Z);
                return double.Hypot(on.X - x, double.Hypot(on.Y - y, on.Z - z));
            }
        }
    }

    private static Coordinate3 Point(double lowerScale, double u, double v)
    {
        var scale = 4 * double.Lerp(lowerScale, 1, v);
        return new(4 * v, scale * u, scale * u * u);
    }

    private static BrepRecord MakeSheet(double lowerScale)
    {
        var p00 = Point(lowerScale, 0, 0);
        var p10 = Point(lowerScale, 1, 0);
        var p11 = Point(lowerScale, 1, 1);
        var p01 = Point(lowerScale, 0, 1);
        var lowerControl = new Coordinate3(0, 2 * lowerScale, 0);
        var upperControl = new Coordinate3(4, 2, 0);
        var surface = new SplineSurfaceRecord(2, 1,
            [p00, p01, lowerControl, upperControl, p10, p11], [.. Quadratic], [.. Linear], []);
        VertexRecord[] vertices = [new(p00, null), new(p11, null), new(p01, null)];
        if (lowerScale != 0)
            vertices = [.. vertices, new(p10, null)];
        var lowerRight = lowerScale == 0 ? 0 : 3;
        EdgeRecord[] edges =
        [
            new(new SegmentRecord(p10, p11), 0, 1, lowerRight, 1, false, null),
            new(new SplineCurveRecord(2, [p01, upperControl, p11], [.. Quadratic], []), 0, 1, 2, 1, false, null),
            new(new SegmentRecord(p00, p01), 0, 1, 0, 2, false, null),
        ];
        if (lowerScale != 0)
            edges = [.. edges, new(new SplineCurveRecord(2, [p00, lowerControl, p10], [.. Quadratic], []), 0, 1, 0, 3, false, null)];
        TrimRecord[] trims =
        [
            new(lowerScale != 0 ? 3 : null, lowerScale == 0 ? 0 : null, false, Uv(0, 0, 1, 0)),
            new(0, null, false, Uv(1, 0, 1, 1)),
            new(1, null, true, Uv(0, 1, 1, 1)),
            new(2, null, true, Uv(0, 0, 0, 1)),
        ];
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [new([.. trims])],
            [new(surface, [0], false, null)], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);

        static SplineCurve2dRecord Uv(double u0, double v0, double u1, double v1) =>
            new(1, [new(u0, v0), new(u1, v1)], [.. Linear]);
    }
}