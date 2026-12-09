using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class AdaptivePoleSagInsertionTests
{
    /// <summary>Splits a two-triangle pole side at the native directional mean without moving the held boundary.</summary>
    [Test]
    [Arguments(56d / 3)]
    [Arguments(.095)]
    public async Task Should_split_a_real_interior_pole_side_after_the_ordinary_chart_probes_pass(double fixedSideSag)
    {
        var input = MakeSheet(fixedSideSag);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var held = BrepTessellator.TessellateAll(input, Settings(0));
        var plan = BrepTessellator.Prepare(input, Settings(1), includeOpenGeometry: true);
        var mesh = plan.Evaluate();
        var direct = BrepTessellator.TessellateAll(input, Settings(1));

        await Assert.That(held.Vertices.Length).IsEqualTo(4);
        await Assert.That(held.Triangles.Length).IsEqualTo(2);
        await Assert.That(mesh.Vertices.Length).IsEqualTo(5);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(4);
        await Assert.That(mesh.Vertices.Take(held.Vertices.Length).SequenceEqual(held.Vertices)).IsTrue();
        await Assert.That(mesh.EdgeVertices.Zip(held.EdgeVertices).All(pair => pair.First.SequenceEqual(pair.Second))).IsTrue();
        await Assert.That(mesh.EdgeVertices.All(edge => edge.Length == 2)).IsTrue();
        await Assert.That(direct.Vertices.SequenceEqual(mesh.Vertices)).IsTrue();
        await Assert.That(direct.Triangles.SequenceEqual(mesh.Triangles)).IsTrue();
        await Assert.That(direct.FaceRefinementLimits.SequenceEqual(mesh.FaceRefinementLimits)).IsTrue();

        // The pole mean on the unchanged left side is (0,.5). The split keeps its
        // measured departure in the point-budget report even when it is within tolerance.
        var heldReport = held.FaceRefinementLimits.Single();
        var report = mesh.FaceRefinementLimits.Single();
        await Assert.That((report.Reason & FaceRefinementLimitReason.PointBudget) != 0).IsTrue();
        await Assert.That((report.Reason & FaceRefinementLimitReason.FixedBoundary) != 0).IsEqualTo(fixedSideSag > .1);
        await Assert.That(report.IsWithinChordTolerance).IsEqualTo((bool?)(fixedSideSag <= .1));
        await Assert.That(heldReport.MaximumChordError).IsEqualTo(Math.Max(.2, fixedSideSag)).Within(1e-9);
        await Assert.That(report.MaximumChordError).IsEqualTo(fixedSideSag).Within(1e-9);
        await Assert.That(report.MaximumCriterionRatio).IsEqualTo(fixedSideSag / .1).Within(1e-8);

        var inserted = held.Vertices.Length;
        var point = mesh.Vertices[inserted];
        await Assert.That(point.X).IsEqualTo(.5);
        await Assert.That(point.Y).IsEqualTo(.025).Within(1e-13);
        await Assert.That(point.Z).IsEqualTo(.2).Within(1e-9);
        var surface = BrepConverter.ToKernel(input).GetFace(new(0)).Surface;
        var (_, du, dv) = surface.EvaluateWithDerivatives(.5, .5);
        await Assert.That(du.Z).IsEqualTo(0).Within(1e-9);
        await Assert.That(dv.Z).IsEqualTo(0).Within(1e-9);

        var occurrences = new Dictionary<(int, int), int>();
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var triangle = mesh.Triangles[i];
            var (a, b, c) = plan.GetCornerParameters(i);
            var uv = triangle.A == inserted ? a : triangle.B == inserted ? b : c;
            await Assert.That(triangle.A == inserted || triangle.B == inserted || triangle.C == inserted).IsTrue();
            await Assert.That(uv).IsEqualTo(new Point2d(.5, .5));
            Count(triangle.A, triangle.B);
            Count(triangle.B, triangle.C);
            Count(triangle.C, triangle.A);
        }
        await Assert.That(occurrences.Values.Count(count => count == 1)).IsEqualTo(4);
        await Assert.That(occurrences.Values.Count(count => count == 2)).IsEqualTo(4);
        await Assert.That(mesh.EdgeVertices.All(edge => occurrences[Side(edge[0], edge[1])] == 1)).IsTrue();

        void Count(int a, int b)
        {
            var side = Side(a, b);
            occurrences[side] = occurrences.GetValueOrDefault(side) + 1;
        }
    }

    /// <summary>Uses the same pole insertion and remaining budget with an explicit, unrestricted facet angle.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    public async Task Should_match_the_default_pole_refinement_at_a_facet_angle_of_pi(int budget)
    {
        var input = MakeSheet(.095);
        var baseline = BrepTessellator.Prepare(input, Settings(budget), includeOpenGeometry: true);
        var unrestricted = BrepTessellator.Prepare(input, Settings(budget, Math.PI), includeOpenGeometry: true);
        var baselineMesh = baseline.Evaluate();
        var mesh = unrestricted.Evaluate();
        var direct = BrepTessellator.TessellateAll(input, Settings(budget, Math.PI));

        var expectedInterior = budget == 0 ? 0 : 1;
        await Assert.That(unrestricted.FixedVertexCount).IsEqualTo(4);
        await Assert.That(unrestricted.VertexCount - unrestricted.FixedVertexCount).IsEqualTo(expectedInterior);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(2 + 2 * expectedInterior);
        await Assert.That(mesh.EdgeVertices.All(edge => edge.Length == 2)).IsTrue();
        await Assert.That(mesh.EdgeVertices.Zip(baselineMesh.EdgeVertices).All(pair => pair.First.SequenceEqual(pair.Second))).IsTrue();
        await Assert.That(mesh.Vertices.SequenceEqual(baselineMesh.Vertices)).IsTrue();
        await Assert.That(mesh.Triangles.SequenceEqual(baselineMesh.Triangles)).IsTrue();
        await Assert.That(mesh.FaceRefinementLimits.SequenceEqual(baselineMesh.FaceRefinementLimits)).IsTrue();
        await Assert.That(direct.Vertices.SequenceEqual(mesh.Vertices)).IsTrue();
        await Assert.That(direct.Triangles.SequenceEqual(mesh.Triangles)).IsTrue();

        for (var i = 0; i < mesh.Triangles.Length; i++)
            await Assert.That(unrestricted.GetCornerParameters(i)).IsEqualTo(baseline.GetCornerParameters(i));
    }

    /// <summary>Inserts the pole-aware site when the revised facets satisfy the finite normal-spread limit.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    public async Task Should_use_the_final_pole_pass_when_the_finite_facet_angle_allows_it(int budget)
    {
        const double angleLimit = Math.PI / 4;
        var input = MakeSheet(.095, probeTilt: .25);
        var surface = BrepConverter.ToKernel(input).GetFace(new(0)).Surface;
        var (site, midpointU, midpointV) = surface.EvaluateWithDerivatives(.5, .5);
        var (_, endpointU, endpointV) = surface.EvaluateWithDerivatives(.5, 1);
        var atMidpoint = midpointU.Cross(midpointV);
        var atBoundary = endpointU.Cross(endpointV);
        var turn = Math.Atan2(atMidpoint.Cross(atBoundary).Length, atMidpoint.Dot(atBoundary));

        var expected = BrepTessellator.Prepare(input, Settings(budget), includeOpenGeometry: true);
        var plan = BrepTessellator.Prepare(input, Settings(budget, angleLimit), includeOpenGeometry: true);
        var mesh = plan.Evaluate();
        var direct = BrepTessellator.TessellateAll(input, Settings(budget, angleLimit));

        await Assert.That(turn).IsEqualTo(Math.Atan(.05)).Within(1e-8);
        await Assert.That(turn).IsLessThan(angleLimit);
        var interior = budget == 0 ? 0 : 1;
        await Assert.That(plan.FixedVertexCount).IsEqualTo(4);
        await Assert.That(plan.VertexCount).IsEqualTo(4 + interior);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(2 + 2 * interior);
        await Assert.That(mesh.EdgeVertices.All(edge => edge.Length == 2)).IsTrue();
        await Assert.That(mesh.EdgeVertices.Zip(expected.EdgeVertices).All(pair => pair.First.SequenceEqual(pair.Second))).IsTrue();
        await Assert.That(mesh.Vertices.SequenceEqual(expected.Evaluate().Vertices)).IsTrue();
        await Assert.That(plan.Triangles.SequenceEqual(expected.Triangles)).IsTrue();
        await Assert.That(direct.Vertices.SequenceEqual(mesh.Vertices) && direct.Triangles.SequenceEqual(mesh.Triangles) &&
            direct.FaceRefinementLimits.SequenceEqual(mesh.FaceRefinementLimits)).IsTrue();

        if (budget == 0)
        {
            await Assert.That(mesh.FaceRefinementLimits.Single().MaximumChordError).IsEqualTo(.2).Within(1e-8);
            return;
        }
        if (budget == 1)
        {
            var limit = mesh.FaceRefinementLimits.Single();
            await Assert.That(limit.Reason).IsEqualTo(FaceRefinementLimitReason.PointBudget);
            await Assert.That(limit.MaximumChordError).IsEqualTo(.095).Within(1e-8);
        }
        else
            await Assert.That(mesh.FaceRefinementLimits.Length).IsEqualTo(0);

        var inserted = mesh.Vertices[4];
        await Assert.That(inserted.X).IsEqualTo(site.X).Within(1e-12);
        await Assert.That(inserted.Y).IsEqualTo(site.Y).Within(1e-12);
        await Assert.That(inserted.Z).IsEqualTo(site.Z).Within(1e-12);
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var triangle = mesh.Triangles[i];
            var (a, b, c) = plan.GetCornerParameters(i);
            var at = triangle.A == 4 ? a : triangle.B == 4 ? b : c;
            await Assert.That(triangle.A == 4 || triangle.B == 4 || triangle.C == 4).IsTrue();
            await Assert.That(at).IsEqualTo(new Point2d(.5, .5));
        }
    }

    /// <summary>Retains the facet-aware path when the caller supplies a smaller normal-spread limit.</summary>
    [Test]
    public async Task Should_keep_a_restrictive_facet_angle_on_the_existing_refinement_path()
    {
        const double angleLimit = Math.PI / 4;
        var input = MakeSheet(.095, probeTilt: 6);
        var surface = BrepConverter.ToKernel(input).GetFace(new(0)).Surface;
        var (_, midpointU, midpointV) = surface.EvaluateWithDerivatives(.5, .5);
        var (_, endpointU, endpointV) = surface.EvaluateWithDerivatives(.5, 1);
        var midpointNormal = midpointU.Cross(midpointV);
        var endpointNormal = endpointU.Cross(endpointV);
        var turn = Math.Atan2(midpointNormal.Cross(endpointNormal).Length, midpointNormal.Dot(endpointNormal));

        var unrestricted = BrepTessellator.Prepare(input, Settings(1, Math.PI), includeOpenGeometry: true);
        var plan = BrepTessellator.Prepare(input, Settings(1, angleLimit), includeOpenGeometry: true);
        var mesh = plan.Evaluate();

        await Assert.That(turn).IsGreaterThan(angleLimit);
        await Assert.That(unrestricted.VertexCount - unrestricted.FixedVertexCount).IsEqualTo(1);
        await Assert.That(plan.FixedVertexCount).IsEqualTo(4);
        await Assert.That(plan.VertexCount).IsEqualTo(4);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(2);
        await Assert.That(mesh.EdgeVertices.All(edge => edge.Length == 2)).IsTrue();
        var report = mesh.FaceRefinementLimits.Single();
        await Assert.That(report.Reason).IsEqualTo(FaceRefinementLimitReason.ParameterResolution);
        await Assert.That(report.MaximumChordError).IsEqualTo(.2).Within(1e-9);
    }

    private static BrepTessellationOptions Settings(int budget, double? facetAngle = null) => new(.1, facetAngleRadians: facetAngle)
    {
        RefineSurfaceInterior = true,
        MaximumInteriorPointsPerFace = budget,
    };

    private static (int, int) Side(int a, int b) => (Math.Min(a, b), Math.Max(a, b));

    private static BrepRecord MakeSheet(double fixedSideSag, double probeTilt = 0)
    {
        const double left = .75;
        const double width = .1;
        var apex = default(Coordinate3);
        var topLeft = new Coordinate3(1, 0, 0);
        var topMiddle = new Coordinate3(1, width / 2, 0);
        var topRight = new Coordinate3(1, width, 0);
        var surface = MakeSurface(left, width, fixedSideSag, probeTilt);
        EdgeRecord[] edges =
        [
            new(new SegmentRecord(apex, topRight), 0, 1, 0, 3, false, null),
            new(new SegmentRecord(topMiddle, topRight), 0, 1, 2, 3, false, null),
            new(new SegmentRecord(topLeft, topMiddle), 0, 1, 1, 2, false, null),
            new(new SplineCurveRecord(2, [apex, new(.5, width * left / 2, 0), topLeft], Knots(2), []), 0, 1, 0, 1, false, null),
        ];
        TrimRecord[] trims =
        [
            new(null, 0, false, Trim(left, 0, 1, 0)),
            new(0, null, false, Trim(1, 0, 1, 1)),
            new(1, null, true, Trim(.5, 1, 1, 1)),
            new(2, null, true, Trim(0, 1, .5, 1)),
            new(3, null, true, Trim(left, 0, 0, 1)),
        ];
        return new(BrepRecord.CurrentVersion, [new(apex, null), new(topLeft, null), new(topMiddle, null), new(topRight, null)],
            [.. edges], [new([.. trims])], [new(surface, [0], false, null)], [new([new(0, false)], [])],
            [new(true, false, [new(0, false)])]);

        static SplineCurve2dRecord Trim(double u0, double v0, double u1, double v1) =>
            new(1, [new(u0, v0), new(u1, v1)], Knots(1));
    }

    private static SplineSurfaceRecord MakeSurface(double left, double width, double fixedSideSag, double probeTilt)
    {
        // The projected chart is (v, width*u*v), with its lower row collapsed to one point.
        // The bottom corner A=(left,0) keeps B outside the A-M-D circumcircle.
        // The height vanishes on every boundary and at the ordinary interior side/centroid probes.
        var height = Product(new double[,] { { 1 } }, (0, 1, 1), (0, 2, -1));
        height = Product(height, (0, 0, 1), (1, 0, -1));
        height = Product(height, (0, 0, -left), (1, 0, 1), (0, 1, left));
        // The two roots in U at v=.5 are 5/8 and 7/8, and at v=2/3 they are 5/12 and 3/4.
        // At v=1/3 the first root is 11/12, the centroid of the collapsed chart triangle.
        height = Product(height, (1, 0, 1), (0, 0, -7d / 4), (0, 1, 3), (0, 2, -1.5));
        height = Product(height, (1, 0, 1), (0, 0, -5d / 4), (0, 1, .75));

        // Scale the directional probe to .2 and make its first height partials zero, so
        // its normal-projected sag is exactly .2 while the ordinary gaps stay below .019.
        var atProbe = .25 * .5 * (.5 - left / 2) * (-.125) * (-.375);
        const double slopeU = 14d / 3;
        const double slopeV = 8;
        height = Product(height, (0, 0, 1 - (slopeU + slopeV) / 2), (1, 0, slopeU), (0, 1, slopeV));
        if (fixedSideSag != 56d / 3)
        {
            // Rescale the held probe at U=0, preserving the value and slope at the
            // insertion site U=.5 and keeping the same zeros at the ordinary sites.
            var multiplier = 4 * (fixedSideSag / (56d / 3) - 1);
            height = Product(height, (0, 0, 1 + multiplier / 4), (1, 0, -multiplier), (2, 0, multiplier));
        }
        // Tilt the directional probe normal while keeping the probe height and all existing roots.
        if (probeTilt != 0)
            height = Product(height, (0, 0, 1 - probeTilt / 2), (0, 1, probeTilt));
        var degreeU = height.GetLength(0) - 1;
        var degreeV = height.GetLength(1) - 1;
        var controls = new List<Coordinate3>((degreeU + 1) * (degreeV + 1));
        for (var i = 0; i <= degreeU; i++)
            for (var j = 0; j <= degreeV; j++)
            {
                var u = (double)i / degreeU;
                var v = (double)j / degreeV;
                var z = i == degreeU || j == 0 || j == degreeV ? 0 : .2 * BernsteinControl(i, j) / atProbe;
                controls.Add(new(v, width * u * v, z));
            }
        return new(degreeU, degreeV, [.. controls], Knots(degreeU), Knots(degreeV), []);

        double BernsteinControl(int i, int j)
        {
            var value = 0d;
            for (var u = 0; u <= i; u++)
                for (var v = 0; v <= j; v++)
                    value += height[u, v] * Choose(i, u) / Choose(degreeU, u) * Choose(j, v) / Choose(degreeV, v);
            return value;
        }
    }

    private static double[,] Product(double[,] polynomial, params (int U, int V, double Value)[] factor)
    {
        var result = new double[polynomial.GetLength(0) + factor.Max(term => term.U),
            polynomial.GetLength(1) + factor.Max(term => term.V)];
        for (var i = 0; i < polynomial.GetLength(0); i++)
            for (var j = 0; j < polynomial.GetLength(1); j++)
                foreach (var (u, v, value) in factor)
                    result[i + u, j + v] += polynomial[i, j] * value;
        return result;
    }

    private static double Choose(int degree, int count)
    {
        var value = 1d;
        for (var i = 1; i <= count; i++)
            value *= (double)(degree + 1 - i) / i;
        return value;
    }

    private static ImmutableArray<double> Knots(int degree) =>
        [.. Enumerable.Repeat(0d, degree + 1), .. Enumerable.Repeat(1d, degree + 1)];
}
