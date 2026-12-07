using TedToolkit.Geometry.Tests.BSplineSurfaceTests;

namespace TedToolkit.Geometry.Tests.SurfaceOfRevolution3dTests;

internal sealed partial class AnalyticSurfaceRegressionTests
{
    private static async Task CheckInversionGrid(double[] grid, string key, Bounds2d bounds,
        SurfaceOfRevolution3d? revolved, BSplineSurface? tensor)
    {
        var sites = 0;
        var offset = 0;
        while (offset < grid.Length)
        {
            var sourceParameters = new Point2d(grid[offset], grid[offset + 1]);
            var target = new Point3d(grid[offset + 2], grid[offset + 3], grid[offset + 4]);
            var tolerance = grid[offset + 5];
            var count = checked((int)grid[offset + 6]);
            var location = $"{key} grid site {sites++}";
            offset += 7;
            var options = new SurfacePointSearchOptions(SurfacePointQuery.Intersect, tolerance);
            var managed = revolved?.SolveStepPoint(target, options) ?? tensor!.SolvePoint(target, options);
            var collapsed = key switch
            {
                "case-3" or "case-4" or "signed-cone" => sourceParameters.Y == bounds.Min.Y,
                "case-5" => true,
                "case-7" => Math.Abs(sourceParameters.Y) == 90,
                _ => false,
            };
            var expectedCount = collapsed ? 1 : key == "signed-cone" &&
                (sourceParameters.X == bounds.Min.X || sourceParameters.X == bounds.Max.X) ? 2 : count;
            await Assert.That(managed.Length).IsEqualTo(expectedCount).Because(location);
            if (collapsed)
                await Assert.That(managed[0].Parameters.U).IsEqualTo(bounds.U).Because($"{location} full angular family");
            foreach (var solution in managed)
                await CheckSolution(solution, bounds, target, tolerance, Evaluate, location);

            for (var i = 0; i < count; i++, offset += 5)
            {
                var parameters = new Point2d(grid[offset], grid[offset + 1]);
                var native = new Point3d(grid[offset + 2], grid[offset + 3], grid[offset + 4]);
                await Assert.That(SurfacePointReference.Separation(native, target)).IsLessThanOrEqualTo(tolerance).Because(location);
                await Assert.That(managed.Any(solution => Contains(solution.Parameters, parameters, bounds))).IsTrue()
                    .Because($"{location} covers native STEP witness at {parameters}");
            }
            if (key == "signed-cone")
            {
                await CheckPoint(Evaluate(sourceParameters), target, $"{location} signed-domain target");
                await Assert.That(managed.Any(solution => Contains(solution.Parameters, sourceParameters, bounds)))
                    .IsTrue().Because($"{location} recovers the source STEP coordinate");
            }
            else if (key == "case-5")
                await CheckPoint(target, default, $"{location} native inside-out grid collapsed to the apex");
        }
        await Assert.That(sites).IsEqualTo(121).Because(key);
        await Assert.That(offset).IsEqualTo(grid.Length).Because(key);

        Point3d Evaluate(Point2d uv) => revolved?.EvaluateStep(uv.X, uv.Y) ?? tensor!.Evaluate(uv.X, uv.Y);
    }

    private static async Task CheckFocusedPointQueries(IReadOnlyDictionary<string, double[]> reference)
    {
        var cylinder = SurfaceOfRevolution3d.CreateCylinder(Frame3d.Identity, 2, new(-2, 3));
        var sphere = SurfaceOfRevolution3d.CreateSphere(Frame3d.Identity.Translate(new(-2, 2, 0)), 1)
            .WithStepDomain(new(0, -90, 90, 90));
        var sector = new Bounds2d(30, -1, 150, 2);
        PointFixture[] fixtures =
        [
            new("point-closest", cylinder, SurfacePointQuery.Closest, 2),
            new("point-farthest", cylinder, SurfacePointQuery.Farthest, 1),
            new("point-normal", cylinder, SurfacePointQuery.Normal, 3, NativeCount: 2),
            new("point-limited-normal", cylinder, SurfacePointQuery.Normal, 2, Limit: 2.5),
            new("point-single", cylinder, SurfacePointQuery.Closest, 1, NativeCount: 2, Single: true),
            new("point-miss", cylinder, SurfacePointQuery.Intersect, 0),
            new("point-axis-closest", cylinder, SurfacePointQuery.Closest, 1, NativeCount: 2),
            new("point-axis-farthest", cylinder, SurfacePointQuery.Farthest, 1, NativeCount: 18),
            new("point-axis-normal", cylinder, SurfacePointQuery.Normal, 1),
            new("point-sector-closest", cylinder, SurfacePointQuery.Closest, 1, Domain: sector),
            new("point-sector-farthest", cylinder, SurfacePointQuery.Farthest, 1, Domain: sector),
            new("point-sphere-center", sphere, SurfacePointQuery.Closest, 1),
            new("point-sphere-closest", sphere, SurfacePointQuery.Closest, 1),
            new("point-sphere-farthest", sphere, SurfacePointQuery.Farthest, 1),
            new("point-sphere-normal", sphere, SurfacePointQuery.Normal, 1),
            new("point-sphere-boundary-pole", sphere, SurfacePointQuery.Closest, 1),
            new("point-near-pole", sphere, SurfacePointQuery.Intersect, 1, NativeCount: 0),
        ];
        foreach (var fixture in fixtures)
        {
            var (key, surface, query, expectedCount, expectedNative, single, limit, domain) = fixture;
            var data = reference[key];
            await Assert.That(data[0]).IsEqualTo(1000d).Because(key);
            var target = new Point3d(data[3], data[4], data[5]);
            var tolerance = data[6];
            var nativeCount = checked((int)data[7]);
            await Assert.That(nativeCount).IsEqualTo(expectedNative ?? expectedCount).Because(key);
            await Assert.That(data.Length).IsEqualTo(8 + 5 * nativeCount).Because(key);
            var options = new SurfacePointSearchOptions(query, tolerance, single, limit);
            var bounds = domain ?? surface.StepDomain;
            var managed = surface.SolveStepPoint(target, options, domain);
            await Assert.That(managed.Length).IsEqualTo(expectedCount).Because(key);
            foreach (var solution in managed)
            {
                await CheckSolution(solution, bounds, target, query == SurfacePointQuery.Intersect ? tolerance : null, Evaluate, key);
                if (query == SurfacePointQuery.Normal)
                    await CheckNormal(surface, target, solution);
            }
            if (key.StartsWith("point-axis-", StringComparison.Ordinal) || key == "point-sphere-boundary-pole")
                await Assert.That(managed.Single().Parameters.U).IsEqualTo(bounds.U).Because(key);
            if (key == "point-sphere-center")
                await Assert.That(managed.Single().Parameters).IsEqualTo(bounds).Because(key);
            if (key == "point-near-pole")
            {
                var parameters = managed.Single().Parameters.Min;
                await Assert.That(Math.Abs(parameters.X - 27)).IsLessThan(1e-5).Because("Near-pole azimuth");
                await GeometryAssert.Close(parameters.Y, 89.999999, "Near-pole latitude");
            }
            if (key == "point-normal")
                await Assert.That(managed.Any(solution => solution.Parameters.U.Contains(180, 1e-8))).IsTrue()
                    .Because("The opposite point is also normal to the cylinder");
            if (key == "point-sphere-farthest")
            {
                var solution = managed.Single();
                var distance = Math.Sqrt(6.25 + 2 * Math.Sqrt(1.25));
                await GeometryAssert.Close(solution.Distance, distance, "Analytic farthest point on the spherical meridian");
                await GeometryAssert.Close(solution.Parameters.Min.X, 90, "Farthest spherical azimuth");
                await GeometryAssert.Close(solution.Parameters.Min.Y, -Math.Atan(.5) * 180 / Math.PI, "Farthest spherical latitude");
            }
            for (var i = 0; i < nativeCount; i++)
            {
                var offset = 8 + 5 * i;
                var parameters = new Point2d(data[offset], data[offset + 1]);
                var point = new Point3d(data[offset + 2], data[offset + 3], data[offset + 4]);
                if (key == "point-sphere-farthest")
                    await Assert.That(managed.Single().Distance).IsGreaterThan(SurfacePointReference.Separation(point, target) + .1)
                        .Because("The native farthest query selects the south pole");
                else
                    await Assert.That(managed.Any(solution => Contains(solution.Parameters, parameters, bounds) ||
                        single && SurfacePointReference.Separation(solution.Point, point) <= tolerance)).IsTrue()
                        .Because($"{key} covers the native STEP witness at {parameters}");
            }

            Point3d Evaluate(Point2d uv) => surface.EvaluateStep(uv.X, uv.Y);
        }

        var parallel = new Bounds2d(0, .4, 360, .4);
        var boundedNormal = new SurfacePointSearchOptions(SurfacePointQuery.Normal, DistanceLimit: 2.5);
        var axial = new Point3d(0, 0, .4);
        var family = cylinder.SolveStepPoint(axial, boundedNormal, parallel).Single();
        await Assert.That(family.Parameters).IsEqualTo(parallel).Because("A fixed-height axial query retains the whole parallel");
        await Assert.That(cylinder.SolveStepPoint(axial, boundedNormal with { DistanceLimit = 1 }, parallel).Length).IsEqualTo(0);

        var meridian = new Bounds2d(90, -90, 90, 90);
        var meridianNormal = sphere.SolveStepPoint(new(-1, 2, 0), boundedNormal, meridian).Single();
        await Assert.That(meridianNormal.Parameters).IsEqualTo(meridian).Because("The constant-distance meridian includes its poles");
    }

    private static async Task CheckSolution(SurfacePointSolution solution, Bounds2d bounds, Point3d target,
        double? contactTolerance, Func<Point2d, Point3d> evaluate, string location)
    {
        var parameters = solution.Parameters;
        await Assert.That(bounds.U.Contains(parameters.Min.X) && bounds.U.Contains(parameters.Max.X) &&
            bounds.V.Contains(parameters.Min.Y) && bounds.V.Contains(parameters.Max.Y)).IsTrue()
            .Because($"{location} keeps parameters inside the query rectangle");
        var point = evaluate(parameters.Min);
        await CheckPoint(solution.Point, point, $"{location} representative");
        await GeometryAssert.Close(solution.Distance, SurfacePointReference.Separation(point, target), location);
        if (contactTolerance is { } tolerance)
            await Assert.That(solution.Distance).IsLessThanOrEqualTo(tolerance).Because($"{location} managed contact distance");
        if (!solution.IsRange)
            return;
        foreach (var u in new[] { parameters.U.Min, parameters.U.Evaluate(.5), parameters.U.Max })
            foreach (var v in new[] { parameters.V.Min, parameters.V.Evaluate(.5), parameters.V.Max })
                await GeometryAssert.Close(SurfacePointReference.Separation(evaluate(new(u, v)), target), solution.Distance, location);
    }

    private static async Task CheckNormal(SurfaceOfRevolution3d surface, Point3d target, SurfacePointSolution solution)
    {
        var uv = solution.Parameters.Min;
        var partials = new Vector3d[2];
        var point = surface.EvaluateStepDerivatives(uv.X, uv.Y, 1, partials);
        foreach (var tangent in partials)
        {
            var dot = (target.X - point.X) * tangent.X + (target.Y - point.Y) * tangent.Y + (target.Z - point.Z) * tangent.Z;
            await GeometryAssert.Close(dot, 0, "STEP normal connector is perpendicular to the tangent");
        }
    }

    private static bool Contains(Bounds2d candidate, Point2d uv, Bounds2d scale) =>
        candidate.U.Contains(uv.X, 1e-8 * scale.Width) && candidate.V.Contains(uv.Y, 1e-8 * scale.Height);

    private readonly record struct PointFixture(string Key, SurfaceOfRevolution3d Surface, SurfacePointQuery Query, int ExpectedCount,
        int? NativeCount = null, bool Single = false, double? Limit = null, Bounds2d? Domain = null);
}
