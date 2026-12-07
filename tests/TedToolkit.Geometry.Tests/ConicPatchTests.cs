using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class ConicPatchTests
{
    private static readonly Frame3d Frame = Frame3d.TryCreate(new(3, -2, 4), new(0, 1, 0), new(-.6, 0, .8), out var frame)
        ? frame
        : throw new InvalidOperationException("The test axes must define a frame.");

    [Test]
    [Arguments("full-cylinder", 3d, 3d, 7d, 20d, 20d, CircularSplineDegree.Quintic, SurfaceParameterAxis.U)]
    [Arguments("frustum", 3d, 1.5d, -5d, -30d, 220d, CircularSplineDegree.Quartic, SurfaceParameterAxis.V)]
    [Arguments("top-apex", 3d, 0d, 7d, 315d, 90d, CircularSplineDegree.Quadratic, SurfaceParameterAxis.U)]
    [Arguments("base-apex", 1e-7, 3d, 7d, 15d, 195d, CircularSplineDegree.Quintic, SurfaceParameterAxis.V)]
    public async Task Should_match_native_chart_and_preserve_each_circular_section(string scenario, double baseRadius, double topRadius,
        double height, double start, double end, CircularSplineDegree degree, SurfaceParameterAxis angularAxis)
    {
        var record = SurfaceOperations.CreateConicPatch(Frame, baseRadius, topRadius, height, Radians(start), Radians(end), degree, angularAxis);
        var surface = (BSplineSurface)SurfaceConverter.ToKernel(record);
        var native = (await LoftCircleMatchingTests.ReadNative())["conic-patch-" + scenario];
        var bounds = surface.ActiveSurfaceBounds;
        var angularInU = angularAxis == SurfaceParameterAxis.U;
        var parityTolerance = degree == CircularSplineDegree.Quintic ? 2e-7 : 1e-8;
        await Assert.That(bounds.Min.X).IsEqualTo(native[0]).Within(parityTolerance);
        await Assert.That(bounds.Min.Y).IsEqualTo(native[1]).Within(parityTolerance);
        await Assert.That(bounds.Max.X).IsEqualTo(native[2]).Within(parityTolerance);
        await Assert.That(bounds.Max.Y).IsEqualTo(native[3]).Within(parityTolerance);
        await Assert.That(angularInU ? surface.DegreeU : surface.DegreeV).IsEqualTo((int)degree);
        await Assert.That(angularInU ? surface.DegreeV : surface.DegreeU).IsEqualTo(1);
        await Assert.That(surface.Weights.IsEmpty).IsFalse();

        var index = 4;
        foreach (var u in new[] { 0d, .137, .4002, .723, 1 })
            foreach (var v in new[] { 0d, .193, .4002, .834, 1 })
            {
                var point = surface.Evaluate(bounds.Min.X + bounds.Width * u, bounds.Min.Y + bounds.Height * v);
                var expected = new Point3d(native[index], native[index + 1], native[index + 2]);
                await Assert.That(point.OffsetFrom(expected).Length).IsLessThan(parityTolerance);
                var local = Frame.ToLocal(point);
                var axial = angularInU ? v : u;
                var radius = double.Lerp(baseRadius > 1e-7 ? baseRadius : 0, topRadius > 1e-7 ? topRadius : 0, axial);
                await Assert.That(local.Z).IsEqualTo(height * axial).Within(1e-11);
                await Assert.That(double.Hypot(local.X, local.Y)).IsEqualTo(radius).Within(1e-11);
                index += 3;
            }

        var atBottom = angularInU ? surface.CreateIsoCurveAtV(0) : surface.CreateIsoCurveAtU(0);
        var atTop = angularInU ? surface.CreateIsoCurveAtV(1) : surface.CreateIsoCurveAtU(1);
        await Assert.That(atTop.Weights.SequenceEqual(atBottom.Weights)).IsTrue();
        if (scenario == "full-cylinder")
            await Assert.That(atBottom.Evaluate(atBottom.DomainStart).OffsetFrom(atBottom.Evaluate(atBottom.DomainEnd)).Length).IsLessThan(1e-10);
        if (scenario == "top-apex")
            await Assert.That(atTop.ControlPoints.IndexOfAnyExcept(atTop.ControlPoints[0])).IsEqualTo(-1);
        if (scenario == "base-apex")
            await Assert.That(atBottom.ControlPoints.IndexOfAnyExcept(atBottom.ControlPoints[0])).IsEqualTo(-1);
    }

    [Test]
    public async Task Should_refuse_doubly_collapsed_sections_and_invalid_axes()
    {
        var native = (await LoftCircleMatchingTests.ReadNative())["conic-patch-refusals"];
        await Assert.That(native).IsEquivalentTo(new[] { 1d, 1d, 1d });
        await Assert.That(() => SurfaceOperations.CreateConicPatch(Frame, 0, 0, 7)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceOperations.CreateConicPatch(Frame, 2, 1, 7, angularAxis: (SurfaceParameterAxis)42))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceOperations.CreateConicPatch(Frame, 2, 1, 7, degree: (CircularSplineDegree)3))
            .Throws<ArgumentOutOfRangeException>();
    }

    private static double Radians(double degrees) => degrees * (Math.PI / 180);
}
