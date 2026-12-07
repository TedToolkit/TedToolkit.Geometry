using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class SplineSheetControlNetEditTests
{
    private const double Tolerance = 1e-7;
    private static readonly BrepFaceUse NaturalFace = new(new(0), false);
    private static readonly Vector3d Delta = new(.125, -.25, .5);

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_transport_edges_and_trims_on_an_edited_whole_spline(bool sphere, bool soft)
    {
        var reference = await CurvatureSampleReference.Read();
        var source = sphere ? SphereSheet(SurfaceControlNetEditTests.ReadSphereSpline(reference)) : OpenSheet();
        var input = BrepConverter.ToRecord(source);
        var moved = (sphere, soft) switch
        {
            (false, false) => BrepOperations.SetSplineSheetControlPoints(input,
                [new(new(1, 2), new(1, 2, 1)), new(new(3, 3), new(3, 3, 1))]),
            (false, true) => BrepOperations.MoveSplineSheetControlLines(input, SurfaceParameterAxis.U, [0, 3], Delta, new(2)),
            (true, false) => BrepOperations.SetSplineSheetControlPoints(input,
                [new(new(0, 0), new(0, 0, -4)), new(new(3, 0), new(.125, -.25, -5))]),
            (true, true) => BrepOperations.MoveSplineSheetControlPoints(input, [new(0, 0), new(1, 2)], Delta,
                new(2, SurfaceControlFalloffShape.Smooth)),
        };
        var key = $"surface-cv-{(sphere ? "sphere" : "open")}-{(soft ? "displaced" : "absolute")}";
        var edited = BrepConverter.ToKernel(moved);
        var surface = (BSplineSurface)SurfaceConverter.ToKernel(BrepOperations.GetSplineSheetControlSurface(moved));
        await SurfaceControlNetEditTests.CheckValues(SurfaceControlNetEditTests.EncodeNet(surface), reference[key], 2e-12);
        await SurfaceControlNetEditTests.CheckValues(
            [edited.Vertices.Length, edited.Edges.Length, edited.Loops[0].Edges.Length], reference[key + "-boundary"], 0);
        await Assert.That(edited.Tolerance).IsEqualTo(Tolerance);
        await Assert.That(edited.Shells[0].Faces.Length).IsEqualTo(2);
        await Assert.That(edited.Loops[0].TrimCount).IsEqualTo(source.Loops[0].TrimCount);
        for (var i = 0; i < source.Loops[0].TrimCount; i++)
        {
            var before = source.GetLoopTrim(NaturalFace, new(0), i);
            var after = edited.GetLoopTrim(NaturalFace, new(0), i);
            await Assert.That(after.Edge).IsEqualTo(before.Edge);
            await Assert.That(after.SingularVertex).IsEqualTo(before.SingularVertex);
            await Assert.That(after.IsReversed).IsEqualTo(before.IsReversed);
            var trim = after.ParameterCurve;
            if (after.Edge is { } edgeId)
            {
                var edge = edited.GetEdge(edgeId);
                var certified = edge.Curve.TryBoundLiftGap(trim, surface, out var gap, edge.Interval, sufficientBound: Tolerance);
                await Assert.That(certified).IsTrue().Because($"trim {i}");
                await Assert.That(gap).IsLessThanOrEqualTo(Tolerance).Because($"trim {i}");
            }
            else
            {
                var vertex = edited.GetVertex(after.SingularVertex!.Value);
                var uv = trim.Evaluate((trim.DomainStart + trim.DomainEnd) * .5);
                await Assert.That(surface.Evaluate(uv.X, uv.Y).OffsetFrom(vertex.Point).Length).IsLessThan(2e-12);
            }
        }
    }

    [Test]
    public async Task Should_refuse_a_clipped_boundary_or_a_replacement_that_breaks_a_shared_pole()
    {
        var open = OpenSheet();
        var half = open.Faces[0].NurbsForm.Extract(new Bounds2d(0, 0, .5, 1));
        await Assert.That(() => open.WithSplineSheetControlSurface(half)).Throws<ArgumentException>();
        var trimmed = new Brep(open.Vertices.ToArray(), open.Edges.ToArray(), open.Loops.ToArray(),
            [new(open.Faces[0].NurbsForm, [new(0)], false, modeledDomain: half.ActiveSurfaceBounds)],
            open.Shells.ToArray(), open.Regions.ToArray(), Tolerance);
        await Assert.That(() => trimmed.GetSplineSheetControlSurface()).Throws<NotSupportedException>();

        var sphere = SurfaceControlNetEditTests.ReadSphereSpline(await CurvatureSampleReference.Read());
        var sheet = SphereSheet(sphere);
        var controls = sphere.ControlPoints.ToArray();
        controls[5] = new(.125, -.25, -5);
        var broken = BSplineSurface.CreateUnclamped(sphere.DegreeU, sphere.DegreeV, controls, sphere.KnotsU, sphere.KnotsV, sphere.Weights);
        await Assert.That(() => sheet.WithSplineSheetControlSurface(broken)).Throws<ArithmeticException>();
    }

    [Test]
    public async Task Should_record_the_deviation_of_an_edited_tolerant_seam()
    {
        var sphere = SurfaceControlNetEditTests.ReadSphereSpline(await CurvatureSampleReference.Read());
        var sheet = SphereSheet(sphere);
        var controls = sphere.ControlPoints.ToArray();
        controls[2] = controls[2] with { X = controls[2].X + Tolerance / 8 };
        var replacement = BSplineSurface.CreateUnclamped(sphere.DegreeU, sphere.DegreeV, controls,
            sphere.KnotsU, sphere.KnotsV, sphere.Weights);
        var moved = sheet.WithSplineSheetControlSurface(replacement);
        var edge = moved.Edges[0];
        var (u0, u1) = replacement.DomainU;
        var sampleGap = replacement.Evaluate(u0, .5).OffsetFrom(replacement.Evaluate(u1, .5)).Length;
        await Assert.That(sampleGap).IsGreaterThan(0);
        await Assert.That(edge.Tolerance).IsGreaterThanOrEqualTo(sampleGap - 1e-14);
        await Assert.That(edge.Tolerance).IsLessThanOrEqualTo(Tolerance);
    }

    private static Brep OpenSheet()
    {
        var rectangle = BrepPrimitives.CreateRectangularSplineSheet(SurfaceControlNetEditTests.Grid(rational: true), null);
        var edges = rectangle.Loops[0].Edges.ToArray();
        return new(rectangle.Vertices.ToArray(), rectangle.Edges.ToArray(),
            [new BrepLoop([edges[1], edges[2], edges[3], edges[0]])], rectangle.Faces.ToArray(),
            rectangle.Shells.ToArray(), rectangle.Regions.ToArray(), Tolerance);
    }

    private static Brep SphereSheet(BSplineSurface surface)
    {
        var (u0, u1) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        var seam = surface.CreateIsoCurveAtU(u1);
        var vertices = new BrepVertex[] { new(seam.Evaluate(v0)), new(seam.Evaluate(v1)) };
        var edges = new BrepEdge[] { new(seam, new(v0, v1), new(0), new(1)) };
        Point3d a = new(u0, v0, 0), b = new(u1, v0, 0), c = new(u1, v1, 0), d = new(u0, v1, 0);
        BrepTrim[] trims =
            [new(null, new(0), false, new LineSegment3d(a, b)), new(new(0), null, false, new LineSegment3d(b, c)),
                new(null, new(1), false, new LineSegment3d(c, d)), new(new(0), null, true, new LineSegment3d(a, d))];
        return new(vertices, edges, [new(trims)], [new(surface, [new(0)])],
            [new(new(0), [NaturalFace, new(new(0), true)])], [new(true, [new(0)])], Tolerance);
    }
}
