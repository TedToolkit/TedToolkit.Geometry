using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class ProjectCurveTests
{
    /// <summary>Verifies signed projection reach, clipping at a hole, and both branches of a cylindrical projection.</summary>
    [Test]
    [Arguments("through")]
    [Arguments("reversed")]
    [Arguments("limited")]
    [Arguments("short")]
    [Arguments("oblique")]
    [Arguments("hole")]
    [Arguments("cylinder")]
    public async Task Should_match_the_pinned_projected_curves(string scenario)
    {
        var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 6, 4);
        if (scenario == "hole")
        {
            var hole = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(2, 1, 0)), 2, 2);
            body = Brep.BooleanPlanar(body, hole, PlanarBooleanOperation.Difference);
        }
        else if (scenario == "cylinder")
            body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4);

        var source = scenario == "cylinder" ? new LineSegment3d(new(-1, -4, 2), new(1, -4, 2)) : new(new(-2, 2, -3), new(8, 2, -3));
        var direction = scenario switch
        {
            "reversed" => new Vector3d(0, 0, -1),
            "oblique" => new(0, 1, 2),
            "cylinder" => new(0, 1, 0),
            _ => new(0, 0, 4),
        };
        double? distance = scenario switch { "limited" => 4, "short" => 2, _ => null };
        var projected = BrepOperations.ProjectCurve(BrepConverter.ToRecord(body), CurveConverter.ToRecord(source), direction, distance,
            tolerance: 1e-6);
        var native = (await CurvatureSampleReference.Read())[$"directed-projection-{scenario}"];
        await IntersectBoundaryTests.CheckSpatialGeometry(projected.Select(item =>
            (item.Curve, new ParameterInterval(item.Curve.DomainStart, item.Curve.DomainEnd))).ToArray(), [],
            [native[0] > 0 ? 1 : 0, native[0], 0, .. native.Skip(1)], 1e-6);
        await Assert.That(direction.TryNormalizeDirection(out var unit)).IsTrue();
        foreach (var result in projected)
        {
            var support = body.GetFace(result.Face).Surface;
            var interval = new ParameterInterval(result.Curve.DomainStart, result.Curve.DomainEnd);
            foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
            {
                var parameter = interval.Evaluate(fraction);
                var point = result.Curve.Evaluate(parameter);
                var uv = result.FaceParameters.Evaluate(parameter);
                var from = result.ProjectionParameters.Evaluate(parameter);
                await Assert.That(support.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThanOrEqualTo(1e-7);
                await Assert.That(source.Evaluate(from.X).Along(unit, from.Y).OffsetFrom(point).Length).IsLessThanOrEqualTo(1e-7);
                if (distance is { } limit)
                {
                    await Assert.That(from.Y).IsGreaterThanOrEqualTo(0);
                    await Assert.That(from.Y).IsLessThanOrEqualTo(limit);
                }
            }
        }
    }

    /// <summary>Verifies a selected face excludes the other projected faces of the same body.</summary>
    [Test]
    public async Task Should_respect_the_face_selection_and_the_sign_of_a_finite_distance()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 6, 4, 1);
        var top = body.ClassifyPoint(new(3, 2, 1)).Boundary!.Value.Face!.Value;
        var source = new LineSegment3d(new(-2, 2, -3), new(8, 2, -3));
        var record = BrepConverter.ToRecord(body);
        var curve = CurveConverter.ToRecord(source);
        var selected = BrepOperations.ProjectCurve(record, curve, new(0, 0, 1), faces: [top]);
        await Assert.That(selected.Length).IsEqualTo(1);
        await Assert.That(selected[0].Face).IsEqualTo(top);
        await Assert.That(BrepOperations.ProjectCurve(record, curve, new(0, 0, 1), distance: -10, faces: [top]).Length).IsEqualTo(0);
        await Assert.That(() => BrepOperations.ProjectCurve(record, curve, new(0, 0, 1e-13))).Throws<ArgumentException>();
    }
}
