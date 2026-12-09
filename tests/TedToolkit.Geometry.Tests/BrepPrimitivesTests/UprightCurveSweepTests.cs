// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/tests/sweep_upright.rs and the pinned placed sweep refusal cases.

using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class UprightCurveSweepTests
{
    private static readonly Vector3d Up = new(0, 0, 1);

    [Test]
    [Arguments(0d)]
    [Arguments(3d)]
    public async Task Should_keep_the_authored_section_upright_and_close_the_native_loop(double lift)
    {
        var points = Enumerable.Range(0, 16).Select(index =>
        {
            var t = Math.Tau * index / 16;
            return new Point3d(10 * Math.Cos(t), 10 * Math.Sin(t), lift * Math.Cos(2 * t));
        }).ToArray();
        var path = BSplineCurve.InterpolateClosed(points);
        var origin = path.Evaluate(path.DomainStart);
        var profile = Line(origin, origin.Along(Up, 2));
        const double tolerance = 1e-4;
        var result = BrepPrimitives.CreateCurveSweep([profile], path,
            new(Tolerance: tolerance) { ProfileAtPathStart = true, UpDirection = new(0, 0, 5) });
        var side = result.SideFaces.ToArray().Single();
        var surface = result.Body.GetFace(side).Surface;

        foreach (var fraction in new[] { 0d, .25, .5, .75, 1 })
        {
            var parameter = double.Lerp(path.DomainStart, path.DomainEnd, fraction);
            var (point, velocity) = path.EvaluateWithDerivative(parameter);
            var tangent = velocity.Divide(velocity.Length);
            var projection = Up.Subtract(tangent.Scale(Up.Dot(tangent)));
            var expectedTop = point.Along(projection.Divide(projection.Length), 2);
            var bottom = surface.Evaluate(parameter, surface.DomainV.Start);
            var top = surface.Evaluate(parameter, surface.DomainV.End);
            var direction = top.OffsetFrom(bottom);
            await Assert.That(bottom.OffsetFrom(point).Length).IsLessThan(5 * tolerance);
            await Assert.That(top.OffsetFrom(expectedTop).Length).IsLessThan(5 * tolerance);
            await Assert.That(Math.Abs(direction.Dot(tangent))).IsLessThan(5 * tolerance);
            await Assert.That(direction.Dot(Up)).IsGreaterThan(0);
        }

        await Assert.That(result.Body.GetFaceEdgeIds(side).Length).IsEqualTo(3);
        await Assert.That(result.StartFaces.Length + result.EndFaces.Length).IsEqualTo(0);
        await Assert.That(result.Body.CheckTopology().Length).IsEqualTo(0);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_selected_edges_and_faces_on_the_same_upright_path(bool fromEdges)
    {
        var plane = new PlanarSurface3d(default, new(0, 1, 0), Up);
        var source = BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 1, 2));
        var face = new BrepFaceId(0);
        var edgeIds = source.GetFaceEdgeIds(face);
        var originalEdges = source.Edges.ToArray();
        var originalVertices = source.Vertices.ToArray();
        var profile = edgeIds.Select(id => BrepCurveGeometry.ToBoundedSpline(source.GetEdge(id), 1e-5)).ToArray();
        var path = PathWithHorizontalStart();
        var options = new CurveSweepOptions(CapEnds: true) { ProfileAtPathStart = true, UpDirection = Up };
        var result = fromEdges ? BrepPrimitives.CreateCurveSweepFromEdges(source, edgeIds, path, options) :
            BrepPrimitives.CreateCurveSweepFromFaces([(source, face)], path, options);
        var ordinary = BrepPrimitives.CreateCurveSweep(profile, path, options);
        ICurve3d[] placedProfile = profile;
        var placed = BrepPrimitives.CreatePlacedSweep(placedProfile, [path], SweepTransport.Upright, upDirection: Up);

        await Assert.That(result.SideFaces.Length).IsEqualTo(4);
        await Assert.That(result.StartFaces.Length).IsEqualTo(1);
        await Assert.That(result.EndFaces.Length).IsEqualTo(1);
        await Assert.That(result.Body.IsManifoldSolid).IsTrue();
        await Assert.That(result.Body.GetVolume(1e-8)).IsEqualTo(ordinary.Body.GetVolume(1e-8)).Within(1e-7);
        await Assert.That(result.Body.GetVolume(1e-8)).IsEqualTo(placed.Body.GetVolume(1e-8)).Within(1e-7);
        var placedVertices = placed.Body.Vertices.ToArray();
        foreach (var vertex in result.Body.Vertices.ToArray())
            await Assert.That(placedVertices.Any(other =>
                other.Point.OffsetFrom(vertex.Point).Length < 1e-8)).IsTrue();
        BrepConverter.ToRecord(result.Body).ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(source.Edges.SequenceEqual(originalEdges)).IsTrue();
        await Assert.That(source.Vertices.SequenceEqual(originalVertices)).IsTrue();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_an_upright_direction_along_a_modeled_tangent(bool interior)
    {
        var reference = await CurvatureSampleReference.Read();
        var key = interior ? "sweep-placed-upright-interior-parallel" : "sweep-placed-upright-start-parallel";
        await Assert.That(reference[key].SequenceEqual([0d, 3d])).IsTrue();
        var path = interior ? new BSplineCurve(2, [default, new(2, 1, 0), new(4, 0, 0)], [0, 0, 0, 1, 1, 1]) :
            PathWithHorizontalStart();
        var profile = Line(default, new(0, 0, 2));
        var options = new CurveSweepOptions { UpDirection = new(1, 0, 0) };
        await Assert.That(() => BrepPrimitives.CreateCurveSweep([profile], path, options)).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_apply_the_scale_field_in_the_upright_frame()
    {
        var path = Line(default, new(6, 0, 0));
        var profile = Line(default, new(0, 0, 2));
        var scale = new CurveSweepScale(path, Line(new(0, 2, 0), new(6, 4, 0)));
        var result = BrepPrimitives.CreateCurveSweep([profile], path, new() { UpDirection = Up }, scale);
        var surface = result.Body.GetFace(result.SideFaces[0]).Surface;
        await Assert.That(surface.Evaluate(surface.DomainU.Start, surface.DomainV.End).OffsetFrom(new(0, 0, 2)).Length)
            .IsLessThan(1e-7);
        await Assert.That(surface.Evaluate(surface.DomainU.End, surface.DomainV.End).OffsetFrom(new(6, 0, 4)).Length)
            .IsLessThan(1e-7);
    }

    [Test]
    public async Task Should_ignore_the_up_direction_for_translation()
    {
        var path = PathWithHorizontalStart();
        var profile = Line(default, new(0, 0, 2));
        var options = new CurveSweepOptions(TranslateProfile: true);
        var baseline = BrepPrimitives.CreateCurveSweep([profile], path, options);
        var translated = BrepPrimitives.CreateCurveSweep([profile], path,
            options with { UpDirection = new(double.NaN, 0, 0) });
        var expected = baseline.Body.GetFace(baseline.SideFaces[0]).Surface;
        var actual = translated.Body.GetFace(translated.SideFaces[0]).Surface;
        await Assert.That(actual.ControlPoints.SequenceEqual(expected.ControlPoints)).IsTrue();
        await Assert.That(actual.KnotsU.SequenceEqual(expected.KnotsU)).IsTrue();
    }

    private static BSplineCurve PathWithHorizontalStart() =>
        new(3, [default, new(2, 0, 0), new(4, 2, 1), new(6, 3, 0)], [0, 0, 0, 0, 1, 1, 1, 1]);

    private static BSplineCurve Line(Point3d a, Point3d b) => new LineSegment3d(a, b).ToBSplineCurve();
}
