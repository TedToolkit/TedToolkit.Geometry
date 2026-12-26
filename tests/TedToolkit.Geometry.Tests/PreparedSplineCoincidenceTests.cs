namespace TedToolkit.Geometry.Tests;

internal sealed class PreparedSplineCoincidenceTests
{
    /// <summary>Ports non_injective_hom_roundtrip_distinct_planes_not_coincident through the original homogeneous chart.</summary>
    [Test]
    public async Task Should_reject_coincidence_of_distinct_homogeneous_planes_that_project_to_equal_cartesian_controls()
    {
        const double q = 1.515625;
        var first = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(Plane(q));
        var second = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(Plane(Math.BitIncrement(q)));
        await Assert.That(first.Surface.ControlPoints.SequenceEqual(second.Surface.ControlPoints)).IsTrue();
        await Assert.That(SurfaceIntersections.CertifyPreparedExactCoincidence(first, second).HasValue).IsFalse();
        var accepted = SurfaceIntersections.TryIntersectSplineTraces(first, second, 1e-7, out var result);
        if (accepted)
            await Assert.That(result!.Curves.ToArray().Any(piece => piece.IsCoincidentBoundary)).IsFalse();
        else
            await Assert.That(result).IsNull();

        static HomogeneousBSplineSurface Plane(double z) => new(1, 1,
            [new(new(0, 0, z), 3), new(new(0, 3, z), 3), new(new(3, 0, z), 3), new(new(3, 3, z), 3)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
    }

    /// <summary>The native original-source wavy bicubic projection collision remains unresolved.</summary>
    [Test]
    public async Task Should_not_emit_a_region_boundary_from_a_colliding_wavy_homogeneous_projection()
    {
        const double q = 1.515625;
        double[] knots = [0, 0, 0, 0, .5, 1, 1, 1, 1];
        var controls = new HomogeneousPoint3d[25];
        for (var i = 0; i < 5; i++)
        for (var j = 0; j < 5; j++)
        {
            var x = i / 4d;
            var y = j / 4d;
            var z = i == 2 && j == 2 ? q : 3 * (.3 * Math.Sin(3 * x) + .25 * Math.Cos(2.5 * y));
            controls[5 * i + j] = new(new(3 * x, 3 * y, z), 3);
        }
        var first = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(new(3, 3, controls, knots, knots));
        controls[12] = new(new(1.5, 1.5, Math.BitIncrement(q)), 3);
        var second = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(new(3, 3, controls, knots, knots));
        await Assert.That(first.Surface.ControlPoints.SequenceEqual(second.Surface.ControlPoints)).IsTrue();
        await Assert.That(SurfaceIntersections.CertifyPreparedExactCoincidence(first, second).HasValue).IsFalse();
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(first, second, 1e-7, out var result)).IsFalse();
        await Assert.That(result).IsNull();
    }

    /// <summary>The native scaled rational bicubic stays identical after exact degree elevation and axis remapping.</summary>
    [Test]
    public async Task Should_certify_and_trace_the_original_weighted_bicubic_across_different_exact_grids()
    {
        var controls = new HomogeneousPoint3d[20];
        for (var i = 0; i < 5; i++)
        for (var j = 0; j < 4; j++)
        {
            var x = -4d + 2 * i;
            var y = -3d + 2 * j;
            var z = 1 + .25 * x * x - .125 * y * y + .0625 * x * y;
            var w = (i + j) % 2 == 0 ? 1d : 2d;
            controls[4 * i + j] = new(new(x * w, y * w, z * w), w);
        }
        double[] uk = [0, 0, 0, 0, .5, 1, 1, 1, 1];
        double[] vk = [0, 0, 0, 0, 1, 1, 1, 1];
        var source = new HomogeneousBSplineSurface(3, 3, controls, uk, vk);
        var scaled = Array.ConvertAll(controls, p => new HomogeneousPoint3d(p.Numerator.Scale(4), 4 * p.Weight));
        var grid = new HomogeneousBSplineSurface(3, 3, scaled, uk, vk).DecomposeToBezierPatches();
        var left = grid[0, 0].ElevateBezierDegree(SurfaceParameterAxis.U, 4);
        var right = grid[1, 0].ElevateBezierDegree(SurfaceParameterAxis.U, 4);
        // Join the elevated Bézier nets with their common boundary row. Higher knot multiplicity
        // changes the representation while the exact tensor polynomial on both spans stays the same.
        var elevatedControls = new HomogeneousPoint3d[9 * 4];
        left.ControlPoints.CopyTo(elevatedControls);
        right.ControlPoints[4..].CopyTo(elevatedControls.AsSpan(20));
        var elevated = new HomogeneousBSplineSurface(4, 3, elevatedControls,
            [0, 0, 0, 0, 0, .5, .5, .5, .5, 1, 1, 1, 1, 1], vk);
        await Assert.That(elevatedControls.Any(p => p.Weight is 5 or 6 or 7)).IsTrue();
        var remapped = elevated.SwapUV().Reverse(SurfaceParameterAxis.U).Reparameterize(new(2, 4, 4, 8));
        var first = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source);
        var second = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(remapped);
        var proof = SurfaceIntersections.CertifyPreparedExactCoincidence(first, second);
        await Assert.That(proof.HasValue).IsTrue();
        var certified = proof.GetValueOrDefault();
        await Assert.That(certified.Map.Swap).IsTrue();
        await Assert.That(certified.Map.ReverseV).IsTrue();
        const double tolerance = 1e-7;
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(first, second, tolerance, out var intersection)).IsTrue();
        var result = intersection!;
        await Assert.That(result.Curves.Length).IsEqualTo(4);
        foreach (var trace in result.Curves.ToArray())
        {
            await Assert.That(trace.IsCoincidentBoundary).IsTrue();
            await Assert.That(trace.Curve.Knots.SequenceEqual(trace.FirstParameters.Knots)).IsTrue();
            await Assert.That(trace.Curve.Knots.SequenceEqual(trace.SecondParameters.Knots)).IsTrue();
            await Assert.That(trace.FirstParameters.Weights.IsEmpty).IsTrue();
            await Assert.That(trace.SecondParameters.Weights.IsEmpty).IsTrue();
            var clock = new ParameterInterval(trace.Curve.DomainStart, trace.Curve.DomainEnd);
            for (var i = 0; i <= 16; i++)
            {
                var t = clock.Evaluate(i / 16d);
                var position = trace.Curve.Evaluate(t);
                var a = trace.FirstParameters.Evaluate(t);
                var b = trace.SecondParameters.Evaluate(t);
                await Assert.That(source.Evaluate(a.X, a.Y).OffsetFrom(position).Length).IsLessThanOrEqualTo(tolerance);
                await Assert.That(remapped.Evaluate(b.X, b.Y).OffsetFrom(position).Length).IsLessThanOrEqualTo(tolerance);
            }
        }
    }

    /// <summary>Ports periodic_coincident_tube_cancels_seam and weighted_periodic_tube_cancels_seam.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_cancel_exact_projective_seams_and_keep_the_two_rim_parameter_visits(bool weighted)
    {
        Point2d[] ring = [new(1, 0), new(0, 1), new(-1, 0), new(0, -1), new(1, 0)];
        var controls = new HomogeneousPoint3d[10];
        for (var i = 0; i < ring.Length; i++)
        {
            var weight = weighted && i == ring.Length - 1 ? 2d : 1d;
            controls[2 * i] = new(new(weight * ring[i].X, weight * ring[i].Y, 0), weight);
            controls[2 * i + 1] = new(new(weight * ring[i].X, weight * ring[i].Y, 2 * weight), weight);
        }
        var source = new HomogeneousBSplineSurface(1, 1, controls, [0, 0, .25, .5, .75, 1, 1], [0, 0, 1, 1]);
        var first = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source);
        var second = SurfaceIntersections.PrepareHomogeneousSplineIntersectionPatch(source);
        await Assert.That(first.ClosedDirections.HasFlag(SurfaceSeamDirections.U)).IsEqualTo(!weighted);
        var proof = SurfaceIntersections.CertifyPreparedExactCoincidence(first, second);
        await Assert.That(proof.HasValue).IsTrue();
        await Assert.That(proof.GetValueOrDefault().CancelledSeamEdges).IsEqualTo((byte)10);
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(first, second, 1e-8, out var intersection)).IsTrue();
        var result = intersection!;
        await Assert.That(result.Curves.Length).IsEqualTo(2);
        foreach (var trace in result.Curves.ToArray())
        {
            await Assert.That(trace.IsCoincidentBoundary).IsTrue();
            var start = trace.Curve.Evaluate(trace.Curve.DomainStart);
            var end = trace.Curve.Evaluate(trace.Curve.DomainEnd);
            await Assert.That(start.OffsetFrom(end).Length).IsLessThan(1e-12);
            var a = trace.FirstParameters.Evaluate(trace.Curve.DomainStart);
            var b = trace.FirstParameters.Evaluate(trace.Curve.DomainEnd);
            await Assert.That(Math.Min(a.X, b.X)).IsEqualTo(0);
            await Assert.That(Math.Max(a.X, b.X)).IsEqualTo(1);
            for (var i = 0; i <= 16; i++)
            {
                var t = double.Lerp(trace.Curve.DomainStart, trace.Curve.DomainEnd, i / 16d);
                var point = trace.Curve.Evaluate(t);
                await Assert.That(Math.Min(Math.Abs(point.Z), Math.Abs(point.Z - 2))).IsLessThan(1e-12);
            }
        }
    }
}
