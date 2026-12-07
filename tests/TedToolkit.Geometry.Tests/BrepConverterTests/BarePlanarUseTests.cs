// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-convert/tests/brep.rs::bare_uses_come_back_with_the_kernels_trims.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class BarePlanarUseTests
{
    /// <summary>Restores the four lines of the pinned square sheet from zero placeholders.</summary>
    [Test]
    public async Task Should_round_trip_the_pinned_square_with_its_recovered_trims()
    {
        var square = Square();
        EdgeUseReferenceRecord[] uses = [new(0, 0, 0, false), new(0, 0, 1, false), new(0, 0, 2, false), new(0, 0, 3, false)];
        var input = WithPlaceholders(square, uses);
        var before = JsonSerializer.Serialize(input);

        await Assert.That(BrepConverter.TryRecoverBarePlanarUses(input, uses, out var recovered)).IsTrue();

        var record = recovered!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(JsonSerializer.Serialize(square));
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var roundTrip = BrepConverter.ToRecordWithRadialUses(body);
        roundTrip.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 4, 4));
        await Assert.That(body.GetSurfaceArea()).IsEqualTo(9d).Within(1e-9);
        await Assert.That(JsonSerializer.Serialize(roundTrip.Loops)).IsEqualTo(JsonSerializer.Serialize(square.Loops));
        await Assert.That(JsonSerializer.Serialize(roundTrip.Edges)).IsEqualTo(JsonSerializer.Serialize(square.Edges));
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    /// <summary>Keeps the selected edge's direction and bounded parameters, with the other trim records intact.</summary>
    [Test]
    public async Task Should_restore_only_the_selected_reversed_occurrence_on_its_active_interval()
    {
        var square = Square();
        var edge = square.Edges[1] with
        {
            Curve = new SegmentRecord(new(3, 4.5, 0), new(3, -1.5, 0)),
            Start = .25,
            End = .75,
            StartVertex = 2,
            EndVertex = 1,
            Uses = [new(0, 0, 1, true)],
        };
        var loop = square.Loops[0];
        var extended = loop.Trims[0] with
        {
            ParameterCurve = new SplineCurve2dRecord(1, [new(-3, 0), new(6, 0)], [-1, -1, 2, 2]),
            ParameterInterval = new(0, 1),
        };
        var reversed = loop.Trims[1] with
        {
            ParameterCurve = new SplineCurve2dRecord(1, [new(3, 3), new(3, 0)], [.25, .25, .75, .75]),
            IsReversed = true,
        };
        var expected = square with
        {
            Edges = square.Edges.SetItem(1, edge),
            Loops = [loop with { Trims = loop.Trims.SetItem(0, extended).SetItem(1, reversed) }],
        };
        EdgeUseReferenceRecord[] selected = [new(0, 0, 1, true)];
        var input = WithPlaceholders(expected, selected);

        await Assert.That(BrepConverter.TryRecoverBarePlanarUses(input, selected, out var recovered)).IsTrue();

        var record = recovered!;
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(JsonSerializer.Serialize(expected));
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var face = body.GetFace(new(0));
        var trim = body.GetLoop(face.Loops[0]).GetTrim(1);
        var spatial = body.GetEdge(new(1));
        await Assert.That(trim.IsReversed).IsTrue();
        for (var i = 0; i <= 4; i++)
        {
            var parameter = spatial.Interval.Evaluate(i / 4d);
            var uv = trim.ParameterCurve.Evaluate(parameter);
            await Assert.That(face.Plane!.Evaluate(uv.X, uv.Y)).IsEqualTo(spatial.Curve.Evaluate(parameter));
        }
        await Assert.That(body.GetSurfaceArea()).IsEqualTo(9d).Within(1e-9);
    }

    /// <summary>Recovers both planar trims of a shared rational arc on the intrinsic interval in each face chart.</summary>
    [Test]
    public async Task Should_recover_opposite_planar_uses_of_a_trimmed_rational_arc()
    {
        var input = SharedArcSheet();
        EdgeUseReferenceRecord[] uses = [new(0, 0, 1, false), new(1, 0, 0, true)];
        var before = JsonSerializer.Serialize(input);
        const double tolerance = 1e-6;

        await Assert.That(BrepConverter.TryRecoverBarePlanarUses(input, uses, out var recovered, tolerance)).IsTrue();

        var record = recovered!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(record with { Loops = input.Loops })).IsEqualTo(before);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((2, 6, 5));
        await Assert.That(body.GetSurfaceArea(1e-9)).IsEqualTo(42000d / 1369).Within(1e-6);
        var spatial = body.GetEdge(new(0));
        await Assert.That(spatial.Interval).IsEqualTo(new ParameterInterval(5, 9));
        await Assert.That(body.TryBoundEdgeTrimGap(new(0), tolerance, out var gap)).IsTrue();
        await Assert.That(gap).IsLessThanOrEqualTo(tolerance);

        foreach (var use in uses)
        {
            var face = record.Faces[use.Face];
            var originalTrims = input.Loops[face.Loops[use.LoopIndex]].Trims;
            var recoveredTrims = record.Loops[face.Loops[use.LoopIndex]].Trims;
            for (var i = 0; i < originalTrims.Length; i++)
                if (i != use.TrimIndex)
                    await Assert.That(JsonSerializer.Serialize(recoveredTrims[i])).IsEqualTo(JsonSerializer.Serialize(originalTrims[i]));

            var trim = recoveredTrims[use.TrimIndex];
            await Assert.That(trim.IsReversed).IsEqualTo(use.IsUpper);
            await Assert.That(trim.ParameterInterval).IsNull();
            var uvRecord = (HomogeneousSplineCurve2dRecord)trim.ParameterCurve;
            await Assert.That(uvRecord.Degree).IsEqualTo(2);
            await Assert.That(uvRecord.Knots.AsSpan().SequenceEqual([5d, 5, 5, 9, 9, 9])).IsTrue();
            var uv = UvCurveConverter.ToKernel(uvRecord);
            var xOffset = use.Face == 0 ? 0d : 2d;
            await Assert.That(uv.Evaluate(5).X).IsEqualTo(175d / 37 - xOffset).Within(1e-12);
            await Assert.That(uv.Evaluate(5).Y).IsEqualTo(-60d / 37).Within(1e-12);
            await Assert.That(uv.Evaluate(7).X).IsEqualTo(5 - xOffset).Within(1e-12);
            await Assert.That(uv.Evaluate(7).Y).IsEqualTo(0d).Within(1e-12);
            await Assert.That(uv.Evaluate(9).X).IsEqualTo(175d / 37 - xOffset).Within(1e-12);
            await Assert.That(uv.Evaluate(9).Y).IsEqualTo(60d / 37).Within(1e-12);
        }
    }

    /// <summary>Recovers a full rational circle with one seam and preserves its intrinsic quarter stations.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_recover_a_full_rational_bare_circle_without_retiming_its_seam(bool reversed)
    {
        const double tolerance = 1e-6;
        var input = ClosedRationalSheet(reversed: reversed);
        var before = JsonSerializer.Serialize(input);
        EdgeUseReferenceRecord[] uses = [new(0, 0, 0, reversed)];
        await Assert.That(BrepConverter.TryRecoverBarePlanarUses(input, uses, out var result, tolerance)).IsTrue();

        var record = result!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(record with { Loops = input.Loops })).IsEqualTo(before);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        var trim = record.Loops.Single().Trims.Single();
        await Assert.That(trim.IsReversed).IsEqualTo(reversed);
        await Assert.That(trim.ParameterInterval).IsNull();
        var uvRecord = (HomogeneousSplineCurve2dRecord)trim.ParameterCurve;
        await Assert.That(uvRecord.Degree).IsEqualTo(2);
        await Assert.That(uvRecord.Controls.Length).IsEqualTo(9);
        await Assert.That(uvRecord.Knots.AsSpan().SequenceEqual([3d, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 7])).IsTrue();

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 1, 1));
        var edge = body.GetEdge(new(0));
        await Assert.That(edge.StartVertex).IsEqualTo((BrepVertexId?)new BrepVertexId(0));
        await Assert.That(edge.EndVertex).IsEqualTo(edge.StartVertex);
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(3, 7));
        await Assert.That(body.TryBoundEdgeTrimGap(new(0), tolerance, out var gap)).IsTrue();
        await Assert.That(gap).IsLessThanOrEqualTo(tolerance);

        var plane = body.GetFace(new(0)).Plane!;
        var uv = UvCurveConverter.ToKernel(uvRecord);
        Point3d[] stations = [new(13, 11, 2), new(8, 16, 2), new(3, 11, 2), new(8, 6, 2), new(13, 11, 2)];
        for (var i = 0; i < stations.Length; i++)
        {
            var parameter = i + 3d;
            var side = i == 4 ? SplineKnotSide.Left : SplineKnotSide.Right;
            var point = uv.Evaluate(parameter, side);
            await Assert.That(point.X).IsEqualTo(stations[i].X - 2).Within(1e-12);
            await Assert.That(point.Y).IsEqualTo((stations[i].Y - 3) * (reversed ? -1 : 1)).Within(1e-12);
            await Assert.That(plane.Evaluate(point.X, point.Y).OffsetFrom(stations[i]).Length).IsLessThan(1e-12);
            await Assert.That(edge.Curve.Evaluate(parameter, side).OffsetFrom(stations[i]).Length).IsLessThan(1e-12);
        }
        await Assert.That(uv.Evaluate(3)).IsEqualTo(uv.Evaluate(7, SplineKnotSide.Left));

        var sense = reversed ? -1 : 1;
        var signedArea = OdeIntegrator.IntegrateScalar(3, 7, 1e-10, parameter =>
        {
            var (point, derivative) = uv.EvaluateWithDerivative(parameter);
            return sense * (point.X * derivative.Y - point.Y * derivative.X) / 2;
        });
        await Assert.That(signedArea).IsEqualTo(25 * Math.PI).Within(1e-6);
        await Assert.That(body.GetSurfaceArea(1e-9)).IsEqualTo(25 * Math.PI).Within(1e-6);
    }

    /// <summary>Refuses closed-looking trim inputs without the exact full circular carrier and seam.</summary>
    [Test]
    [Arguments("ellipse", 1e-6)]
    [Arguments("partial", 1e-6)]
    [Arguments("wrong-seam", 1e-6)]
    [Arguments("wrong-seam", 3d)]
    [Arguments("backtrack", 1e-6)]
    public async Task Should_refuse_an_uncertified_closed_bare_quadratic(string variant, double tolerance)
    {
        var input = ClosedRationalSheet(variant);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var before = JsonSerializer.Serialize(input);
        EdgeUseReferenceRecord[] uses = [new(0, 0, 0, false)];

        await Assert.That(BrepConverter.TryRecoverBarePlanarUses(input, uses, out var result, tolerance)).IsFalse();

        await Assert.That(result).IsNull();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    /// <summary>Verifies that flipping only a trim's use reverses its outer boundary in either plane chart.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_clockwise_outer_loop_even_on_a_reflected_plane(bool reflected)
    {
        var source = ClosedRationalSheet(reversed: reflected);
        var use = new EdgeUseReferenceRecord(0, 0, 0, !reflected);
        var input = source with
        {
            Edges = [source.Edges[0] with { Uses = [use] }],
            Loops = [source.Loops[0] with { Trims = [source.Loops[0].Trims[0] with { IsReversed = !reflected }] }],
        };
        input.ValidateTopology(requireMatchingTrimParameters: true);

        await Assert.That(BrepConverter.TryRecoverBarePlanarUses(input, [use], out var result, 1e-6)).IsFalse();

        await Assert.That(result).IsNull();
    }

    /// <summary>Refuses a recovered UV seam that exceeds the authored vertex tolerance when lifted.</summary>
    [Test]
    public async Task Should_refuse_a_lifted_bare_circle_seam_outside_the_vertex_zone()
    {
        const double tolerance = 3;
        var source = ClosedRationalSheet();
        var face = source.Faces[0];
        var planeRecord = (PlaneSurfaceRecord)face.Plane!;
        var shiftedRecord = planeRecord with { Origin = new(2, 3, 2.001) };
        var input = source with { Faces = [face with { Plane = shiftedRecord }] };
        input.ValidateTopology(requireMatchingTrimParameters: true);

        var plane = SurfaceConverter.ReadPlane(shiftedRecord);
        var curve = BrepConverter.ReadCurve(input.Edges[0].Curve);
        var vertex = new Point3d(13, 11, 2);
        await Assert.That(curve.Evaluate(3)).IsEqualTo(vertex);
        await Assert.That(SurfaceParameterCurves.TryRecoverExact(plane, new(curve, new(3, 7)), out var candidate, tolerance))
            .IsTrue();
        var uv = candidate!.Evaluate(3);
        await Assert.That(plane.Evaluate(uv.X, uv.Y).OffsetFrom(vertex).Length).IsEqualTo(.001).Within(1e-12);

        await Assert.That(BrepConverter.TryRecoverBarePlanarUses(input, [new(0, 0, 0, false)], out var result, tolerance))
            .IsFalse();
        await Assert.That(result).IsNull();
    }

    /// <summary>Refuses noncircular controls even when the radius is small relative to their translation.</summary>
    [Test]
    public async Task Should_refuse_a_tiny_overshooting_quarter_form_far_from_the_origin()
    {
        const double origin = 1_099_511_627_776;
        const double radius = 1d / 1024;
        var unit = ConicSplineForm.CreateUnitQuarterArcs(0, 4).Reparameterize(new(3, 7));
        var centered = unit.TransformAffine(new(new(origin, origin, 0), new(radius, 0, 0), new(0, radius, 0), new(0, 0, 1)));
        var enlarged = unit.TransformAffine(new(new(origin, origin, 0), new(2 * radius, 0, 0), new(0, 2 * radius, 0), new(0, 0, 1)));
        var controls = centered.ControlPoints.ToArray();
        for (var i = 1; i < controls.Length; i += 2)
            controls[i] = enlarged.ControlPoints[i];
        var carrier = new HomogeneousBSplineCurve(2, controls, centered.Knots);
        var input = ClosedRationalSheet((HomogeneousSplineCurveRecord)BrepConverter.WriteCurve(carrier),
            new(origin + radius, origin, 0), new(origin, origin, 0), 7, reversed: false);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var middle = carrier.Evaluate(3.5);
        await Assert.That(middle.OffsetFrom(new(origin, origin, 0)).Length).IsGreaterThan(1.25 * radius);

        await Assert.That(BrepConverter.TryRecoverBarePlanarUses(input, [new(0, 0, 0, false)], out var result, 3)).IsFalse();

        await Assert.That(result).IsNull();
    }

    /// <summary>Refuses recovery when the second face cannot lift its shared arc, without publishing the first trim.</summary>
    [Test]
    public async Task Should_refuse_a_shared_arc_atomically_when_one_face_cannot_lift_it()
    {
        var input = SharedArcSheet(secondFaceHeight: 1);
        EdgeUseReferenceRecord[] uses = [new(0, 0, 1, false), new(1, 0, 0, true)];
        var before = JsonSerializer.Serialize(input);

        await Assert.That(BrepConverter.TryRecoverBarePlanarUses(input, uses, out var recovered)).IsFalse();

        await Assert.That(recovered).IsNull();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    /// <summary>Refuses a planar circular arc whose intrinsic angles cannot be stored as the same-parameter UV spline.</summary>
    [Test]
    public async Task Should_refuse_bare_circles_with_angular_parameters()
    {
        var input = SharedArcSheet(angular: true);
        EdgeUseReferenceRecord[] uses = [new(0, 0, 1, false), new(1, 0, 0, true)];

        await Assert.That(BrepConverter.TryRecoverBarePlanarUses(input, uses, out var recovered)).IsFalse();

        await Assert.That(recovered).IsNull();
    }

    /// <summary>Refuses a positive-weight quadratic whose distinct model endpoints project to one point.</summary>
    [Test]
    public async Task Should_refuse_a_rational_arc_with_coincident_projected_endpoints()
    {
        var sheet = PlanarSheet(default, [default, new(0, 0, 1e-8), new(3, 0, 0), new(3, 3, 0), new(0, 3, 0)]);
        double[] knots = [5, 5, 5, 9, 9, 9];
        var source = new HomogeneousSplineCurveRecord(2, [new(default, 1), new(new(0, 1, 0), 1), new(new(0, 0, 1e-8), 1)], [.. knots]);
        var edge = sheet.Edges[0] with { Curve = source, Start = 5, End = 9 };
        EdgeUseReferenceRecord[] uses = [new(0, 0, 0, false)];
        var input = WithPlaceholders(sheet with { Edges = sheet.Edges.SetItem(0, edge) }, uses);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var curve = new HomogeneousBSplineCurve(2, [new(default, 1), new(new(0, 1, 0), 1), new(new(0, 0, 1e-8), 1)], knots);
        await Assert.That(SurfaceParameterCurves.TryRecoverExact(plane, new(curve, new(5, 9)), out var projected)).IsTrue();
        var candidate = projected!;
        await Assert.That(candidate.Evaluate(5)).IsEqualTo(candidate.Evaluate(9));
        await Assert.That(candidate.Evaluate(7).Y).IsEqualTo(.5);

        await Assert.That(BrepConverter.TryRecoverBarePlanarUses(input, uses, out var recovered)).IsFalse();

        await Assert.That(recovered).IsNull();
    }

    /// <summary>Requires unique valid occurrences in face, loop, and trim order before publishing any change.</summary>
    [Test]
    [Arguments("unsorted")]
    [Arguments("duplicate")]
    [Arguments("bad-index")]
    [Arguments("bad-direction")]
    public async Task Should_reject_malformed_selection_without_changing_the_input(string kind)
    {
        EdgeUseReferenceRecord first = new(0, 0, 0, false);
        EdgeUseReferenceRecord next = new(0, 0, 1, false);
        var input = WithPlaceholders(Square(), [first, next]);
        var before = JsonSerializer.Serialize(input);
        EdgeUseReferenceRecord[] invalid = kind switch
        {
            "unsorted" => [next, first],
            "duplicate" => [first, first],
            "bad-index" => [first, new(0, 0, 4, false)],
            "bad-direction" => [first, next with { IsUpper = true }],
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };

        await Assert.That(() => BrepConverter.TryRecoverBarePlanarUses(input, invalid, out _)).Throws<ArgumentException>();

        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    /// <summary>Refuses a collapsed segment or one that cannot be lifted from the plane within tolerance.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_spatial_segment_that_cannot_define_a_planar_trim(bool collapsed)
    {
        var square = Square();
        var segment = collapsed ? new SegmentRecord(default, default) : new SegmentRecord(new(0, 0, 1), new(3, 0, 1));
        var first = square.Edges[0] with { Curve = segment };
        EdgeUseReferenceRecord[] uses = [new(0, 0, 0, false)];
        var input = WithPlaceholders(square with { Edges = square.Edges.SetItem(0, first) }, uses);
        var before = JsonSerializer.Serialize(input);

        await Assert.That(BrepConverter.TryRecoverBarePlanarUses(input, uses, out var recovered)).IsFalse();

        await Assert.That(recovered).IsNull();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    /// <summary>Keeps a representable short UV segment and refuses one whose projected endpoints coincide.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_require_distinct_projected_endpoints_for_a_short_edge(bool projectsToPoint)
    {
        var origin = new Coordinate3(1e8, 0, 0);
        Coordinate3 next = projectsToPoint ? new(origin.X, 0, 1e-8) : new(Math.BitIncrement(origin.X), 0, 0);
        var sheet = PlanarSheet(origin, [origin, next, new(origin.X + 3, 0, 0), new(origin.X + 3, 3, 0), new(origin.X, 3, 0)]);
        EdgeUseReferenceRecord[] uses = [new(0, 0, 0, false)];
        var input = WithPlaceholders(sheet, uses);
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var before = JsonSerializer.Serialize(input);
        var plane = new PlanarSurface3d(new(origin.X, 0, 0), new(1, 0, 0), new(0, 1, 0));
        var segment = new LineSegment3d(new(origin.X, 0, 0), new(next.X, next.Y, next.Z));
        await Assert.That(SurfaceParameterCurves.TryRecoverExact(plane, new(segment, new(0, 1)), out var projected)).IsTrue();
        var controls = ((BSplineCurve2d)projected!).ControlPoints.ToArray();
        await Assert.That(controls[0] == controls[1]).IsEqualTo(projectsToPoint);

        var success = BrepConverter.TryRecoverBarePlanarUses(input, uses, out var recovered);

        await Assert.That(success).IsEqualTo(!projectsToPoint);
        if (projectsToPoint)
            await Assert.That(recovered).IsNull();
        else
            await Assert.That(JsonSerializer.Serialize(recovered)).IsEqualTo(JsonSerializer.Serialize(sheet));
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    private static BrepRecord Square() => PlanarSheet(default, [default, new(3, 0, 0), new(3, 3, 0), new(0, 3, 0)]);

    private static BrepRecord ClosedRationalSheet(string variant = "circle", bool reversed = false)
    {
        var form = ConicSplineForm.CreateUnitQuarterArcs(0, 4)
            .TransformAffine(new(new(8, 11, 2), new(5, 0, 0), new(0, variant == "ellipse" ? 4 : 5, 0), new(0, 0, 1)))
            .Reparameterize(new(3, 7));
        var carrier = (HomogeneousSplineCurveRecord)BrepConverter.WriteCurve(form);
        if (variant == "backtrack")
        {
            var points = carrier.Controls;
            carrier = carrier with { Controls = points.SetItem(5, points[3]).SetItem(6, points[2]).SetItem(7, points[1]) };
        }

        return ClosedRationalSheet(carrier, new(variant == "wrong-seam" ? 12 : 13, 11, 2), new(2, 3, 2),
            variant == "partial" ? 6d : 7d, reversed);
    }

    private static BrepRecord ClosedRationalSheet(HomogeneousSplineCurveRecord carrier, Coordinate3 seam,
        Coordinate3 chartOrigin, double end, bool reversed)
    {
        var edge = new EdgeRecord(carrier, 3, end, 0, 0, false, null)
        {
            Tolerance = 1e-6,
            Uses = [new(0, 0, 0, reversed)],
        };
        var trim = new TrimRecord(0, null, reversed, new SplineCurve2dRecord(1, [default, default], [3, 3, end, end]));
        var face = FaceRecord.FromPlane(new PlaneSurfaceRecord(chartOrigin, new(1, 0, 0), new(0, reversed ? -1 : 1, 0)),
            new(-20, -20, 20, 20), [0]);
        var vertex = new VertexRecord(seam, null) { Tolerance = 1e-6 };
        return new(BrepRecord.CurrentVersion, [vertex], [edge], [new([trim])], [face],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]) { Tolerance = 1e-6 };
    }

    private static BrepRecord SharedArcSheet(double secondFaceHeight = 0, bool angular = false)
    {
        Coordinate3[] points = [default, new(175d / 37, -60d / 37, 0), new(175d / 37, 60d / 37, 0),
            new(350d / 37, -120d / 37, 0), new(350d / 37, 120d / 37, 0)];
        CurveRecord carrier = angular
            ? new CircleRecord(default, new(0, -1, 0), new(1, 0, 0), 5)
            : new HomogeneousSplineCurveRecord(2, [new(new(4, -3, 0), 1), new(new(5, 0, 0), .8), new(new(4, 3, 0), 1)],
                [3, 3, 3, 11, 11, 11]);
        var start = angular ? Math.Atan2(175, 60) : 5;
        var end = angular ? Math.Atan2(175, -60) : 9;
        var arc = new EdgeRecord(carrier, start, end, 1, 2, false, null)
        {
            Tolerance = 1e-6,
            Uses = [new(0, 0, 1, false), new(1, 0, 0, true)],
        };
        EdgeRecord[] edges = [arc, Line(0, 1, 0, 0), Line(2, 0, 0, 2),
            Line(1, 3, 1, 1), Line(3, 4, 1, 2), Line(4, 2, 1, 3)];
        LoopRecord[] loops =
        [
            new([LineTrim(1, 0, 1, 0), BareArc(false), LineTrim(2, 2, 0, 0)]),
            new([BareArc(true), LineTrim(3, 1, 3, 2), LineTrim(4, 3, 4, 2), LineTrim(5, 4, 2, 2)]),
        ];
        FaceRecord[] faces =
        [
            FaceRecord.FromPlane(new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0)), new(-1, -4, 10, 4), [0]),
            FaceRecord.FromPlane(new PlaneSurfaceRecord(new(2, 0, secondFaceHeight), new(1, 0, 0), new(0, 1, 0)),
                new(-1, -4, 10, 4), [1]),
        ];
        return new(BrepRecord.CurrentVersion, [.. points.Select(point => new VertexRecord(point, null) { Tolerance = 1e-6 })],
            [.. edges], [.. loops], [.. faces], [new([new(0, false), new(1, false)], [])],
            [new(true, false, [new(0, false)])]) { Tolerance = 1e-6 };

        EdgeRecord Line(int a, int b, int face, int trim) => new(new SegmentRecord(points[a], points[b]), 0, 1, a, b, false, null)
        {
            Tolerance = 1e-6,
            Uses = [new(face, 0, trim, false)],
        };

        TrimRecord LineTrim(int edge, int a, int b, double offset) => new(edge, null, false,
            new SplineCurve2dRecord(1, [new(points[a].X - offset, points[a].Y), new(points[b].X - offset, points[b].Y)], [0, 0, 1, 1]));

        TrimRecord BareArc(bool reversed) => new(0, null, reversed,
            new SplineCurve2dRecord(1, [default, default], [start, start, end, end]));
    }

    private static BrepRecord PlanarSheet(Coordinate3 origin, Coordinate3[] corners)
    {
        var vertices = corners.Select(point => new VertexRecord(point, null) { Tolerance = 1e-6 });
        var edges = Enumerable.Range(0, corners.Length).Select(i => new EdgeRecord(new SegmentRecord(corners[i], corners[Next(i)]),
            0, 1, i, Next(i), false, null) { Tolerance = 1e-6, Uses = [new(0, 0, i, false)] });
        var trims = Enumerable.Range(0, corners.Length).Select(i => new TrimRecord(i, null, false,
            new SplineCurve2dRecord(1, [Uv(corners[i]), Uv(corners[Next(i)])], [0, 0, 1, 1])));
        var face = FaceRecord.FromPlane(new PlaneSurfaceRecord(origin, new(1, 0, 0), new(0, 1, 0)), new(0, 0, 3, 3), [0]);
        return new(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [new([.. trims])], [face],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]) { Tolerance = 1e-6 };

        int Next(int i) => (i + 1) % corners.Length;
        Coordinate2 Uv(Coordinate3 point) => new(point.X - origin.X, point.Y - origin.Y);
    }

    private static BrepRecord WithPlaceholders(BrepRecord body, ReadOnlySpan<EdgeUseReferenceRecord> uses)
    {
        var loop = body.Loops[0];
        var trims = loop.Trims.ToBuilder();
        foreach (var use in uses)
        {
            var trim = trims[use.TrimIndex];
            var edge = body.Edges[trim.Edge!.Value];
            trims[use.TrimIndex] = trim with
            {
                ParameterCurve = new SplineCurve2dRecord(1, [default, default], [edge.Start, edge.Start, edge.End, edge.End]),
                ParameterInterval = null,
            };
        }
        return body with { Loops = [loop with { Trims = trims.ToImmutable() }] };
    }
}
