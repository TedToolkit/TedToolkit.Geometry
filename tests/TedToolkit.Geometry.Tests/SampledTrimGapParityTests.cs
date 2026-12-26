// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Native topology/face/p2.rs::a_sampled_trim_gap_sees_what_the_trim_shows
// and the_trim_sampling_skips_the_per_span_samples.

namespace TedToolkit.Geometry.Tests;

internal sealed class SampledTrimGapParityTests
{
    [Test]
    public async Task Should_measure_the_original_trims_of_a_ten_unit_box()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var count = 0;
        for (var i = 0; i < box.Faces.Length; i++)
        {
            var face = box.GetFace(new(i));
            for (var j = 0; j < face.Loops.Length; j++)
            {
                var loop = box.GetLoop(face.Loops[j]);
                for (var k = 0; k < loop.TrimCount; k++)
                {
                    var occurrence = new BrepEdgeUseReference(new(i), j, k, false);
                    await Assert.That(box.TrySampleEdgeTrimGap(occurrence, out var gap)).IsTrue();
                    await Assert.That(gap.Maximum).IsLessThan(1e-9);
                    await Assert.That(gap.SampleCount).IsGreaterThanOrEqualTo(33);
                    count++;
                }
            }
        }
        await Assert.That(count).IsEqualTo(24);
    }

    [Test]
    public async Task Should_use_only_the_33_even_sites_when_checking_which_trim_coverage_proof_to_try_first()
    {
        var (face, edge, trim) = FirstEdge();
        var range = edge.Interval;
        var start = trim.Evaluate(range.Min);
        var end = trim.Evaluate(range.Max);
        const int spans = 13;
        var points = new Point3d[spans + 1];
        var knots = new double[spans + 3];
        knots[0] = range.Min;
        for (var i = 0; i <= spans; i++)
        {
            var fraction = i / (double)spans;
            points[i] = start.Along(end.OffsetFrom(start), fraction);
            knots[i + 1] = range.Evaluate(fraction);
        }
        knots[^1] = range.Max;
        var candidate = new BSplineCurve(1, points, knots);
        await Assert.That(Brep.TrimGapSeenPast(face, edge, candidate, 1e-5, out var inspected)).IsFalse();
        await Assert.That(inspected).IsEqualTo(33);
        await Assert.That(Brep.TrySampleTrimGap(face, edge, candidate, out var measured)).IsTrue();
        await Assert.That(measured.Maximum).IsLessThan(1e-9);
        await Assert.That(measured.SampleCount).IsGreaterThan(33);
    }

    [Test]
    public async Task Should_find_a_narrow_knot_span_excursion_and_distinguish_endpoint_undershoot()
    {
        var (face, edge, trim) = FirstEdge();
        var range = edge.Interval;
        var start = trim.Evaluate(range.Min);
        var end = trim.Evaluate(range.Max);
        var chord = end.OffsetFrom(start);
        var perpendicular = new Vector3d(-chord.Y, chord.X, 0).Scale(1 / chord.Length);
        Point3d At(double fraction) => start.Along(chord, fraction);

        // The excursion can be missed by all 33 even sites, but the knot span samples include it.
        var excursion = new BSplineCurve(1, [start, At(.5), At(.51).Along(perpendicular, .02), At(.52), end],
            [range.Min, range.Min, range.Evaluate(.5), range.Evaluate(.51), range.Evaluate(.52), range.Max, range.Max]);
        await Assert.That(Brep.TrimGapSeenPast(face, edge, excursion, .005, out var inspected)).IsFalse();
        await Assert.That(inspected).IsEqualTo(33);
        await Assert.That(Brep.TrySampleTrimGap(face, edge, excursion, out var measured)).IsTrue();
        await Assert.That(measured.Along).IsEqualTo(.02).Within(1e-9);
        await Assert.That(measured.Endpoints).IsLessThan(1e-9);

        // Closest edge points cover this shorter image, so the corresponding endpoints
        // detect the undershoot independently of the Newton samples.
        var undershoot = new BSplineCurve(1, [At(.1), At(.9)], [range.Min, range.Min, range.Max, range.Max]);
        await Assert.That(Brep.TrySampleTrimGap(face, edge, undershoot, out var shortGap)).IsTrue();
        await Assert.That(shortGap.Along).IsLessThan(1e-9);
        await Assert.That(shortGap.Endpoints).IsEqualTo(1).Within(1e-9);
        await Assert.That(Brep.TrimGapSeenPast(face, edge, undershoot, .005, out var shortInspected)).IsTrue();
        await Assert.That(shortInspected).IsEqualTo(0);

        var shorterClock = new BSplineCurve(1, [start, end],
            [range.Evaluate(.1), range.Evaluate(.1), range.Max, range.Max]);
        await Assert.That(Brep.TrySampleTrimGap(face, edge, shorterClock, out _)).IsFalse();
        var cancelled = new CancellationToken(canceled: true);
        await Assert.That(() => Brep.TrySampleTrimGap(face, edge, trim, out _, cancelled)).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_sample_an_exact_retained_offset_instead_of_its_nearby_spline_form()
    {
        var basis = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(new(0, 0, 1, 1));
        // The side proof bounds the radial term by |height² - 1|. At .999 this is .001999,
        // inside the .002 certificate while retaining a .001 displacement from the exact offset.
        var form = new PlanarSurface3d(new(0, 0, .999), new(1, 0, 0), new(0, 1, 0))
            .CreatePatch(new(0, 0, 1, 1)).ElevateDegreeU(3).ElevateDegreeV(3);
        var offset = new OffsetFaceDefinition(basis, 1, .002);
        await Assert.That(offset.CertifyForm(form)).IsTrue();
        var face = new BrepFace(form, [], false, surfaceLabel: offset);
        var edge = new BrepEdge(new LineSegment3d(new(0, 0, 1), new(1, 0, 1)), new(0, 1), null, null);
        ICurve3d trim = new LineSegment3d(default, new(1, 0, 0));
        await Assert.That(Brep.TrySampleTrimGap(face, edge, trim, out var gap)).IsTrue();
        await Assert.That(gap.Maximum).IsLessThan(1e-9);
        var formOnly = new BrepFace(form, [], false);
        await Assert.That(Brep.TrySampleTrimGap(formOnly, edge, trim, out var formGap)).IsTrue();
        await Assert.That(formGap.Maximum).IsEqualTo(.001).Within(1e-9);
        await Assert.That(Brep.TrySampleTrimGap(face, default, trim, out _)).IsFalse();
        await Assert.That(Brep.TrimGapSeenPast(face, default, trim, .01, out var inspected)).IsFalse();
        await Assert.That(inspected).IsEqualTo(0);
    }

    private static (BrepFace Face, BrepEdge Edge, ICurve3d Trim) FirstEdge()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var face = box.GetFace(new(0));
        var trim = box.GetLoop(face.Loops[0]).GetTrim(0);
        return (face, box.GetEdge(trim.Edge!.Value), trim.ParameterCurve);
    }
}
