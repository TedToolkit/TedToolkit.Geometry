// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the positive radial rows of Torus::create_offset_surface and the Ops lamina offset sequence.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class NonRingToroidalFaceOffsetTests
{
    private const double MajorRadius = 3;
    private static readonly BrepFaceId Face = new(0);

    [Test]
    [Arguments(3d, 25d, 105d, .5d, false, false)]
    [Arguments(3d, 25d, 105d, .5d, true, true)]
    [Arguments(4d, 250d, 330d, -2d, false, false)]
    [Arguments(4d, 250d, 330d, -2d, true, false)]
    public async Task Should_offset_an_outward_horn_or_spindle_lamina_in_its_authored_chart(double tubeRadius,
        double lower, double upper, double growth, bool swapped, bool tilted)
    {
        var frame = Frame3d.Identity.Translate(new(2, -3, 4));
        if (tilted && !Frame3d.TryCreateOrthonormal(frame.Origin, new(2, 1, -1), new(0, 1, 2), out frame))
            throw new InvalidOperationException("The tilted test frame must be regular.");
        var start = tilted ? 350d : 15d;
        var domain = new Bounds2d(start, lower, start + 70, upper);
        var source = SurfaceOfRevolution3d.CreateTorus(frame, MajorRadius, tubeRadius).WithStepDomain(domain);
        var form = source.ToBSplineSurface();
        var authored = swapped ? form.SwapUV() : form;
        var sourceLabel = new TorusFaceLabel(frame, MajorRadius, tubeRadius, 0);
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateRectangularSplineSheet(authored, sourceLabel));
        var initial = JsonSerializer.Serialize(record);

        var result = BrepOperations.OffsetSurfaces(record, [Face], swapped ? -growth : growth, .001);
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result.Body))!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable);
        var face = body.GetFace(Face);
        var radius = tubeRadius + growth;
        await Assert.That(result.IsClosed).IsFalse();
        await Assert.That(result.OpenEdges.Length).IsEqualTo(4);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, face.Loops.Length)).IsEqualTo((1, 4, 4, 1));
        await Assert.That((TorusFaceLabel)face.SurfaceLabel!).IsEqualTo(sourceLabel with { MinorRadius = radius });
        await Assert.That((face.NurbsForm.ControlPointCountU, face.NurbsForm.ControlPointCountV)).IsEqualTo((3, 3));
        await Assert.That(face.NurbsForm.KnotsU.SequenceEqual(authored.KnotsU)).IsTrue();
        await Assert.That(face.NurbsForm.KnotsV.SequenceEqual(authored.KnotsV)).IsTrue();
        await Assert.That(face.NurbsForm.Weights.SequenceEqual(authored.Weights)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(initial);

        const double radians = Math.PI / 180;
        foreach (var u in new[] { 0d, .19, .63, 1d })
            foreach (var v in new[] { 0d, .27, .72, 1d })
            {
                var s = form.ActiveSurfaceBounds.U.Evaluate(u);
                var t = form.ActiveSurfaceBounds.V.Evaluate(v);
                var angles = source.ConvertSplineToStep(new(s, t));
                var (sinU, cosU) = Math.SinCos(radians * angles.X);
                var (sinV, cosV) = Math.SinCos(radians * angles.Y);
                var radial = MajorRadius + radius * cosV;
                var expected = frame.ToWorld(new Point3d(radial * cosU, radial * sinU, radius * sinV));
                var actual = swapped ? face.Surface.Evaluate(t, s) : face.Surface.Evaluate(s, t);
                await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(2e-12);
            }
        var area = radius * domain.U.Length * radians * (MajorRadius * domain.V.Length * radians +
            radius * (Math.Sin(radians * upper) - Math.Sin(radians * lower)));
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(area).Within(2e-7);

        foreach (var use in body.GetLoop(face.Loops[0]).Edges.ToArray())
        {
            var edge = body.GetEdge(use.Edge);
            var pcurve = use.ParameterCurve;
            await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(pcurve.DomainStart, pcurve.DomainEnd));
            foreach (var fraction in new[] { 0d, .29, .73, 1d })
            {
                var parameter = edge.Interval.Evaluate(fraction);
                var uv = pcurve.Evaluate(parameter);
                var actual = edge.Curve.Evaluate(parameter);
                await Assert.That(actual.OffsetFrom(face.Surface.Evaluate(uv.X, uv.Y)).Length).IsLessThan(2e-12);
            }
        }
    }

    [Test]
    public async Task Should_keep_the_generic_offset_when_a_torus_label_does_not_match_the_interior_weight()
    {
        var frame = Frame3d.Identity.Translate(new(2, -3, 4));
        var form = SurfaceOfRevolution3d.CreateTorus(frame, MajorRadius, MajorRadius)
            .WithStepDomain(new(15, 25, 85, 105)).ToBSplineSurface();
        var weights = form.Weights.ToArray();
        weights[4] *= 1.001;
        var altered = new BSplineSurface(2, 2, form.ControlPoints, form.KnotsU, form.KnotsV, weights);
        var source = BrepPrimitives.CreateRectangularSplineSheet(altered, new TorusFaceLabel(frame, MajorRadius, MajorRadius, 0));
        var result = BrepOperations.OffsetSurfaces(BrepConverter.ToRecord(source), [Face], .1, .001);
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var face = BrepConverter.ToKernel(result.Body).GetFace(Face);
        await Assert.That(face.SurfaceLabel is OffsetFaceDefinition).IsTrue();
        await Assert.That(result.IsClosed).IsFalse();
        await Assert.That(result.OpenEdges.Length).IsEqualTo(4);
    }

    [Test]
    public async Task Should_reject_a_reversed_normal_away_from_the_outward_anchor()
    {
        const double radius = 1e12;
        var canonical = ThinHorn(radius, radius);
        var controls = canonical.ControlPoints.ToArray();
        const double shift = .05;
        for (var i = 3; i <= 5; i++)
            controls[i] = controls[i] with { Y = controls[i].Y + shift };
        var altered = new BSplineSurface(2, 2, controls, canonical.KnotsU, canonical.KnotsV, canonical.Weights);

        // Every perturbed control fits the positional budget. A thin angular span can still turn back.
        await Assert.That(Math.Abs(controls[3].Y - canonical.ControlPoints[3].Y)).IsLessThan(CertifiedGeometry.Gamma(512) * radius);
        await Assert.That(NormalX(altered, canonical.DomainU.Start)).IsGreaterThan(0d);
        await Assert.That(NormalX(altered, canonical.DomainU.End)).IsLessThan(0d);
        await Assert.That(canonical.HasAlignedToroidalSpanNormal(canonical, Frame3d.Identity, radius, radius)).IsTrue();
        await Assert.That(altered.HasAlignedToroidalSpanNormal(canonical, Frame3d.Identity, radius, radius)).IsFalse();

        static double NormalX(BSplineSurface form, double u)
        {
            var (_, du, dv) = form.EvaluateWithDerivatives(u, form.DomainV.Start);
            return du.Cross(dv).X;
        }
    }

    [Test]
    public async Task Should_require_the_offset_to_follow_an_aligned_but_tilted_normal()
    {
        const double radius = 1e12;
        var canonical = ThinHorn(radius, radius);
        var controls = canonical.ControlPoints.ToArray();
        for (var i = 3; i <= 5; i++)
            controls[i] = controls[i] with { X = controls[i].X + .005 };
        var authored = new BSplineSurface(2, 2, controls, canonical.KnotsU, canonical.KnotsV, canonical.Weights);
        var candidate = ThinHorn(radius, radius + 1);
        var (point, du, dv) = authored.EvaluateWithDerivatives(0, 0);
        if (!du.Cross(dv).TryGetLengthAndDirection(out _, out var normal))
            throw new InvalidOperationException("The thin horn must have a regular normal at its first corner.");

        await Assert.That(Math.Abs(controls[3].X - canonical.ControlPoints[3].X)).IsLessThan(CertifiedGeometry.Gamma(512) * radius);
        await Assert.That(authored.HasAlignedToroidalSpanNormal(canonical, Frame3d.Identity, radius, radius)).IsTrue();
        await Assert.That(candidate.Evaluate(0, 0).OffsetFrom(point.Along(normal, 1)).Length).IsGreaterThan(.4);
        await Assert.That(authored.CertifiesToroidalSpanOffset(candidate, 1, .001)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_a_shifted_pcurve_interval_even_when_its_boundary_has_the_same_shape()
    {
        var frame = Frame3d.Identity.Translate(new(2, -3, 4));
        var form = SurfaceOfRevolution3d.CreateTorus(frame, MajorRadius, MajorRadius)
            .WithStepDomain(new(15, 25, 85, 105)).ToBSplineSurface();
        var source = BrepPrimitives.CreateRectangularSplineSheet(form, new TorusFaceLabel(frame, MajorRadius, MajorRadius, 0));
        var record = BrepConverter.ToRecord(source);
        var loop = record.Loops[0];
        var first = loop.Trims[0];
        var guide = (SplineCurveRecord)first.ParameterCurve;
        var shifted = first with { ParameterCurve = guide with { Knots = [.. guide.Knots.Select(t => 10 + t)] } };
        var malformed = record with { Loops = record.Loops.SetItem(0, loop with { Trims = loop.Trims.SetItem(0, shifted) }) };
        malformed.ValidateTopology();
        await Assert.That(() => malformed.ValidateTopology(requireMatchingTrimParameters: true)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.OffsetSurfaces(malformed, [Face], .5, .001)).Throws<NotSupportedException>()
            .WithMessageMatching("*same-parameter spatial edges and UV trims*");
    }

    [Test]
    public async Task Should_keep_a_valid_degree_elevated_affine_pcurve()
    {
        var frame = Frame3d.Identity.Translate(new(2, -3, 4));
        var form = SurfaceOfRevolution3d.CreateTorus(frame, MajorRadius, MajorRadius)
            .WithStepDomain(new(15, 25, 85, 105)).ToBSplineSurface();
        var source = BrepPrimitives.CreateRectangularSplineSheet(form, new TorusFaceLabel(frame, MajorRadius, MajorRadius, 0));
        var record = BrepConverter.ToRecord(source);
        var loop = record.Loops[0];
        var trim = loop.Trims[0];
        var original = (SplineCurveRecord)trim.ParameterCurve;
        var elevated = new SplineCurveRecord(2, [new(0, 25, 0), new(.5, 25, 0), new(1, 25, 0)], [0, 0, 0, 1, 1, 1], []);
        await Assert.That(original.Controls.SequenceEqual(new[] { elevated.Controls[0], elevated.Controls[^1] })).IsTrue();
        var valid = record with { Loops = record.Loops.SetItem(0, loop with { Trims = loop.Trims.SetItem(0,
            trim with { ParameterCurve = elevated }) }) };
        valid.ValidateTopology(requireMatchingTrimParameters: true);

        var result = BrepOperations.OffsetSurfaces(valid, [Face], .5, .001);
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var face = BrepConverter.ToKernel(result.Body).GetFace(Face);
        await Assert.That(((TorusFaceLabel)face.SurfaceLabel!).MinorRadius).IsEqualTo(3.5);
        var output = (SplineCurveRecord)result.Body.Loops[0].Trims[0].ParameterCurve;
        await Assert.That(output.Degree).IsEqualTo(2);
        await Assert.That(output.Controls.SequenceEqual(elevated.Controls)).IsTrue();
        await Assert.That(output.Knots.SequenceEqual(elevated.Knots)).IsTrue();
    }

    private static BSplineSurface ThinHorn(double major, double minor)
    {
        const double degrees = 180 / Math.PI;
        return SurfaceOfRevolution3d.CreateTorus(Frame3d.Identity, major, minor)
            .WithStepDomain(new(0, 0, 1e-14 * degrees, 1e-3 * degrees)).ToBSplineSurface();
    }
}
