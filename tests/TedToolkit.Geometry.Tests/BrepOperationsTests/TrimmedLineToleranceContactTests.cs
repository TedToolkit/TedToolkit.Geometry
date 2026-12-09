using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class TrimmedLineToleranceContactTests
{
    [Test]
    public async Task Should_clip_the_pinned_shallow_contact_at_the_hole_and_keep_its_source_face()
    {
        // The unit cylinder and line come from p10.rs::a_shallow_secant_s_crossings_are_typed_crossings.
        // The added UV hole intercepts only the middle of the chord classified by face/p4.rs.
        const double tolerance = 1.0001e-3;
        const double y = 1 - 2e-3 / 22;
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 1, 1);
        var wall = Enumerable.Range(0, cylinder.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => cylinder.GetFace(id).SurfaceLabel is CylinderFaceLabel);
        var surface = cylinder.GetFace(wall).Surface;
        var uMiddle = double.Lerp(surface.DomainU.Start, surface.DomainU.End, .25);
        var u = new ParameterInterval(uMiddle - .002, uMiddle + .002);
        var v = new ParameterInterval(.4, .6);
        BSplineCurve[] border = [surface.CreateIsoCurveAtV(v.Min).Extract(u), surface.CreateIsoCurveAtU(u.Max).Extract(v),
            surface.CreateIsoCurveAtV(v.Max).Extract(u), surface.CreateIsoCurveAtU(u.Min).Extract(v)];
        var split = cylinder.SplitFaceByCurves(wall, border) ?? throw new InvalidOperationException("The cylinder wall did not split.");
        var outside = split.Regions.Single(x => split.Body.GetFace(x.Face).Loops.Length == 2).Face;
        await Assert.That(split.Body.ClassifyFaceUv(outside, new(uMiddle, .5)).Location).IsEqualTo(BrepFacePointLocation.Outside);

        var segment = new LineSegment3d(new(-1, y, .5), new(1, y, .5));
        var support = surface.IntersectCurve(new Line3d(segment.Start, new(2, 0, 0)), tolerance, new(0, 1));
        await Assert.That(support.Points.Length).IsEqualTo(2);
        var left = support.Points[0];
        var right = support.Points[1];
        var halfSpan = Math.Sqrt(1 - y * y) / 2;
        await Assert.That(left.CurveParameter).IsEqualTo(.5 - halfSpan).Within(1e-12);
        await Assert.That(right.CurveParameter).IsEqualTo(.5 + halfSpan).Within(1e-12);
        await Assert.That(left.SurfaceParameters.X > u.Max && right.SurfaceParameters.X < u.Min).IsTrue();
        var expected = new ParameterInterval[] { new(left.CurveParameter, AtU(u.Max)), new(AtU(u.Min), right.CurveParameter) };
        var record = BrepConverter.ToRecordWithRadialUses(split.Body);
        var curve = CurveConverter.ToRecord(segment);

        var face = BrepOperations.IntersectCurve(record, outside, curve, tolerance, new(.45, .55));
        var body = BrepOperations.IntersectCurve(record, curve, tolerance);
        await Assert.That(face.Points.Length).IsEqualTo(2);
        await Assert.That(body.Points.Length).IsEqualTo(2);
        await Assert.That(face.Overlaps.Length + body.Overlaps.Length).IsEqualTo(0);
        await Assert.That(face.ToleranceContactRanges.Length).IsEqualTo(expected.Length);
        await Assert.That(body.ToleranceContactRanges.Length).IsEqualTo(expected.Length);

        for (var i = 0; i < expected.Length; i++)
        {
            var addressed = body.ToleranceContactRanges[i];
            var contact = face.ToleranceContactRanges[i];
            await Assert.That(addressed.Face).IsEqualTo(outside);
            await Assert.That(addressed.Contact.CurveParameters.Min).IsEqualTo(expected[i].Min).Within(2e-9);
            await Assert.That(addressed.Contact.CurveParameters.Max).IsEqualTo(expected[i].Max).Within(2e-9);
            await Assert.That(contact.CurveParameters.Min).IsEqualTo(expected[i].Min).Within(2e-9);
            await Assert.That(contact.CurveParameters.Max).IsEqualTo(expected[i].Max).Within(2e-9);
            var interval = contact.CurveParameters;
            var sampledMaximum = Enumerable.Range(0, 17).Max(j =>
            {
                var t = interval.Evaluate(j / 16d);
                return segment.Evaluate(t).OffsetFrom(contact.Trace.Evaluate(t)).Length;
            });
            await Assert.That(sampledMaximum <= contact.GapUpperBound && contact.GapUpperBound <= tolerance).IsTrue();
        }

        double AtU(double station) => double.Lerp(left.CurveParameter, right.CurveParameter,
            (station - left.SurfaceParameters.X) / (right.SurfaceParameters.X - left.SurfaceParameters.X));
    }
}
