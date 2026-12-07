using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class ConicRoundOffsetFormTests
{
    private const string Fixture = "native_exact_canal";
    private const string Reference = "TEDTOOLKIT_NATIVE_EXACT_CANAL_REFERENCE";

    /// <summary>Verifies that both signed offsets keep the native chart, including the mapped knot and the two contact rails.</summary>
    [Test]
    [Arguments("conic")]
    [Arguments("conic-swapped")]
    public async Task Should_build_a_certified_normal_offset_in_the_original_chart(string name)
    {
        var (source, definition) = await ReadRound(name);
        var bounds = source.ActiveSurfaceBounds;
        var alongV = definition.LeaderMap.Axis == SurfaceParameterAxis.V;
        var along = alongV ? bounds.V : bounds.U;
        var across = alongV ? bounds.U : bounds.V;
        var breaks = (alongV ? source.KnotsV.ToArray() : source.KnotsU.ToArray()).Distinct().ToArray();
        var stations = breaks.Concat(new[] { along.Evaluate(.21), along.Evaluate(.66) }).ToArray();
        foreach (var distance in new[] { -.25, .25 })
        {
            var raw = ExactRoundBuilder.CreateExactRoundOffsetSurface(definition, source, distance)!;
            var made = ExactRoundBuilder.TryCreateExactConicRoundOffsetForm(definition, source, distance,
                out var form, out var bound);
            await Assert.That(made).IsTrue();
            await Assert.That(form!.ActiveSurfaceBounds).IsEqualTo(bounds);
            await Assert.That(form.DegreeU).IsEqualTo(alongV ? 2 : 6);
            await Assert.That(form.DegreeV).IsEqualTo(alongV ? 6 : 2);
            await Assert.That(bound).IsLessThanOrEqualTo(Brep.DefaultTolerance);

            foreach (var station in stations)
            foreach (var section in new[] { across.Min, across.Evaluate(.37), across.Max })
            {
                var uv = alongV ? new Point2d(section, station) : new Point2d(station, section);
                var actual = form.Evaluate(uv.X, uv.Y);
                await Assert.That(actual.OffsetFrom(raw.Evaluate(uv.X, uv.Y)).Length).IsLessThanOrEqualTo(bound + 1e-10);
                foreach (var side in new[] { SplineKnotSide.Left, SplineKnotSide.Right })
                {
                    var sideU = alongV ? SplineKnotSide.Right : side;
                    var sideV = alongV ? side : SplineKnotSide.Right;
                    var (point, su, sv) = source.EvaluateWithDerivatives(uv.X, uv.Y, sideU, sideV);
                    var (offsetPoint, ou, ov) = form.EvaluateWithDerivatives(uv.X, uv.Y, sideU, sideV);
                    var normal = su.Cross(sv);
                    await Assert.That(normal.Dot(ou.Cross(ov))).IsGreaterThan(0);
                    var expected = point.Along(normal, distance / normal.Length);
                    await Assert.That(offsetPoint.OffsetFrom(expected).Length).IsLessThanOrEqualTo(bound + 1e-10);
                }
            }
        }
    }

    /// <summary>Verifies that a constant ball radius alone cannot establish the offset in the authored chart.</summary>
    [Test]
    public async Task Should_refuse_a_constant_radius_form_that_leaves_the_envelope()
    {
        var (_, definition) = await ReadRound("conic");
        var leader = definition.Leader as BSplineCurve;
        if (leader is null && definition.Leader is HomogeneousBSplineCurve homogeneous)
            homogeneous.TryToBSplineCurve(out leader);
        var center = leader!;
        var midpoint = double.Lerp(center.DomainStart, center.DomainEnd, .5);
        var tangent = center.EvaluateJet(midpoint, SplineKnotSide.Right).FirstDerivative;
        var vertical = new Vector3d(0, 0, 1);
        await Assert.That(Frame3d.TryCreate(default, vertical, tangent.Cross(vertical), out var sectionFrame)).IsTrue();
        var circle = new Circle3d(sectionFrame, definition.Radius);
        var arc = new CircularArc3d(circle, 0, Math.PI / 2).ToBSplineCurve();
        var form = BSplineSurface.CreateTranslationalSweep(center, arc);
        const double distance = .25;

        // The fixed section is perpendicular to the leader at the midpoint only.
        await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(definition, form)).IsTrue();
        await Assert.That(ExactRoundBuilder.CreateExactRoundOffsetSurface(definition, form, distance) is OffsetSurface3d).IsTrue();
        var made = ExactRoundBuilder.TryCreateExactConicRoundOffsetForm(definition, form, distance, out var moved, out var bound);
        await Assert.That(made).IsFalse();
        await Assert.That(moved).IsNull();
        await Assert.That(bound).IsEqualTo(0d);
    }

    private static async Task<(BSplineSurface Form, ExactRoundFaceLabel Definition)> ReadRound(string name)
    {
        var (solid, _) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"{name}-body");
        var face = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true).GetFace(new(0));
        return (face.NurbsForm, (ExactRoundFaceLabel)face.SurfaceLabel!);
    }
}
