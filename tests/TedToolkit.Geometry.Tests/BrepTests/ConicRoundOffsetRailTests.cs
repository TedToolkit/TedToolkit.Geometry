using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class ConicRoundOffsetRailTests
{
    private const string Fixture = "native_exact_canal";
    private const string Reference = "TEDTOOLKIT_NATIVE_EXACT_CANAL_REFERENCE";

    /// <summary>Verifies same-parameter rails of a displaced round against both analytic supports and the exact lift.</summary>
    [Test]
    [Arguments("conic")]
    [Arguments("conic-swapped")]
    public async Task Should_preserve_the_native_conic_contact_parameters(string name)
    {
        var (form, definition, radiusSign) = await ReadRound(name);
        var bounds = form.ActiveSurfaceBounds;
        var alongV = definition.LeaderMap.Axis == SurfaceParameterAxis.V;
        var along = alongV ? bounds.V : bounds.U;
        var across = alongV ? bounds.U : bounds.V;
        var alongKnots = alongV ? form.KnotsV.ToArray() : form.KnotsU.ToArray();
        var interiorKnots = alongKnots.Where(knot => along.Min < knot && knot < along.Max).Distinct().ToArray();
        await Assert.That(interiorKnots.Length).IsGreaterThan(0);
        var axis = new Vector3d(0, -.5, Math.Sqrt(3) * .5);
        const double tolerance = Brep.DefaultTolerance;

        foreach (var radiusChange in new[] { -.25, .25 })
        {
            var distance = radiusSign * radiusChange;
            var offset = ExactRoundBuilder.CreateExactRoundOffsetSurface(definition, form, distance)!;
            await Assert.That(ExactRoundBuilder.TryCreateExactConicRoundOffsetRails(definition, form, distance,
                out var plane, out var cylinder, tolerance)).IsTrue();
            await AssertRail(plane!);
            await AssertRail(cylinder!);

            foreach (var station in new[] { along.Min, along.Evaluate(.23), along.Evaluate(.67), along.Max })
            {
                var planar = plane!.Curve.Evaluate(station);
                var axial = cylinder!.Curve.Evaluate(station).OffsetFrom(default);
                var radial = axial.Subtract(axis.Scale(axial.Dot(axis)));
                await Assert.That(planar.Z).IsEqualTo(-radiusChange).Within(1e-9);
                await Assert.That(radial.Length).IsEqualTo(3 - radiusChange).Within(1e-9);
            }

            async Task AssertRail(ExactConicRoundOffsetRail rail)
            {
                await Assert.That(rail.Curve.DomainStart).IsEqualTo(along.Min);
                await Assert.That(rail.Curve.DomainEnd).IsEqualTo(along.Max);
                await Assert.That(rail.RoundParameters.DomainStart).IsEqualTo(along.Min);
                await Assert.That(rail.RoundParameters.DomainEnd).IsEqualTo(along.Max);
                await Assert.That(rail.CertifiedDeviation).IsLessThanOrEqualTo(tolerance);
                foreach (var station in new[] { along.Min, along.Evaluate(.23), along.Evaluate(.67), along.Max })
                {
                    var uv = rail.RoundParameters.Evaluate(station);
                    await Assert.That(alongV ? uv.Y : uv.X).IsEqualTo(station).Within(1e-12);
                    var section = alongV ? uv.X : uv.Y;
                    await Assert.That(Math.Min(Math.Abs(section - across.Min), Math.Abs(section - across.Max))).IsLessThan(1e-12);
                    await Assert.That(rail.Curve.Evaluate(station).OffsetFrom(offset.Evaluate(uv.X, uv.Y)).Length)
                        .IsLessThan(tolerance);
                }

                foreach (var knot in interiorKnots)
                foreach (var side in new[] { SplineKnotSide.Left, SplineKnotSide.Right })
                {
                    var uv = rail.RoundParameters.Evaluate(knot);
                    var (point, du, dv) = alongV
                        ? form.EvaluateWithDerivatives(uv.X, knot, SplineKnotSide.Right, side)
                        : form.EvaluateWithDerivatives(knot, uv.Y, side, SplineKnotSide.Right);
                    var normal = du.Cross(dv);
                    var moved = point.Along(normal, distance / normal.Length);
                    await Assert.That(rail.Curve.Evaluate(knot, side).OffsetFrom(moved).Length).IsLessThan(tolerance);
                }
            }
        }
    }

    /// <summary>Verifies refusal when the carrier survives but its displaced cylinder loses positive radius.</summary>
    [Test]
    public async Task Should_refuse_the_collapsed_cylinder_and_uncertified_round()
    {
        var (form, definition, radiusSign) = await ReadRound("conic");
        var distance = radiusSign * 3.25;
        await Assert.That(ExactRoundBuilder.CreateExactRoundOffsetSurface(definition, form, distance) is OffsetSurface3d).IsTrue();
        await Assert.That(ExactRoundBuilder.TryCreateExactConicRoundOffsetRails(definition, form, distance,
            out var plane, out var cylinder)).IsFalse();
        await Assert.That(plane).IsNull();
        await Assert.That(cylinder).IsNull();
        await Assert.That(ExactRoundBuilder.TryCreateExactConicRoundOffsetRails(definition with { Radius = definition.Radius + .1 },
            form, .25, out _, out _)).IsFalse();
    }

    /// <summary>Verifies that translation preserves both rails and a plane gap larger than the caller's tolerance is refused.</summary>
    [Test]
    public async Task Should_check_absolute_support_distance_after_translation()
    {
        var shift = new Vector3d(2097152, 0, 0);
        var (form, definition, radiusSign) = await ReadRound("conic", shift);
        var distance = radiusSign * .25;
        const double tolerance = 5e-9;
        await Assert.That(ExactRoundBuilder.TryCreateExactConicRoundOffsetRails(definition, form, distance,
            out var plane, out var cylinder, tolerance)).IsTrue();
        var planePoint = plane!.Curve.Evaluate(plane.Curve.DomainStart);
        var cylinderPoint = cylinder!.Curve.Evaluate(cylinder.Curve.DomainStart).OffsetFrom(shift.AsPoint());
        var axis = new Vector3d(0, -.5, Math.Sqrt(3) * .5);
        await Assert.That(planePoint.X).IsGreaterThan(shift.X - 4);
        await Assert.That(planePoint.Z).IsEqualTo(-.25).Within(1e-8);
        await Assert.That(cylinderPoint.Subtract(axis.Scale(cylinderPoint.Dot(axis))).Length).IsEqualTo(2.75).Within(1e-8);

        const double supportGap = 8e-9;
        await Assert.That(definition.First.Kind).IsEqualTo(BlendSupportKind.Plane);
        var originalPlane = ExactRoundBuilder.ReadRoundSupportSpline(definition.First.Form)!;
        var wrongPlane = originalPlane.Transform(Transform3d.Identity.Translate(new(0, 0, supportGap)));
        var uv = plane!.RoundParameters.Evaluate(plane.RoundParameters.DomainStart);
        var authoredPoint = form.Evaluate(uv.X, uv.Y);
        var wrongPoint = wrongPlane.Evaluate(wrongPlane.DomainU.Start, wrongPlane.DomainV.Start);
        await Assert.That(Math.Abs(authoredPoint.Z - wrongPoint.Z)).IsGreaterThan(tolerance);
        var malformed = definition with { First = definition.First with { Form = wrongPlane } };
        await Assert.That(ExactRoundBuilder.CreateExactRoundOffsetSurface(malformed, form, distance, tolerance) is OffsetSurface3d)
            .IsTrue();
        await Assert.That(ExactRoundBuilder.TryCreateExactConicRoundOffsetRails(malformed, form, distance,
            out plane, out cylinder, tolerance)).IsFalse();
        await Assert.That(plane).IsNull();
        await Assert.That(cylinder).IsNull();
    }

    private static async Task<(BSplineSurface Form, ExactRoundFaceLabel Definition, int RadiusSign)> ReadRound(
        string name, Vector3d translation = default)
    {
        var (solid, _) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"{name}-body");
        var face = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(solid), validateTopology: true)
            .Translate(translation).GetFace(new(0));
        var definition = (ExactRoundFaceLabel)face.SurfaceLabel!;
        var form = face.NurbsForm;
        var midpoint = form.ActiveSurfaceBounds.Midpoint;
        var map = definition.LeaderMap;
        var along = map.Axis == SurfaceParameterAxis.V ? midpoint.Y : midpoint.X;
        var center = definition.Leader!.Evaluate(map.Offset + map.Scale * along);
        var (point, du, dv) = form.EvaluateWithDerivatives(midpoint.X, midpoint.Y);
        var sign = Math.Sign(point.OffsetFrom(center).Dot(du.Cross(dv)));
        await Assert.That(Math.Abs(sign)).IsEqualTo(1);
        return (form, definition, sign);
    }
}
