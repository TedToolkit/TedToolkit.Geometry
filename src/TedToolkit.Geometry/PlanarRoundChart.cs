// Adapts the circular and high-order sections in SolidCore's blend/fillet_section/{definition,form}.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;
using EnclosedVector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal sealed class PlanarRoundChart(Point3d origin, ParameterInterval stations, RoundedSplineControl[] section,
    RoundedSplineControl[] motion, double? thumbweight = null)
{
    internal Point3d Origin => origin;
    internal int Degree => section.Length - 1;
    internal double? Thumbweight => thumbweight;
    internal static PlanarRoundChart CreateChord(Point3d origin, ParameterInterval stations, EnclosedVector start,
        EnclosedVector end, EnclosedVector travel)
    {
        var motion = new RoundedSplineControl(travel.X, travel.Y, travel.Z, 0);
        return new(origin, stations, [new(start.X, start.Y, start.Z, 1), new(end.X, end.Y, end.Z, 1)], [motion, motion]);
    }


    internal static PlanarRoundChart? CreateCircular(RollingBallSupport first, RollingBallSupport second, ICurve3d leader)
    {
        return PlanarBlendSpine.Create(first, second, leader) is { } spine
            ? CreateCircular(spine, Math.Abs(first.SignedOffset), Math.Abs(second.SignedOffset)) : null;
    }

    internal static PlanarRoundChart? CreateCircular(PlanarBlendSpine spine, double firstRadius, double secondRadius)
    {
        if (!(firstRadius > 0 && secondRadius > 0))
            return null;
        var a = spine.FirstRadius;
        var b = spine.SecondRadius;
        var half = (a / firstRadius + b / secondRadius) * .5;
        var weight = EnclosedVector.SquareRoot(half.SquaredLength);
        if (!(weight.Low > 0 && double.IsFinite(weight.High)))
            return null;
        var middle = spine.Center * weight + (a + b) / (2 * weight);
        var start = spine.Center + a;
        var end = spine.Center + b;
        return middle.IsFinite && start.IsFinite && end.IsFinite
            ? TranslateSection(spine, [new(start.X, start.Y, start.Z, 1), new(middle.X, middle.Y, middle.Z, weight),
                new(end.X, end.Y, end.Z, 1)]) : null;
    }

    internal static PlanarRoundChart? CreateHighOrder(RollingBallSupport first, RollingBallSupport second, ICurve3d leader,
        int order, double? thumbweight)
    {
        if (PlanarBlendSpine.Create(first, second, leader) is not { } spine || !spine.RadiusShift.IsFinite)
            return null;
        // A planar foot is affine in the radius multiplier.
        Span<EnclosedVector> firstFoot = [spine.Center + spine.FirstRadius, spine.RadiusShift + spine.FirstRadius];
        Span<EnclosedVector> secondFoot = [spine.Center + spine.SecondRadius, spine.RadiusShift + spine.SecondRadius];
        return CreateHighOrder(spine, order, thumbweight, firstFoot, secondFoot);
    }

    internal static PlanarRoundChart? CreateHighOrder(PlanarBlendSpine spine, int order, double? thumbweight,
        ReadOnlySpan<EnclosedVector> firstFoot, ReadOnlySpan<EnclosedVector> secondFoot)
    {
        var weight = thumbweight.GetValueOrDefault();
        if (!thumbweight.HasValue)
        {
            if (!spine.FirstRadius.Midpoint.TryNormalizeDirection(out var a) || !spine.SecondRadius.Midpoint.TryNormalizeDirection(out var b))
                return null;
            var sweep = Math.Atan2(a.Cross(b).Length, a.Dot(b));
            try
            {
                weight = ExactRoundBuilder.GetEqualAreaThumbweight(order, Math.PI - sweep);
            }
            catch (ArgumentOutOfRangeException)
            {
                return null;
            }
        }

        var basis = new HighOrderSectionBasis(order, weight);
        var controls = new RoundedSplineControl[basis.Weights.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var denominator = basis.Weights[i];
            var numerator = default(EnclosedVector);
            for (var k = 0; k < firstFoot.Length; k++)
                numerator += firstFoot[k] * basis.First[k][i];
            for (var k = 0; k < secondFoot.Length; k++)
                numerator += secondFoot[k] * basis.Second[k][i];
            if (!(denominator.Low > 0 && double.IsFinite(denominator.High)) || !numerator.IsFinite)
                return null;
            controls[i] = new(numerator.X, numerator.Y, numerator.Z, denominator);
        }
        return TranslateSection(spine, controls, weight);
    }

    internal static PlanarRoundChart? CreateAffineRadius(RollingBallSupport first, RollingBallSupport second, ICurve3d leader,
        BSplineCurve law, ParameterInterval range)
    {
        if (law.Degree != 1 ||
            PlanarBlendSpine.Create(first with { SignedOffset = Math.Sign(first.SignedOffset) },
                second with { SignedOffset = Math.Sign(second.SignedOffset) }, leader) is not { } spine ||
            !spine.RadiusShift.IsFinite)
            return null;
        var firstSpan = SplineBasis.FindSpan(law.Knots, 1, range.Min);
        var lastSpan = SplineBasis.FindSpan(law.Knots, 1, range.Max, SplineKnotSide.Left);
        if (firstSpan != lastSpan)
        {
            if (!(law.DomainStart <= range.Min && range.Min < range.Max && range.Max <= law.DomainEnd) ||
                !ExactRoundBuilder.TryReadAffineRadiusLawAcrossKnots(law, out var affine))
                return null;
            law = affine;
            firstSpan = law.Degree;
        }
        if (!law.Weights.IsEmpty && law.Weights[firstSpan - 1] != law.Weights[firstSpan])
            return null;

        var r0 = law.ControlPoints[firstSpan - 1].X;
        var r1 = law.ControlPoints[firstSpan].X;
        var lawStart = law.Knots[firstSpan];
        var slope = ((Interval)r1 - r0) / ((Interval)law.Knots[firstSpan + 1] - lawStart);
        var radius = r0 + slope * ((Interval)range.Min - lawStart);
        var endRadius = r0 + slope * ((Interval)range.Max - lawStart);
        if (!(radius.Low > 0 && endRadius.Low > 0 && double.IsFinite(radius.High) && double.IsFinite(endRadius.High)))
            return null;

        var guideWidth = (Interval)spine.LeaderDomain.Max - spine.LeaderDomain.Min;
        var velocity = spine.Travel / guideWidth + spine.RadiusShift * slope;
        // The envelope meets its ball in the plane perpendicular to center velocity.
        // These offsets are per unit radius, and are constant over an affine law.
        var shift = velocity * ((0 - slope) / velocity.SquaredLength);
        var a = spine.FirstRadius - shift;
        var b = spine.SecondRadius - shift;
        var half = (a.Normalize() + b.Normalize()) * .5;
        var weight = EnclosedVector.SquareRoot(half.SquaredLength);
        if (!(weight.Low > 0 && double.IsFinite(weight.High)) ||
            !(a.SquaredLength.Low > 0 && b.SquaredLength.Low > 0))
            return null;

        var middle = shift * weight + (a + b) / (2 * weight);
        var fraction = ((Interval)range.Min - spine.LeaderDomain.Min) / guideWidth;
        var center = spine.Center + spine.Travel * fraction + spine.RadiusShift * (radius - 1);
        var width = (Interval)range.Max - range.Min;
        var travel = velocity * width;
        var change = slope * width;
        Span<EnclosedVector> offsets = [spine.FirstRadius, middle, spine.SecondRadius];
        Span<Interval> weights = [1, weight, 1];
        var controls = new RoundedSplineControl[3];
        var motion = new RoundedSplineControl[3];
        for (var i = 0; i < offsets.Length; i++)
        {
            var value = center * weights[i] + offsets[i] * radius;
            var rate = travel * weights[i] + offsets[i] * change;
            if (!value.IsFinite || !rate.IsFinite)
                return null;
            controls[i] = new(value.X, value.Y, value.Z, weights[i]);
            motion[i] = new(rate.X, rate.Y, rate.Z, 0);
        }
        return new(spine.Origin, range, controls, motion);
    }

    private static PlanarRoundChart TranslateSection(PlanarBlendSpine spine, RoundedSplineControl[] section, double? thumbweight = null)
    {
        var motion = Array.ConvertAll(section, control =>
        {
            var displacement = spine.Travel * control.Weight;
            return new RoundedSplineControl(displacement.X, displacement.Y, displacement.Z, 0);
        });
        return new(spine.Origin, spine.LeaderDomain, section, motion, thumbweight);
    }

    internal void ReadTranslatedSectionJets(Span<HomogeneousTaylorControl> controls, out RoundedVector3d velocity)
    {
        // Constant-radius charts translate the whole section without changing its shape.
        var rate = motion[0];
        velocity = new RoundedVector3d(rate.X, rate.Y, rate.Z) / (section[0].Weight * ((Interval)stations.Max - stations.Min));
        for (var i = 0; i < controls.Length; i++)
        {
            var control = section[i];
            controls[i] = new(new(control.X, control.Y, control.Z), control.Weight);
        }
    }

    internal (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) Evaluate(double u, double v, bool includePartials = true)
    {
        var (s, t) = PlanarBlendSpine.MapParameters(stations, u, v, ProceduralBlendParameterMap.Identity);
        Span<RoundedSplineControl> work = stackalloc RoundedSplineControl[section.Length];
        Span<RoundedSplineControl> rates = stackalloc RoundedSplineControl[section.Length];
        PlaceSection(work, s);
        if (includePartials)
            motion.CopyTo(rates);
        for (var n = Degree; n > 1; n--)
        {
            Reduce(work[..(n + 1)], t);
            if (includePartials)
                Reduce(rates[..(n + 1)], t);
        }
        var before = work[0];
        var after = work[1];
        var control = Blend(before, after, t);
        var relative = new EnclosedVector(control.X, control.Y, control.Z) / control.Weight;
        var point = origin.Along(relative.Midpoint, 1);
        if (!point.IsFinite)
            throw new ArithmeticException("The planar round exceeds the finite range.");
        if (!includePartials)
            return (point, default, default);
        var slope = new EnclosedVector(after.X - before.X, after.Y - before.Y, after.Z - before.Z);
        var across = (slope - relative * (after.Weight - before.Weight)) * (Degree / control.Weight);
        var along = Blend(rates[0], rates[1], t);
        var du = (new EnclosedVector(along.X, along.Y, along.Z) / control.Weight).Midpoint.Divide(stations.Length);
        var dv = across.Midpoint;
        if (!du.IsFinite || !dv.IsFinite)
            throw new ArithmeticException("The planar round partials exceed the finite range.");
        return (point, du, dv);
    }

    internal bool TryEvaluateJet(double u, double v, out SurfaceDerivatives3d jet)
    {
        var (s, _) = PlanarBlendSpine.MapParameters(stations, u, v, ProceduralBlendParameterMap.Identity);
        Span<RoundedSplineControl> placed = stackalloc RoundedSplineControl[section.Length];
        PlaceSection(placed, s);
        Span<HomogeneousTaylorControl> controls = stackalloc HomogeneousTaylorControl[section.Length];
        for (var index = 0; index < placed.Length; index++)
        {
            var point = placed[index];
            var rate = motion[index];
            IntervalTaylor x = point.X;
            IntervalTaylor y = point.Y;
            IntervalTaylor z = point.Z;
            x[1] = rate.X / stations.Length;
            y[1] = rate.Y / stations.Length;
            z[1] = rate.Z / stations.Length;
            controls[index] = new(new(x, y, z), point.Weight);
        }
        return BlendDefinitionCertificate.TryEvaluateSection(origin, controls, v, out jet);
    }

    internal void ReadPatch(Bounds2d bounds, ProceduralBlendParameterMap map, Span<RoundedSplineControl> controls)
    {
        var (s0, t0) = PlanarBlendSpine.MapParameters(stations, bounds.Min.X, bounds.Min.Y, map);
        var (s1, t1) = PlanarBlendSpine.MapParameters(stations, bounds.Max.X, bounds.Max.Y, map);
        ReadRow(controls, s0, t0, t1, 0, map.SwapAxes ? 2 : 1);
        ReadRow(controls, s1, t0, t1, map.SwapAxes ? 1 : section.Length, map.SwapAxes ? 2 : 1);
    }

    private void ReadRow(Span<RoundedSplineControl> controls, Interval along, Interval t0, Interval t1, int first, int stride)
    {
        // Restrict or reverse each section by its homogeneous blossom.
        Span<RoundedSplineControl> row = stackalloc RoundedSplineControl[section.Length];
        PlaceSection(row, along);
        Span<RoundedSplineControl> work = stackalloc RoundedSplineControl[section.Length];
        for (var i = 0; i < section.Length; i++)
        {
            row.CopyTo(work);
            for (var n = Degree; n > 0; n--)
                Reduce(work[..(n + 1)], n > i ? t0 : t1);
            controls[first + stride * i] = work[0];
        }
    }

    private void PlaceSection(Span<RoundedSplineControl> work, Interval along)
    {
        for (var i = 0; i < work.Length; i++)
            work[i] = RoundedSplineControl.Add(section[i], RoundedSplineControl.Scale(motion[i], along));
    }

    internal static bool TryCreateForm(ProceduralBlendDefinition3d definition, Bounds2d domain, PlanarRoundChart? chart,
        double maximumDeviation, [NotNullWhen(true)] out ProceduralBlendSurface3d? surface)
    {
        if (!(maximumDeviation > 0 && double.IsFinite(maximumDeviation)))
            throw new ArgumentOutOfRangeException(nameof(maximumDeviation));
        surface = null;
        if (chart is null)
            return false;
        var map = ProceduralBlendParameterMap.Identity;
        var count = 2 * (chart.Degree + 1);
        Span<RoundedSplineControl> controls = stackalloc RoundedSplineControl[count];
        chart.ReadPatch(domain, map, controls);
        Span<Point3d> points = stackalloc Point3d[count];
        Span<double> weights = stackalloc double[count];
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            weights[i] = EnclosedVector.Middle(control.Weight);
            points[i] = chart.Origin.Along((new EnclosedVector(control.X, control.Y, control.Z) / control.Weight).Midpoint, 1);
            if (!points[i].IsFinite || !(weights[i] > 0 && double.IsFinite(weights[i])))
                return false;
        }
        Span<double> knots = stackalloc double[count];
        knots.Clear();
        knots[(chart.Degree + 1)..].Fill(1);
        var form = new BSplineSurface(1, chart.Degree, points, [domain.U.Min, domain.U.Min, domain.U.Max, domain.U.Max],
            knots, weights);
        if (!form.CertifyPlanarBlend(definition, map, maximumDeviation))
            return false;
        surface = new(definition, form, maximumDeviation);
        return true;
    }

    private static void Reduce(Span<RoundedSplineControl> controls, Interval t)
    {
        for (var i = 0; i < controls.Length - 1; i++)
            controls[i] = Blend(controls[i], controls[i + 1], t);
    }

    private static RoundedSplineControl Blend(RoundedSplineControl first, RoundedSplineControl second, Interval t) =>
        RoundedSplineControl.Add(RoundedSplineControl.Scale(first, 1 - t), RoundedSplineControl.Scale(second, t));
}
