// Adapts the moving touch circle in SolidCore's blend/fillet_section/definition.rs. See NOTICE.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal sealed class CylindricalRadiusLawChart(CylindricalRoundSpine.Geometry spine, int firstSign, int secondSign,
    ParameterInterval span, Interval[] numerator, Interval[] denominator) : RoundSpanChart
{
    private readonly Interval[][] _numerator = Derivatives(numerator, span);
    private readonly Interval[][] _denominator = Derivatives(denominator, span);

    internal override Point3d Origin => spine.Origin;
    internal override int Degree => 3;

    internal override bool TryPatch(Interval s0, Interval s1, double budget, out RoundSpanCertificate patch)
    {
        patch = default;
        var range = s0.Hull(s1);
        if (!TrySection(spine, firstSign, secondSign, range, ReadRadius(s0, s1), out var enclosed) ||
            !TrySection(spine, firstSign, secondSign, s0, ReadRadius(s0, s0), out var start) ||
            !TrySection(spine, firstSign, secondSign, s1, ReadRadius(s1, s1), out var end))
            return false;

        if (!HermiteRoundPatch.TryCreate(start, end, enclosed, s1 - s0, budget, out var controls, out var error))
            return false;
        patch = new(new(controls, error));
        return true;
    }

    internal static bool TryEvaluate(CylindricalRoundSpine.Geometry spine, int firstSign, int secondSign, double u,
        double v, double radius, double rate, double acceleration, bool includePartials,
        out (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) result)
    {
        result = default;
        IntervalTaylor law = (Interval)radius;
        law[1] = rate;
        law[2] = (Interval)acceleration / 2;
        if (!TrySection(spine, firstSign, secondSign, u, law, out var section))
            return false;
        var t = (Interval)v;
        var a = 1 - t;
        var w = (IntervalTaylor)a.Square() + section.Weight * (2 * a * t) + (IntervalTaylor)t.Square();
        var point = (section.First * a.Square() + section.Middle * (2 * a * t) + section.Second * t.Square()) / w;
        var position = spine.Origin.Along(point.Read(0).Midpoint, 1);
        if (!position.IsFinite)
            return false;
        if (!includePartials)
        {
            result = (position, default, default);
            return true;
        }
        var wRate = 2 * (t - a) + 2 * (a - t) * section.Weight[0];
        var across = (section.First.Read(0) * (-2 * a) + section.Middle.Read(0) * (2 * (a - t)) +
            section.Second.Read(0) * (2 * t) - point.Read(0) * wRate) / w[0];
        var along = point.Read(1);
        if (!along.IsFinite || !across.IsFinite)
            return false;
        result = (position, along.Midpoint, across.Midpoint);
        return true;
    }

    internal static bool TryEvaluateJet(CylindricalRoundSpine.Geometry spine, int firstSign, int secondSign,
        double u, double v, IntervalTaylor radius, out SurfaceDerivatives3d jet)
    {
        jet = default;
        if (!TrySection(spine, firstSign, secondSign, u, radius, out var section))
            return false;
        Span<HomogeneousTaylorControl> controls = stackalloc HomogeneousTaylorControl[3];
        section.CopyTo(controls);
        return BlendDefinitionCertificate.TryEvaluateSection(spine.Origin, controls, v, out jet);
    }

    private IntervalTaylor ReadRadius(Interval s0, Interval s1)
    {
        var width = (Interval)span.Max - span.Min;
        var u0 = (s0 - span.Min) / width;
        var u1 = (s1 - span.Min) / width;
        var exact = s0 == s1;
        IntervalTaylor n = default;
        IntervalTaylor d = default;
        for (var i = 0; i < IntervalTaylor.Count; i++)
        {
            n[i] = Enclose(_numerator[i]);
            d[i] = Enclose(_denominator[i]);
        }
        return d[0].Low > 0 ? n / d : default;

        Interval Enclose(Interval[] values)
        {
            if (values.Length == 1)
                return values[0];
            var restricted = Restrict(values, u0, u1);
            var range = restricted[0];
            if (!exact)
                for (var i = 1; i < restricted.Length; i++)
                    range = range.Hull(restricted[i]);
            return range;
        }
    }

    private static Interval[][] Derivatives(Interval[] controls, ParameterInterval domain)
    {
        var result = new Interval[IntervalTaylor.Count][];
        result[0] = controls;
        for (var i = 1; i < result.Length; i++)
        {
            var previous = result[i - 1];
            result[i] = previous.Length == 1 ? [0] : Differentiate(previous, domain);
            for (var j = 0; j < result[i].Length; j++)
                result[i][j] /= i;
        }
        return result;
    }

    private static bool TrySection(CylindricalRoundSpine.Geometry spine, int firstSign, int secondSign, Interval station,
        IntervalTaylor radius, out HomogeneousRoundSection section)
    {
        section = default;
        if (!(radius[0].Low > 0))
            return false;
        var signA = spine.Swapped ? secondSign : firstSign;
        var signB = spine.Swapped ? firstSign : secondSign;
        var a = radius * signA;
        var b = radius * signB;
        var ra = (IntervalTaylor)spine.FirstRadius + a;
        var rb = (IntervalTaylor)spine.SecondRadius.GetValueOrDefault() + b;
        var direction = (IntervalTaylorVector)spine.Direction;
        var x = (IntervalTaylor)spine.PlaneStation + b;
        if (spine.SecondRadius is { } cylinder)
        {
            if (!(rb[0].Low > 0))
                return false;
            // Equal offset magnitudes cancel the quadratic term in the radius law.
            var initial = (spine.FirstRadius.Square() - cylinder.Square() + spine.OtherOrigin.SquaredLength) / (2 * spine.Separation);
            var change = (spine.FirstRadius * signA - cylinder * signB) / spine.Separation;
            x = (IntervalTaylor)initial + radius * change;
        }
        var h2 = ra.Square() - x.Square();
        if (!(ra[0].Low > 0 && h2[0].Low > 0))
            return false;
        var transverse = direction * x + (IntervalTaylorVector)spine.Side * h2.Sqrt();
        var normalA = transverse / ra;
        var normalB = spine.SecondRadius.HasValue ? (transverse - spine.OtherOrigin) / rb : direction;
        var basePoint = (IntervalTaylorVector)spine.BasePoint + transverse;
        IntervalTaylor s = station;
        s[1] = 1;
        var fraction = (s - (IntervalTaylor)(Interval)spine.Domain.Min) /
            ((Interval)spine.Domain.Max - spine.Domain.Min);
        var ball = basePoint - (IntervalTaylorVector)spine.Axis * (basePoint.Dot(spine.Guide) / spine.Projection)
            + (IntervalTaylorVector)spine.Travel * fraction;
        var offsetA = normalA * (default(IntervalTaylor) - a);
        var offsetB = normalB * (default(IntervalTaylor) - b);
        if (!HomogeneousRoundSection.TryCreateEnvelope(ball, ball + offsetA, ball + offsetB, offsetA, offsetB, out section))
            return false;
        if (spine.Swapped)
            section = new(section.Second, section.Middle, section.First, section.Weight);
        return true;
    }

}
