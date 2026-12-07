// Adapts the form assembly and recertification in SolidCore's blend/fillet_section/{section,recertify}.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal readonly record struct RoundPatch(RoundedSplineControl[] Controls, double Error);

internal readonly record struct RoundSpanCertificate(RoundPatch Primary, RoundPatch? Alternate = null);

internal abstract class RoundSpanChart
{
    internal abstract Point3d Origin { get; }
    internal abstract int Degree { get; }
    internal virtual int SectionDegree => 2;
    internal virtual int SubdivisionLimit => 12;
    internal virtual bool UsesOutgoingRow(double station) => false;
    internal abstract bool TryPatch(Interval s0, Interval s1, double budget, out RoundSpanCertificate patch);

    internal static (ParameterInterval Domain, RoundSpanChart Chart)[] ReadContinuousSpans(
        ProceduralBlendDefinition3d definition, ParameterInterval range)
    {
        if (definition is not CircularRoundSurface3d { RadiusLaw: { } law } circle)
            return SplineSupportRoundChart.ReadSpans(definition, range);
        var firstSign = Math.Sign(definition.First.SignedOffset);
        var secondSign = Math.Sign(definition.Second.SignedOffset);
        var planar = PlanarBlendSpine.Create(definition.First with { SignedOffset = firstSign },
            definition.Second with { SignedOffset = secondSign }, definition.Leader);
        var cylindrical = circle.CylindricalSpine;
        if (planar is { RadiusShift.IsFinite: false })
            return [];
        if (planar is null && cylindrical is null)
            return SplineSupportRoundChart.ReadSpans(definition, range);
        var n = law.Degree;
        var knots = law.Knots;
        var first = SplineBasis.FindSpan(knots, n, range.Min);
        var last = SplineBasis.FindSpan(knots, n, range.Max, SplineKnotSide.Left);
        var source = new RoundedSplineControl[n + 1];
        var spans = new List<(ParameterInterval, RoundSpanChart)>();
        var previous = first;
        for (var k = first; k <= last; k++)
        {
            var start = knots[k];
            var end = knots[k + 1];
            if (start == end)
                continue;
            // A shared envelope section requires both the radius and its slope.
            // An interior knot of multiplicity below the degree guarantees both.
            if (k - previous >= n)
                return [];
            previous = k;
            for (var i = 0; i < source.Length; i++)
            {
                var j = k - n + i;
                Interval weight = law.Weights.IsEmpty ? 1d : law.Weights[j];
                source[i] = new(weight * law.ControlPoints[j].X, default, default, weight);
            }
            var net = BSplineSurface.ExtractAxis(source, n + 1, 1, k - n, knots, start, end, alongU: true);
            var numerator = Array.ConvertAll(net, c => c.X);
            var denominator = Array.ConvertAll(net, c => c.Weight);
            var domain = new ParameterInterval(start, end);
            RoundSpanChart chart = planar is { } spine
                ? new PlanarRadiusLawChart(spine, domain, numerator, denominator)
                : new CylindricalRadiusLawChart(cylindrical!.Value, firstSign, secondSign, domain, numerator, denominator);
            spans.Add((new(Math.Max(range.Min, start), Math.Min(range.Max, end)), chart));
        }
        return spans.ToArray();
    }

    internal static bool TryBuildForm(ProceduralBlendDefinition3d definition, ParameterInterval range, double tolerance,
        [NotNullWhen(true)] out ProceduralBlendSurface3d? surface)
    {
        surface = null;
        var spans = ReadContinuousSpans(definition, range);
        if (spans.Length == 0)
            return false;
        var degree = spans[0].Chart.Degree;
        var sectionDegree = spans[0].Chart.SectionDegree;
        var rowLength = sectionDegree + 1;
        var points = new List<Point3d>();
        var weights = new List<double>();
        var knots = Enumerable.Repeat(range.Min, degree + 1).ToList();
        foreach (var (domain, chart) in spans)
            if (!Append(chart, domain.Min, domain.Max, 0))
                return false;
        knots.Add(range.Max);
        var sectionKnots = new double[rowLength * 2];
        sectionKnots.AsSpan(rowLength).Fill(1);
        var form = new BSplineSurface(degree, sectionDegree, points.ToArray(), knots.ToArray(), sectionKnots, weights.ToArray());
        if (!form.CertifyPlanarBlend(definition, ProceduralBlendParameterMap.Identity, tolerance))
            return false;
        surface = new(definition, form, tolerance);
        return true;

        bool Append(RoundSpanChart chart, double lower, double upper, int depth)
        {
            if (!chart.TryPatch(lower, upper, tolerance * .2, out var certificate))
            {
                var mid = lower + (upper - lower) * .5;
                return depth < chart.SubdivisionLimit && lower < mid && mid < upper &&
                    Append(chart, lower, mid, depth + 1) && Append(chart, mid, upper, depth + 1);
            }

            // Match the projective scales before sharing an endpoint row.
            // Import proves the resulting net including the rounded joins.
            var controls = certificate.Primary.Controls;
            var first = points.Count == 0 ? 0 : rowLength;
            var scale = first == 0 ? 1 : weights[^rowLength] / Vector.Middle(controls[0].Weight);
            // A position jump shares the outgoing row, as SolidCore does.
            // The proof below accounts for its discrepancy on the incoming span.
            var replace = first != 0 && chart.UsesOutgoingRow(lower);
            for (var i = replace ? 0 : first; i < controls.Length; i++)
            {
                var c = controls[i];
                var weight = Vector.Middle(c.Weight) * scale;
                var point = chart.Origin.Along((new Vector(c.X, c.Y, c.Z) / c.Weight).Midpoint, 1);
                if (!(weight > 0 && double.IsFinite(weight)) || !point.IsFinite)
                    return false;
                if (i < first)
                {
                    weights[weights.Count - rowLength + i] = weight;
                    points[points.Count - rowLength + i] = point;
                }
                else
                {
                    weights.Add(weight);
                    points.Add(point);
                }
            }
            knots.AddRange(Enumerable.Repeat(upper, degree));
            return true;
        }
    }

    protected static Interval[] Restrict(Interval[] controls, Interval first, Interval last)
    {
        var output = new Interval[controls.Length];
        var work = new Interval[controls.Length];
        for (var i = 0; i < output.Length; i++)
        {
            controls.CopyTo(work, 0);
            for (var n = output.Length - 1; n > 0; n--)
            {
                var t = n > i ? first : last;
                for (var j = 0; j < n; j++)
                    work[j] = (1 - t) * work[j] + t * work[j + 1];
            }
            output[i] = work[0];
        }
        return output;
    }

    protected static Interval[] Differentiate(Interval[] controls, ParameterInterval domain)
    {
        var result = new Interval[controls.Length - 1];
        var scale = (Interval)result.Length / ((Interval)domain.Max - domain.Min);
        for (var i = 0; i < result.Length; i++)
            result[i] = (controls[i + 1] - controls[i]) * scale;
        return result;
    }
}
