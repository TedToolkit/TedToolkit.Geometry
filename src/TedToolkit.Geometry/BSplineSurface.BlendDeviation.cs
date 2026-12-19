// Adapts the homogeneous patch difference bound in SolidCore's blend/fillet_section/recertify.rs. See NOTICE.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Point = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal bool CertifyPlanarBlend(ProceduralBlendDefinition3d definition, ProceduralBlendParameterMap map, double tolerance,
        bool sectionContinuation = false)
    {
        if (!sectionContinuation && map == ProceduralBlendParameterMap.Identity &&
            definition is HighOrderRoundSurface3d { CoaxialRound: { } coaxial } &&
            definition.Domain == ActiveSurfaceBounds && CertifyCoaxialBlend(coaxial, tolerance))
            return true;

        if (!sectionContinuation && map == ProceduralBlendParameterMap.Identity &&
            definition is CircularRoundSurface3d { RadiusLaw: null } extruded && definition.Domain == ActiveSurfaceBounds &&
            CertifyExtrudedRound(extruded, tolerance) is { } verdict)
            return verdict;

        (int Order, Interval Thumbweight)? continuation = null;
        if (sectionContinuation)
        {
            var bounds = ActiveSurfaceBounds;
            var first = map.ToDefinition(bounds.Min.X, bounds.Min.Y);
            var last = map.ToDefinition(bounds.Max.X, bounds.Max.Y);
            var across = map.SwapAxes ? bounds.U : bounds.V;
            var section = MapSection(map, across.Min).Hull(MapSection(map, across.Max));
            if (!section.IsFinite)
                return false;
            if (first.Y < 0 || first.Y > 1 || last.Y < 0 || last.Y > 1)
            {
                if (definition is HighOrderRoundSurface3d high)
                {
                    if (!BlendSectionContinuation.TryGetThumbweight(high, new(first.X, last.X), out var weight) ||
                        !(BlendSectionContinuation.GetSectionWeights(high.Order, new(0, 1), section.Hull(new(0, 1)), weight).Minimum > 0))
                        return false;
                    continuation = (high.Order, weight);
                }
                else
                    continuation = (definition is CircularRoundSurface3d ? 1 : 0, default);
            }
        }
        if (!sectionContinuation && definition is ChamferSurface3d chordDefinition &&
            CertifyConditionedChamfer(chordDefinition, map, tolerance) is { } proved)
            return proved;

        var chamfer = (definition as ChamferSurface3d)?.PlanarChart;
        var round = definition.PlanarRound;
        if (round is null && definition is CircularRoundSurface3d circle)
        {
            var min = ActiveSurfaceBounds.Min;
            var max = ActiveSurfaceBounds.Max;
            round = circle.ReadPlanarRound(new(map.ToDefinition(min.X, min.Y).X, map.ToDefinition(max.X, max.Y).X));
            if (round is null)
                return CertifyRoundSpans(circle, map, tolerance, continuation);
        }
        if (round is null && (definition is HighOrderRoundSurface3d || definition is ChamferSurface3d && chamfer is null))
            return CertifyRoundSpans(definition, map, tolerance, continuation);
        var origin = chamfer?.Origin ?? round?.Origin;
        if (origin is null)
            return false;

        var sectionDegree = round?.Degree ?? 1;
        var targetU = map.SwapAxes ? sectionDegree : 1;
        var targetV = map.SwapAxes ? 1 : sectionDegree;
        var limit = ((Interval)tolerance).Square().Low;
        var uSpans = ReadSpans(_knotsU, DegreeU, ActiveSurfaceBounds.U);
        var vSpans = ReadSpans(_knotsV, DegreeV, ActiveSurfaceBounds.V);
        Span<RoundedSplineControl> target = stackalloc RoundedSplineControl[(targetU + 1) * (targetV + 1)];
        foreach (var (u, spanU) in uSpans)
        foreach (var (v, spanV) in vSpans)
        {
            var bounds = new Bounds2d(u, v);
            var source = ExtractSectionControls(this, bounds, spanU, spanV, origin.Value, 1);
            if (!RoundedSplineControl.TryMakeWeightsPositive(source))
                return false;
            if (round is not null)
                round.ReadPatch(bounds, map, target);
            else if (chamfer is { } chord)
            {
                target[0] = ToControl(chord.Enclose(u.Min, v.Min, map));
                target[1] = ToControl(chord.Enclose(u.Min, v.Max, map));
                target[2] = ToControl(chord.Enclose(u.Max, v.Min, map));
                target[3] = ToControl(chord.Enclose(u.Max, v.Max, map));
            }
            if (!CertifyRationalPatch(source, target, DegreeU, DegreeV, targetU, targetV, limit))
                return false;
        }
        return true;

        static RoundedSplineControl ToControl(Point point) => new(point.X, point.Y, point.Z, 1);
    }

    private bool CertifyRoundSpans(ProceduralBlendDefinition3d definition, ProceduralBlendParameterMap map, double tolerance,
        (int Order, Interval Thumbweight)? continuation, int remaining = int.MaxValue)
    {
        var bounds = ActiveSurfaceBounds;
        var range = new ParameterInterval(map.ToDefinition(bounds.Min.X, bounds.Min.Y).X,
            map.ToDefinition(bounds.Max.X, bounds.Max.Y).X);
        var charts = RoundSpanChart.ReadContinuousSpans(definition, range);
        if (charts.Length == 0)
            return false;
        var stationDomain = map.SwapAxes ? bounds.V : bounds.U;
        var sectionSpans = map.SwapAxes
            ? ReadSpans(_knotsU, DegreeU, bounds.U)
            : ReadSpans(_knotsV, DegreeV, bounds.V);
        foreach (var (domain, chart) in charts)
        {
            var station = stationDomain;
            if (charts.Length > 1)
            {
                // The inverse image of a law knot can fall between two doubles.
                // Enclose it on both sides to cover the whole modeled rectangle.
                var first = ToForm(domain.Min);
                var last = ToForm(domain.Max);
                var lower = Math.Max(stationDomain.Min, Math.Min(first.Low, last.Low));
                var upper = Math.Min(stationDomain.Max, Math.Max(first.High, last.High));
                if (!(lower < upper))
                    return false;
                station = new(lower, upper);
            }
            var stationSpans = map.SwapAxes
                ? ReadSpans(_knotsV, DegreeV, station)
                : ReadSpans(_knotsU, DegreeU, station);
            foreach (var (a, along) in stationSpans)
            foreach (var (b, across) in sectionSpans)
            {
                var ok = map.SwapAxes
                    ? Verify(chart, new(b, a), across, along, 0)
                    : Verify(chart, new(a, b), along, across, 0);
                if (!ok)
                    return false;
            }
        }
        return true;

        Interval ToForm(double knot) => map.Offset.X == 0 && map.Scale.X == 1
            ? (Interval)knot
            : ((Interval)knot - map.Offset.X) / map.Scale.X;

        bool Verify(RoundSpanChart chart, Bounds2d piece, int spanU, int spanV, int depth)
        {
            if (remaining-- <= 0)
                return false;
            var station = map.SwapAxes ? piece.V : piece.U;
            var across = map.SwapAxes ? piece.U : piece.V;
            var identityClock = map.Scale.X == 1 && map.Offset.X == 0;
            var s0 = identityClock ? (Interval)station.Min : map.Offset.X + (Interval)map.Scale.X * station.Min;
            var s1 = identityClock ? (Interval)station.Max : map.Offset.X + (Interval)map.Scale.X * station.Max;
            if (chart.TryPatch(s0, s1, tolerance * .25, out var reference))
            {
                var source = ExtractSectionControls(this, piece, spanU, spanV, chart.Origin, 1);
                if (!RoundedSplineControl.TryMakeWeightsPositive(source))
                    return false;
                var fitsPrimary = FitsReference(chart, across, source, reference.Primary, out var refine);
                if (reference.Alternate is not { } alternate)
                {
                    if (fitsPrimary || !refine)
                        return fitsPrimary;
                }
                else if (fitsPrimary && FitsReference(chart, across, source, alternate, out _))
                    return true;
                // A continued branch may only be needed near the knot.
                // Subdivision lets each child prove which branches reach it.
            }
            var mid = station.Min + (station.Max - station.Min) * .5;
            if (depth == chart.SubdivisionLimit || !(station.Min < mid && mid < station.Max))
                return false;
            var a = new ParameterInterval(station.Min, mid);
            var b = new ParameterInterval(mid, station.Max);
            return map.SwapAxes
                ? Verify(chart, new(across, a), spanU, spanV, depth + 1) && Verify(chart, new(across, b), spanU, spanV, depth + 1)
                : Verify(chart, new(a, across), spanU, spanV, depth + 1) && Verify(chart, new(b, across), spanU, spanV, depth + 1);
        }

        bool FitsReference(RoundSpanChart chart, ParameterInterval across, RoundedSplineControl[] source, RoundPatch reference,
            out bool refine)
        {
            refine = false;
            var t0 = ChartSectionValue(across.Min);
            var t1 = ChartSectionValue(across.Max);
            var count = chart.SectionDegree + 1;
            var rows = chart.Degree + 1;
            var raw = reference.Controls;
            var target = new RoundedSplineControl[raw.Length];
            Span<RoundedSplineControl> row = stackalloc RoundedSplineControl[count];
            for (var i = 0; i < rows; i++)
            {
                var controls = raw.AsSpan(i * count, count);
                for (var j = 0; j < count; j++)
                {
                    var index = map.SwapAxes ? j * rows + i : i * count + j;
                    if (t0 == (Interval)0 && t1 == (Interval)1)
                    {
                        target[index] = controls[j];
                        continue;
                    }
                    controls.CopyTo(row);
                    for (var n = count - 1; n > 0; n--)
                    {
                        var t = n > j ? t0 : t1;
                        for (var k = 0; k < n; k++)
                            row[k] = Blend(row[k], row[k + 1], t);
                    }
                    target[index] = row[0];
                }
            }
            Interval referenceError = reference.Error;
            if (continuation is { } continued)
            {
                var section = t0.Hull(t1);
                var outside = Math.Max(-section.Low, ((Interval)section.High).TightSubtract(1).High);
                if (outside > 0)
                {
                    var maximum = 0d;
                    foreach (var control in raw)
                        maximum = Math.Max(maximum, control.Weight.High);
                    var minimum = double.PositiveInfinity;
                    foreach (var control in target)
                        minimum = Math.Min(minimum, control.Weight.Low);
                    var weights = BlendSectionContinuation.GetSectionWeights(continued.Order, new(0, 1), section, continued.Thumbweight);
                    if (!(minimum > 0 && weights.Minimum > 0))
                        return false;
                    var growth = BlendSectionContinuation.GetGrowth(chart.SectionDegree, chart.SectionDegree, outside,
                        weights, maximum, minimum);
                    referenceError = referenceError.TightMultiply(growth);
                    if (!referenceError.IsFinite)
                        return false;
                    // The Hermite certificate bounds the reference on the original section.
                    // Subdivide along the leader when its extrapolated error needs a tighter proof.
                    refine = referenceError.High > tolerance * .125;
                }
            }
            var available = ((Interval)tolerance).TightSubtract(referenceError).Low;
            if (!(available > 0))
                return false;
            return CertifyRationalPatch(source, target, DegreeU, DegreeV, map.SwapAxes ? chart.SectionDegree : chart.Degree,
                map.SwapAxes ? chart.Degree : chart.SectionDegree, ((Interval)available).Square().Low);
        }

        Interval ChartSectionValue(double t) => map.Offset.Y == 0 && map.Scale.Y == 1
            ? (Interval)t : map.Offset.Y + (Interval)map.Scale.Y * t;

        static RoundedSplineControl Blend(RoundedSplineControl a, RoundedSplineControl b, Interval t) =>
            RoundedSplineControl.Add(RoundedSplineControl.Scale(a, 1 - t), RoundedSplineControl.Scale(b, t));
    }

    private static Interval MapSection(ProceduralBlendParameterMap map, double parameter) =>
        ((Interval)map.Scale.Y).TightMultiply(parameter).TightAdd(map.Offset.Y);

    private static bool CertifyRationalPatch(RoundedSplineControl[] source, ReadOnlySpan<RoundedSplineControl> target,
        int degreeU, int degreeV, int targetU, int targetV, double limit)
    {
        var u = degreeU + targetU;
        var v = degreeV + targetV;
        var residual = new RoundedSplineControl[(u + 1) * (v + 1)];
        Span<Interval> weightsU = stackalloc Interval[targetU + 1];
        Span<Interval> weightsV = stackalloc Interval[targetV + 1];
        // Clear the two denominators at equal form parameters. The residual is
        // (Nf * Wg - Ng * Wf) / (Wf * Wg), in the product Bernstein basis.
        for (var i = 0; i <= u; i++)
        {
            var firstU = RoundedBernstein.FillProductWeights(targetU, degreeU, i, weightsU, out var countU);
            for (var j = 0; j <= v; j++)
            {
                var firstV = RoundedBernstein.FillProductWeights(targetV, degreeV, j, weightsV, out var countV);
                var index = i * (v + 1) + j;
                for (var a = 0; a < countU; a++)
                for (var b = 0; b < countV; b++)
                {
                    var iu = firstU + a;
                    var iv = firstV + b;
                    var f = source[(i - iu) * (degreeV + 1) + j - iv];
                    var g = target[iu * (targetV + 1) + iv];
                    var d = new RoundedSplineControl(f.X * g.Weight - g.X * f.Weight,
                        f.Y * g.Weight - g.Y * f.Weight, f.Z * g.Weight - g.Z * f.Weight, f.Weight * g.Weight);
                    residual[index] = RoundedSplineControl.Add(residual[index],
                        RoundedSplineControl.Scale(d, weightsU[a] * weightsV[b]));
                }
            }
        }
        return FitsResidual(residual, u, v, limit, subdivisions: 12);
    }

    private static bool FitsResidual(RoundedSplineControl[] controls, int degreeU, int degreeV, double limit, int subdivisions)
    {
        if (!Within(controls[0], limit) || !Within(controls[degreeV], limit) ||
            !Within(controls[degreeU * (degreeV + 1)], limit) || !Within(controls[^1], limit))
            return false;
        foreach (var control in controls)
        {
            if (Within(control, limit))
                continue;
            if (subdivisions == 0)
                return false;
            var (left, right) = BisectControlGrid(controls, degreeU, degreeV, alongU: subdivisions % 2 == 0);
            return FitsResidual(left, degreeU, degreeV, limit, subdivisions - 1) &&
                FitsResidual(right, degreeU, degreeV, limit, subdivisions - 1);
        }
        return true;

        static bool Within(RoundedSplineControl control, double limit) => control.Weight.Low > 0 &&
            (new Point(control.X / control.Weight, control.Y / control.Weight, control.Z / control.Weight)).SquaredLength.High <= limit;
    }
}
