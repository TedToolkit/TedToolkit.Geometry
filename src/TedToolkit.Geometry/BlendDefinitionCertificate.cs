// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts homogeneous section differentiation in SolidCore's blend/fillet_section/definition_box.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal readonly record struct BlendPartialBounds(RoundedVector3d U, RoundedVector3d V, RoundedVector3d UU,
    RoundedVector3d UV, RoundedVector3d VV)
{
    internal RoundedVector3d? RailNormal { get; init; }

    internal RoundedVector3d Normal(bool reversed) => reversed ? V.Cross(U) : U.Cross(V);

    internal RoundedVector3d Direction(bool reversed)
    {
        var normal = Normal(reversed);
        if (RailNormal is not { } rail)
            return normal;
        // At a regular rail both section tangents lie in the support tangent
        // plane. The partials' cross product proves rank and the common sign.
        var agreement = normal.Dot(rail);
        return agreement.Low > 0 ? rail : agreement.High < 0 ? default(RoundedVector3d) - rail : normal;
    }

    internal BlendPartialBounds Hull(BlendPartialBounds other) =>
        new(Hull(U, other.U), Hull(V, other.V), Hull(UU, other.UU), Hull(UV, other.UV), Hull(VV, other.VV))
        {
            RailNormal = RailNormal is { } a && other.RailNormal is { } b ? Hull(a, b) : null,
        };

    private static RoundedVector3d Hull(RoundedVector3d first, RoundedVector3d second) =>
        new(first.X.Hull(second.X), first.Y.Hull(second.Y), first.Z.Hull(second.Z));
}

internal sealed class BlendDefinitionCertificate(ProceduralBlendParameterMap map, ParameterInterval leader,
    PlanarRoundChart? translated, (ParameterInterval Domain, RoundSpanChart Chart)[] spans)
{
    internal static BlendDefinitionCertificate? TryCreate(ProceduralBlendSurface3d blend)
    {
        if (blend.Definition is not CircularRoundSurface3d { RadiusLaw: null } definition)
            return null;

        var map = blend.ParameterMap;
        var bounds = blend.Domain;
        var lo = map.ToDefinition(bounds.Min.X, bounds.Min.Y).X;
        var hi = map.ToDefinition(bounds.Max.X, bounds.Max.Y).X;
        var leader = new ParameterInterval(Math.Min(lo, hi), Math.Max(lo, hi));
        var exact = definition.PlanarRound;
        if (exact is not null)
            return new(map, leader, exact, []);
        var spans = SplineSupportRoundChart.ReadSpans(definition, leader);
        return spans.Length > 0 ? new(map, leader, null, spans) : null;
    }

    internal bool TryRead(Interval u, Interval v, int order, out BlendPartialBounds partials)
    {
        partials = default;
        if (map.SwapAxes)
            (u, v) = (v, u);
        var station = Map(u, map.Scale.X, map.Offset.X);
        var section = Map(v, map.Scale.Y, map.Offset.Y);
        if (translated is not null)
        {
            Span<HomogeneousTaylorControl> jets = stackalloc HomogeneousTaylorControl[3];
            translated.ReadTranslatedSectionJets(jets, out var velocity);
            if (!TryProject(jets, section, order, out var local))
                return false;
            partials = ToForm(local with { U = velocity, UU = default, UV = default });
            return true;
        }

        // The map and the chart endpoints describe the same closed leader range.
        var start = Math.Max(station.Low, leader.Min);
        var end = Math.Min(station.High, leader.Max);
        if (start > end)
            return false;
        var covered = start;
        var found = false;
        foreach (var (domain, span) in spans)
        {
            if (domain.Max < start || domain.Min > end)
                continue;
            var from = Math.Max(start, domain.Min);
            var to = Math.Min(end, domain.Max);
            if (from > covered || span is not SplineSupportRoundChart chart ||
                !chart.TryReadDefinitionPartials(new(from, to), section, order, out var local))
                return false;
            partials = found ? partials.Hull(local) : local;
            found = true;
            covered = Math.Max(covered, to);
        }
        if (!found || covered < end)
            return false;
        partials = ToForm(partials);
        return true;
    }

    private BlendPartialBounds ToForm(BlendPartialBounds local)
    {
        Interval s = map.Scale.X;
        Interval t = map.Scale.Y;
        var su = Scale(local.U, s);
        var sv = Scale(local.V, t);
        var suu = Scale(local.UU, s == (Interval)1 ? s : s.Square());
        var suv = Scale(local.UV, s == (Interval)1 ? t : t == (Interval)1 ? s : s * t);
        var svv = Scale(local.VV, t == (Interval)1 ? t : t.Square());
        var mapped = map.SwapAxes ? new BlendPartialBounds(sv, su, svv, suv, suu) : new(su, sv, suu, suv, svv);
        return mapped with { RailNormal = local.RailNormal };
    }

    private static RoundedVector3d Scale(RoundedVector3d vector, Interval factor) =>
        factor == (Interval)1 ? vector : vector * factor;

    private static Interval Map(Interval value, double scale, double offset) =>
        (scale == 1 ? value : value * scale) + offset;

    internal static bool TryProject(ReadOnlySpan<HomogeneousTaylorControl> jets, Interval section, int order,
        out BlendPartialBounds partials) => TryProject(jets, section, order, out _, out partials);

    internal static bool TryEvaluateSection(Point3d origin, ReadOnlySpan<HomogeneousTaylorControl> jets, double section,
        out SurfaceDerivatives3d result)
    {
        result = default;
        if (!TryProject(jets, section, 2, out var point, out var partials))
            return false;
        var position = origin.Along(Middle(point), 1);
        if (!position.IsFinite)
            return false;
        result = new(position, Middle(partials.U), Middle(partials.V), Middle(partials.UU), Middle(partials.UV), Middle(partials.VV));
        return true;

        static Vector3d Middle(RoundedVector3d value) =>
            new(PlanarBlendSpine.EnclosedVector.Middle(value.X), PlanarBlendSpine.EnclosedVector.Middle(value.Y),
                PlanarBlendSpine.EnclosedVector.Middle(value.Z));
    }

    internal static bool TryEvaluateMixedStationSection(Point3d origin, ReadOnlySpan<HomogeneousTaylorControl> controls,
        double section, out SmoothInteriorSectionJet jet)
    {
        jet = default;
        if (!origin.IsFinite || !(section >= 0 && section <= 1) || controls.Length is < 2 or > 14)
            return false;

        const int rowLength = 3;
        Span<RoundedSplineControl> homogeneous = stackalloc RoundedSplineControl[rowLength * rowLength];
        for (var s = 0; s < rowLength; s++)
        for (var t = 0; t < rowLength; t++)
            homogeneous[s * rowLength + t] = ReadGeneral(s, t, controls, section);
        var weight = homogeneous[0].Weight;
        if (!(weight.Low > 0 && double.IsFinite(weight.High)))
            return false;

        // Differentiate numerator = weight * Cartesian point. Each nonconstant weight term uses
        // a Cartesian entry already obtained at a lower station or section derivative order.
        Span<RoundedVector3d> projected = stackalloc RoundedVector3d[rowLength * rowLength];
        for (var s = 0; s < rowLength; s++)
        for (var t = 0; t < rowLength; t++)
        {
            var index = s * rowLength + t;
            var numerator = Vector(homogeneous[index]);
            for (var i = 0; i <= s; i++)
            for (var j = i == 0 ? 1 : 0; j <= t; j++)
            {
                var term = homogeneous[i * rowLength + j].Weight * (Choose(s, i) * Choose(t, j));
                numerator -= projected[(s - i) * rowLength + t - j] * term;
            }
            var value = numerator / weight;
            if (!value.IsFinite)
                return false;
            projected[index] = value;
        }

        var point = projected[0] + new RoundedVector3d(origin);
        if (!point.IsFinite)
            return false;
        jet = new(new(point, projected[1], projected[2]), new(projected[3], projected[4], projected[5]),
            new(projected[6], projected[7], projected[8]));
        return true;

        static int Choose(int order, int index) => order == 2 && index == 1 ? 2 : 1;
    }

    private static bool TryProject(ReadOnlySpan<HomogeneousTaylorControl> jets, Interval section, int order,
        out RoundedVector3d position,
        out BlendPartialBounds partials)
    {
        partials = default;
        position = default;
        var point = Read(0, 0, jets, section);
        if (!(point.Weight.Low > 0 && double.IsFinite(point.Weight.High)))
            return false;
        var s = Read(1, 0, jets, section);
        var t = Read(0, 1, jets, section);
        var p = Vector(point) / point.Weight;
        position = p;
        var ps = (Vector(s) - p * s.Weight) / point.Weight;
        var pt = (Vector(t) - p * t.Weight) / point.Weight;
        var pss = order == 2 ? Second(Read(2, 0, jets, section), ps, ps, s, s) : default;
        var pst = order == 2 ? Second(Read(1, 1, jets, section), ps, pt, s, t) : default;
        var ptt = order == 2 ? Second(Read(0, 2, jets, section), pt, pt, t, t) : default;
        partials = new(ps, pt, pss, pst, ptt);
        return ps.IsFinite && pt.IsFinite && pss.IsFinite && pst.IsFinite && ptt.IsFinite;

        RoundedVector3d Second(RoundedSplineControl mixed, RoundedVector3d a, RoundedVector3d b,
            RoundedSplineControl first, RoundedSplineControl second) =>
            (Vector(mixed) - p * mixed.Weight - a * second.Weight - b * first.Weight) / point.Weight;
    }

    private static RoundedSplineControl Read(int ds, int dt, ReadOnlySpan<HomogeneousTaylorControl> jets, Interval section)
    {
        if (jets.Length != 3)
            return ReadGeneral(ds, dt, jets, section);
        var a = jets[0].Read(ds);
        var b = jets[1].Read(ds);
        var c = jets[2].Read(ds);
        var ab = dt == 0 ? Blend(a, b, section) : Difference(b, a);
        var bc = dt == 0 ? Blend(b, c, section) : Difference(c, b);
        var result = dt == 2 ? Difference(bc, ab) : Blend(ab, bc, section);
        return ds == 2 || dt > 0 ? RoundedSplineControl.Scale(result, 2) : result;
    }

    private static RoundedSplineControl ReadGeneral(int ds, int dt, ReadOnlySpan<HomogeneousTaylorControl> jets, Interval section)
    {
        if (dt >= jets.Length)
            return default;
        Span<RoundedSplineControl> controls = stackalloc RoundedSplineControl[jets.Length];
        for (var i = 0; i < jets.Length; i++)
            controls[i] = jets[i].Read(ds);
        var degree = jets.Length - 1;
        for (var d = 0; d < dt; d++, degree--)
            for (var i = 0; i < degree; i++)
                controls[i] = RoundedSplineControl.Scale(Difference(controls[i + 1], controls[i]), degree);
        for (; degree > 0; degree--)
            for (var i = 0; i < degree; i++)
                controls[i] = Blend(controls[i], controls[i + 1], section);
        return ds == 2 ? RoundedSplineControl.Scale(controls[0], 2) : controls[0];
    }

    private static RoundedSplineControl Difference(RoundedSplineControl a, RoundedSplineControl b) =>
        new(a.X - b.X, a.Y - b.Y, a.Z - b.Z, a.Weight - b.Weight);

    private static RoundedSplineControl Blend(RoundedSplineControl a, RoundedSplineControl b, Interval section)
    {
        var lower = At(section.Low);
        if (section.Low == section.High)
            return lower;
        var upper = At(section.High);
        return new(lower.X.Hull(upper.X), lower.Y.Hull(upper.Y), lower.Z.Hull(upper.Z), lower.Weight.Hull(upper.Weight));

        RoundedSplineControl At(double t) => t is 0 ? a : t is 1 ? b : RoundedSplineControl.Blend(a, b, t);
    }

    private static RoundedVector3d Vector(RoundedSplineControl control) => new(control.X, control.Y, control.Z);
}
