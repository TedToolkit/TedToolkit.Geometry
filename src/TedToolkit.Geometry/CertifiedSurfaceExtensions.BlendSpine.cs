// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the along-spine branch of surface/extend/blend.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class CertifiedSurfaceExtensions
{
    private static CertifiedSurfaceBoundaryExtension ExtendBlendSpine(ProceduralBlendSurface3d blend, Bounds2d domain,
        Bounds2d measure, SurfaceBoundarySides side, bool low, double distance)
    {
        var map = blend.ParameterMap;
        var net = blend.NurbsForm;
        if (map.SwapAxes || net.DegreeU != 3 || net.ControlPointCountV != net.DegreeV + 1 ||
            blend.Domain.V != domain.V || map.ToDefinition(0, domain.V.Min).Y != 0 || map.ToDefinition(0, domain.V.Max).Y != 1)
            return new(CertifiedSurfaceExtensionStatus.UnsupportedSurface, null, domain, domain);
        var joint = low ? net.DomainU.Start : net.DomainU.End;
        if (!blend.Domain.Contains(domain.Min) || !blend.Domain.Contains(domain.Max) || SideCoordinate(domain, true, low) != joint)
            throw new ArgumentException("The source rectangle must share the active spine boundary.", nameof(domain));
        var original = blend.Definition;
        var oldStation = Station(joint);
        var towardStart = low == (map.Scale.X > 0);
        var spineEnd = towardStart ? original.Domain.U.Min : original.Domain.U.Max;
        if (oldStation != spineEnd && !(original.Domain.U.Min < oldStation && oldStation < original.Domain.U.Max))
            return new(CertifiedSurfaceExtensionStatus.UnsupportedSurface, null, domain, domain);

        var lastTarget = double.NaN;
        ProceduralBlendDefinition3d? lastDefinition = null;
        var lastBound = 0d;
        var result = net.SolveBlendSpineDistance(distance, side, measure, low, Make);
        if (result.Status != CertifiedSurfaceExtensionStatus.Extended)
            return new(result.Status, null, domain, domain, WorkableDistance: result.WorkableDistance);
        var grown = result.Surface!;
        var boundary = low ? grown.DomainU.Start : grown.DomainU.End;
        if ((lastTarget != boundary || lastDefinition is null) && Make(boundary).Surface is null)
            return new(CertifiedSurfaceExtensionStatus.DistanceNotCertified, null, domain, domain);
        var continued = new ProceduralBlendSurface3d(lastDefinition!, grown, lastBound, map);
        return new(result.Status, continued, WidenDomain(domain, true, low, boundary), domain, result.Length,
            MaximumConstructionError: result.MaximumConstructionError!.Value);

        (BSplineSurface? Surface, double Rounding) Make(double target)
        {
            lastTarget = target;
            lastDefinition = null;
            var nextStation = Station(target);
            if (!double.IsFinite(nextStation) || (towardStart ? nextStation >= oldStation : nextStation <= oldStation) ||
                BlendSpineContinuation.Continue(original, nextStation) is not { } definition)
                return default;
            var stations = BlendSpineContinuation.GetInteriorStations(definition, new(oldStation, nextStation));
            var splits = new List<double>(stations.Length + 1);
            var modeled = new ParameterInterval(joint, target);
            foreach (var station in stations)
            {
                var parameter = (station - map.Offset.X) / map.Scale.X;
                if (!(modeled.Min < parameter && parameter < modeled.Max))
                    return default;
                splits.Add(parameter);
            }
            splits.Sort();
            if (low)
                splits.Reverse();
            splits.Add(target);
            var first = joint;
            var current = net;
            var rounding = 0d;
            var bound = blend.FormDeviationBound;
            foreach (var end in splits)
            {
                var range = new ParameterInterval(Station(first), Station(end));
                if (!(range.Length > 0) || !BlendSpineContinuation.FeetStayOnSupports(definition, range) ||
                    BuildSpineStrip(definition, range, new(first, end), blend) is not { } strip ||
                    current.AppendBlendSpineStrip(strip, low) is not { } joined)
                    return default;
                var stripBound = ((Interval)blend.FormDeviationBound).TightAdd(joined.JoinError).TightAdd(joined.Rounding).High;
                bound = Math.Max(bound, stripBound);
                rounding = Math.Max(rounding, joined.Rounding);
                current = joined.Surface;
                first = end;
            }
            if (!double.IsFinite(bound))
                return default;
            lastDefinition = definition;
            lastBound = bound;
            return (current, rounding);
        }

        double Station(double u) => map.ToDefinition(u, domain.V.Min).X;
    }

    private static BSplineSurface? BuildSpineStrip(ProceduralBlendDefinition3d definition, ParameterInterval authored,
        ParameterInterval formStations, ProceduralBlendSurface3d source)
    {
        var bound = source.FormDeviationBound;
        var chart = definition switch
        {
            ChamferSurface3d chamfer => chamfer.PlanarChart?.ToSplineChart() ?? chamfer.PlanarRound,
            CircularRoundSurface3d circular => circular.ReadPlanarRound(authored),
            _ => definition.PlanarRound,
        };
        ProceduralBlendSurface3d? reference;
        if (chart is not null)
        {
            if (!PlanarRoundChart.TryCreateForm(definition, new(authored, new(0, 1)), chart, bound, out reference))
                return null;
        }
        else if (!RoundSpanChart.TryBuildForm(definition, authored, bound, out reference))
            return null;

        var strip = reference.NurbsForm;
        var width = source.NurbsForm.DegreeV;
        if (strip.DegreeV > width)
            return null;
        if (source.ParameterMap == ProceduralBlendParameterMap.Identity && strip.DegreeU == 3 && strip.DegreeV == width)
            return strip;
        if (source.ParameterMap.Scale.X < 0)
            strip = strip.ReverseU();
        strip = strip.ElevateDegreeU(3).ElevateDegreeV(width)
            .Reparameterize(new(formStations, source.Domain.V));
        return strip.CertifyPlanarBlend(definition, source.ParameterMap, bound) ? strip : null;
    }
}
