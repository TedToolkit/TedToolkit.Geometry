// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the in-domain and ruled-extension jets in offset/offset_executive/reach/net.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Jet = TedToolkit.Geometry.SurfaceCertification.GapSurfaceJet;

namespace TedToolkit.Geometry;

internal sealed class LocalOffsetSplineNet
{
    private readonly BSplineSurface _surface;
    private readonly bool[] _ruled;

    internal LocalOffsetSplineNet(BSplineSurface surface)
    {
        _surface = surface;
        Domain = surface.ActiveSurfaceBounds;
        _ruled = [CanExtend(true, true), CanExtend(true, false), CanExtend(false, true), CanExtend(false, false)];
    }

    internal Bounds2d Domain { get; }

    internal bool TryJet(Interval u, Interval v, out Jet result)
    {
        result = default;
        if (!u.IsFinite || !v.IsFinite)
            return false;
        Span<AxisPiece> acrossU = stackalloc AxisPiece[3];
        Span<AxisPiece> acrossV = stackalloc AxisPiece[3];
        var countU = Split(u, Domain.U, acrossU);
        var countV = Split(v, Domain.V, acrossV);
        var any = false;
        foreach (var a in acrossU[..countU])
            foreach (var b in acrossV[..countV])
            {
                if (!TryPiece(a, b, out var piece))
                    return false;
                result = any ? result.Union(piece) : piece;
                any = true;
            }
        return any;
    }

    internal BSplineCurve Boundary(int side) => side switch
    {
        0 => _surface.CreateIsoCurveAtU(Domain.Min.X),
        1 => _surface.CreateIsoCurveAtU(Domain.Max.X),
        2 => _surface.CreateIsoCurveAtV(Domain.Min.Y),
        _ => _surface.CreateIsoCurveAtV(Domain.Max.Y),
    };

    private bool TryPiece(AxisPiece u, AxisPiece v, out Jet result)
    {
        result = default;
        var outsideU = u.Side >= 0;
        var outsideV = v.Side >= 0;
        if (outsideU && !_ruled[u.Side] || outsideV && !_ruled[2 + v.Side])
            return false;
        if (!SurfaceCertification.TryReadGapSurfaceJet(_surface, u.Parameter, v.Parameter, outsideU || outsideV ? 2 : 1,
            out var jet, useDifferenceNets: true))
            return false;
        if (!outsideU && !outsideV)
        {
            result = jet;
            return true;
        }

        // For constant end weight ratios the two native ruled constructions have the same speed.
        // The V extension starts from the U extension, so both shifts contribute the mixed term.
        result = new(jet.Position + jet.U * u.Delta + jet.V * v.Delta + jet.UV * (u.Delta * v.Delta),
            jet.U + jet.UV * v.Delta, jet.V + jet.UV * u.Delta, default, default, default);
        return result.IsFinite;
    }

    private bool CanExtend(bool alongU, bool low)
    {
        var axis = alongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
        var knots = alongU ? _surface.KnotsU : _surface.KnotsV;
        var range = alongU ? Domain.U : Domain.V;
        if ((low ? knots[0] != range.Min : knots[^1] != range.Max) || _surface.IsClosed(axis))
            return false;
        var edge = Boundary((alongU ? 0 : 2) + (low ? 0 : 1));
        var controls = edge.ControlPoints;
        var hasLength = false;
        for (var i = 1; i < controls.Length; i++)
            hasLength |= controls[i] != controls[0];
        if (!hasLength)
            return false;
        var weights = _surface.Weights;
        if (weights.IsEmpty)
            return true;

        var rows = alongU ? _surface.ControlPointCountU : _surface.ControlPointCountV;
        var columns = alongU ? _surface.ControlPointCountV : _surface.ControlPointCountU;
        var stride = _surface.ControlPointCountV;
        var row = low ? 0 : rows - 1;
        var next = low ? 1 : rows - 2;
        var first = alongU ? row * stride : row;
        var other = alongU ? next * stride : next;
        var step = alongU ? 1 : stride;
        for (var i = 1; i < columns; i++)
            if (weights[first] != weights[first + i * step] || weights[other] != weights[other + i * step])
            {
                // The equality is exact even when the two products round at different scales.
                var a = weights[first] * weights[other + i * step];
                var b = weights[other] * weights[first + i * step];
                if (!(a == b && a > 0 && double.IsFinite(a)) ||
                    Math.FusedMultiplyAdd(weights[first], weights[other + i * step], -a) !=
                    Math.FusedMultiplyAdd(weights[other], weights[first + i * step], -b))
                    return false;
            }
        return true;
    }

    private static int Split(Interval interval, ParameterInterval domain, Span<AxisPiece> pieces)
    {
        var count = 0;
        if (interval.Low < domain.Min)
            pieces[count++] = new(domain.Min, new Interval(interval.Low, Math.Min(interval.High, domain.Min)) - domain.Min, 0);
        if (interval.High >= domain.Min && interval.Low <= domain.Max)
            pieces[count++] = new(new(Math.Max(interval.Low, domain.Min), Math.Min(interval.High, domain.Max)), default, -1);
        if (interval.High > domain.Max)
            pieces[count++] = new(domain.Max, new Interval(Math.Max(interval.Low, domain.Max), interval.High) - domain.Max, 1);
        return count;
    }

    private readonly record struct AxisPiece(Interval Parameter, Interval Delta, int Side);
}
