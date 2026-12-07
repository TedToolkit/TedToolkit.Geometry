// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar routes of N_SrfType and N_SrfOffset in USD BRep v1.0.2.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private bool TryOffsetPlanarNet(double distance, double tolerance, SurfaceOffsetParameterization mode,
        [NotNullWhen(true)] out BSplineSurface? result)
    {
        result = null;
        var a = _controlPoints[0];
        var b = _controlPoints[^_countV];
        var c = _controlPoints[^1];
        var d = _controlPoints[_countV - 1];
        var ab = PositionOffset(b, a);
        var bc = PositionOffset(c, b);
        var cd = PositionOffset(d, c);
        var da = PositionOffset(a, d);
        Span<ScaledVector3d> corners = [da.Cross(ab), ab.Cross(bc), bc.Cross(cd), cd.Cross(da)];
        var strongest = corners[0];
        var length = strongest.Length;
        for (var i = 1; i < corners.Length; i++)
        {
            var candidate = corners[i].Length;
            if (candidate.MagnitudeWithin(length))
                continue;
            strongest = corners[i];
            length = candidate;
        }
        if (length.MagnitudeWithin(ScaledNumber.From(1e-7)))
            return false;

        var sum = default(ScaledVector3d);
        foreach (var cross in corners)
            sum = strongest.Dot(cross).Significand < 0 ? sum.Subtract(cross) : sum.Add(cross);
        var planeNormal = sum.Scale(ScaledNumber.From(1).Divide(sum.Length));
        var center = ab.Add(PositionOffset(c, a)).Subtract(da).Scale(ScaledNumber.From(.25));
        var limit = ScaledNumber.From(tolerance);
        foreach (var point in _controlPoints)
            if (!PositionOffset(point, a).Subtract(center).Dot(planeNormal).MagnitudeWithin(limit))
                return false;

        if (!HasStraightOffsetEdge(0, _countV, ControlPointCountU, limit) ||
            !HasStraightOffsetEdge(_countV - 1, _countV, ControlPointCountU, limit) ||
            !HasStraightOffsetEdge(0, 1, _countV, limit) ||
            !HasStraightOffsetEdge(_controlPoints.Length - _countV, 1, _countV, limit))
            return false;

        var normal = corners[0];
        if (normal.IsZero)
            normal = corners[1].IsZero ? corners[3] : corners[1];
        if (normal.IsZero)
            normal = strongest;
        var unit = normal.Unit(normal.Length);
        if (mode != SurfaceOffsetParameterization.Inherited)
        {
            var u = DomainU;
            var v = DomainV;
            result = new BSplineSurface(1, 1,
                [DisplaceOffsetPoint(a, unit, distance), DisplaceOffsetPoint(d, unit, distance),
                 DisplaceOffsetPoint(b, unit, distance), DisplaceOffsetPoint(c, unit, distance)],
                [u.Start, u.Start, u.End, u.End], [v.Start, v.Start, v.End, v.End]);
            return true;
        }

        var controls = new Point3d[_controlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = DisplaceOffsetPoint(_controlPoints[i], unit, distance);
        result = new BSplineSurface(DegreeU, DegreeV, controls, _knotsU, _knotsV, _weights);
        return true;
    }

    private bool HasStraightOffsetEdge(int begin, int stride, int count, ScaledNumber tolerance)
    {
        var start = _controlPoints[begin];
        var chord = PositionOffset(_controlPoints[begin + (count - 1) * stride], start);
        var squared = chord.Dot(chord);
        for (var i = 1; i < count - 1; i++)
        {
            var offset = PositionOffset(_controlPoints[begin + i * stride], start);
            var fraction = squared.IsZero ? 0 : Math.Clamp(offset.Dot(chord).Divide(squared).ToDouble(), 0, 1);
            if (!offset.Subtract(chord.Scale(ScaledNumber.From(fraction))).Length.MagnitudeWithin(tolerance))
                return false;
        }
        return true;
    }
}
