// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts NetNormals::interval and piece_cone in surface/surface/fold_certificate.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal ParameterInterval? EncloseNetNormalAngles(Bounds2d domain, RoundedVector3d direction,
        bool reversed, CancellationToken cancellationToken, Vector3d? extrusion = null)
    {
        const int maximumDepth = 8;
        const int maximumDegree = 17;
        const double fineAngle = .02;
        if (DegreeU > maximumDegree || DegreeV > maximumDegree || !(domain.Width > 0 && domain.Height > 0) ||
            !domain.IsContainedBy(ActiveSurfaceBounds))
            return null;

        var u = ReadSpans(_knotsU, DegreeU, domain.U);
        var v = ReadSpans(_knotsV, DegreeV, domain.V);
        var rational = _weights.Length != 0;
        var factor = rational ? 2 : 1;
        var size = (factor * DegreeU + 1) * (factor * DegreeV + 1);
        var remaining = (1 << 16) * 256 / (size * size);
        if ((long)u.Length * v.Length > remaining)
            return null;
        var lo = Math.PI;
        var hi = 0d;
        var pending = new Stack<(OffsetPolynomialVector Normal, int Depth)>();
        foreach (var (uDomain, spanU) in u)
        foreach (var (vDomain, spanV) in v)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var origin = _controlPoints[(spanU - DegreeU) * _countV + spanV - DegreeV];
            var scale = extrusion?.MaximumMagnitude ?? 0;
            for (var i = spanU - DegreeU; i <= spanU; i++)
            for (var j = spanV - DegreeV; j <= spanV; j++)
                scale = Math.Max(scale, _controlPoints[i * _countV + j].OffsetFrom(origin).MaximumMagnitude);
            if (!(scale > 0 && double.IsFinite(scale)))
                return null;
            var controls = ExtractSectionControls(this, new(uDomain, vDomain), spanU, spanV, origin, scale);
            if (extrusion is { } advance)
            {
                var displacement = new RoundedVector3d(advance) / scale;
                for (var i = 0; i < controls.Length; i += 2)
                {
                    var a = controls[i];
                    var b = new RoundedVector3d(a.X, a.Y, a.Z) + displacement * a.Weight;
                    controls[i + 1] = new(b.X, b.Y, b.Z, a.Weight);
                }
            }
            var patch = OffsetPolynomialPatch.Read(controls, DegreeU, DegreeV, rational);
            if (patch.Weight is { } weight && !(weight.Bounds.Low > 0))
                return null;
            pending.Push((patch.ReadReducedNormal(), 0));
            while (pending.TryPop(out var item))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (--remaining < 0)
                    return null;
                var last = item.Depth == maximumDepth;
                if (ReadNormalCone(item.Normal) is { } cone)
                {
                    var axis = reversed ? cone.Axis.Scale(-1) : cone.Axis;
                    var angles = SurfaceNormalCones.EncloseOrientedAngles(axis, cone.HalfAngle, direction);
                    if (angles is not { } range)
                        return null;
                    if (last || cone.HalfAngle <= fineAngle || range.Min >= lo && range.Max <= hi)
                    {
                        lo = Math.Min(lo, range.Min);
                        hi = Math.Max(hi, range.Max);
                        continue;
                    }
                }
                else if (last)
                    return null;

                var (left, right) = item.Normal.Split(alongU: true);
                var next = item.Depth + 1;
                if (extrusion is null)
                {
                    var (ll, lh) = left.Split(alongU: false);
                    var (rl, rh) = right.Split(alongU: false);
                    pending.Push((ll, next));
                    pending.Push((lh, next));
                    pending.Push((rl, next));
                    pending.Push((rh, next));
                }
                else
                {
                    pending.Push((left, next));
                    pending.Push((right, next));
                }
            }
        }
        return lo <= hi ? new(lo, hi) : null;
    }

    internal static ParameterInterval? EncloseExtrusionNormalAngles(BSplineCurve profile, Vector3d translation,
        ParameterInterval profileDomain, RoundedVector3d direction, bool reversed, CancellationToken cancellationToken)
    {
        if (!profileDomain.IsContainedBy(new(profile.DomainStart, profile.DomainEnd)))
            return null;
        var points = new Point3d[2 * profile.ControlPoints.Length];
        var weights = profile.Weights.IsEmpty ? [] : new double[points.Length];
        for (var i = 0; i < profile.ControlPoints.Length; i++)
        {
            points[2 * i] = points[2 * i + 1] = profile.ControlPoints[i];
            if (weights.Length != 0)
                weights[2 * i] = weights[2 * i + 1] = profile.Weights[i];
        }
        // The translated column is added in the interval net, so it retains its exact offset at large coordinates.
        var form = CreateUnclamped(profile.Degree, 1, points, profile.Knots, [0, 0, 1, 1], weights);
        return form.EncloseNetNormalAngles(new(profileDomain, new(0, 1)), direction, reversed, cancellationToken, translation);
    }

    private static SurfaceNormalCone3d? ReadNormalCone(OffsetPolynomialVector normal)
    {
        var middle = normal.AtMiddle();
        var estimate = new Vector3d(Midpoint(middle.X), Midpoint(middle.Y), Midpoint(middle.Z));
        if (!estimate.TryNormalizeDirection(out var axis))
            return null;
        var along = normal.Dot(axis).Bounds;
        if (!(along.Low > 0 && along.IsFinite))
            return null;
        // Dot against the cross-product rows before taking any hulls to retain cancellation.
        var across = new RoundedVector3d(normal.Dot(new Vector3d(0, axis.Z, -axis.Y)).Bounds,
            normal.Dot(new Vector3d(-axis.Z, 0, axis.X)).Bounds,
            normal.Dot(new Vector3d(axis.Y, -axis.X, 0)).Bounds).ScaledLength();
        if (!across.IsFinite)
            return null;
        var half = Math.Atan2(across.High, along.Low);
        half = Math.BitIncrement(half + CertifiedGeometry.Gamma(8) * (1 + half));
        return half < Math.PI / 2 ? new(axis, half) : null;

        static double Midpoint(RoundedInterval value) => double.Lerp(value.Low, value.High, .5);
    }
}
