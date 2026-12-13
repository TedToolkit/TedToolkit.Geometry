// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/face/p1.rs::{planes_part,plane_gap,edge_parts}.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool FacePlanesSeparate(BrepFaceId first, Plane3d firstPlane, Brep secondBody, BrepFaceId second,
        Plane3d secondPlane, CancellationToken cancellationToken = default)
    {
        var zone = GetFace(first).Tolerance;
        var otherZone = secondBody.GetFace(second).Tolerance;
        if (zone == 0)
            zone = Tolerance;
        if (otherZone == 0)
            otherZone = secondBody.Tolerance;
        var coincidence = Math.Max(DefaultTolerance, Math.Max(zone, otherZone));
        var bounds = GetFaceBounds(first, modelTolerance: 0).Union(secondBody.GetFaceBounds(second, modelTolerance: 0));
        var size = bounds.Max.OffsetFrom(bounds.Min);
        var diagonal = Math.Sqrt(size.X * size.X + size.Y * size.Y + size.Z * size.Z);
        // If the angle cannot vary the gap across these faces, the offset is tested
        // at the sum used to intersect their surfaces.
        var offset = CertifiedPlaneGap.TryCreate(firstPlane, secondPlane, out var gap) &&
            gap.Sine.High * diagonal <= coincidence;
        var band = offset ? (RoundedInterval)zone + otherZone : coincidence;
        return HasPlaneSeparation(first, firstPlane, secondPlane, band, cancellationToken) ||
            secondBody.HasPlaneSeparation(second, secondPlane, firstPlane, band, cancellationToken);
    }

    private bool HasPlaneSeparation(BrepFaceId face, Plane3d own, Plane3d other, RoundedInterval facesBand,
        CancellationToken cancellationToken)
    {
        if (!CertifiedPlaneGap.TryCreate(own, other, out var gap))
            return false;
        foreach (var id in GetFaceEdgeIds(face))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            if (gap.EdgeLeavesBand(edge.Curve, edge.Interval, facesBand, edge.Tolerance, cancellationToken))
                return true;
        }
        return false;
    }

    private readonly record struct CertifiedPlaneGap(RoundedVector3d Origin, RoundedVector3d Gradient, RoundedInterval Offset,
        RoundedInterval Sine)
    {
        private const int MaximumDepth = 40;
        private const int MaximumHalvings = 1024;

        internal static bool TryCreate(Plane3d own, Plane3d other, out CertifiedPlaneGap result)
        {
            result = default;
            var first = new RoundedVector3d(own.Normal);
            var second = new RoundedVector3d(other.Normal);
            var firstLength = first.Length();
            var secondLength = second.Length();
            if (!(firstLength.Low > 0 && secondLength.Low > 0 && double.IsFinite(firstLength.High) &&
                double.IsFinite(secondLength.High)))
                return false;
            var a = first / firstLength;
            var b = second / secondLength;
            var origin = new RoundedVector3d(own.Origin);
            var gradient = b - a * a.Dot(b);
            var offset = (origin - new RoundedVector3d(other.Origin)).Dot(b);
            if (!gradient.IsFinite || !double.IsFinite(offset.Magnitude))
                return false;
            result = new(origin, gradient, offset, a.Cross(b).Length());
            return true;
        }

        internal bool EdgeLeavesBand(ICurve3d curve, ParameterInterval range, RoundedInterval facesBand, double edgeTolerance,
            CancellationToken cancellationToken)
        {
            var band = (facesBand + Sine * edgeTolerance).High;
            if (!double.IsFinite(band) || !(range.Length > 0 && double.IsFinite(range.Length)))
                return false;
            if (curve is not (Circle3d or Ellipse3d) && (range.Min < curve.DomainStart || range.Max > curve.DomainEnd))
                return false;

            List<RoundedSplineControl[]> nets;
            try
            {
                if (!CertifiedCurveSegments.TryRead(curve, range, reversed: false, subdivisionDepth: 0, out nets))
                    return false;
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return false;
            }

            var pending = new Stack<(RoundedSplineControl[] Controls, int Depth)>();
            for (var span = nets.Count - 1; span >= 0; span--)
            {
                var controls = nets[span];
                // The first coordinate holds the homogeneous gap. Keeping its weight gives a rational Bernstein hull.
                for (var i = 0; i < controls.Length; i++)
                {
                    var point = controls[i];
                    var numerator = new RoundedVector3d(point.X, point.Y, point.Z);
                    var signed = Gradient.Dot(numerator - Origin * point.Weight) + Offset * point.Weight;
                    controls[i] = new(signed, 0, 0, point.Weight);
                }
                pending.Push((controls, 0));
            }

            var halvings = 0;
            while (pending.TryPop(out var piece))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (controls, depth) = piece;
                if (ExceedsBand(controls[0], band) || ExceedsBand(controls[^1], band))
                    return true;
                if (controls.Length <= 2 || depth == MaximumDepth || halvings == MaximumHalvings || HullWithin(controls, band))
                    continue;
                var (left, right) = BSplineSurface.BisectControlGrid(controls, controls.Length - 1, 0, alongU: true);
                pending.Push((right, depth + 1));
                pending.Push((left, depth + 1));
                halvings++;
            }
            return false;
        }

        private static bool ExceedsBand(RoundedSplineControl end, double band)
        {
            var gap = end.X / end.Weight;
            return gap.Low > band || gap.High < -band;
        }

        private static bool HullWithin(ReadOnlySpan<RoundedSplineControl> controls, double band)
        {
            foreach (var control in controls)
                if (!((control.X / control.Weight).Magnitude <= band))
                    return false;
            return true;
        }
    }
}
