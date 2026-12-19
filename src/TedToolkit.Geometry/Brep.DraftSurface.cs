// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts plane_draft, net_sense, and cone_draft from solidcore-kernel/src/offset/draft/definition.rs.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;
using IVector = TedToolkit.Geometry.RoundedVector3d;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Drafts the planar or circular conical support of an outward face use.</summary>
    /// <param name="face">The face whose support and chart will supply the draft.</param>
    /// <param name="draft">The neutral plane, pull direction, and signed angle.</param>
    /// <param name="result">The drafted chart and its derivation on success.</param>
    /// <param name="refusal">The reason for a geometric refusal, or none on success.</param>
    /// <returns>True when the draft retains a valid chart on the derived support.</returns>
    /// <remarks>The returned surface keeps the original UV parameters. This operation computes a replacement support for the face.</remarks>
    /// <exception cref="ArgumentNullException">The draft is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside this body.</exception>
    /// <exception cref="InvalidOperationException">The body has no resolvable outward use for the face.</exception>
    public bool TryDraftSurface(BrepFaceId face, SurfaceDraft draft, [NotNullWhen(true)] out DraftedFaceSurface? result,
        out DraftSurfaceRefusal refusal)
    {
        ArgumentNullException.ThrowIfNull(draft);
        var source = RequireFaceForQuery(face);
        var sides = LazyInitializer.EnsureInitialized(ref _outwardFaceSides, ReadOutwardSides);
        if (sides[face.Index] is not { } reverse)
            throw new InvalidOperationException("The face must have a resolvable outward use.");

        var support = DraftedFaceSurface.ReadRadialSupport(source.SurfaceLabel) ?? ReadJoinPlane(source);
        refusal = ComputeDraft(source.NurbsForm, support, !reverse, draft, out result);
        return result is not null;
    }

    internal static DraftSurfaceRefusal ComputeDraft(BSplineSurface form, ISurface3d? support, bool outward,
        SurfaceDraft draft, out DraftedFaceSurface? result)
    {
        result = null;
        return support switch
        {
            PlanarSurface3d plane => DraftPlane(form, plane, outward, draft, out result),
            CylinderSurface3d cylinder => DraftRadial(form, cylinder, cylinder.Frame, cylinder.Radius, 0, outward, draft, out result),
            ConeSurface3d cone => DraftRadial(form, cone, cone.Frame, cone.RadiusAtOrigin, cone.Slope, outward, draft, out result),
            _ => DraftSurfaceRefusal.UnsupportedSupport,
        };
    }

    private static DraftSurfaceRefusal DraftPlane(BSplineSurface form, PlanarSurface3d plane, bool outward,
        SurfaceDraft draft, out DraftedFaceSurface? result)
    {
        result = null;
        var normal = outward ? plane.Normal : plane.Normal.Scale(-1);
        var neutral = draft.NeutralPlane.Normal;
        var pull = draft.PullDirection;
        if (Math.Abs(normal.Dot(pull)) > 1e-6)
            return DraftSurfaceRefusal.PlaneAcrossPull;
        if (Math.Abs(pull.Dot(neutral)) < 1e-12)
            return DraftSurfaceRefusal.PullInNeutralPlane;

        var n = new IVector(normal);
        var axisNormal = new IVector(neutral);
        var along = n.Cross(axisNormal);
        var inPlane = axisNormal - n * n.Dot(axisNormal);
        var divisor = inPlane.Dot(axisNormal);
        if (!(divisor.Low > 0) || divisor.High - divisor.Low > divisor.Low / 1_048_576 ||
            !normal.Cross(neutral).TryGetLengthAndDirection(out var axisLength, out var axis) || axisLength <= 1e-12)
            return DraftSurfaceRefusal.PlaneParallelToNeutral;
        var lean = DraftSign(along.Cross(n).Dot(new(pull)));
        if (lean == 0)
            return DraftSurfaceRefusal.HingeAlongPull;
        axis = axis.Scale(lean);

        var m = neutral.Subtract(normal.Scale(normal.Dot(neutral)));
        var hinge = plane.Origin.Along(m, draft.NeutralPlane.Origin.OffsetFrom(plane.Origin).Dot(neutral) / m.Dot(neutral));
        if (!hinge.IsFinite)
            return DraftSurfaceRefusal.PlaneParallelToNeutral;
        var sine = axis.Cross(normal).Dot(pull);
        var ratio = Math.Sin(draft.AngleRadians) / sine;
        if (!(sine > 0 && Math.Abs(ratio) <= 1))
            return DraftSurfaceRefusal.AngleBeyondHinge;

        var transform = Transform3d.CreateAxisRotation(hinge, axis, Math.Asin(ratio));
        var support = new PlanarSurface3d(transform.Transform(plane.Origin), transform.Transform(plane.AxisU), transform.Transform(plane.AxisV));
        result = new(form.Transform(transform), support, form, plane, outward, draft);
        return DraftSurfaceRefusal.None;
    }

    private static DraftSurfaceRefusal DraftRadial(BSplineSurface form, ISurface3d source, Frame3d frame, double radius,
        double slope, bool outward, SurfaceDraft draft, out DraftedFaceSurface? result)
    {
        result = null;
        var axis = frame.ZAxis;
        var alignment = axis.Dot(draft.PullDirection);
        if (Math.Abs(Math.Abs(alignment) - 1) > 1e-9)
            return DraftSurfaceRefusal.AxisNotAlongPull;
        var neutral = draft.NeutralPlane.Normal;
        var crossing = axis.Dot(neutral);
        if (Math.Abs(crossing) < 1e-12)
            return DraftSurfaceRefusal.AxisInNeutralPlane;
        var orientation = ReadDraftNetSense(form, frame);
        if (orientation == 0)
            return DraftSurfaceRefusal.SenseNotProved;

        var sense = Math.CopySign(1, alignment);
        var height = draft.NeutralPlane.Origin.OffsetFrom(frame.Origin).Dot(neutral) / crossing;
        var center = frame.Origin.Along(axis, height);
        // Cone::radius uses a rounded product before adding the base radius.
        var neutralRadius = slope == 0 ? radius : radius + slope * height;
        if (!(neutralRadius > 0))
            return DraftSurfaceRefusal.NeutralPlanePastApex;

        var lean = outward ? orientation : -orientation;
        var turned = sense * Math.Tan(Math.Atan(sense * slope) - lean * draft.AngleRadians);
        if (!double.IsFinite(neutralRadius) || !double.IsFinite(turned) || !center.IsFinite)
            return DraftSurfaceRefusal.ConeCloses;

        var controls = form.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
        {
            var point = controls[i];
            var station = point.OffsetFrom(center).Dot(axis);
            var was = Math.FusedMultiplyAdd(station, slope, neutralRadius);
            var now = Math.FusedMultiplyAdd(station, turned, neutralRadius);
            if (!(was > 0 && now > 0 && double.IsFinite(was) && double.IsFinite(now)))
                return DraftSurfaceRefusal.ConeCloses;
            var foot = center.Along(axis, station);
            controls[i] = foot.Along(point.OffsetFrom(foot), now / was);
            if (!controls[i].IsFinite)
                return DraftSurfaceRefusal.ConeCloses;
        }

        var developed = new BSplineSurface(form.DegreeU, form.DegreeV, controls, form.KnotsU, form.KnotsV, form.Weights);
        if (!Frame3d.TryReadOrthonormalAxes(center, frame.XAxis, frame.YAxis, out var anchor))
            return DraftSurfaceRefusal.ConeCloses;
        var angle = Math.Atan(turned);
        ISurface3d support = Math.Abs(angle) < 1e-12
            ? new CylinderSurface3d(anchor, neutralRadius)
            : new ConeSurface3d(anchor, neutralRadius, angle);
        if (!developed.LiesOnAnalyticSupport(support))
            return DraftSurfaceRefusal.ConeCloses;
        result = new(developed, support, form, source, outward, draft);
        return DraftSurfaceRefusal.None;
    }

    private static int ReadDraftNetSense(BSplineSurface form, Frame3d frame)
    {
        var uLast = form.ControlPointCountU - 1;
        var vLast = form.ControlPointCountV - 1;
        if (!Clamped(form.KnotsU, form.DegreeU, uLast + 1) || !Clamped(form.KnotsV, form.DegreeV, vLast + 1))
            return 0;
        var origin = new IVector(frame.Origin);
        var z = new IVector(frame.XAxis).Cross(new(frame.YAxis));
        var squaredAxis = z.Dot(z);
        var sign = 0;
        for (var endU = 0; endU <= 1; endU++)
            for (var endV = 0; endV <= 1; endV++)
            {
                var u = endU * uLast;
                var v = endV * vLast;
                var p = new IVector(form.ControlPoints[u * (vLast + 1) + v]);
                // Positive rational weights only scale each corner derivative, so their signs are unnecessary here.
                var du = (new IVector(form.ControlPoints[(u + 1 - 2 * endU) * (vLast + 1) + v]) - p) * (1 - 2 * endU);
                var dv = (new IVector(form.ControlPoints[u * (vLast + 1) + v + 1 - 2 * endV]) - p) * (1 - 2 * endV);
                var d = p - origin;
                var normal = du.Cross(dv);
                var sense = DraftSign(squaredAxis * d.Dot(normal) - d.Dot(z) * z.Dot(normal));
                if (sense == 0)
                    continue;
                if (sign != 0 && sense != sign)
                    return 0;
                sign = sense;
            }
        return sign;

        static bool Clamped(ReadOnlySpan<double> knots, int degree, int count) => degree > 0 && count > 1 &&
            knots[0] == knots[degree] && knots[degree] < knots[degree + 1] &&
            knots[count - 1] < knots[count] && knots[count] == knots[^1];
    }

    private static int DraftSign(Interval value) => value.Low > 0 ? 1 : value.High < 0 ? -1 : 0;
}
