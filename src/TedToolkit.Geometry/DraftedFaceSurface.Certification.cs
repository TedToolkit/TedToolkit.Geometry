// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts DraftDefinition::{recertify,transform} from solidcore/src/offset/draft.rs.

namespace TedToolkit.Geometry;

public sealed partial class DraftedFaceSurface
{
    internal static ISurface3d? ReadRadialSupport(IBrepFaceLabel? label) => label switch
    {
        CylinderFaceLabel cylinder => new CylinderSurface3d(cylinder.Frame, cylinder.Radius),
        ConeFaceLabel cone => new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
        _ => null,
    };

    internal static DraftedFaceSurface FromCertifiedData(BSplineSurface form, ISurface3d support, BSplineSurface sourceForm,
        ISurface3d sourceSupport, bool outward, SurfaceDraft draft)
    {
        if (!Fits(sourceForm, sourceSupport) ||
            Brep.ComputeDraft(sourceForm, sourceSupport, outward, draft, out var derived) != DraftSurfaceRefusal.None ||
            derived is null || (support is PlanarSurface3d) != (derived.Support is PlanarSurface3d) ||
            !Fits(form, support) || !Fits(form, derived.Support))
            throw new ArgumentException("The stored spline does not certify against its draft definition.", nameof(form));

        return new(form, support, sourceForm, sourceSupport, outward, draft);
    }

    private static bool Fits(BSplineSurface form, ISurface3d support)
    {
        if (support is not PlanarSurface3d plane)
            return support is CylinderSurface3d or ConeSurface3d && form.LiesOnAnalyticSupport(support);
        if (!AffineSurfaceChart.TryCreate(form, out _))
            return false;

        // With positive weights, the signed distances of all control points bound the whole net.
        var origin = new RoundedVector3d(plane.Origin);
        var normal = new RoundedVector3d(plane.Normal);
        foreach (var point in form.ControlPoints)
        {
            var scale = Math.Max(point.MaximumMagnitude, plane.Origin.MaximumMagnitude);
            var allowance = 64 * (scale - Math.BitDecrement(scale));
            var gap = (new RoundedVector3d(point) - origin).Dot(normal);
            if (!(gap.Magnitude <= allowance))
                return false;
        }
        return true;
    }

    internal static PlanarSurface3d? ReadNativePlane(BSplineSurface form)
    {
        if (!AffineSurfaceChart.TryCreate(form, out var chart))
            return null;
        var size = Math.Max(chart.AlongU, chart.AlongV);
        if (!(Math.Abs(chart.AcrossV) <= 64 * (size - Math.BitDecrement(size))))
            return null;
        var u = chart.Frame.XAxis.Scale(chart.AlongU / chart.U.Length);
        var v = chart.Frame.YAxis.Scale(chart.AlongV / chart.V.Length);
        var origin = chart.Frame.Origin.Along(u, -chart.U.Min).Along(v, -chart.V.Min);
        return origin.IsFinite && u.IsFinite && v.IsFinite ? new PlanarSurface3d(origin, u, v) : null;
    }

    /// <summary>Moves the drafted chart and the source definition together.</summary>
    /// <param name="transform">A rigid motion or orientation-preserving uniform scale.</param>
    /// <returns>The transformed surface, certified in the original UV chart.</returns>
    /// <exception cref="ArgumentException">The map is not an orientation-preserving similarity, or the result cannot be certified.</exception>
    public DraftedFaceSurface Transform(Transform3d transform)
    {
        if (!transform.Origin.IsFinite || !transform.TryGetSimilarityScale(out var scale) ||
            !(transform.XAxis.Divide(scale).Cross(transform.YAxis.Divide(scale)).Dot(transform.ZAxis.Divide(scale)) > 0))
            throw new ArgumentException("A draft requires a rigid motion or positive uniform scale.", nameof(transform));

        var draft = new SurfaceDraft(new(transform.Transform(Draft.NeutralPlane.Origin),
            transform.Transform(Draft.NeutralPlane.Normal).Divide(scale)), transform.Transform(Draft.PullDirection).Divide(scale), Draft.AngleRadians);
        return FromCertifiedData(Form.Transform(transform), MoveSupport(Support), OriginalForm.Transform(transform),
            MoveSupport(OriginalSupport), UsesOutwardNormal, draft);

        ISurface3d MoveSupport(ISurface3d surface) => surface switch
        {
            PlanarSurface3d plane => new PlanarSurface3d(transform.Transform(plane.Origin), transform.Transform(plane.AxisU),
                transform.Transform(plane.AxisV)),
            CylinderSurface3d cylinder => new CylinderSurface3d(MoveFrame(cylinder.Frame), cylinder.Radius * scale),
            ConeSurface3d cone => new ConeSurface3d(MoveFrame(cone.Frame), cone.RadiusAtOrigin * scale, cone.HalfAngleRadians),
            _ => throw new InvalidOperationException("The certificate has no transformable support."),
        };

        Frame3d MoveFrame(Frame3d frame) => Frame3d.TryReadOrthonormalAxes(transform.Transform(frame.Origin),
            transform.Transform(frame.XAxis).Divide(scale), transform.Transform(frame.YAxis).Divide(scale), out var moved)
            ? moved : throw new ArgumentException("The draft's transformed frame cannot be represented.", nameof(transform));
    }
}
