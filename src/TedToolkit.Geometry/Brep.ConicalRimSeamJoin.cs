// Adapts the adjacent-rim junction proof in SolidCore's topology/brep/seam_turn.rs::join_at.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool CertifyConicalRimJoin(BrepFace face, BrepEdgeUseReference capA, BrepEdgeUseReference capB,
        BrepEdge a, BrepEdge b, ICurve3d trimA, ICurve3d trimB, bool aStartsAtJoint,
        ref Point3d uvA0, ref Point3d uvA1, ref Point3d uvB0, ref Point3d uvB1)
    {
        if (face is not { SurfaceLabel: ConeFaceLabel { HalfAngleRadians: not 0 } cone, DraftedSurface: null,
                ScrewSweepDefinition: null, NativeScrewProvenance: null } ||
            face.NurbsForm.ActiveSurfaceBounds != face.Surface.ActiveSurfaceBounds ||
            !TryReadSeamBandChart(face, out var chart, out var swapped))
            return false;
        var cap = GetFace(capA.Face);
        if (ReadJoinPlane(cap) is not { } plane ||
            !HasActiveRimClock(GetLoop(cap.Loops[capA.LoopIndex]).GetTrim(capA.TrimIndex).ParameterCurve, a.Interval) ||
            !HasActiveRimClock(GetLoop(cap.Loops[capB.LoopIndex]).GetTrim(capB.TrimIndex).ParameterCurve, b.Interval))
            return false;

        var bounds = chart.ActiveSurfaceBounds;
        var sectionParameter = ConicalRimStation(aStartsAtJoint ? uvA0 : uvA1, swapped);
        if (!NormalizeConicalRimEndpoint(bounds, swapped, sectionParameter, ref uvA0) ||
            !NormalizeConicalRimEndpoint(bounds, swapped, sectionParameter, ref uvA1) ||
            !NormalizeConicalRimEndpoint(bounds, swapped, sectionParameter, ref uvB0) ||
            !NormalizeConicalRimEndpoint(bounds, swapped, sectionParameter, ref uvB1) ||
            !FitsRimTrim(trimA, a.Interval, uvA0, uvA1, bounds) || !FitsRimTrim(trimB, b.Interval, uvB0, uvB1, bounds))
            return false;

        var row = chart.CreateIsoCurveAtV(sectionParameter);
        var axis = cone.Frame.ZAxis;
        var distance = row.Evaluate(row.DomainStart).OffsetFrom(cone.Frame.Origin).Dot(axis);
        var radius = Math.FusedMultiplyAdd(Math.Tan(cone.HalfAngleRadians), distance, cone.RadiusAtOrigin);
        if (!(radius > 0 && double.IsFinite(radius)))
            return false;
        var section = cone.Frame.Translate(axis.Scale(distance));
        var magnitude = Math.Max(radius, Math.Max(section.Origin.MaximumMagnitude, plane.Origin.MaximumMagnitude));
        var allowance = Math.Min(Tolerance, CertifiedGeometry.Gamma(64) * magnitude);
        return plane.Normal.Cross(axis).Length <= CertifiedGeometry.Gamma(64) &&
            Math.Abs(section.Origin.OffsetFrom(plane.Origin).Dot(plane.Normal)) <= allowance &&
            ConicSectionForm.FromSpline(new Circle3d(section, radius), row) is { Angles.Length: var sweep } &&
            sweep >= Math.Tau - CertifiedGeometry.Gamma(128) * Math.Tau;

        static bool FitsRimTrim(ICurve3d trim, ParameterInterval span, Point3d from, Point3d to, Bounds2d bounds) =>
            HasActiveRimClock(trim, span) && BrepCurveGeometry.ReadExactAffineSpline(trim, span) is { } spline &&
            HasActiveRimClock(spline, span) && spline.FitsAlignedCurve(
                new LineSegment3d(from, to).ToBSplineCurve().Reparameterize(span),
                CertifiedGeometry.Gamma(32) * Math.Max(1, bounds.MaximumMagnitude));

        static bool HasActiveRimClock(ICurve3d trim, ParameterInterval span) =>
            span.HasSameBounds(trim.DomainStart, trim.DomainEnd);
    }

    private static double ConicalRimStation(Point3d uv, bool swapped) => swapped ? uv.X : uv.Y;

    private static bool NormalizeConicalRimEndpoint(Bounds2d bounds, bool swapped, double station, ref Point3d uv)
    {
        if (!uv.IsFinite || !bounds.V.Contains(station))
            return false;
        var angular = swapped ? uv.Y : uv.X;
        var axial = ConicalRimStation(uv, swapped);
        var uRoundoff = CertifiedGeometry.Gamma(16) * Math.Max(1, bounds.U.MaximumMagnitude);
        var vRoundoff = CertifiedGeometry.Gamma(16) * Math.Max(1, bounds.V.MaximumMagnitude);
        if (Math.Abs(axial - station) > vRoundoff || !bounds.U.Contains(angular, uRoundoff))
            return false;

        // Independent circle and trim solvers can put the same seam endpoint a few ulps
        // to either side of the periodic boundary. The original spans still have to fit.
        if (Math.Abs(angular - bounds.U.Min) <= uRoundoff)
            angular = bounds.U.Min;
        else if (Math.Abs(angular - bounds.U.Max) <= uRoundoff)
            angular = bounds.U.Max;
        uv = swapped ? new(station, angular, uv.Z) : new(angular, station, uv.Z);
        return true;
    }
}
