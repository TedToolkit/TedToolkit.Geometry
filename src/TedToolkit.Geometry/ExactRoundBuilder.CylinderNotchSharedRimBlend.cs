// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the common floor arc of the 200/305 degree cylinder notch in SolidCore #21416.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryInsertSharedRimCylinderNotchBlend(Brep body, BrepEdgeId guide, double size, bool chamfer,
        double tolerance, CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId made)
    {
        result = null;
        made = default;
        token.ThrowIfCancellationRequested();
        if (body is not { Faces.Length: 5, Edges.Length: 9, Vertices.Length: 6, Loops.Length: 5, Shells.Length: 2 } ||
            (uint)guide.Index >= (uint)body.Edges.Length || !(size > tolerance && tolerance > 0 && double.IsFinite(size)) ||
            !body.IsManifoldSolid || body.GetMaterialCensus() != (1, 0))
            return false;

        try
        {
            var edge = body.GetEdge(guide);
            if (edge is not { Curve: LineSegment3d, MassAttribute: null, CurveLabel: null, IsNativeBareLine: null,
                    StartVertex: { } start, EndVertex: { } end } || start == end ||
                body.GetVertex(start) is not { Point: var from, MassAttribute: null } ||
                body.GetVertex(end) is not { Point: var to, MassAttribute: null } ||
                body.GetRadialEdgeUses(guide) is not [var a, var b] || a.Face == b.Face ||
                !TryReadPairedCylinderGuideAxis(body, guide, edge, from, to, tolerance / 8, token, out var along) ||
                !TryReadOpenCap(body, a.Face, b.Face, guide, start, out var near) ||
                !TryReadOpenCap(body, a.Face, b.Face, guide, end, out var far) || near.Id != far.Id || near.Loop != far.Loop ||
                !body.TryReadRadialFaceSides(a.Face, b.Face, out var firstUse, out var secondUse, requireMaterial: true))
                return false;

            if (!TryReadNotchLensFloor(body, firstUse, guide, tolerance, out var floor, out var rim))
            {
                if (!TryReadNotchLensFloor(body, secondUse, guide, tolerance, out floor, out rim))
                    return false;
                near = SwapOwners(near);
                far = SwapOwners(far);
                secondUse = firstUse;
            }
            if (near.First != rim || far.First != rim || near.Second == far.Second || near.Second == rim || far.Second == rim ||
                !TryReadPlanarRoundFace(body, secondUse, tolerance, out var wall) ||
                Math.Abs(floor.Inward.Dot(wall.Inward)) > AngularRoundoff ||
                body.GetEdgeConvexityAtVertex(guide, start, Math.PI / 90) != false ||
                body.GetEdgeConvexityAtVertex(guide, end, Math.PI / 90) != false)
                return false;

            var cap = body.GetFace(near.Id);
            if (cap is not { SurfaceLabel: CylinderFaceLabel cylinder, ProceduralBlend: null, ProceduralSweep: null,
                    NativeScrewProvenance: null, DraftedSurface: null, ScrewSweepDefinition: null } ||
                !IsCoordinateAxis(cylinder.Frame.ZAxis) || cylinder.Frame.ZAxis.Dot(along) != 0 ||
                Math.Abs(floor.Inward.Dot(cylinder.Frame.ZAxis)) < 1 - AngularRoundoff ||
                Math.Abs(wall.Inward.Dot(cylinder.Frame.ZAxis)) > AngularRoundoff)
                return false;
            var roundoff = Math.Min(tolerance / 64, Math.BitIncrement(CertifiedGeometry.Gamma(1024) *
                Math.Max(1, cap.Surface.GetControlNetBounds().Size.Length)));
            if (!(roundoff > 0) || !ProveNotchCylinderChart(cap, cylinder, roundoff) && !ProveSharedNotchCylinderChart(cap, cylinder, roundoff) ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !body.CheckOutwardSolid(cancellationToken: token).IsOutward ||
                !TryBuildStraightBlendSection(floor, wall, from, to, along, -1, size, chamfer, tolerance, out var profile, out var label))
                return false;
            foreach (var id in new[] { guide, near.Second, far.Second })
                if (!HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: true, token))
                    return false;
            if (!HasCertifiedTwoOwnerTrims(body, rim, tolerance, requireSameClock: true, token) &&
                !ProveCrossedNotchRimTrims(body, rim, floor.Id, near.Id, tolerance, roundoff, token))
                return false;

            var reach = new ParameterInterval(0, to.OffsetFrom(from).Dot(along));
            foreach (var point in cap.Surface.ControlPoints)
                reach = reach.Include(point.OffsetFrom(from).Dot(along));
            var full = BSplineSurface.CreateParameterizedExtrusion(profile, along,
                new(reach.Min - tolerance, reach.Max + tolerance)).SwapUV();
            if (!TryFitNotchRib(body, near, start, along, cap, cylinder, full, tolerance, roundoff, token, out var left) ||
                !TryFitNotchRib(body, far, end, along, cap, cylinder, full, tolerance, roundoff, token, out var right))
                return false;
            var leftU = Range(left.BlendTrim, angular: false);
            var rightU = Range(right.BlendTrim, angular: false);
            var leftV = Range(left.CylinderTrim, angular: true);
            var rightV = Range(right.CylinderTrim, angular: true);
            if (!(leftU.Max + tolerance < rightU.Min) || !(leftV.Max + roundoff < rightV.Min || rightV.Max + roundoff < leftV.Min))
                return false;
            var blend = full.Extract(new(new(leftU.Min, rightU.Max), full.ActiveSurfaceBounds.V));
            if (!ClearsOpenRoundFaces(body, floor.Id, wall.Id, near.Id, far.Id, blend, tolerance) ||
                !TrySewSeamAwayNotchRibs(body, guide, floor, wall, left, right, blend, label, tolerance, roundoff, token, out result))
                return false;
            made = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }

        static OpenCapSite SwapOwners(OpenCapSite site) => site with
        {
            First = site.Second,
            Second = site.First,
            FirstEnd = site.SecondEnd,
            SecondEnd = site.FirstEnd,
        };

        static ParameterInterval Range(BSplineCurve trim, bool angular)
        {
            var result = ParameterInterval.Empty;
            foreach (var point in trim.ControlPoints)
                result = result.Include(angular ? point.Y : point.X);
            return result;
        }
    }

    private static bool TryReadNotchLensFloor(Brep body, BrepFaceUse side, BrepEdgeId guide, double tolerance,
        [NotNullWhen(true)] out PlanarTaperFace? floor, out BrepEdgeId rim)
    {
        floor = null;
        rim = default;
        var face = body.GetFace(side.Face);
        if (face.Plane is null || face.Loops.Length != 1 || !AffineSurfaceChart.TryCreate(face.Surface, out var chart))
            return false;
        var id = face.Loops[0];
        var loop = body.GetLoop(id);
        if (loop.TrimCount != 2 || loop.Edges is not [var a, var b] || (a.Edge == guide) == (b.Edge == guide))
            return false;
        rim = a.Edge == guide ? b.Edge : a.Edge;
        if (body.GetEdge(rim) is not { Curve: BSplineCurve { Degree: 2, IsClamped: true } })
            return false;
        var edgeA = body.GetEdge(a.Edge);
        var edgeB = body.GetEdge(b.Edge);
        var start = a.IsReversed ? edgeA.EndVertex : edgeA.StartVertex;
        var end = a.IsReversed ? edgeA.StartVertex : edgeA.EndVertex;
        if (start is not { } first || end is not { } last || first == last ||
            (b.IsReversed ? edgeB.EndVertex : edgeB.StartVertex) != last ||
            (b.IsReversed ? edgeB.StartVertex : edgeB.EndVertex) != first)
            return false;
        Point3d[] corners = [body.GetVertex(first).Point, body.GetVertex(last).Point];
        if (corners.Any(point => Math.Abs(chart.Frame.ToLocal(point).Z) > tolerance))
            return false;
        floor = new(side.Face, id, chart, chart.Frame.ZAxis.Scale(side.IsReversed ? -1 : 1), [a, b], corners);
        return true;
    }

    private static bool ProveSharedNotchCylinderChart(BrepFace face, CylinderFaceLabel label, double roundoff)
    {
        var form = face.Surface;
        var domain = form.ActiveSurfaceBounds;
        if (form is not { DegreeU: 1, DegreeV: 2, ControlPointCountU: 2, ControlPointCountV: 9 } ||
            face.ModeledDomain is { } modeled && modeled != domain || !HasConsumedWallClock(form.KnotsV, domain.V) ||
            !form.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)))
            return false;
        var reference = SurfaceSplineForm.Create(label, new Bounds2d(0, domain.U.Min, Math.Tau, domain.U.Max)).Spline.SwapUV();
        return Matches(reference) || Matches(reference.ReverseV());

        bool Matches(BSplineSurface expected)
        {
            if (form.Weights.Length != expected.Weights.Length)
                return false;
            var minimumWeight = double.PositiveInfinity;
            var weightDebit = 0d;
            var controlDebit = 0d;
            for (var i = 0; i < form.ControlPoints.Length; i++)
            {
                var weight = form.Weights[i];
                var canonical = expected.Weights[i];
                var difference = ((RoundedInterval)weight).TightSubtract(canonical).Magnitude;
                if (!(weight > 0 && difference <= 4 * (Math.BitIncrement(canonical) - canonical)) ||
                    !CurveGapQueries.TryBoundPointDistance(form.ControlPoints[i], expected.ControlPoints[i], out var gap))
                    return false;
                minimumWeight = Math.Min(minimumWeight, weight);
                weightDebit = Math.Max(weightDebit, difference);
                controlDebit = Math.Max(controlDebit, gap);
            }
            var hull = expected.GetControlNetBounds();
            var diameter = (new RoundedVector3d(hull.Max) - new RoundedVector3d(hull.Min)).ScaledLength();
            // Use the common positive basis in each actual quarter cell. Changing its weights
            // moves the point by at most the hull diameter times the maximum relative weight debit.
            return ((RoundedInterval)weightDebit).TightDivide(minimumWeight).TightMultiply(diameter)
                .TightAdd(controlDebit).High <= roundoff;
        }
    }
}
