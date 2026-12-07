// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts create_cliff_roll_over_side_fg in blend/fillet_solver/p2.rs and calc_edge_on_edge in blend/fillet_geom/p6.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Represents the inputs for building the extended side of a cliff rollover.</summary>
/// <param name="Distance">The finite nonnegative tangent extension in model units.</param>
/// <param name="StartOnOriginalEdge">The endpoint or existing support foot used for the start of the original-edge rail.</param>
/// <param name="EndOnOriginalEdge">The endpoint or existing support foot used for the end of the original-edge rail.</param>
public sealed record CliffRolloverSideExtension(double Distance, Point3d StartOnOriginalEdge, Point3d EndOnOriginalEdge);

/// <summary>Represents a corner section and the endpoint of the cliff rail to which it connects.</summary>
/// <param name="Curve">The spatial section in intrinsic parameter order.</param>
/// <param name="OppositeEnd">The vertex at the section's other end, used as a closest-point target.</param>
/// <param name="RailEnd">The end of the cliff rail at this corner.</param>
/// <param name="FirstParameters">An optional UV trim with the section's parameter interval.</param>
/// <param name="SecondParameters">An optional second UV trim with the section's parameter interval.</param>
/// <param name="HasSplitEdge">Whether an existing split edge supplies the support foot at this corner.</param>
public sealed record CliffRolloverCornerSection(BSplineCurve Curve, Point3d OppositeEnd, CurveEnd RailEnd,
    BSplineCurve? FirstParameters = null, BSplineCurve? SecondParameters = null, bool HasSplitEdge = false);

/// <summary>Represents the corner contact and section cut at a rollover side.</summary>
/// <param name="Section">The retained spatial section and any supplied UV trims, in intrinsic order.</param>
/// <param name="CornerParameter">The first contact in intrinsic order, including the start of an overlap.</param>
/// <param name="Point">The model point of the corner.</param>
/// <param name="SideParameters">The contact in the returned side surface's chart.</param>
/// <param name="TrimInterval">The common cut interval when a positive section span was found.</param>
/// <param name="SplitEdge">The new side section from the original edge to the corner, when needed.</param>
public sealed record CliffRolloverCornerTrim(CliffRolloverCornerSection Section, double CornerParameter,
    Point3d Point, Point2d SideParameters, ParameterInterval? TrimInterval, BSplineCurve? SplitEdge);

/// <summary>Represents the support geometry for one side of a cliff rollover.</summary>
/// <param name="Surface">The original or tangent-extended side support.</param>
/// <param name="OriginalRail">The directed rail cut from the original side edge when producing an extended side patch.</param>
/// <param name="Corner">The updated corner section, when supplied.</param>
public sealed record CliffRolloverSidePreparation(BSplineSurface Surface, BSplineCurve? OriginalRail, CliffRolloverCornerTrim? Corner);

public static partial class ExactRoundBuilder
{
    /// <summary>Prepares the side support, corner cut, and original-edge rail for a cliff rollover.</summary>
    /// <param name="body">The original B-rep snapshot.</param>
    /// <param name="sideFace">The side face supporting the rollover.</param>
    /// <param name="sideEdge">The original guide edge on the side face.</param>
    /// <param name="preparation">The prepared side on success.</param>
    /// <param name="extension">The extension and original-edge rail inputs, or null to reuse the side support.</param>
    /// <param name="corner">The section and its opposite vertex when one end is a corner.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for contacts and intersections.</param>
    /// <param name="cancellationToken">Cancels the preparation and searches.</param>
    /// <returns>True when the selected support and all requested rail or corner geometry can be prepared.</returns>
    /// <remarks>
    /// The corner is moved to the first contact of its section with the selected support. One interval
    /// cuts the spatial section and its UV trims. When extending without an existing split edge, a
    /// normal section connects the closest point on the original edge to the corner, and this point
    /// supersedes the corresponding original-edge rail input. An existing split uses the supplied foot.
    /// The operation reads the original snapshot and returns geometry for later assembly.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The body or a requested section curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An ID, tolerance, distance, or rail endpoint kind is invalid.</exception>
    /// <exception cref="ArgumentException">A supplied point is nonfinite or a UV trim has a different interval.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryPrepareCliffRolloverSide(Brep body, BrepFaceId sideFace, BrepEdgeId sideEdge,
        [NotNullWhen(true)] out CliffRolloverSidePreparation? preparation, CliffRolloverSideExtension? extension = null,
        CliffRolloverCornerSection? corner = null, double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        if ((uint)sideFace.Index >= (uint)body.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(sideFace));
        if ((uint)sideEdge.Index >= (uint)body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(sideEdge));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (extension is not null)
        {
            if (!(extension.Distance >= 0 && double.IsFinite(extension.Distance)))
                throw new ArgumentOutOfRangeException(nameof(extension));
            if (!extension.StartOnOriginalEdge.IsFinite || !extension.EndOnOriginalEdge.IsFinite)
                throw new ArgumentException("The original-edge rail requires finite endpoint targets.", nameof(extension));
        }
        if (corner is not null)
        {
            ArgumentNullException.ThrowIfNull(corner.Curve);
            if (corner.RailEnd is not (CurveEnd.Start or CurveEnd.End))
                throw new ArgumentOutOfRangeException(nameof(corner));
            if (!corner.OppositeEnd.IsFinite)
                throw new ArgumentException("The opposite endpoint must be finite.", nameof(corner));
            if (!SameSectionDomain(corner.FirstParameters, corner.Curve) || !SameSectionDomain(corner.SecondParameters, corner.Curve))
                throw new ArgumentException("The section and supplied UV curves must use the same interval.", nameof(corner));
        }

        preparation = null;
        cancellationToken.ThrowIfCancellationRequested();
        var incident = false;
        foreach (var use in body.GetRadialEdgeUses(sideEdge))
            incident |= use.Face == sideFace;
        if (!incident)
            return false;

        try
        {
            var face = body.GetFace(sideFace);
            if (ReadCliffSupport(face, extension?.Distance ?? 0, cancellationToken) is not { } support)
                return false;

            var original = body.GetEdge(sideEdge);
            CliffRolloverCornerTrim? cut = null;
            Point3d? splitFoot = null;
            if (corner is not null)
            {
                if (!TryGetFirstRolloverContact(support, corner.Curve, range: null, tolerance, cancellationToken, out var hit))
                    return false;
                var kept = corner;
                ParameterInterval? retained = null;
                var other = corner.Curve.DropPoint(corner.OppositeEnd, new(CurvePointQuery.Closest, tolerance)).Solution;
                if (other is { } end && end.Parameters.Min != hit.Parameter)
                {
                    var interval = new ParameterInterval(hit.Parameter, end.Parameters.Min);
                    kept = corner with
                    {
                        Curve = corner.Curve.Extract(interval),
                        FirstParameters = corner.FirstParameters?.Extract(interval),
                        SecondParameters = corner.SecondParameters?.Extract(interval),
                    };
                    retained = interval;
                }

                BSplineCurve? split = null;
                if (extension is not null && !corner.HasSplitEdge &&
                    !TryPrepareCliffSplit(support, original, hit.Point, tolerance, cancellationToken, out split, out splitFoot))
                    return false;
                cut = new(kept, hit.Parameter, hit.Point, hit.Parameters, retained, split);
            }

            BSplineCurve? rail = null;
            if (extension is not null)
            {
                var start = splitFoot.HasValue && corner!.RailEnd == CurveEnd.Start ? splitFoot.Value : extension.StartOnOriginalEdge;
                var end = splitFoot.HasValue && corner!.RailEnd == CurveEnd.End ? splitFoot.Value : extension.EndOnOriginalEdge;
                if (!TryCutOriginalCliffRail(original, start, end, out rail))
                    return false;
            }

            preparation = new(support, rail, cut);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return false;
        }

        static bool SameSectionDomain(BSplineCurve? uv, BSplineCurve curve) =>
            uv is null || uv.DomainStart == curve.DomainStart && uv.DomainEnd == curve.DomainEnd;
    }

    internal static BSplineSurface? ReadCliffSupport(BrepFace face, double distance, CancellationToken cancellationToken)
    {
        if (distance == 0)
            return face.NurbsForm;
        var continued = Brep.ContinueCornerFaceSupport(face, distance, cancellationToken);
        if (continued.Failure.HasValue)
            return null;
        var grown = ReadContinuedRimSupport(continued);
        if (grown is not null)
            return grown;
        if (face.SurfaceLabel is not { } label ||
            continued.Surface is not (CylinderSurface3d or ConeSurface3d or SphereSurface3d or TorusSurface3d))
            return null;
        var form = SurfaceSplineForm.CreateOnOwnArcs(label, continued.Domain);
        return form.Spline.Extract(form.ModeledDomain);
    }

    internal static bool TryCutOriginalCliffRail(BrepEdge edge, Point3d start, Point3d end,
        [NotNullWhen(true)] out BSplineCurve? rail)
    {
        rail = null;
        if (ReadCliffEdgeSpline(edge) is not { } source)
            return false;
        var options = new CurvePointDropOptions(CurvePointQuery.Closest, edge.Tolerance);
        var first = source.DropPoint(start, options).Solution;
        var second = source.DropPoint(end, options).Solution;
        if (first is not { } from || second is not { } to || from.Parameters.Min == to.Parameters.Min)
            return false;
        var retained = source.Extract(new(from.Parameters.Min, to.Parameters.Min));
        rail = from.Parameters.Min < to.Parameters.Min ? retained : retained.Reverse();
        return true;
    }

    private static bool TryPrepareCliffSplit(BSplineSurface support, BrepEdge original, Point3d corner,
        double tolerance, CancellationToken cancellationToken, out BSplineCurve? split, out Point3d? splitFoot)
    {
        split = null;
        splitFoot = null;
        if (ReadCliffEdgeSpline(original) is not { } source ||
            source.DropPoint(corner).Solution is not { } closest)
            return false;
        var t = closest.Parameters.Min;
        var (foot, tangent) = source.EvaluateWithDerivative(t, closest.Side);
        if (!corner.OffsetFrom(foot).TryNormalizeDirection(out var u) ||
            !tangent.TryNormalizeDirection(out var alongOriginal) ||
            !alongOriginal.Cross(u).TryNormalizeDirection(out var v))
            return false;
        var plane = new PlanarSurface3d(foot, u, v);
        var sections = IntersectRimPlane(support, plane, tolerance);
        if (!sections.TrySelectPath(new(Start: foot, End: corner), out var path, tolerance, cancellationToken) ||
            path.Pieces.Length != 1)
            return false;
        split = path.Pieces[0].Curve;
        splitFoot = foot;
        return true;
    }

    private static BSplineCurve? ReadCliffEdgeSpline(BrepEdge edge)
    {
        if (!(edge.Interval.Length > 0 && double.IsFinite(edge.Interval.Length)))
            return null;
        return BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval)?.Reparameterize(edge.Interval);
    }
}
