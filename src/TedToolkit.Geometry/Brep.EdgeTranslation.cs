// Adapts TranslationalSweepGeometry::edge_sweep_higher in SolidCore. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>An edge swept by a translation, with the roles of its resulting boundary edges.</summary>
/// <param name="Sheet">The new sheet. All edge IDs below belong to this snapshot.</param>
/// <param name="SourceBoundary">The original profile end of the sheet.</param>
/// <param name="TranslatedBoundary">The translated profile end of the sheet.</param>
/// <param name="StartRail">The edge traced by the source edge's start vertex.</param>
/// <param name="EndRail">The edge traced by the end vertex, or null when a closed profile shares the start rail.</param>
/// <param name="StartNormal">The natural surface normal at the start of the source boundary.</param>
public sealed record BrepTranslatedEdgeSheet(Brep Sheet, BrepEdgeId SourceBoundary, BrepEdgeId TranslatedBoundary,
    BrepEdgeId StartRail, BrepEdgeId? EndRail, Vector3d StartNormal);

public sealed partial class Brep
{
    /// <summary>Sweeps one trimmed edge by a translation into a two-sided sheet.</summary>
    /// <param name="edge">The source edge ID in this snapshot.</param>
    /// <param name="displacement">The finite translation from the original profile to the far profile.</param>
    /// <param name="result">The sheet and its boundary roles when the sweep succeeds.</param>
    /// <param name="cancellationToken">Cancels the tangent search and construction.</param>
    /// <returns>True when the trimmed source admits a regular surface over the translation.</returns>
    /// <remarks>The source curve must have an exact Cartesian spline form. The sweep refuses tangencies
    /// parallel to the translation and displacements no longer than twice an incident entity's tolerance.
    /// The generated surface uses U for the translation fraction and V for the trimmed spline parameter.
    /// The two profile edges retain the source edge tolerance. The rails retain the corresponding vertex tolerances.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or displacement is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryTranslateEdgeAsSheet(BrepEdgeId edge, Vector3d displacement, [NotNullWhen(true)] out BrepTranslatedEdgeSheet? result,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = RequireEdgeForQuery(edge);
        if (!displacement.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(displacement));
        result = null;
        if (source.Curve is null || source.StartVertex is not { } start || source.EndVertex is not { } end ||
            !(source.Interval.Length > 0) || !displacement.TryGetLengthAndDirection(out var length, out var axis) || !double.IsFinite(length))
            return false;

        var from = GetVertex(start);
        var to = GetVertex(end);
        if (!(length > 2 * Math.Max(source.Tolerance, Math.Max(from.Tolerance, to.Tolerance))))
            return false;

        try
        {
            var profile = BrepCurveGeometry.ToBoundedSpline(source, tolerance: 0);
            if (!MatchesEndpoint(profile.Evaluate(profile.DomainStart), from) ||
                !MatchesEndpoint(profile.Evaluate(profile.DomainEnd), to) ||
                profile.FindParallelTangents(axis, cancellationToken: cancellationToken).Length != 0)
                return false;
            var surface = BSplineSurface.CreateExtrusion(profile, displacement);
            if (!surface.TryEvaluateNormal(0, surface.DomainV.Start, out var normal))
                return false;

            cancellationToken.ThrowIfCancellationRequested();
            // A displacement certified by the edge and vertices must retain its rails below the body tolerance.
            var joinTolerance = Math.Min(Tolerance, length / 4);
            var sheet = BrepPrimitives.CreateSurfaceSheetCore(surface, null, null, joinTolerance, false, null, out var sides);
            if (sides is not [{ } firstRail, { } farProfile, { } lastRail, { } originalProfile] ||
                (firstRail == lastRail) != (start == end))
                return false;

            SetSweepBoundaryTolerance(sheet, originalProfile, source.Tolerance);
            SetSweepBoundaryTolerance(sheet, farProfile, source.Tolerance);
            SetSweepBoundaryTolerance(sheet, firstRail, from.Tolerance, includeVertices: true);
            if (lastRail != firstRail)
                SetSweepBoundaryTolerance(sheet, lastRail, to.Tolerance, includeVertices: true);
            result = new(sheet.WithTolerance(Tolerance), originalProfile, farProfile, firstRail, lastRail == firstRail ? null : lastRail, normal);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }

        bool MatchesEndpoint(Point3d point, BrepVertex vertex) =>
            point.OffsetFrom(vertex.Point).Length <= Math.Max(Tolerance, Math.Max(source.Tolerance, vertex.Tolerance));
    }

    private static void SetSweepBoundaryTolerance(Brep sheet, BrepEdgeId? edge, double tolerance, bool includeVertices = false)
    {
        if (edge is not { } id)
            return;
        // The new sheet owns these arrays and has not escaped to callers.
        var boundary = sheet._edges[id.Index];
        sheet._edges[id.Index] = boundary with { Tolerance = tolerance };
        if (includeVertices && boundary.StartVertex is { } a && boundary.EndVertex is { } b)
        {
            sheet._vertices[a.Index] = sheet._vertices[a.Index] with { Tolerance = Math.Max(sheet._vertices[a.Index].Tolerance, tolerance) };
            sheet._vertices[b.Index] = sheet._vertices[b.Index] with { Tolerance = Math.Max(sheet._vertices[b.Index].Tolerance, tolerance) };
        }
    }
}
