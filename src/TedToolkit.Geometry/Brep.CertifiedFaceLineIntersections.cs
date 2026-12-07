using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Searches the stored spline of a trimmed face for certified transverse line crossings.</summary>
    /// <param name="face">The selected face in this snapshot.</param>
    /// <param name="line">The line with a finite origin and a finite nonzero direction.</param>
    /// <param name="lineRange">The finite search range in the line's original parameter.</param>
    /// <param name="boxBudget">The maximum number of spline parameter boxes to examine.</param>
    /// <param name="cancellationToken">Cancels the spline search or the trim checks.</param>
    /// <returns>The crossings inside the trims and UV boxes still requiring a decision.</returns>
    /// <remarks>A crossing whose enclosure meets a trim stays unresolved. The query uses authored UV trims
    /// that admit an exact spline representation on the stored chart. A procedural face uses its stored spline carrier.</remarks>
    /// <exception cref="ArgumentException">The origin or direction of the line is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID, line range, or box budget is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public SplineLineSearchResult SearchCertifiedFaceLineIntersections(BrepFaceId face, Line3d line, ParameterInterval lineRange,
        int boxBudget = 4096, CancellationToken cancellationToken = default)
    {
        var entity = RequireFaceForQuery(face);
        var surface = entity.Surface;
        var search = surface.SearchCertifiedLineIntersections(line, surface.ActiveSurfaceBounds, lineRange, boxBudget, cancellationToken);
        if (entity.Loops.IsEmpty || search.Crossings.IsEmpty && search.UnresolvedBoxes.IsEmpty)
            return search;

        if (ReadCertifiedLineTrimRegion(entity, cancellationToken) is not { } region)
            return search with
            {
                Crossings = [],
                UnresolvedBoxes = search.UnresolvedBoxes.AddRange(search.Crossings.Select(root => root.SurfaceParameters)),
            };

        var inside = ImmutableArray.CreateBuilder<SplineLineIntersectionCertificate>();
        var unresolved = ImmutableArray.CreateBuilder<Bounds2d>();
        foreach (var root in search.Crossings)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var membership = region.ClassifyPatch(root.SurfaceParameters);
            if (membership == SurfaceNodeClassification.Inside)
                inside.Add(root);
            else if (membership == SurfaceNodeClassification.Boundary)
                unresolved.Add(root.SurfaceParameters);
        }
        foreach (var box in search.UnresolvedBoxes)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (region.ClassifyPatch(box) != SurfaceNodeClassification.Outside)
                unresolved.Add(box);
        }
        return new(inside.ToImmutable(), unresolved.ToImmutable(), search.ExaminedBoxes);
    }

    private FaceUvRegion? ReadCertifiedLineTrimRegion(BrepFace face, CancellationToken cancellationToken)
    {
        try
        {
            var chart = face.Surface.ActiveSurfaceBounds;
            var resolution = FaceUvRegion.ReadResolution(chart);
            foreach (var id in face.Loops)
            {
                var loop = GetLoop(id);
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var curve = loop.GetTrim(i).ParameterCurve;
                    if (curve is null)
                        return null;
                    var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                    if (BrepCurveGeometry.ReadExactAffineSpline(curve, interval) is null ||
                        !CurveGapQueries.TryEncloseCurve(curve, interval, out var enclosure) ||
                        !chart.Contains(new(enclosure.X.Low, enclosure.Y.Low), resolution) ||
                        !chart.Contains(new(enclosure.X.High, enclosure.Y.High), resolution))
                        return null;
                }
            }
            return new(this, face, cancellationToken: cancellationToken, requireAuthoredTrims: true);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return null;
        }
    }
}
