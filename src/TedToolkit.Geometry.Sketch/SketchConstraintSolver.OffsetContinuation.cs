namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private static SketchSolveResult2d? ContinueOffsetAttachments(SketchSolveRequest2d request, OffsetGeometry geometry,
        SketchSolveResult2d previous, ReadOnlySpan<SketchPoint2d> targetPoints, ReadOnlySpan<SketchCircle2d> targetCircles,
        CancellationToken cancellationToken, out int steps)
    {
        steps = 0;
        var holds = geometry.CompleteHolds;
        var fixedPoints = ReadFixedPoints(previous, holds);
        var points = new List<SketchLinkedPoint2d>();
        for (var index = 0; index < targetPoints.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (fixedPoints[index])
                points.Add(new(index, targetPoints[index].Position));
        }
        var radii = new List<SketchLinkedRadius2d>();
        for (var index = 0; index < targetCircles.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (targetCircles[index].IsFixed || holds.Radii[index])
                radii.Add(new(index, targetCircles[index].Radius));
        }
        var workspace = new LinkRefreshWorkspace(previous, points.ToArray(), radii.ToArray(), cancellationToken, holds);
        if (workspace.Span == 0)
            return null;

        // Fully held dimensions can depend on the endpoint of the walk. Restore
        // them in the complete solve once the attachment geometry has followed.
        var staged = new OffsetConstraints(request, geometry, sourceOnly: false, cancellationToken, walking: true);
        var at = staged.At(previous.Points.AsSpan(), previous.Segments.AsSpan(), previous.Circles.AsSpan(),
            previous.Arcs.AsSpan(), previous.Ellipses.AsSpan());
        var branches = CaptureEditBranches(at, previous, cancellationToken);
        var given = GetGivenLinkPoints(at, workspace.FixedPoints, cancellationToken);
        CaptureLinkCorners(at.PointConstraints, previous, given, branches, cancellationToken);
        var senses = CaptureLinkSenses(at.SegmentRelations, previous.Segments, given);
        var directions = CaptureDistanceDirections(branches.Distances, previous, staged.ToStage(previous.DistanceDirections));
        return WalkLinkGeometry(workspace, at, previous, branches, senses, directions, cancellationToken, out steps,
            analyzeFinal: false);
    }
}
