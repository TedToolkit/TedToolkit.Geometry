using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Matches a boundary edge of a portable spline sheet to its reflection in a plane.</summary>
    /// <param name="sheet">The portable one-face spline sheet.</param>
    /// <param name="edge">The edge of the sheet to match.</param>
    /// <param name="plane">The point and normal specifying the mirror plane.</param>
    /// <param name="order">The geometric continuity to hold.</param>
    /// <param name="rows">The rows to move and how the motion spreads.</param>
    /// <param name="held">The tolerance floor for each protected measurement.</param>
    /// <returns>The portable rebuilt sheet and its seam measurements.</returns>
    public static (BrepRecord Sheet, SurfaceSeamBounds Seam) MatchSplineSheetToMirrorPlane(BrepRecord sheet, BrepEdgeId edge,
        Plane3d plane, SurfaceSeamMatchOrder order, SurfaceSeamMatchRows rows, SurfaceSeamBounds held = default)
    {
        SurfaceOperations.CheckEditCoordinates(plane.Origin.X, plane.Origin.Y, plane.Origin.Z, nameof(plane));
        SurfaceOperations.CheckEditCoordinates(plane.Normal.X, plane.Normal.Y, plane.Normal.Z, nameof(plane));
        var (matched, seam) = BrepConverter.ToKernel(sheet).MatchSplineSheetToMirrorPlane(edge, plane, order, rows, held);
        return (BrepConverter.ToRecordWithRadialUses(matched), seam);
    }

    /// <summary>Matches an edge of one portable spline sheet to an edge of another sheet.</summary>
    /// <param name="sheet">The sheet to edit.</param>
    /// <param name="edge">The edge to match.</param>
    /// <param name="target">The sheet supplying the fixed target.</param>
    /// <param name="targetEdge">The target edge.</param>
    /// <param name="order">The geometric continuity to hold.</param>
    /// <param name="rows">The rows to move and how the motion spreads.</param>
    /// <param name="held">The tolerance floor for each protected measurement.</param>
    /// <returns>The portable rebuilt sheet and its seam measurements.</returns>
    public static (BrepRecord Sheet, SurfaceSeamBounds Seam) MatchSplineSheetEdge(BrepRecord sheet, BrepEdgeId edge,
        BrepRecord target, BrepEdgeId targetEdge, SurfaceSeamMatchOrder order, SurfaceSeamMatchRows rows, SurfaceSeamBounds held = default)
    {
        var (matched, seam) = BrepConverter.ToKernel(sheet).MatchSplineSheetEdge(edge,
            BrepConverter.ToKernel(target), targetEdge, order, rows, held);
        return (BrepConverter.ToRecordWithRadialUses(matched), seam);
    }

    /// <summary>Reads the spline used to edit a face of a portable body.</summary>
    /// <param name="body">The portable body.</param>
    /// <param name="face">The face to prepare for editing.</param>
    /// <returns>The portable spline control surface.</returns>
    public static SplineSurfaceRecord GetFaceControlSurface(BrepRecord body, BrepFaceId face) =>
        (SplineSurfaceRecord)SurfaceConverter.ToRecord(BrepConverter.ToKernel(body).GetFaceControlSurface(face));

    /// <summary>Sets selected face controls and rebuilds affected spline and planar neighbors.</summary>
    /// <param name="body">The portable body.</param>
    /// <param name="face">The selected face.</param>
    /// <param name="moves">Absolute positions in application order.</param>
    /// <returns>The edited body with the source topology IDs.</returns>
    public static BrepRecord SetFaceControlPoints(BrepRecord body, BrepFaceId face, ReadOnlySpan<SurfaceControlPointMove> moves)
    {
        SurfaceOperations.CheckControlPointMoves(moves);
        return BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(body).WithFaceControlPointMoves(face, moves));
    }

    /// <summary>Displaces selected face controls and rebuilds affected spline and planar neighbors.</summary>
    /// <param name="body">The portable body.</param>
    /// <param name="face">The selected face.</param>
    /// <param name="selected">The selected control indices.</param>
    /// <param name="displacement">The displacement at full influence.</param>
    /// <param name="falloff">The influence within the selected face. Adjacent faces follow at their tied controls.</param>
    /// <returns>The edited body with the source topology IDs.</returns>
    public static BrepRecord MoveFaceControlPoints(BrepRecord body, BrepFaceId face, ReadOnlySpan<SurfaceControlPointIndex> selected,
        Vector3d displacement, SurfaceControlFalloff falloff = default)
    {
        var source = BrepConverter.ToKernel(body);
        SurfaceOperations.CheckDisplacementCoordinates(displacement);
        return WriteDisplacedFaces(source, source.MoveFaceControlPoints(face, selected, displacement, falloff));
    }

    /// <summary>Displaces selected face control lines and rebuilds affected spline and planar neighbors.</summary>
    /// <param name="body">The portable body.</param>
    /// <param name="face">The selected face.</param>
    /// <param name="fixedAxis">U selects rows and V selects columns.</param>
    /// <param name="selected">The selected line indices.</param>
    /// <param name="displacement">The displacement at full influence.</param>
    /// <param name="falloff">The influence within the selected face. Adjacent faces follow at their tied controls.</param>
    /// <returns>The edited body with the source topology IDs.</returns>
    public static BrepRecord MoveFaceControlLines(BrepRecord body, BrepFaceId face, SurfaceParameterAxis fixedAxis,
        ReadOnlySpan<int> selected, Vector3d displacement, SurfaceControlFalloff falloff = default)
    {
        var source = BrepConverter.ToKernel(body);
        SurfaceOperations.CheckDisplacementCoordinates(displacement);
        return WriteDisplacedFaces(source, source.MoveFaceControlLines(face, fixedAxis, selected, displacement, falloff));
    }

    private static BrepRecord WriteDisplacedFaces(Brep source, Brep edited)
    {
        for (var i = 0; i < edited.Faces.Length; i++)
            if (!ReferenceEquals(edited.Faces[i], source.Faces[i]))
                SurfaceOperations.CheckDisplacedSurface(edited.Faces[i].NurbsForm);
        return BrepConverter.ToRecordWithRadialUses(edited);
    }
}
