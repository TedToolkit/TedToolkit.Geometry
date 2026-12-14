using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryInsertSelectedDraftedCylinderChordRound(Brep stock, BrepEdgeRound selection, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace)
    {
        rounded = null;
        roundFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (stock.Faces.Length is < 4 or > 5 || !(selection.Radius > tolerance) ||
            stock.GetEdge(selection.Edge) is not { StartVertex: { } start, EndVertex: { } end, MassAttribute: null } ||
            start == end || stock.GetVertex(start).MassAttribute is not null || stock.GetVertex(end).MassAttribute is not null ||
            stock.GetRadialEdgeUses(selection.Edge) is not [var first, var second] || first.Face == second.Face ||
            !TryReadOpenCap(stock, first.Face, second.Face, selection.Edge, start, out var left) ||
            !TryReadOpenCap(stock, first.Face, second.Face, selection.Edge, end, out var right) ||
            !TryReadDraftedCylinderChord(stock, first.Face, second.Face, left.Id, right.Id, start, end, tolerance, out _) ||
            !stock.GetVertex(end).Point.OffsetFrom(stock.GetVertex(start).Point).TryNormalizeDirection(out var along) ||
            !TryInsertStraightBlendAtCurvedEnds(stock, selection.Edge, start, end, along, selection.Radius,
                chamfer: false, tolerance, out var candidate))
            return false;

        var inserted = new BrepFaceId(stock.Faces.Length);
        if (candidate.Faces.Length != stock.Faces.Length + 1 ||
            candidate.GetFace(inserted).SurfaceLabel is not CylinderFaceLabel label || label.Radius != selection.Radius)
            return false;

        cancellationToken.ThrowIfCancellationRequested();
        rounded = candidate;
        roundFace = inserted;
        return true;
    }
}
