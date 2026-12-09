// Adapts the axial plane/cylinder round in solidcore-ops/tests/issue_3045_round_at_plate_arc_end.rs.
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryRoundSelectedCylinderRulingEdge(BrepEdgeRound round, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? body, out BrepFaceId made)
    {
        cancellationToken.ThrowIfCancellationRequested();
        body = null;
        made = default;
        if (!(round.Radius > tolerance) || !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return false;

        var edge = GetEdge(round.Edge);
        var uses = GetRadialEdgeUses(round.Edge);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face ||
            edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end ||
            edge.Curve is not (LineSegment3d or BSplineCurve { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true }) ||
            !TryReadRolloverLine(edge, out var firstPoint, out var lastPoint, out var direction))
            return false;

        var firstIsPlanar = ReadJoinPlane(GetFace(uses[0].Face)) is not null;
        var secondIsPlanar = ReadJoinPlane(GetFace(uses[1].Face)) is not null;
        if (firstIsPlanar == secondIsPlanar)
            return false;
        var wallId = firstIsPlanar ? uses[1].Face : uses[0].Face;
        var wall = GetFace(wallId);
        if (wall.DraftedSurface is not null || !TryReadSeamBandChart(wall, out _, out var swapped))
            return false;

        var cylinder = wall.SurfaceLabel is null ? wall.Surface.RecognizeAnalyticSupport(0) as CylinderSurface3d : ReadSeamCylinder(wall);
        if (cylinder is null || !wall.NurbsForm.LiesOnAnalyticSupport(cylinder) ||
            !(direction.Cross(cylinder.Frame.ZAxis).Length * lastPoint.OffsetFrom(firstPoint).Length <= tolerance / 8) ||
            !TryBoundEdgeTrimGap(round.Edge, tolerance, out _, cancellationToken) ||
            !HasConvexSelectedRulingMaterial(round.Edge, wallId, swapped, firstPoint, lastPoint))
            return false;

        var working = this;
        CylinderFaceLabel? temporary = null;
        if (wall.SurfaceLabel is null)
        {
            // The cap continuation and rim join read a named cylinder. Supply the
            // certified support on a private snapshot without changing the held chart.
            temporary = new(cylinder.Frame, cylinder.Radius);
            var faces = Faces.ToArray();
            faces[wallId.Index] = wall.WithSurfaceLabel(temporary);
            working = WithRulingRoundFaces(faces);
        }

        if (!working.TryReadRollingBallGuide(round.Edge, round.Radius, round.Radius, out var guide) ||
            working.TrySelectWholeTangentRollover(guide.Offsets, out var selection, BatchRolloverTangency, cancellationToken) &&
                (selection.First.HasValue || selection.Second.HasValue) ||
            !working.TryInsertWholeTangentRollover(guide.Offsets, default, tolerance, BatchRolloverTangency, checkClearance: false,
                cancellationToken, out var done, out var placement, continueCylinderCap: true))
            return false;

        if (temporary is not null)
        {
            var faces = done.Faces.ToArray();
            var wallIndex = Array.FindIndex(faces, face => ReferenceEquals(face.SurfaceLabel, temporary));
            if (wallIndex < 0 || wallIndex == placement.FirstRoundFace.Index ||
                Array.FindLastIndex(faces, face => ReferenceEquals(face.SurfaceLabel, temporary)) != wallIndex)
                return false;
            faces[wallIndex] = faces[wallIndex].WithSurfaceLabel(null);
            done = done.WithRulingRoundFaces(faces);
        }
        made = placement.FirstRoundFace;
        cancellationToken.ThrowIfCancellationRequested();
        body = CoverSelectedRulingRoundoff(done.WithTolerance(Tolerance), made, start, end, tolerance);
        return true;
    }

    private Brep WithRulingRoundFaces(BrepFace[] faces) =>
        new(_vertices, _edges, _loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);

    private Brep CoverSelectedRulingRoundoff(Brep result, BrepFaceId round, BrepVertexId start, BrepVertexId end, double tolerance)
    {
        var candidate = result.WithCoveredSweepSewingVertexRoundoff(tolerance);
        if (ReferenceEquals(result, candidate))
            return result;

        // Certify the surviving authored vertices before publishing a zone
        // change. Vertex equality alone does not include zone or mass data.
        var retained = new HashSet<int>();
        for (var i = 0; i < _vertices.Length; i++)
        {
            if (i == start.Index || i == end.Index)
                continue;
            var original = _vertices[i];
            var index = Array.FindIndex(result._vertices, vertex => vertex.Point == original.Point);
            if (index < 0 || !retained.Add(index) ||
                Array.FindLastIndex(result._vertices, vertex => vertex.Point == original.Point) != index)
                return result;
            var after = candidate._vertices[index];
            if (after.Point != original.Point || after.Tolerance != original.Tolerance || after.MassAttribute != original.MassAttribute)
                return result;
        }

        var roundVertices = new HashSet<int>();
        foreach (var id in result.GetFaceEdgeIds(round))
        {
            var edge = result.GetEdge(id);
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b)
                return result;
            roundVertices.Add(a.Index);
            roundVertices.Add(b.Index);
        }
        for (var i = 0; i < result._vertices.Length; i++)
        {
            if (result._vertices[i].Tolerance == candidate._vertices[i].Tolerance)
                continue;
            var point = new RoundedVector3d(result._vertices[i].Point);
            if (retained.Contains(i) || !roundVertices.Contains(i) ||
                _vertices.Any(vertex => !((point - new RoundedVector3d(vertex.Point)).ScaledLength().Low > tolerance)))
                return result;
        }
        return candidate;
    }

    private bool HasConvexSelectedRulingMaterial(BrepEdgeId edge, BrepFaceId wall, bool swapped, Point3d first, Point3d last)
    {
        if (!TryReadStraightWedgeMaterial(edge, out var useA, out var materialA, out var useB, out var materialB))
            return false;
        var range = GetEdge(edge).Interval;
        var chord = new RoundedVector3d(last) - new RoundedVector3d(first);
        var length = chord.ScaledLength();
        if (!(length.Low > 0 && double.IsFinite(length.High)) ||
            !ReadNormal(useA, materialA, out var normalA) || !ReadNormal(useB, materialB, out var normalB))
            return false;

        var along = chord / length;
        // A material use faces into its region. With the outward senses, each
        // face's inward tangent must point into the other support's half-space.
        var inA = normalA.Cross(along * (useA.IsUpper == materialA.IsReversed ? -1 : 1));
        var inB = normalB.Cross(along * (useB.IsUpper == materialB.IsReversed ? -1 : 1));
        return inA.Dot(normalB).High < -1e-8 && inB.Dot(normalA).High < -1e-8;

        bool ReadNormal(BrepEdgeUseReference use, BrepFaceUse material, out RoundedVector3d normal)
        {
            normal = default;
            var face = GetFace(use.Face);
            var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            var held = trim.ParameterCurve;
            var curve = held is BoundedUvCurve window ? window.Source : held;
            if (trim.IsReversed != use.IsUpper || held is null || held.DomainStart > range.Min || held.DomainEnd < range.Max ||
                curve is not (LineSegment3d or BSplineCurve { Degree: 1, ControlPoints.Length: 2, Weights.IsEmpty: true }))
                return false;
            var start = held.Evaluate(range.Min);
            var end = held.Evaluate(range.Max, SplineKnotSide.Left);
            // The cylinder's constant angular station has the same normal
            // along the entire ruling. The other support is an affine plane.
            if (use.Face == wall && (swapped ? start.Y != end.Y || start.X == end.X : start.X != end.X || start.Y == end.Y))
                return false;
            var middle = held.Evaluate(range.Midpoint);
            var outward = material with { IsReversed = !material.IsReversed };
            if (!TryGetFaceNormalAtUv(outward, new(middle.X, middle.Y), out var certified))
                return false;
            var error = new RoundedInterval(-certified.ErrorBound, certified.ErrorBound);
            normal = new((RoundedInterval)certified.Direction.X + error, (RoundedInterval)certified.Direction.Y + error,
                (RoundedInterval)certified.Direction.Z + error);
            return normal.IsFinite;
        }
    }
}
