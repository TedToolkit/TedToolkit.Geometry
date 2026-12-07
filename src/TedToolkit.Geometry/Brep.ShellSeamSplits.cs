// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic seam split preparation in solidcore/src/offset/shell_seams.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? TryJoinShellSeamSplit(BrepEdgeId edgeId, ReadOnlySpan<BrepFaceId> openings,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var edge = GetEdge(edgeId);
        var radial = GetRadialEdgeUses(edgeId);
        if (radial.Length != 2 || edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end)
            return null;
        var (left, right) = (radial[0], radial[1]);
        if (left.Face == right.Face || openings.Contains(left.Face) || openings.Contains(right.Face))
            return null;

        var first = GetFace(left.Face);
        var second = GetFace(right.Face);
        var frame = first.SurfaceLabel switch
        {
            CylinderFaceLabel cylinder => (Frame3d?)cylinder.Frame,
            ConeFaceLabel cone => cone.Frame,
            _ => null,
        };
        if (frame is not { } support || !Equals(first.SurfaceLabel, second.SurfaceLabel) ||
            !SameSplineChart(first.NurbsForm, second.NurbsForm))
            return null;
        var form = first.NurbsForm;
        var swap = form.DegreeU == 1 && form.ControlPointCountU == 2;
        var chart = swap ? form.SwapUV() : form;
        if (chart.DegreeV != 1 || chart.ControlPointCountV != 2 || !chart.IsClosed(SurfaceParameterAxis.U))
            return null;
        var domain = chart.ActiveSurfaceBounds;
        var slack = FaceUvRegion.ReadResolution(domain);
        if (ReadShellMeridian(support, chart.Evaluate(domain.U.Min, domain.V.Midpoint)) is not { } seamAngle)
            return null;
        var seamDirection = ShellRadialDirection(support, seamAngle);
        var across = support.ZAxis.Cross(seamDirection);
        if (!OnSeam(start) || !OnSeam(end))
            return null;
        var firstSide = ReadSeamSide(first, left);
        var secondSide = ReadSeamSide(second, right);
        if (firstSide is null || secondSide is null || firstSide == secondSide)
            return null;

        var windows = new List<ParameterInterval>();
        var seen = new HashSet<BrepEdgeId>();
        var angles = new List<double>();
        foreach (var faceId in new[] { left.Face, right.Face })
        foreach (var rim in GetFaceEdgeIds(faceId))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (IsShellBandSeam(faceId, rim))
                return null;
            if (!seen.Add(rim))
                continue;
            angles.Clear();
            if (ReadShellFeatureCurve(GetEdge(rim)) is not { } curve || !ReadShellMeridians(support, curve.ControlPoints, angles) ||
                ReadShellCover(angles, out var window) is not null)
                return null;
            windows.Add(window);
        }
        if (WidestShellMeridianGap(windows) is not { } gap ||
            ReadBandSeamParameter(chart, support, ShellRadialDirection(support, gap.Midpoint),
                (first.SurfaceLabel as CylinderFaceLabel)?.Radius) is not { } parameter)
            return null;

        try
        {
            if (chart.MoveClosedUSeam(parameter) is not { } turned)
                return null;
            var loops = (BrepLoop[])_loops.Clone();
            var faces = (BrepFace[])_faces.Clone();
            if (!Place(left.Face, first) || !Place(right.Face, second))
                return null;
            var trial = new Brep(_vertices, _edges, loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
            if (trial.TryRemoveFaceBoundary(edgeId, [], [], cancellationToken) is not { } joined ||
                joined.Body.Faces.Length != _faces.Length - 1 || joined.Edges.ContainsKey(edgeId))
                return null;
            var cleaned = joined.Body;
            BrepVertexId? remainingEnd = joined.Vertices.TryGetValue(end, out var mappedEnd) ? mappedEnd : null;
            if (joined.Vertices.TryGetValue(start, out var mappedStart) &&
                cleaned.TryJoinAtVertex(mappedStart, [], joinPlanarSplineEdges: false, cancellationToken,
                    joinSharedCylinderRim: true) is { } firstJoin)
            {
                cleaned = firstJoin.Body;
                remainingEnd = remainingEnd.HasValue && firstJoin.Vertices.TryGetValue(remainingEnd.Value, out var remapped)
                    ? remapped : null;
            }
            if (remainingEnd is { } last &&
                cleaned.TryJoinAtVertex(last, [], joinPlanarSplineEdges: false, cancellationToken,
                    joinSharedCylinderRim: true) is { } secondJoin)
                cleaned = secondJoin.Body;
            return (!IsManifoldSolid || cleaned.IsManifoldSolid) && cleaned.CheckTopology(cancellationToken).Length == 0
                ? cleaned : null;

            bool Place(BrepFaceId id, BrepFace face)
            {
                foreach (var loop in face.Loops)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (!ReadBandHoleTrims(GetLoop(loop), swap, out var trims, out var interval) ||
                        !domain.U.Contains(interval.Min, slack) || !domain.U.Contains(interval.Max, slack) ||
                        interval.Min < parameter + slack && interval.Max > parameter - slack)
                        return false;
                    var shift = interval.Max < parameter ? domain.Width : 0;
                    loops[loop.Index] = new(Array.ConvertAll(trims, trim => ShiftHoleTrim(trim, swap, shift)));
                }
                var placed = PlaceTurnedBandFace(face, support, chart, turned, swap, parameter, face.Loops.ToArray());
                if (placed is null)
                    return false;
                faces[id.Index] = placed;
                return true;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        bool OnSeam(BrepVertexId id)
        {
            var vertex = GetVertex(id);
            var point = vertex.Point.OffsetFrom(support.Origin);
            var tolerance = Math.Max(vertex.Tolerance, Tolerance);
            return point.Dot(seamDirection) > tolerance && Math.Abs(point.Dot(across)) <= tolerance;
        }

        bool? ReadSeamSide(BrepFace face, BrepEdgeUseReference use)
        {
            var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            if (BrepCurveGeometry.ReadExactAffineSpline(trim, new(trim.DomainStart, trim.DomainEnd)) is not { } spline)
                return null;
            var lowest = true;
            var highest = true;
            foreach (var point in spline.ControlPoints)
            {
                var u = swap ? point.Y : point.X;
                lowest &= Math.Abs(u - domain.U.Min) <= slack;
                highest &= Math.Abs(u - domain.U.Max) <= slack;
            }
            return lowest != highest ? lowest : null;
        }
    }
}
