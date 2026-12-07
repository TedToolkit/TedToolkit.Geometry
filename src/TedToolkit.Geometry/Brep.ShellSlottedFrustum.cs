// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/offset/tests.rs::a_lens_whose_offset_is_empty_leaves_the_shell and
// the one axis-parallel cone/plane case of solidcore/src/offset/offset_executive/empty_lens.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record SlottedFrustum(Frame3d Frame, double LowerRadius, double UpperRadius, double Height,
        Bounds3d Cutter, BrepFaceId[] Faces);

    private Brep? TryShellSlottedFrustum(double wall, double tolerance, CancellationToken cancellationToken)
    {
        if (ReadSlottedFrustum(tolerance, cancellationToken) is not { } stock)
            return null;

        var fit = Math.Min(Tolerance, tolerance) / 32;
        var center = stock.Frame.Origin;
        var height = stock.Height;
        var sourceTop = center.Z + height;
        var radialExtent = Math.Max(Math.Abs(center.X), Math.Abs(center.Y)) + stock.LowerRadius;
        var frustumExtent = Math.Max(radialExtent, Math.Max(height, Math.Max(Math.Abs(center.Z), Math.Abs(sourceTop))));
        var extent = Math.Max(frustumExtent, Math.Max(stock.Cutter.Min.MaximumMagnitude, stock.Cutter.Max.MaximumMagnitude));
        if (!(double.IsFinite(extent) && extent * CertifiedGeometry.Gamma(1024) < fit))
            return null;

        var slope = (stock.UpperRadius - stock.LowerRadius) / height;
        var shift = wall * double.Hypot(1, slope);
        var insetFrame = stock.Frame.Translate(new(0, 0, wall));
        var low = insetFrame.Origin.Z;
        var span = (sourceTop - wall) - low;
        var high = low + span;
        var intendedCeiling = stock.Cutter.Z.Max + wall;
        var ceiling = stock.Cutter.Z.Min + (intendedCeiling - stock.Cutter.Z.Min);
        var side = stock.Cutter.Y.Min - wall;
        var lowStation = low - center.Z;
        var highStation = high - sourceTop;
        var r0 = Math.FusedMultiplyAdd(slope, lowStation, stock.LowerRadius - shift);
        var r1 = Math.FusedMultiplyAdd(slope, highStation, stock.UpperRadius - shift);
        var sideDistance = side - center.Y;
        var lensWidth = Math.FusedMultiplyAdd((r1 - r0) / span, ceiling - low, r0) - sideDistance;
        var margin = 8 * tolerance;
        // Use the planes that CreateCone and CreateBox place from their base and height, including
        // the re-addition at the top. A positive requested distance need not move a represented plane.
        if (!(span > margin && ResolvesShift(low, center.Z, wall) && ResolvesShift(sourceTop, high, wall) &&
              ResolvesShift(stock.Cutter.Y.Min, side, wall) && ResolvesShift(ceiling, stock.Cutter.Z.Max, wall) &&
              ResolvesShift(Math.FusedMultiplyAdd(slope, lowStation, stock.LowerRadius), r0, shift) &&
              ResolvesShift(Math.FusedMultiplyAdd(slope, highStation, stock.UpperRadius), r1, shift) &&
              ceiling - low > margin && high - ceiling > margin && r1 > margin &&
              sideDistance - r1 > margin && r0 - sideDistance > margin && Math.Abs(lensWidth) > margin))
            return null;

        // Rebuild the original from its whole carriers before assigning material to either side
        // of the slot. A label, a two-edge face and representative points do not prove that shape.
        if (!ProvesSlottedFrustum(stock, tolerance, fit, cancellationToken))
            return null;
        if (!HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            throw new ArgumentException("Shelling requires a valid outward solid.");

        // Every point in the inner cell clears the original caps and cone by the normal wall
        // distance. It also lies either on the retained side of the inward wall or above the moved
        // slot ceiling, so it clears the original cut on that plane by the same wall distance.
        var cutter = new Bounds3d(stock.Cutter.X, new(side, stock.Cutter.Y.Max), new(stock.Cutter.Z.Min, intendedCeiling));
        var cavity = BuildSlottedFrustumCell(insetFrame, r0, r1, span,
            cutter, tolerance, cancellationToken);
        var retainedLens = lensWidth > 0;
        if (cavity._faces.Length != (retainedLens ? 5 : 4) || cavity.GetMaterialCensus() != (1, 0) ||
            !cavity.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !cavity.HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            throw new InvalidOperationException("The displaced frustum and slot do not enclose a valid cavity.");

        var exterior = Enumerable.Range(0, _faces.Length).Select(i => ReadOutwardFaceUse(new(i))).ToArray();
        return InstallFootprintCavities(exterior, [(cavity, null)], tolerance, cancellationToken, lineage: null);

        bool ResolvesShift(double larger, double smaller, double requested)
        {
            var displacement = ((RoundedInterval)larger).TightSubtract(smaller);
            return displacement.Low > 0 && displacement.TightSubtract(requested).Magnitude <= fit;
        }
    }

    private bool ProvesSlottedFrustum(SlottedFrustum stock, double tolerance, double fit, CancellationToken cancellationToken)
    {
        try
        {
            var reference = BuildSlottedFrustumCell(stock.Frame, stock.LowerRadius, stock.UpperRadius, stock.Height,
                stock.Cutter, Math.Min(Tolerance, tolerance), cancellationToken);
            return reference.ReadSlottedFrustum(tolerance, cancellationToken) is { } expected &&
                MatchesSlottedFrustum(reference, stock.Faces, expected.Faces, fit, cancellationToken) &&
                CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private SlottedFrustum? ReadSlottedFrustum(double tolerance, CancellationToken cancellationToken)
    {
        if (_faces.Length != 5 || _edges.Length != 9 || _vertices.Length != 6 || _loops.Length != 5 ||
            _faces.Any(face => face.Loops.Length != 1 || face.MassAttribute.HasValue || face.ProceduralBlend is not null ||
                face.ProceduralSweep is not null || face.DraftedSurface is not null ||
                face.ModeledDomain is { } domain && domain != face.Surface.ActiveSurfaceBounds) ||
            _edges.Any(edge => edge.MassAttribute.HasValue || edge.StartVertex is null || edge.EndVertex is null) ||
            _vertices.Any(vertex => vertex.MassAttribute.HasValue) || CheckTopology(cancellationToken).Length != 0)
            return null;

        var wall = Array.FindIndex(_faces, face => face.SurfaceLabel is ConeFaceLabel);
        if (wall < 0 || _faces[wall] is not { SurfaceLabel: ConeFaceLabel label,
                Surface: { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2 } surface } ||
            !(label.HalfAngleRadians is > -Math.PI / 2 and < 0 && label.RadiusAtOrigin > 0 && double.IsFinite(label.RadiusAtOrigin)) ||
            label.Frame.XAxis != new Vector3d(1, 0, 0) || label.Frame.YAxis != new Vector3d(0, 1, 0))
            return null;

        var origin = label.Frame.Origin;
        var height = surface.ActiveSurfaceBounds.V.Max;
        var lowerRadius = surface.ControlPoints[0].X - origin.X;
        var upperRadius = surface.ControlPoints[1].X - origin.X;
        if (!(surface.ActiveSurfaceBounds.V.Min == 0 && height > tolerance && lowerRadius > upperRadius && upperRadius > tolerance) ||
            !surface.LiesOnAnalyticSupport(new ConeSurface3d(label.Frame, label.RadiusAtOrigin, label.HalfAngleRadians)))
            return null;

        BrepFaceId? bottom = null, top = null, side = null, ceiling = null;
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (i == wall)
                continue;
            var id = new BrepFaceId(i);
            if (_faces[i].SurfaceLabel is not null || ReadSlantedSupportPlane(id, tolerance) is not { } planar)
                return null;
            if (planar.Normal == new Vector3d(0, 1, 0) && side is null)
                side = id;
            else if (planar.Normal == new Vector3d(0, 0, 1) && top is null && Math.Abs(planar.Plane.Origin.Z - (origin.Z + height)) <= tolerance / 32)
                top = id;
            else if (planar.Normal == new Vector3d(0, 0, -1) && bottom is null && Math.Abs(planar.Plane.Origin.Z - origin.Z) <= tolerance / 32)
                bottom = id;
            else if (planar.Normal == new Vector3d(0, 0, -1) && ceiling is null)
                ceiling = id;
            else
                return null;
        }
        if (bottom is not { } lower || top is not { } upper || side is not { } cut || ceiling is not { } lensFace ||
            GetOffsetLens(lensFace, cancellationToken) is not { } lens ||
            !(lens.First.Neighbor.Index == wall && lens.Second.Neighbor == cut || lens.Second.Neighbor.Index == wall && lens.First.Neighbor == cut) ||
            ReadSlotPlaneBox(GetFace(cut), horizontal: false) is not { } wallBox ||
            ReadSlotPlaneBox(GetFace(lensFace), horizontal: true) is not { } ceilingBox || wallBox.X != ceilingBox.X ||
            wallBox.Y.Min != ceilingBox.Y.Min || wallBox.Z.Max != ceilingBox.Z.Max)
            return null;

        var margin = 8 * tolerance;
        var distance = wallBox.Y.Min - origin.Y;
        var station = wallBox.Z.Max - origin.Z;
        var radiusAtCeiling = double.Lerp(lowerRadius, upperRadius, station / height);
        if (!(wallBox.X.Min < origin.X - lowerRadius - margin && wallBox.X.Max > origin.X + lowerRadius + margin &&
              ceilingBox.Y.Max > origin.Y + lowerRadius + margin && wallBox.Z.Min < origin.Z - margin &&
              station > margin && height - station > margin && distance > upperRadius + margin && radiusAtCeiling - distance > margin))
            return null;

        return new(label.Frame, lowerRadius, upperRadius, height, new(wallBox.X, ceilingBox.Y, wallBox.Z),
            [new(wall), lower, upper, cut, lensFace]);
    }

    private static Bounds3d? ReadSlotPlaneBox(BrepFace face, bool horizontal)
    {
        if (face.Plane is null || face.Surface is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2,
                ControlPointCountV: 2, Weights.IsEmpty: true } surface)
            return null;
        var box = Bounds3d.Empty;
        foreach (var p in surface.ControlPoints)
            box = box.Include(p);
        var variable = horizontal ? box.Y : box.Z;
        var fixedAxis = horizontal ? box.Z : box.Y;
        if (!(box.X.Length > 0 && variable.Length > 0 && fixedAxis.Min == fixedAxis.Max))
            return null;
        var corners = new HashSet<Point3d>();
        foreach (var p in surface.ControlPoints)
        {
            var coordinate = horizontal ? p.Y : p.Z;
            if (!(p.X == box.X.Min || p.X == box.X.Max) || !(coordinate == variable.Min || coordinate == variable.Max) || !corners.Add(p))
                return null;
        }
        return box;
    }

    private bool MatchesSlottedFrustum(Brep expected, BrepFaceId[] faces, BrepFaceId[] referenceFaces, double fit,
        CancellationToken cancellationToken)
    {
        var edges = new Dictionary<BrepEdgeId, BrepEdgeId>();
        var vertices = new Dictionary<BrepVertexId, BrepVertexId>();
        for (var i = 0; i < faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var actual = GetFace(faces[i]);
            var reference = expected.GetFace(referenceFaces[i]);
            if (ReadOutwardFaceUse(faces[i]).IsReversed != expected.ReadOutwardFaceUse(referenceFaces[i]).IsReversed ||
                !FitsSlantedConicNet(actual.Surface, reference.Surface, fit) ||
                !TryReadSlantedChartMap(reference.Surface.ActiveSurfaceBounds, actual.Surface.ActiveSurfaceBounds, out var chart))
                return false;

            var loop = GetLoop(actual.Loops[0]);
            var other = expected.GetLoop(reference.Loops[0]);
            if (loop.TrimCount != other.TrimCount || loop.Edges.Length != loop.TrimCount || other.Edges.Length != other.TrimCount)
                return false;
            var start = 0;
            while (start < other.TrimCount && !TrimMatches(loop.Edges[0], other.Edges[start]))
                start++;
            if (start == other.TrimCount)
                return false;
            for (var j = 0; j < loop.TrimCount; j++)
            {
                var a = loop.Edges[j];
                var b = other.Edges[(start + j) % other.TrimCount];
                var edge = GetEdge(a.Edge);
                var predicted = expected.GetEdge(b.Edge);
                if (!TrimMatches(a, b) || !FitsSlantedConicCurve(edge.Curve, predicted.Curve, fit, edge.Interval, predicted.Interval) ||
                    !Bind(edges, a.Edge, b.Edge) || !MatchVertex(edge.StartVertex!.Value, predicted.StartVertex!.Value) ||
                    !MatchVertex(edge.EndVertex!.Value, predicted.EndVertex!.Value))
                    return false;
            }

            bool TrimMatches(BrepEdgeUse a, BrepEdgeUse b) => a.IsReversed == b.IsReversed &&
                FitsSlantedConicCurve(a.ParameterCurve, b.ParameterCurve, fit, chartMap: chart);
        }
        return edges.Count == _edges.Length && vertices.Count == _vertices.Length;

        bool MatchVertex(BrepVertexId a, BrepVertexId b) =>
            (new RoundedVector3d(GetVertex(a).Point) - new RoundedVector3d(expected.GetVertex(b).Point)).ScaledLength().High <= fit &&
            Bind(vertices, a, b);

        static bool Bind<T>(Dictionary<T, T> map, T actual, T reference) where T : struct, IEquatable<T>
        {
            if (map.TryGetValue(actual, out var existing))
                return existing.Equals(reference);
            return !map.ContainsValue(reference) && map.TryAdd(actual, reference);
        }
    }

    private static Brep BuildSlottedFrustumCell(Frame3d frame, double lowerRadius, double upperRadius, double height,
        Bounds3d cutter, double tolerance, CancellationToken cancellationToken)
    {
        var cone = BrepPrimitives.CreateCone(frame, lowerRadius, upperRadius, height);
        var boxFrame = Frame3d.Identity.Translate(cutter.Min.OffsetFrom(default));
        var box = BrepPrimitives.CreateBox(boxFrame, cutter.X.Length, cutter.Y.Length, cutter.Z.Length);
        return BooleanCore(cone, box, BrepBooleanOperation.Difference, tolerance, cancellationToken);
    }
}
