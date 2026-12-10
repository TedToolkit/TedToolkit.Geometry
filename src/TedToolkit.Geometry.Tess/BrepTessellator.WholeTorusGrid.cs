// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the display sag pass and MAX_REFINE in solidcore-tess/src/mesher/mod.rs.

using ChartTriangle = TedToolkit.Geometry.Tess.PlanarTriangulation.ChartTriangle;

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private const int WholeTorusSagPointLimit = 20_000;

        private BrepTessellationOptions? ReadWholeTorusGridSettings(BrepFace face, Node[][] sides) =>
            options is { FacetAngleRadians: null or MeshTolerance.DisplayAngleRadians, MaximumEdgeLength: null, UseFaceSizing: false,
                UsesFaceRefinement: false, UseStructuredFaceGrids: false } settings && HasWholeTorusGrid(face, sides)
                ? settings : null;

        private bool TryRefineWholeTorusGrid(BrepFaceId id, BrepFace face, Node[,] grid, bool reverse,
            BrepTessellationOptions settings, int interiorCount)
        {
            var rows = grid.GetLength(0);
            var columns = grid.GetLength(1);
            var budget = Math.Min(WholeTorusSagPointLimit, settings.MaximumInteriorPointsPerFace - interiorCount);

            var nodes = new List<Node>(grid.Length);
            var indexed = new int[rows, columns];
            for (var x = 0; x < columns - 1; x++)
                Append(0, x);
            for (var y = 0; y < rows - 1; y++)
                Append(y, columns - 1);
            for (var x = columns - 1; x > 0; x--)
                Append(rows - 1, x);
            for (var y = rows - 1; y > 0; y--)
                Append(y, 0);
            var boundary = nodes.Select(node => node.Uv).ToArray();
            var held = nodes.Select(node => Position(node.Vertex)).ToArray();
            for (var y = 1; y < rows - 1; y++)
                for (var x = 1; x < columns - 1; x++)
                    Append(y, x);

            var triangles = new ChartTriangle[checked(2 * (rows - 1) * (columns - 1))];
            var index = 0;
            for (var y = 1; y < rows; y++)
                for (var x = 1; x < columns; x++)
                {
                    triangles[index++] = new(indexed[y - 1, x - 1], indexed[y - 1, x], indexed[y, x]);
                    triangles[index++] = new(indexed[y - 1, x - 1], indexed[y, x], indexed[y, x - 1]);
                }

            var domain = face.Surface.ActiveSurfaceBounds;
            var seed = new FaceChartGrid(nodes.Skip(boundary.Length).Select(node => node.Uv).ToArray(), triangles);
            var display = settings.FacetAngleRadians.HasValue ? face.SurfaceLabel as TorusFaceLabel : null;
            var center = display is null ? default : new RoundedVector3d(display.Frame.Origin);
            var displayAxis = display is null ? default : new RoundedVector3d(display.Frame.ZAxis);
            if (display is not null)
                displayAxis /= displayAxis.ScaledLength();
            if (display is not null && !seed.Triangles.Any(triangle => DisplayChord(triangle, display).Low > settings.ChordTolerance))
                return false;
            var sag = new StructuredMeshSag(Evaluate, static (_, _) => false);
            var vertexBase = _vertices.Count;
            var accepted = false;
            try
            {
                var refined = budget > 0 ? sag.Apply(boundary, held, seed, settings.ChordTolerance, budget, flip: false) : null;
                if (budget > 0 && (refined is null || refined.Grid.Interior.Length <= interiorCount))
                    return false;
                var retained = refined?.Grid ?? seed;
                foreach (var uv in retained.Interior.AsSpan(interiorCount))
                {
                    if (Evaluate(uv) is not { } sample)
                        return false;
                    nodes.Add(new(uv, Add(sample.Position)));
                }
                var ring = Enumerable.Range(0, boundary.Length).ToArray();
                if (!retained.Triangles.All(IsRegular) ||
                    !HasWeldedPeriodicIncidence(ring, nodes.ConvertAll(node => node.Vertex), retained.Triangles) ||
                    display is not null && !FitsDisplayTurn(retained.Triangles, display, settings.FacetAngleRadians!.Value))
                    return false;

                var (maximum, unmeasured) = sag.Measure(boundary, held, retained);
                if (unmeasured != 0)
                    return false;
                var displayMaximum = display is null ? 0 : retained.Triangles.Max(triangle => DisplayChord(triangle, display).High);
                maximum = Math.Max(maximum, displayMaximum);
                if (maximum > settings.ChordTolerance)
                {
                    var reason = (budget == 0 || refined is { Capped: true }) && retained.Interior.Length == interiorCount + budget
                        ? FaceRefinementLimitReason.PointBudget : FaceRefinementLimitReason.None;
                    if (refined is { Blocked: true })
                        reason |= FaceRefinementLimitReason.ParameterResolution;
                    if (refined is { BoundaryResidual: true })
                        reason |= FaceRefinementLimitReason.FixedBoundary;
                    if (displayMaximum > settings.ChordTolerance && reason == FaceRefinementLimitReason.None)
                        return false;
                    if (reason != FaceRefinementLimitReason.None)
                        _faceLimits.Add(new(id.Index, reason, maximum, maximum / settings.ChordTolerance)
                        {
                            ChordTolerance = settings.ChordTolerance,
                        });
                }

                foreach (var (a, b, c) in retained.Triangles)
                    Triangle(id, reverse, nodes[a], nodes[b], nodes[c]);
                accepted = true;
                return true;
            }
            finally
            {
                if (!accepted)
                    _vertices.RemoveRange(vertexBase, _vertices.Count - vertexBase);
            }

            void Append(int y, int x)
            {
                indexed[y, x] = nodes.Count;
                nodes.Add(grid[y, x]);
            }

            Point3d Position(int vertex)
            {
                var p = _vertices[vertex];
                return new(p.X, p.Y, p.Z);
            }

            bool IsRegular(ChartTriangle triangle)
            {
                var (a, b, c) = (nodes[triangle.A], nodes[triangle.B], nodes[triangle.C]);
                var area = (b.Uv.X - a.Uv.X) * (c.Uv.Y - a.Uv.Y) - (b.Uv.Y - a.Uv.Y) * (c.Uv.X - a.Uv.X);
                return area > 0 && double.IsFinite(area) && a.Vertex != b.Vertex && b.Vertex != c.Vertex && a.Vertex != c.Vertex;
            }

            RoundedInterval DisplayChord(ChartTriangle triangle, TorusFaceLabel label)
            {
                var a = new RoundedVector3d(Position(nodes[triangle.A].Vertex)) - center;
                var b = new RoundedVector3d(Position(nodes[triangle.B].Vertex)) - center;
                var c = new RoundedVector3d(Position(nodes[triangle.C].Vertex)) - center;
                var third = ((RoundedInterval)1) / 3;
                return Max(Departure((a + b + c) * third), Max(Departure((a + b) * .5),
                    Max(Departure((b + c) * .5), Departure((c + a) * .5))));

                RoundedInterval Departure(RoundedVector3d sample)
                {
                    // Reduce the torus distance to its generating circle in the meridian plane.
                    var height = sample.Dot(displayAxis);
                    var radial = (sample - displayAxis * height).ScaledLength().TightSubtract(label.MajorRadius);
                    var delta = new RoundedVector3d(radial, height, 0).ScaledLength().TightSubtract(label.MinorRadius);
                    return new(delta.Low > 0 ? delta.Low : delta.High < 0 ? -delta.High : 0, delta.Magnitude);
                }

                static RoundedInterval Max(RoundedInterval first, RoundedInterval second) =>
                    new(Math.Max(first.Low, second.Low), Math.Max(first.High, second.High));
            }

            bool FitsDisplayTurn(ChartTriangle[] facets, TorusFaceLabel label, double angle)
            {
                var normal = new Vector3d[nodes.Count];
                var axis = label.Frame.ZAxis;
                for (var i = 0; i < normal.Length; i++)
                {
                    var offset = Position(nodes[i].Vertex).OffsetFrom(label.Frame.Origin);
                    var height = offset.Dot(axis);
                    var outward = offset.Subtract(axis.Scale(height));
                    if (!outward.TryGetLengthAndDirection(out var radius, out var radial) ||
                        !radial.Scale(radius - label.MajorRadius).Add(axis.Scale(height)).TryNormalizeDirection(out normal[i]))
                        return false;
                }

                var turn = Math.Cos(angle);
                foreach (var (ia, ib, ic) in facets)
                {
                    var a = Position(nodes[ia].Vertex);
                    var b = Position(nodes[ib].Vertex);
                    var c = Position(nodes[ic].Vertex);
                    var winding = b.OffsetFrom(a).Cross(c.OffsetFrom(a));
                    if (reverse)
                        winding = winding.Scale(-1);
                    if (!(winding.Dot(normal[ia]) > 0 && winding.Dot(normal[ib]) > 0 && winding.Dot(normal[ic]) > 0 &&
                          normal[ia].Dot(normal[ib]) >= turn && normal[ib].Dot(normal[ic]) >= turn && normal[ic].Dot(normal[ia]) >= turn))
                        return false;
                }
                return true;
            }

            StructuredMeshSag.Sample? Evaluate(Point2d uv)
            {
                if (!domain.Contains(uv))
                    return null;
                try
                {
                    var (p, u, v) = face.Surface.EvaluateWithDerivatives(uv.X, uv.Y);
                    return p.IsFinite && u.Cross(v).TryNormalizeDirection(out var normal) ? new(p, normal) : null;
                }
                catch (ArithmeticException)
                {
                    return null;
                }
            }
        }

        private bool HasWholeTorusGrid(BrepFace face, Node[][] sides)
        {
            if (body.Faces.Length != 1 || body.Edges.Length != 2 || body.Vertices.Length != 1 || !body.IsManifoldSolid ||
                face.SurfaceLabel is not TorusFaceLabel label || !(label.MinorRadius > 0 && label.MajorRadius > label.MinorRadius) ||
                face.Loops is not [var loop] || body.GetLoop(loop).Edges is not [var a, var b, var c, var d] ||
                a.Edge == b.Edge || a.Edge != c.Edge || b.Edge != d.Edge || a.IsReversed == c.IsReversed || b.IsReversed == d.IsReversed)
                return false;

            var surface = face.Surface;
            var periodic = PeriodicFaceChart.FromSurface(surface);
            var domain = surface.ActiveSurfaceBounds;
            if (!(periodic.UPeriod > 0 && periodic.VPeriod > 0) ||
                !surface.LiesOnAnalyticSupport(new TorusSurface3d(label.Frame, label.MajorRadius, label.MinorRadius, label.TubeStartRadians)))
                return false;
            return Pairs(sides[0], sides[2]) && Pairs(sides[1], sides[3]);

            bool Pairs(Node[] first, Node[] opposite) => first.Zip(opposite).All(pair =>
                pair.First.Vertex == pair.Second.Vertex &&
                (pair.First.Uv.X == pair.Second.Uv.X && Ends(pair.First.Uv.Y, pair.Second.Uv.Y, domain.V) ||
                 pair.First.Uv.Y == pair.Second.Uv.Y && Ends(pair.First.Uv.X, pair.Second.Uv.X, domain.U)));
        }
    }
}
