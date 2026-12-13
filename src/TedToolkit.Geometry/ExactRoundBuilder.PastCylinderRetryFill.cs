// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the rolling and smooth-End patches in solidcore/src/blend/blend_corner/end.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryInsertSelectedCylinderRetryRound(Brep stock, BrepEdgeRound round, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out ImmutableArray<BrepFaceId> added)
    {
        rounded = null;
        added = [];
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            if (TryPrepareCylinderRetry(stock, round, tolerance, cancellationToken) is not { } retry ||
                TryPrepareCylinderRetryEndCuts(stock, retry, tolerance, cancellationToken) is not { } ends ||
                TryPrepareCylinderRetryRollingPatches(stock, retry, ends, round.Radius, tolerance, cancellationToken) is not { } rolling ||
                TryBuildCylinderRetryFill(stock, retry, ends, rolling, tolerance, cancellationToken) is not { } fill ||
                !stock.TryInsertCylinderRetryPrepared(retry, ends, fill, tolerance, out var candidate, cancellationToken))
                return false;

            // Sewing keeps the retained faces first. Verify each deposited face by its
            // immutable chart (and its construction) before exposing any result IDs.
            var first = stock.Faces.Length;
            if (candidate.Faces.Length != first + fill.Faces.Length)
                return false;
            var faces = ImmutableArray.CreateBuilder<BrepFaceId>(fill.Faces.Length);
            for (var i = 0; i < fill.Faces.Length; i++)
            {
                var id = new BrepFaceId(first + i);
                var expected = fill.GetFace(new(i));
                var installed = candidate.GetFace(id);
                if (!ReferenceEquals(expected.Surface, installed.Surface) ||
                    !ReferenceEquals(expected.ProceduralBlend, installed.ProceduralBlend) ||
                    !ReferenceEquals(expected.Plane, installed.Plane))
                    return false;
                faces.Add(id);
            }

            cancellationToken.ThrowIfCancellationRequested();
            rounded = candidate;
            added = faces.MoveToImmutable();
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    internal static Brep? TryBuildCylinderRetryFill(Brep stock, PreparedCylinderRetry retry, CylinderRetrySupportCuts ends,
        CylinderRetryRollingPatches rolling, double tolerance, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            return null;
        try
        {
            return Build();
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        Brep? Build()
        {
            var near = retry.Rails.Curved;
            var far = retry.Rails.Flat;
            var nearPatch = rolling.Near;
            var farPatch = rolling.Far;
            if (!HasPatchBounds(nearPatch) || !HasPatchBounds(farPatch) || !HasSupportBounds(ends.Near) || !HasSupportBounds(ends.Far) ||
                ends.Near.Wall.Corner != retry.Near.Vertex || ends.Near.Pocket.Corner != retry.Near.Vertex ||
                ends.Far.Wall.Corner != retry.Far.Vertex || ends.Far.Pocket.Corner != retry.Far.Vertex)
                return null;

            var nearCorner = new BrepVertexId(0);
            var farCorner = new BrepVertexId(1);
            var nearWall = new BrepVertexId(2);
            var nearPocket = new BrepVertexId(3);
            var transitionWall = new BrepVertexId(4);
            var transitionPocket = new BrepVertexId(5);
            var farWall = new BrepVertexId(6);
            var farPocket = new BrepVertexId(7);
            BrepVertex[] vertices =
            [
                new(stock.GetVertex(retry.Near.Vertex).Point),
                new(stock.GetVertex(retry.Far.Vertex).Point),
                new(near.Wall.End.Point) { Tolerance = tolerance },
                new(near.Pocket.End.Point) { Tolerance = tolerance },
                new(ReadEnd(rolling.Transition, start: true)) { Tolerance = tolerance },
                new(ReadEnd(rolling.Transition, start: false)) { Tolerance = tolerance },
                new(far.Wall.End.Point) { Tolerance = tolerance },
                new(far.Pocket.End.Point) { Tolerance = tolerance },
            ];
            var edges = new List<BrepEdge>(11);
            var lowerRail = AddRail(near.Wall, near.TransitionParameter, nearWall, transitionWall);
            var lowerPocket = AddRail(near.Pocket, near.TransitionParameter, nearPocket, transitionPocket);
            var upperRail = AddRail(far.Wall, far.TransitionParameter, farWall, transitionWall);
            var upperPocket = AddRail(far.Pocket, far.TransitionParameter, farPocket, transitionPocket);
            var transition = AddCurve(rolling.Transition, transitionWall, transitionPocket);
            var nearRib = AddCurve(nearPatch.End.Curve, nearWall, nearPocket);
            var farRib = AddCurve(farPatch.End.Curve, farWall, farPocket);
            var nearWallCut = AddCurve(ends.Near.Wall.Curve, nearCorner, nearWall);
            var nearPocketCut = AddCurve(ends.Near.Pocket.Curve, nearCorner, nearPocket);
            var farWallCut = AddCurve(ends.Far.Wall.Curve, farCorner, farWall);
            var farPocketCut = AddCurve(ends.Far.Pocket.Curve, farCorner, farPocket);

            // The directed cycles agree across the interior joins. Normalize each UV loop
            // below without changing the relative orientation of either side of a shared edge.
            BrepEdgeUse[][] uses =
            [
                [
                    Use(lowerRail, nearWall, nearPatch.WallParameters),
                    Use(transition, transitionWall, nearPatch.TransitionParameters),
                    Use(lowerPocket, transitionPocket, nearPatch.PocketParameters),
                    Use(nearRib, nearPocket, nearPatch.End.SurfaceParameters),
                ],
                [
                    Use(upperRail, transitionWall, farPatch.WallParameters),
                    Use(farRib, farWall, farPatch.End.SurfaceParameters),
                    Use(upperPocket, farPocket, farPatch.PocketParameters),
                    Use(transition, transitionPocket, farPatch.TransitionParameters),
                ],
                [
                    Use(nearWallCut, nearCorner, ends.Near.Wall.CapParameters),
                    Use(nearRib, nearWall, nearPatch.End.PlaneParameters),
                    Use(nearPocketCut, nearPocket, ends.Near.Pocket.CapParameters),
                ],
                [
                    Use(farPocketCut, farCorner, ends.Far.Pocket.CapParameters),
                    Use(farRib, farPocket, farPatch.End.PlaneParameters),
                    Use(farWallCut, farWall, ends.Far.Wall.CapParameters),
                ],
            ];
            BrepFace[] faces =
            [
                new(nearPatch.Surface.NurbsForm, [new(0)]),
                new(farPatch.Surface.NurbsForm, [new(1)]),
                new(ends.Near.Plane, ends.Near.Domain, [new(2)]),
                new(ends.Far.Plane, ends.Far.Domain, [new(3)]),
            ];
            var provisional = ReadSheet();
            for (var i = 0; i < faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = new BrepFaceId(i);
                var loop = new BrepLoopId(i);
                if (!IsConnected(uses[i], faces[i].Surface.ActiveSurfaceBounds))
                    return null;
                switch (provisional.GetFaceLoopUvOrientation(id, loop, cancellationToken))
                {
                    case BrepLoopOrientation.Counterclockwise:
                        break;
                    case BrepLoopOrientation.Clockwise:
                        Array.Reverse(uses[i]);
                        for (var j = 0; j < uses[i].Length; j++)
                            uses[i][j] = uses[i][j] with { IsReversed = !uses[i][j].IsReversed };
                        faces[i] = faces[i].WithLoops([loop], firstSideIsReversed: true);
                        break;
                    default:
                        return null;
                }
            }

            faces[0] = faces[0].WithPreparedProceduralBlend(nearPatch.Surface);
            faces[1] = faces[1].WithPreparedProceduralBlend(farPatch.Surface);
            var sheet = ReadSheet();
            if (!sheet.IsOrientedSheet || sheet.CheckTopology(cancellationToken).Length != 0 ||
                Enumerable.Range(0, sheet.Edges.Length).Count(i => sheet.GetRadialEdgeUses(new(i)).Length == 1) != 8)
                return null;
            for (var i = 0; i < sheet.Faces.Length; i++)
                if (sheet.CheckFaceLoops(new(i), checkIntersections: true, cancellationToken).Length != 0)
                    return null;
            for (var i = 0; i < sheet.Edges.Length; i++)
                if (!sheet.TryBoundEdgeTrimGap(new(i), tolerance, out _, cancellationToken))
                    return null;
            return sheet;

            Brep ReadSheet()
            {
                var loops = Array.ConvertAll(uses, row => new BrepLoop((BrepEdgeUse[])row.Clone()));
                var sides = new BrepFaceUse[2 * faces.Length];
                for (var i = 0; i < faces.Length; i++)
                {
                    var id = new BrepFaceId(i);
                    var reverse = faces[i].FirstSideIsReversed;
                    sides[2 * i] = new(id, reverse);
                    sides[2 * i + 1] = new(id, !reverse);
                }
                return new(vertices, edges.ToArray(), loops, (BrepFace[])faces.Clone(),
                    [new(new(0), sides)], [new(true, [new(0)])], tolerance);
            }

            BrepEdgeId AddRail(CylinderRetryContactRail rail, double clock, BrepVertexId end, BrepVertexId join)
            {
                var station = rail.End.Parameters.Min;
                return station < clock ? Add(rail.Curve, new(station, clock), end, join) :
                    Add(rail.Curve, new(clock, station), join, end);
            }

            BrepEdgeId AddCurve(BSplineCurve curve, BrepVertexId first, BrepVertexId last) =>
                Add(curve, new(curve.DomainStart, curve.DomainEnd), first, last);

            BrepEdgeId Add(BSplineCurve curve, ParameterInterval clock, BrepVertexId first, BrepVertexId last)
            {
                if (!(clock.Length > 0 && first != last && curve.DomainStart <= clock.Min && clock.Max <= curve.DomainEnd) ||
                    !Agree(curve.Evaluate(clock.Min), vertices[first.Index].Point, tolerance) ||
                    !Agree(curve.Evaluate(clock.Max, SplineKnotSide.Left), vertices[last.Index].Point, tolerance))
                    throw new ArithmeticException("A prepared retry edge does not reach its declared vertices.");
                var id = new BrepEdgeId(edges.Count);
                edges.Add(new(curve, clock, first, last) { Tolerance = tolerance });
                return id;
            }

            BrepEdgeUse Use(BrepEdgeId id, BrepVertexId from, BSplineCurve parameters)
            {
                var edge = edges[id.Index];
                if (from != edge.StartVertex && from != edge.EndVertex ||
                    !edge.Interval.HasSameBounds(parameters.DomainStart, parameters.DomainEnd))
                    throw new ArithmeticException("A prepared retry trim has a different edge clock or start vertex.");
                return new(id, from == edge.EndVertex, parameters);
            }

            bool IsConnected(BrepEdgeUse[] row, Bounds2d chart)
            {
                var resolution = FaceUvRegion.ReadResolution(chart);
                for (var j = 0; j < row.Length; j++)
                {
                    var a = row[j];
                    var b = row[(j + 1) % row.Length];
                    var one = edges[a.Edge.Index];
                    var two = edges[b.Edge.Index];
                    if ((a.IsReversed ? one.StartVertex : one.EndVertex) != (b.IsReversed ? two.EndVertex : two.StartVertex) ||
                        !Agree(ReadEnd(a.ParameterCurve, a.IsReversed), ReadEnd(b.ParameterCurve, !b.IsReversed), resolution))
                        return false;
                }
                return true;
            }
        }

        bool HasPatchBounds(CylinderRetryRollingPatch patch) => HasBound(patch.WallLift) && HasBound(patch.PocketLift) &&
            HasBound(patch.TransitionLift) && HasBound(patch.EndSurfaceLift) && HasBound(patch.EndPlaneLift);

        bool HasSupportBounds(CylinderRetryEndCuts cut) => HasBound(cut.Wall.OwnerLiftGap) && HasBound(cut.Pocket.OwnerLiftGap) &&
            HasBound(cut.Wall.CapLiftGap) && HasBound(cut.Pocket.CapLiftGap);

        bool HasBound(double gap) => gap >= 0 && gap <= tolerance;

        static Point3d ReadEnd(ICurve3d curve, bool start) => start ? curve.Evaluate(curve.DomainStart, SplineKnotSide.Right) :
            curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);

        static bool Agree(Point3d a, Point3d b, double within) =>
            CertifiedGeometry.Distance(a, b).AtMost(within) == ToleranceVerdict.Yes;
    }
}
