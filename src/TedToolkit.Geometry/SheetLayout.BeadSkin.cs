// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the oriented skin faces in SolidCore's develop/bead.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class SheetLayout
{
    private const double BeadSupportPadding = 1;
    private const double BeadHeightTolerance = 1e-9;

    private readonly record struct BeadFormGeometry(double Length, double HalfWidth, double EndExpansion, bool NegativeIsLeft);

    private static bool TryBuildBeadSkin(BeadFormGeometry shape, BeadSkinProfile flank, BeadSkinProfile ramp,
        bool raised, bool topSkin, Func<Point3d, Point3d> world, ImmutableArray<SheetBeadFormFace>.Builder faces,
        out SheetBeadFailure failure)
    {
        failure = default;
        var heights = new List<double>(6);
        foreach (var height in flank.Heights.Concat(ramp.Heights).Order())
            if (heights.Count == 0 || Math.Abs(heights[^1] - height) >= BeadHeightTolerance)
                heights.Add(height);
        if (heights.Count < 2 || heights[^1] <= heights[0])
        {
            failure = new(SheetBeadRefusal.NotPositive);
            return false;
        }
        var traces = new Point3d[heights.Count - 1][];
        for (var i = 0; i < traces.Length; i++)
            if (!TryTraceBeadCrease(flank, ramp, shape.HalfWidth, shape.EndExpansion, heights[i], heights[i + 1],
                    out traces[i], out var deviation))
            {
                failure = new(SheetBeadRefusal.Crease, MaximumDeviation: deviation);
                return false;
            }
        var vertices = new Point3d[heights.Count];
        vertices[0] = new(-shape.HalfWidth, -shape.EndExpansion, flank.Base);
        for (var i = 1; i < traces.Length; i++)
            vertices[i] = traces[i][0];
        vertices[^1] = new(-shape.HalfWidth + flank.CrownRun, -shape.EndExpansion + ramp.CrownRun, flank.Crown);
        var outward = raised ? 1d : -1d;
        for (var i = 0; i < flank.Pieces.Length; i++)
        {
            var flankPiece = flank.Pieces[i];
            var rampPiece = ramp.Pieces[i];
            var section = (SheetBeadProfilePart)i;
            AddSide(flankPiece, section, 0, 2, 1, shape.NegativeIsLeft, Index(flank.Heights[i]), Index(flank.Heights[i + 1]));
            AddSide(flankPiece, section, 1, 3, -1, !shape.NegativeIsLeft, Index(flank.Heights[i]), Index(flank.Heights[i + 1]));
            AddRamp(rampPiece, section, 0, 1, 1, true, Index(ramp.Heights[i]), Index(ramp.Heights[i + 1]));
            AddRamp(rampPiece, section, 2, 3, -1, false, Index(ramp.Heights[i]), Index(ramp.Heights[i + 1]));
        }
        var top = heights.Count - 1;
        AddFace(
            [new SheetBeadEdge.Line(Corner(0, top), Corner(1, top)), new SheetBeadEdge.Line(Corner(1, top), Corner(3, top)),
             new SheetBeadEdge.Line(Corner(3, top), Corner(2, top)), new SheetBeadEdge.Line(Corner(2, top), Corner(0, top))],
            new(topSkin, SheetBeadFacePart.Crown), null, new(0, shape.Length / 2, flank.Crown), new(0, 0, outward));
        return true;

        int Index(double height) => heights.FindIndex(value => Math.Abs(value - height) < BeadHeightTolerance);

        Point3d Corner(int corner, int height) => MapCorner(vertices[height], corner);

        Point3d MapCorner(Point3d point, int corner) =>
            new((corner & 1) == 0 ? point.X : -point.X, corner < 2 ? point.Y : shape.Length - point.Y, point.Z);

        SheetBeadEdge.CubicChain Crease(int corner, int height, bool reverse)
        {
            var chain = Array.ConvertAll(traces[height], point => MapCorner(point, corner));
            chain[0] = Corner(corner, height);
            chain[^1] = Corner(corner, height + 1);
            if (reverse)
                Array.Reverse(chain);
            return new([.. chain]);
        }

        List<SheetBeadEdge> Band(int start, int end, int low, int high)
        {
            var edges = new List<SheetBeadEdge>(2 * (high - low) + 2) { new SheetBeadEdge.Line(Corner(start, low), Corner(end, low)) };
            for (var height = low; height < high; height++)
                edges.Add(Crease(end, height, false));
            edges.Add(new SheetBeadEdge.Line(Corner(end, high), Corner(start, high)));
            for (var height = high - 1; height >= low; height--)
                edges.Add(Crease(start, height, true));
            return edges;
        }

        void AddSide(BeadProfilePiece piece, SheetBeadProfilePart section, int start, int end, double sign,
            bool left, int low, int high)
        {
            var middle = piece.Evaluate(.5);
            var tangent = piece.Tangent(.5);
            var probe = new Point3d(sign * (-shape.HalfWidth + middle.X), shape.Length / 2, middle.Y);
            var normal = new Vector3d(-tangent.Y * sign, 0, tangent.X).Scale(outward);
            SheetBeadExtrusion? surface = piece.IsArc
                ? new(At(0), At(.5), At(1), new(0, shape.Length + 2 * shape.EndExpansion + 2 * BeadSupportPadding, 0)) : null;
            AddFace(Band(start, end, low, high), new(topSkin, left ? SheetBeadFacePart.Left : SheetBeadFacePart.Right, section),
                surface, probe, normal);

            Point3d At(double station)
            {
                var point = piece.Evaluate(station);
                return new(sign * (-shape.HalfWidth + point.X), -shape.EndExpansion - BeadSupportPadding, point.Y);
            }
        }

        void AddRamp(BeadProfilePiece piece, SheetBeadProfilePart section, int left, int right, double sign,
            bool start, int low, int high)
        {
            var middle = piece.Evaluate(.5);
            var tangent = piece.Tangent(.5);
            var probe = new Point3d(0, Y(middle.X), middle.Y);
            var normal = new Vector3d(0, -tangent.Y * sign, tangent.X).Scale(outward);
            SheetBeadExtrusion? surface = piece.IsArc
                ? new(At(0), At(.5), At(1), new(2 * shape.HalfWidth + 2 * BeadSupportPadding, 0, 0)) : null;
            AddFace(Band(left, right, low, high),
                new(topSkin, start ? SheetBeadFacePart.StartRamp : SheetBeadFacePart.EndRamp, section), surface, probe, normal);

            double Y(double coordinate) => start ? -shape.EndExpansion + coordinate : shape.Length + shape.EndExpansion - coordinate;

            Point3d At(double station)
            {
                var point = piece.Evaluate(station);
                return new(-shape.HalfWidth - BeadSupportPadding, Y(point.X), point.Y);
            }
        }

        void AddFace(List<SheetBeadEdge> edges, SheetBeadFaceId id, SheetBeadExtrusion? extrusion, Point3d probe, Vector3d normal)
        {
            if (BeadBoundaryNormal(edges).Dot(normal) < 0)
            {
                edges.Reverse();
                for (var i = 0; i < edges.Count; i++)
                    edges[i] = edges[i] is SheetBeadEdge.Line line
                        ? new SheetBeadEdge.Line(line.End, line.Start)
                        : new SheetBeadEdge.CubicChain([.. ((SheetBeadEdge.CubicChain)edges[i]).Controls.Reverse()]);
            }
            var point = world(probe);
            SheetBeadExtrusion? placed = extrusion is { } surface
                ? new(world(surface.Start), world(surface.Midpoint), world(surface.End),
                    world(surface.Start.Along(surface.Sweep, 1)).OffsetFrom(world(surface.Start)))
                : null;
            faces.Add(new(id, [.. edges.Select(WorldEdge)], placed, point, world(probe.Along(normal, 1)).OffsetFrom(point)));
        }

        SheetBeadEdge WorldEdge(SheetBeadEdge edge) => edge is SheetBeadEdge.Line line
            ? new SheetBeadEdge.Line(world(line.Start), world(line.End))
            : new SheetBeadEdge.CubicChain([.. ((SheetBeadEdge.CubicChain)edge).Controls.Select(world)]);
    }

    private static Vector3d BeadBoundaryNormal(List<SheetBeadEdge> edges)
    {
        var points = new List<Point3d>();
        foreach (var edge in edges)
            if (edge is SheetBeadEdge.Line line)
                points.Add(line.Start);
            else if (edge is SheetBeadEdge.CubicChain chain)
                for (var i = 0; i < chain.Controls.Length - 1; i++)
                    points.Add(chain.Controls[i]);
        var normal = default(Vector3d);
        var origin = points[0];
        for (var i = 1; i + 1 < points.Count; i++)
            normal = normal.Add(points[i].OffsetFrom(origin).Cross(points[i + 1].OffsetFrom(origin)));
        return normal;
    }
}
