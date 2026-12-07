// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the iterative plane partition tree from SolidCore's faceted_exchange/difference.rs. See NOTICE.

namespace TedToolkit.Geometry;

internal static partial class FacetDifference
{
    private sealed class Partition
    {
        internal readonly List<Piece> Facing = [];
        internal readonly List<Piece> Against = [];
        internal readonly List<Piece> Front = [];
        internal readonly List<Piece> Back = [];
    }

    private sealed class Work(long budget, double tolerance)
    {
        private long _remaining = budget;

        internal Partition Split(Plane plane, List<Piece> faces)
        {
            var pieces = new Partition();
            foreach (var piece in faces)
            {
                _remaining -= piece.Corners.Count;
                if (_remaining < 0)
                    throw new WorkLimitException();
                var mask = 0;
                foreach (var point in piece.Corners)
                    mask |= Side(plane, point);
                switch (mask)
                {
                    case 0:
                        (plane.Normal.Dot(piece.Plane.Normal) > 0 ? pieces.Facing : pieces.Against).Add(piece);
                        break;
                    case 1:
                        pieces.Front.Add(piece);
                        break;
                    case 2:
                        pieces.Back.Add(piece);
                        break;
                    default:
                        SplitCrossing(plane, piece, pieces);
                        break;
                }
            }
            return pieces;
        }

        private int Side(Plane plane, Vector3d point)
        {
            var distance = plane.Normal.Dot(point) - plane.At;
            return distance > tolerance ? 1 : distance < -tolerance ? 2 : 0;
        }

        private void SplitCrossing(Plane plane, Piece piece, Partition pieces)
        {
            var front = new List<Vector3d>();
            var back = new List<Vector3d>();
            for (var i = 0; i < piece.Corners.Count; i++)
            {
                var a = piece.Corners[i];
                var b = piece.Corners[(i + 1) % piece.Corners.Count];
                var (sa, sb) = (Side(plane, a), Side(plane, b));
                if (sa != 2)
                    front.Add(a);
                if (sa != 1)
                    back.Add(a);
                if ((sa | sb) == 3)
                {
                    var edge = b.Subtract(a);
                    var parameter = (plane.At - plane.Normal.Dot(a)) / plane.Normal.Dot(edge);
                    var intersection = a.Add(edge.Scale(parameter));
                    front.Add(intersection);
                    back.Add(intersection);
                }
            }
            if (front.Count >= 3)
                pieces.Front.Add(new(piece.Plane, front));
            if (back.Count >= 3)
                pieces.Back.Add(new(piece.Plane, back));
        }
    }

    private sealed class Node
    {
        internal Plane? Plane;
        internal List<Piece> Faces = [];
        internal int? Front;
        internal int? Back;
    }

    private sealed class Tree
    {
        private readonly List<Node> _nodes = [new()];

        internal Tree(List<Piece> faces, Work work) => Add(faces, work);

        internal void Add(List<Piece> faces, Work work)
        {
            var stack = new Stack<(int Node, List<Piece> Faces)>();
            stack.Push((0, faces));
            while (stack.TryPop(out var item))
            {
                if (item.Faces.Count == 0)
                    continue;
                var node = _nodes[item.Node];
                var plane = node.Plane ?? item.Faces[0].Plane;
                node.Plane = plane;
                var split = work.Split(plane, item.Faces);
                node.Faces.AddRange(split.Facing);
                node.Faces.AddRange(split.Against);
                AddChild(ref node.Back, split.Back);
                AddChild(ref node.Front, split.Front);
            }

            void AddChild(ref int? link, List<Piece> child)
            {
                if (child.Count == 0)
                    return;
                if (!link.HasValue)
                {
                    link = _nodes.Count;
                    _nodes.Add(new());
                }
                stack.Push((link.Value, child));
            }
        }

        internal void Invert()
        {
            foreach (var node in _nodes)
            {
                node.Plane = node.Plane?.Reverse();
                foreach (var face in node.Faces)
                    face.Reverse();
                (node.Front, node.Back) = (node.Back, node.Front);
            }
        }

        internal void ClipAgainst(Tree other, Work work)
        {
            foreach (var node in _nodes)
                node.Faces = other.Outside(node.Faces, work);
        }

        private List<Piece> Outside(List<Piece> faces, Work work)
        {
            var kept = new List<Piece>();
            var stack = new Stack<(int? Node, List<Piece> Faces)>();
            stack.Push((0, faces));
            while (stack.TryPop(out var item))
            {
                if (item.Faces.Count == 0)
                    continue;
                if (item.Node is not { } id || _nodes[id].Plane is not { } plane)
                {
                    kept.AddRange(item.Faces);
                    continue;
                }
                var node = _nodes[id];
                var split = work.Split(plane, item.Faces);
                if (node.Back.HasValue)
                {
                    split.Back.AddRange(split.Against);
                    stack.Push((node.Back, split.Back));
                }
                split.Front.AddRange(split.Facing);
                stack.Push((node.Front, split.Front));
            }
            return kept;
        }

        internal List<Piece> GetFaces()
        {
            var faces = new List<Piece>();
            var stack = new Stack<int>();
            stack.Push(0);
            while (stack.TryPop(out var index))
            {
                var node = _nodes[index];
                faces.AddRange(node.Faces);
                if (node.Back is { } back)
                    stack.Push(back);
                if (node.Front is { } front)
                    stack.Push(front);
            }
            return faces;
        }
    }
}
