// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the unchanged-input pointer-pass shortcut in topology/stamped.rs and topology/brep/validation/assert_valid.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // Native arenas track mutable access. Some managed construction paths hold aliases to the backing
    // arrays, so compare the actual inputs to CheckTopology before reusing a successful pointer pass.
    // A stored reading is paired with its originating Brep by the validation memo.
    internal long[]? CaptureTopologyReading(CancellationToken token, long[]? previous = null)
    {
        var fields = previous is null ? new List<long>() : null;
        var index = 0;
        var matches = true;
        void Write(long value)
        {
            // Bound the retained and temporary storage. Larger bodies take the normal validation path.
            if (!matches) return;
            if (index == 65536 || previous is not null && (index == previous.Length || previous[index] != value))
            {
                matches = false;
                return;
            }
            fields?.Add(value);
            index++;
        }
        void Number(double value) => Write(BitConverter.DoubleToInt64Bits(value));
        void Optional(int? index) => Write(index is int i ? i : long.MinValue);
        Number(Tolerance);
        Write(_vertices.Length);
        foreach (var vertex in _vertices)
        {
            token.ThrowIfCancellationRequested();
            Number(vertex.Point.X); Number(vertex.Point.Y); Number(vertex.Point.Z);
            Number(vertex.Tolerance);
        }
        Write(_edges.Length);
        foreach (var edge in _edges)
        {
            token.ThrowIfCancellationRequested();
            if (edge.Curve is not (BSplineCurve or LineSegment3d)) return null;
            Optional(edge.StartVertex?.Index); Optional(edge.EndVertex?.Index);
            Number(edge.Interval.Min); Number(edge.Interval.Max); Number(edge.Tolerance);
            Number(edge.Curve.DomainStart); Number(edge.Curve.DomainEnd);
        }
        Write(_loops.Length);
        foreach (var loop in _loops)
        {
            token.ThrowIfCancellationRequested();
            Optional(loop.Vertex?.Index);
            Write(loop.Edges.Length);
            foreach (var use in loop.Edges)
            {
                Write(use.Edge.Index);
                Write(use.IsReversed ? 1 : 0);
            }
            Write(loop.TrimCount);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                Optional(trim.Edge?.Index); Optional(trim.SingularVertex?.Index);
                Write(trim.IsReversed ? 1 : 0);
            }
        }
        Write(_faces.Length);
        foreach (var face in _faces)
        {
            token.ThrowIfCancellationRequested();
            Write(face.Loops.Length);
            foreach (var loop in face.Loops) Write(loop.Index);
        }
        Write(_shells.Length);
        foreach (var shell in _shells)
        {
            token.ThrowIfCancellationRequested();
            Write(shell.Region.Index); Optional(shell.Vertex?.Index);
            Write(shell.Faces.Length);
            foreach (var use in shell.Faces)
            {
                Write(use.Face.Index); Write(use.IsReversed ? 1 : 0);
            }
            Write(shell.WireEdges.Length);
            foreach (var edge in shell.WireEdges) Write(edge.Index);
        }
        Write(_regions.Length);
        foreach (var region in _regions)
        {
            token.ThrowIfCancellationRequested();
            Write(region.IsExterior ? 1 : 0);
            Write(region.Shells.Length);
            foreach (var shell in region.Shells) Write(shell.Index);
        }
        Optional(_authoredRadialUses?.Length);
        if (_authoredRadialUses is { } cycles)
        foreach (var cycle in cycles)
        {
            token.ThrowIfCancellationRequested();
            Optional(cycle?.Length);
            if (cycle is null) continue;
            foreach (var use in cycle)
            {
                Write(use.Face.Index); Write(use.LoopIndex); Write(use.TrimIndex);
                Write(use.IsUpper ? 1 : 0);
            }
        }
        return matches && (previous is null || index == previous.Length) ? previous ?? fields!.ToArray() : null;
    }
}
