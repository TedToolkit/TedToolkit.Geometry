// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the first, second, and third derivative lifts used by surface/volume/p1.rs.

namespace TedToolkit.Geometry;

internal readonly ref struct VolumeDerivativeJet(int order, ReadOnlySpan<Vector3d> partials, Frame3d? inputFrame)
{
    private readonly ReadOnlySpan<Vector3d> _partials = partials;

    internal Vector3d First(Vector3d a) => Linear(InFrame(a));

    internal Vector3d Second(Vector3d a, Vector3d b, Vector3d ab) =>
        Linear(InFrame(ab)).Add(Bilinear(InFrame(a), InFrame(b)));

    internal Vector3d Third(Vector3d a, Vector3d b, Vector3d c, Vector3d ab, Vector3d ac, Vector3d bc, Vector3d abc)
    {
        a = InFrame(a);
        b = InFrame(b);
        c = InFrame(c);
        return Linear(InFrame(abc))
            .Add(Bilinear(InFrame(ab), c))
            .Add(Bilinear(InFrame(ac), b))
            .Add(Bilinear(InFrame(bc), a))
            .Add(Trilinear(a, b, c));
    }

    internal void ComposeVolume(ReadOnlySpan<Vector3d> inner, Span<Vector3d> result)
    {
        if (order == 0)
            return;
        for (var i = 0; i < 3; i++)
        {
            var at = Index(order, i);
            result[at] = First(inner[at]);
            if (order < 2)
                continue;
            for (var j = i; j < 3; j++)
            {
                var ij = Index(order, i, j);
                result[ij] = Second(inner[at], inner[Index(order, j)], inner[ij]);
                if (order < 3)
                    continue;
                for (var k = j; k < 3; k++)
                {
                    var ijk = Index(order, i, j, k);
                    result[ijk] = Third(inner[at], inner[Index(order, j)], inner[Index(order, k)],
                        inner[ij], inner[Index(order, i, k)], inner[Index(order, j, k)], inner[ijk]);
                }
            }
        }
    }

    internal static int Index(int order, int a, int b = -1, int c = -1)
    {
        return VolumeMap3d.PartialIndex(order, Count(0), Count(1), Count(2));

        int Count(int axis) => (a == axis ? 1 : 0) + (b == axis ? 1 : 0) + (c == axis ? 1 : 0);
    }

    private Vector3d InFrame(Vector3d vector) => inputFrame is { } frame ? frame.ToLocal(vector) : vector;

    private Vector3d Linear(Vector3d vector) => _partials[Index(order, 0)].Scale(vector.X)
        .Add(_partials[Index(order, 1)].Scale(vector.Y)).Add(_partials[Index(order, 2)].Scale(vector.Z));

    private Vector3d Bilinear(Vector3d first, Vector3d second)
    {
        var sum = default(Vector3d);
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
            sum = sum.Add(_partials[Index(order, i, j)].Scale(Component(first, i) * Component(second, j)));
        return sum;
    }

    private Vector3d Trilinear(Vector3d first, Vector3d second, Vector3d third)
    {
        var sum = default(Vector3d);
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
        for (var k = 0; k < 3; k++)
            sum = sum.Add(_partials[Index(order, i, j, k)].Scale(Component(first, i) * Component(second, j) * Component(third, k)));
        return sum;
    }

    private static double Component(Vector3d vector, int axis) =>
        axis switch { 0 => vector.X, 1 => vector.Y, _ => vector.Z };
}
