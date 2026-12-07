// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the closed forms and control nets in topology/brep/primitive_outward.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static readonly Interval PrimitivePi = new(Math.PI, Math.BitIncrement(Math.PI));
    private static readonly Interval QuarterCircleWeight = RoundedInterval.Outward(Math.Sqrt(.5), Math.Sqrt(.5));

    private enum PrimitiveTrim { Rectangle, BottomDisc, TopDisc }

    private sealed record PrimitiveFace(int DegreeU, int DegreeV, int CountV, RoundedSplineControl[] Net,
        PrimitiveTrim Trim = PrimitiveTrim.Rectangle, bool PoleEnds = false)
    {
        public int CountU => Net.Length / CountV;

        public RoundedSplineControl[] Boundary(ReadOnlySpan<RoundedSplineControl> net, int side, bool reverse)
        {
            var alongU = side is 0 or 2;
            var controls = new RoundedSplineControl[alongU ? CountU : CountV];
            for (var i = 0; i < controls.Length; i++)
            {
                var u = alongU ? i : side == 1 ? CountU - 1 : 0;
                var v = alongU ? side == 2 ? CountV - 1 : 0 : i;
                controls[reverse ? controls.Length - 1 - i : i] = net[u * CountV + v];
            }
            return controls;
        }
    }

    private sealed record PrimitiveModel(PrimitiveFace[] Faces, Interval Volume);

    private static PrimitiveModel? ReadPrimitiveModel(BrepPrimitiveTemplate template)
    {
        switch (template)
        {
            case BrepPrimitiveTemplate.Box { Length: var x, Width: var y, Height: var z }
                when Positive(x) && Positive(y) && Positive(z):
                return new(
                [
                    Plane(new(0, 0, 0), new(0, y, 0), new(x, 0, 0)),
                    Plane(new(0, 0, z), new(x, 0, 0), new(0, y, 0)),
                    Plane(new(0, 0, 0), new(0, 0, z), new(0, y, 0)),
                    Plane(new(x, 0, 0), new(0, y, 0), new(0, 0, z)),
                    Plane(new(0, 0, 0), new(x, 0, 0), new(0, 0, z)),
                    Plane(new(0, y, 0), new(0, 0, z), new(x, 0, 0)),
                ], ((Interval)x).TightMultiply(y).TightMultiply(z));
            case BrepPrimitiveTemplate.Cylinder { Radius: var r, Height: var h } when Positive(r) && Positive(h):
                var d = ((Interval)r).TightMultiply(2);
                return new(
                [
                    Revolve([(r, 0, 1), (r, h, 1)], 1),
                    Plane(new(-r, -r, 0), new(0, d, 0), new(d, 0, 0), PrimitiveTrim.BottomDisc),
                    Plane(new(-r, -r, h), new(d, 0, 0), new(0, d, 0), PrimitiveTrim.TopDisc),
                ], PrimitivePi.TightMultiply(r).TightMultiply(r).TightMultiply(h));
            case BrepPrimitiveTemplate.Sphere { Radius: var r } when Positive(r):
                return new([Revolve([(0, -r, 1), (r, -r, QuarterCircleWeight), (r, 0, 1),
                    (r, r, QuarterCircleWeight), (0, r, 1)], 2, poleEnds: true)],
                    ((Interval)4).TightDivide(3).TightMultiply(PrimitivePi).TightMultiply(r).TightMultiply(r).TightMultiply(r));
            case BrepPrimitiveTemplate.Torus { MajorRadius: var major, MinorRadius: var r }
                when Positive(major) && Positive(r) && major > r:
                var profile = PrimitiveCircle().Select(p => (((Interval)major).TightAdd(((Interval)r).TightMultiply(p.X)),
                    ((Interval)r).TightMultiply(p.Y), p.Weight)).ToArray();
                return new([Revolve(profile, 2)], ((Interval)2).TightMultiply(PrimitivePi).TightMultiply(PrimitivePi)
                    .TightMultiply(major).TightMultiply(r).TightMultiply(r));
            default:
                return null;
        }

        static bool Positive(double value) => value > 0 && double.IsFinite(value);
    }

    private static PrimitiveFace Plane(RoundedVector3d origin, RoundedVector3d u, RoundedVector3d v,
        PrimitiveTrim trim = PrimitiveTrim.Rectangle) =>
        new(1, 1, 2, [Homogeneous(origin, 1), Homogeneous(origin + v, 1),
            Homogeneous(origin + u, 1), Homogeneous(origin + u + v, 1)], trim);

    private static PrimitiveFace Revolve((Interval Radius, Interval Height, Interval Weight)[] profile, int degree,
        bool poleEnds = false)
    {
        var net = new List<RoundedSplineControl>(9 * profile.Length);
        foreach (var direction in PrimitiveCircle())
            foreach (var row in profile)
                net.Add(Homogeneous(new(row.Radius.TightMultiply(direction.X), row.Radius.TightMultiply(direction.Y), row.Height),
                    direction.Weight.TightMultiply(row.Weight)));
        return new(2, degree, profile.Length, net.ToArray(), PoleEnds: poleEnds);
    }

    private static (double X, double Y, Interval Weight)[] PrimitiveCircle() =>
    [
        (1, 0, 1), (1, 1, QuarterCircleWeight), (0, 1, 1), (-1, 1, QuarterCircleWeight),
        (-1, 0, 1), (-1, -1, QuarterCircleWeight), (0, -1, 1), (1, -1, QuarterCircleWeight), (1, 0, 1),
    ];

    private static RoundedSplineControl Homogeneous(RoundedVector3d point, Interval weight) =>
        new(point.X.TightMultiply(weight), point.Y.TightMultiply(weight), point.Z.TightMultiply(weight), weight);
}
