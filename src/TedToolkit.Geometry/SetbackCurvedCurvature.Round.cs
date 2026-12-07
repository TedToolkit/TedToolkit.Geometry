// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts round_row_k in SolidCore's blend/blend_setback/curved.rs.

namespace TedToolkit.Geometry;

internal static partial class SetbackCurvedCurvature
{
    internal static double ReadRoundBound(SetbackEndSection section, Vector3d into,
        bool startOnPlane = false, bool endOnPlane = false, bool lineSpine = false)
    {
        var secondJet = section.Second ?? throw new ArgumentException("The round bound requires second derivatives.", nameof(section));
        var sectionCurve = section.Position;
        var degree = sectionCurve.Degree;
        var width = degree + 1;
        var controls = new HomogeneousPoint3d[3 * width];
        for (var i = 0; i < width; i++)
        {
            var position = sectionCurve.ControlPoints[i];
            var first = section.First.ControlPoints[i];
            var second = secondJet.ControlPoints[i];
            controls[i] = position;
            controls[width + i] = Add(position, first, .5);
            controls[2 * width + i] = Add(Add(position, first, 1), second, .5);
        }

        var start = sectionCurve.Evaluate(0);
        var mid = sectionCurve.Evaluate(.5);
        var end = sectionCurve.Evaluate(1);
        if (!Circle3d.TryGetCircumcenter(start, mid, end, out var center, out _))
            throw new ArgumentException("The round's end section must be a circular arc.", nameof(section));
        var radius = start.OffsetFrom(center).Length;
        if (!(radius > 0 && double.IsFinite(radius)))
            throw new ArgumentException("The round's end section must have a finite positive radius.", nameof(section));

        var net = new SetbackBezierNet(2, degree, controls);
        var products = new BernsteinTensor.Products();
        var h = net.ReadHomogeneousCoordinates();
        var offset = RelativeCoordinates(h, center);
        var w = AtEnd(h[3]);
        var w2 = products.Multiply(w, w);
        var sphere = BernsteinTensor.Constant(0);
        foreach (var coordinate in offset)
        {
            var row = AtEnd(coordinate);
            sphere = sphere.AddScaled(1, products.Multiply(row, row));
        }
        var radiusSquared = radius * radius;
        var sphereError = sphere.AddScaled(-radiusSquared, w2).MaximumMagnitude();
        var sphereScale = sphere.MaximumMagnitude() + radiusSquared * w2.MaximumMagnitude();
        if (!(sphereError <= 1e-11 * sphereScale))
            throw new ArgumentException("The round's end section must be a circular arc.", nameof(section));

        var curvature = SetbackPatchConvexity.ReadCurvature(net, into);
        var orientation = AtEnd(curvature.Orientation);
        var radialOrientation = AtEnd(SetbackPatchConvexity.ReadFieldDeterminant(h, offset, products));
        var sign = SetbackPatchConvexity.ReadOrientation(orientation, Depth);
        var radialSign = SetbackPatchConvexity.ReadOrientation(radialOrientation, Depth);
        if (sign == 0 || radialSign == 0)
            throw new ArgumentException("The round's end section turns across the supplied direction.", nameof(into));

        var w4 = products.Multiply(w2, w2);
        BernsteinTensor[] secondForm = [AtEnd(curvature.L), AtEnd(curvature.M), AtEnd(curvature.N)];
        var firstForm = ReadFirstForm(h, products);
        for (var i = 0; i < 3; i++)
        {
            secondForm[i] = products.Multiply(w4, secondForm[i]).Scale(sign * radius);
            firstForm[i] = products.Multiply(radialOrientation, AtEnd(firstForm[i])).Scale(radialSign);
        }
        // A planar rail is straight and already tangent to the support.
        // Its pure rail and mixed normal curvatures vanish at that end.
        for (var i = 0; i < 2; i++)
            secondForm[i] = lineSpine ? BernsteinTensor.Constant(0) : secondForm[i].ClearVSides(startOnPlane, endOnPlane);

        if (Certifies(0))
            return 0;
        var low = -1 / radius;
        var high = 0d;
        for (var i = 0; i < 64 && !Certifies(low); i++)
        {
            high = low;
            low *= 2;
        }
        if (!Certifies(low))
            throw new ArithmeticException("The round's least normal curvature could not be bounded.");
        while (high - low > 1e-13 * Math.Abs(low))
        {
            var middle = .5 * (low + high);
            if (middle == low || middle == high)
                break;
            if (Certifies(middle))
                low = middle;
            else
                high = middle;
        }
        return low;

        bool Certifies(double minimum)
        {
            var entries = new BernsteinTensor[3];
            Span<double> scale = stackalloc double[3];
            for (var i = 0; i < 3; i++)
            {
                entries[i] = secondForm[i].AddScaled(-minimum, firstForm[i]);
                scale[i] = secondForm[i].MaximumMagnitude() + Math.Abs(minimum) * firstForm[i].MaximumMagnitude();
            }
            return CheckPositiveSemidefinite(entries, scale, 1, products, SetbackCurvedRounding.Plain) == BernsteinSign.Nonnegative;
        }

        static BernsteinTensor AtEnd(BernsteinTensor tensor) =>
            new(0, tensor.DegreeV, tensor.Controls[..(tensor.DegreeV + 1)].ToArray());

        static HomogeneousPoint3d Add(HomogeneousPoint3d a, HomogeneousPoint3d b, double scale) =>
            new(a.Numerator.Add(b.Numerator.Scale(scale)), a.Weight + scale * b.Weight);
    }
}
